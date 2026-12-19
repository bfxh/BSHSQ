//! # vxl-phys-sim-runtime
//!
//! **模拟器运行时层**：把 [`vxl_phys_sim::Scene`] 一次性映射成 BSHSQ 的
//! `vxl_phys::World`，之后每 tick 只做 `World::step` + 读回快照。
//!
//! 这里不复制任何碰撞/求解逻辑：
//! - 宽相/窄相/求解/积分/CCD 全在 BSHSQ 的管线里；
//! - 本层只负责体号映射、固定步时钟、快照缓冲复用；
//! - `SimId` 与 `BodyId` 分离，场景模型可以换后端而体号不变。
//!
//! 性能约束：正常路径每 tick 不分配（`Snapshot` 在构造期按体数预分配），
//! 快照按场景插入序读取 SoA，顺序固定。
//! `PHYSICS-FIDELITY-RULE: NO-SIMPLIFICATION`：本层是游戏/模拟运行时，不复制、不简化、不绕过物理规则；只做精确编排与读回，优化必须逐位等价。
//! 叙事接入：`attach_story` 把 `vxl_story::StoryRunner` 挂上来之后，
//! 剧情到终态或状态被判破损时，玩家驱动（`set_kinematic_*`）会被拒绝；
//! 自由体照常演算。见 [`Runtime::story_allows_motion`]。

#![forbid(unsafe_code)]

mod config;
mod rewind;
mod save_file;
mod save_ring;
mod save_runtime;
mod story_link;
mod world_gate;

pub use config::RuntimeConfig;
pub use rewind::SavePoint;
pub use save_file::{DirLock, FileError, FileLoad, RollbackBar, SaveDir, StoreError};
pub use save_ring::{Autosave, DiskDone, FrameReport, LoadReport, SaveRing, RING_SLOTS};
pub use save_runtime::{
    seal as seal_save, upgrade_v1 as upgrade_save_v1, LoadOutcome, SaveIoError,
    MAGIC as SAVE_MAGIC, SAVE_HISTORY, VERSION as SAVE_VERSION,
};
pub use world_gate::{GuardError, WorldBreak, WorldGuardExt, WorldReq};

use vxl_phys::{BodyBuildExt, BodyId, KinematicExt, World};
use vxl_phys_sim::{
    BodyKind, BodyState, ClockError, FixedClock, Scene, SceneError, SimId, Snapshot,
};
use vxl_story::{BeatId, Step, StoryRunner, Violation};

use story_link::StoryLink;

/// 运行时构造/驱动错误。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RuntimeError {
    /// 场景构建失败。
    Scene(SceneError),
    /// 配置的固定步长非法。
    Clock(ClockError),
    /// 场景里没有这个 `SimId`。
    UnknownBody(SimId),
    /// 该体不是运动学体，不能按运动学方式驱动。
    NotKinematic(SimId),
    /// 运行时没有接入叙事层。
    NoStory,
    /// 叙事状态被审计判为破损（`breaks` 条），歪档不许驱动世界。
    StoryDamaged(usize),
    /// 剧情已到终态，玩家驱动被冻结。
    StoryFrozen(BeatId),
    /// 叙事推进被拒（原因见 `vxl_story::Violation`，叙事层已记日志）。
    StoryRejected(Violation),
    /// 目标节点的**世界不变量**不成立，推进被拒（剧情与世界都没动）。
    WorldRejected(WorldBreak),
    /// 当前节点的世界不变量被违反（`breaks` 条），这一帧不许推进。
    WorldBroken(usize),
    /// 该体没有绑定在当前剧情节点上（接了绑定表之后才可能发生）。
    NotBoundToBeat {
        /// 被拒的体。
        id: SimId,
        /// 当前剧情节点。
        beat: BeatId,
    },
    /// 找不到与目标剧情节点配对的物理存档点（剧情**没退**，两边仍对齐）。
    NoSavePoint(BeatId),
    /// 物理存档点的体数与当前世界不符（不属同一个世界，拒绝写回）。
    SaveShape {
        /// 存档里的体数。
        expected: usize,
        /// 当前世界的体数。
        found: usize,
    },
    /// 回滚屏障写不进去：拒绝回滚（状态一个字节都没动），避免崩后读回未来档。
    RollbackBarrier,
}

impl From<SceneError> for RuntimeError {
    fn from(value: SceneError) -> Self {
        Self::Scene(value)
    }
}

impl From<ClockError> for RuntimeError {
    fn from(value: ClockError) -> Self {
        Self::Clock(value)
    }
}

impl std::fmt::Display for RuntimeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Scene(err) => write!(f, "scene error: {err}"),
            Self::Clock(err) => write!(f, "clock error: {err}"),
            Self::UnknownBody(id) => write!(f, "unknown body: {id:?}"),
            Self::NotKinematic(id) => write!(f, "body is not kinematic: {id:?}"),
            Self::NoStory => write!(f, "no story attached"),
            Self::StoryDamaged(count) => write!(f, "story state is damaged: {count} break(s)"),
            Self::StoryFrozen(id) => write!(f, "story is frozen at terminal beat {}", id.0),
            Self::StoryRejected(violation) => write!(f, "story rejected the step: {violation}"),
            Self::NotBoundToBeat { id, beat } => {
                write!(f, "body {id:?} is not bound to beat {}", beat.0)
            }
            Self::NoSavePoint(id) => {
                write!(f, "no physics save point paired with beat {}", id.0)
            }
            Self::SaveShape { expected, found } => write!(
                f,
                "save point shape mismatch: saved {expected} bodies, world has {found}"
            ),
            Self::RollbackBarrier => write!(f, "could not persist the rollback barrier"),
            Self::WorldRejected(broken) => write!(
                f,
                "world invariant #{} of beat {} rejected the entry (body {:?})",
                broken.req, broken.beat.0, broken.body
            ),
            Self::WorldBroken(n) => write!(f, "{n} world invariant(s) broken at the current beat"),
        }
    }
}

impl std::error::Error for RuntimeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scene(err) => Some(err),
            Self::Clock(err) => Some(err),
            Self::StoryRejected(violation) => Some(violation),
            Self::UnknownBody(_)
            | Self::NotKinematic(_)
            | Self::NoStory
            | Self::StoryDamaged(_)
            | Self::StoryFrozen(_)
            | Self::NoSavePoint(_)
            | Self::SaveShape { .. }
            | Self::RollbackBarrier
            | Self::NotBoundToBeat { .. }
            | Self::WorldRejected(_)
            | Self::WorldBroken(_) => None,
        }
    }
}

/// 绑定的存档目录健康状态（[`Runtime::bind_save_dir`] 的结果，可随时查询）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SaveDirHealth {
    /// 还没绑定目录。
    Unbound,
    /// 目录可用：没有屏障，或屏障完好且回滚序号已恢复。
    Ready,
    /// `rollback.bar` 解不开（fail-closed）：读档与写档都会拒绝；用
    /// [`SaveDir::quarantine_barrier`] 隔离坏屏障后，下一次绑定/写档自动恢复。
    BarrierCorrupt,
    /// 屏障文件读不出来（其它 I/O 错）；下一次绑定/写档会重试。
    Unreadable,
}

/// 一帧自愈推进的结果（[`Runtime::step_recovering`]）。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Tick {
    /// 这一帧为了自愈退了几格（0 = 根本没坏，直接推进）。
    pub rewound: u32,
    /// 推进之后剧情停在哪（没接叙事层时为 `BeatId(0)`）。
    pub at: BeatId,
}

/// 场景 + BSHSQ 世界 + 固定步时钟。
pub struct Runtime {
    world: World,
    clock: FixedClock,
    scene: Scene,
    /// 按 `SimId` 稠密索引；`scene.push` 保证 `0..n`。
    bodies: Vec<BodyId>,
    snapshot: Snapshot,
    /// **快照是否过期**：`false` 且上一帧 `world.is_idle()` ⇒ [`Self::snapshot`] 只刷新
    /// `tick`/`time_s`，跳过全量重填（100 万体 10.9 ms → 0）。任何能改世界的出口
    /// （非 idle 的 `step`、`presettle`、`world_mut`、运动学驱动）都必须把它标 `true`。
    snapshot_dirty: bool,
    /// **强制整表重建**：逃逸口/读档/回滚等绕过正常 `step` 的改动无法用活跃位推断
    /// 哪些行变了 ⇒ 置 `true`；正常 `step` 只置 `snapshot_dirty`（走增量）。
    snapshot_full: bool,
    /// 上次快照时每一行是否为「动态/运动学且清醒」：增量更新据此覆盖刚睡下那一帧。
    snapshot_active: Vec<bool>,
    /// 自上次快照以来醒过/被 NaN 隔离修复过的世界体号：覆盖两次 snapshot 之间完成
    /// 「醒→动→再睡」的体（末态 awake=false，按清醒位判断会漏刷）。
    snapshot_touched: Vec<bool>,
    story: StoryLink,
    /// **剧情节点 → 场景体号**。空 = 不限制驱动（默认、向后兼容）；一旦有绑定，
    /// 每帧只允许驱动**当前节点**绑定的体 —— 剧情没到那一段，玩家就推不动它。
    beat_bodies: Vec<(BeatId, Vec<SimId>)>,
    /// **物理存档点栈**：与剧情检查点同深、同一次触发（`advance_story` 前留底），
    /// 让 `rewind*` 能把世界和剧情一起退。上限见 [`rewind::MAX_SAVES`]。
    saves: Vec<SavePoint>,
    /// **自动存档环**：坏档不等于进度全丢 —— 从新到旧试，第一个健康的胜出。
    /// 只存字节，不占世界的结构；容量见 [`save_ring::RING_SLOTS`]。
    ring: SaveRing,
    /// **节点 → 世界不变量**。规则不是状态：不进存档、不随回滚变化；
    /// 进节点时验目标、每拍验当前，见 [`Runtime::guard_beat`]。
    guards: Vec<(BeatId, Box<[WorldReq]>)>,
    /// 绑定的存档目录：`rewind*` 成功后在盘上落回滚屏障，保证“回滚后崩掉”
    /// 重启时也不会把回滚前的未来档读回来。由自动存档入口自动绑定。
    save_dir: Option<SaveDir>,
    /// 回滚序号：每次回滚 +1；后台 worker 捕获旧序号后不再 commit。
    rollback_seq: u64,
    /// 最近一次绑定存档目录的健康状态（坏屏障不静默，见 [`Runtime::save_dir_health`]）。
    save_dir_health: SaveDirHealth,
}

impl Runtime {
    /// 把场景一次性映射进 BSHSQ `World`，使用默认物理配置。
    ///
    /// 默认配置是 **串行**（`threads = 1`）且 **2 子步 × 3 次速度迭代**，用于确定性
    /// 回归；要并行或换成真实度预设，用 [`Self::with_config`]。
    pub fn new(scene: Scene) -> Result<Self, RuntimeError> {
        Self::with_config(scene, RuntimeConfig::default())
    }

    /// 用显式 [`RuntimeConfig`] 把场景映射进 BSHSQ `World`。
    ///
    /// `config.phys.gravity` 会被 `scene.gravity()` 覆盖：场景是重力的唯一真源。
    /// 其余字段原样交给 `World::new`；入口收口可能钳制非法值，构造后以
    /// `runtime.world().config` 为准。
    pub fn with_config(scene: Scene, config: RuntimeConfig) -> Result<Self, RuntimeError> {
        let mut phys = config.phys;
        phys.gravity = scene.gravity();
        let mut world = World::new(phys);

        let mut bodies = Vec::with_capacity(scene.len());
        for spec in scene.bodies() {
            let id = match spec.kind {
                BodyKind::Static => world.add_static(spec.shape, spec.position, spec.rotation),
                BodyKind::Dynamic => {
                    world.add_dynamic(spec.shape, spec.position, spec.rotation, spec.density)
                }
                BodyKind::Kinematic => {
                    world.add_kinematic(spec.shape, spec.position, spec.rotation)
                }
            };
            bodies.push(id);
        }

        let clock = FixedClock::new(world.config.dt)?;
        let scene_len = scene.len();
        let snapshot = Snapshot::with_capacity(scene_len);
        Ok(Self {
            world,
            clock,
            scene,
            bodies,
            snapshot,
            snapshot_dirty: true,
            snapshot_full: true,
            snapshot_active: Vec::with_capacity(scene_len),
            snapshot_touched: Vec::new(),
            story: StoryLink::empty(),
            beat_bodies: Vec::new(),
            saves: Vec::new(),
            ring: SaveRing::default(),
            guards: Vec::new(),
            save_dir: None,
            rollback_seq: 0,
            save_dir_health: SaveDirHealth::Unbound,
        })
    }

    /// 绑定存档目录：之后每次 `rewind*` 成功都会同步落一份回滚屏障。
    ///
    /// 自动存档入口（`Autosave::frame/tick_disk*`）会自动调用；手动驱动 `rewind`
    /// 又需要崩溃安全的调用方应显式绑定。
    ///
    /// 坏屏障不静默：`rollback.bar` 解不开时返回 [`StoreError::BarrierCorrupt`]，
    /// 并把 [`Runtime::save_dir_health`] 记为 [`SaveDirHealth::BarrierCorrupt`]。
    /// 目录仍然记下，但读写都会 fail-closed，直到用 [`SaveDir::quarantine_barrier`]
    /// 显式隔离坏屏障 —— 之后下一次绑定（或下一次自动存档入口）会重新读屏障并恢复。
    /// 同一目录已健康绑定时走零 I/O 的快路径，不重读盘。
    pub fn bind_save_dir(&mut self, dir: &SaveDir) -> Result<(), StoreError> {
        if self.save_dir.as_ref() == Some(dir) && self.save_dir_health == SaveDirHealth::Ready {
            return Ok(());
        }
        self.save_dir = Some(dir.to_owned());
        match dir.rollback_bar() {
            Ok(Some(bar)) => {
                self.rollback_seq = bar.seq;
                self.save_dir_health = SaveDirHealth::Ready;
                Ok(())
            }
            Ok(None) => {
                self.save_dir_health = SaveDirHealth::Ready;
                Ok(())
            }
            Err(StoreError::BarrierCorrupt) => {
                self.save_dir_health = SaveDirHealth::BarrierCorrupt;
                Err(StoreError::BarrierCorrupt)
            }
            Err(err) => {
                self.save_dir_health = SaveDirHealth::Unreadable;
                Err(err)
            }
        }
    }

    /// 最近一次绑定存档目录的健康状态（坏屏障在这里可查，不再静默跳过）。
    pub const fn save_dir_health(&self) -> SaveDirHealth {
        self.save_dir_health
    }

    /// 当前回滚序号（后台写档捕获用：比屏障旧就不 commit）。
    pub(crate) fn rollback_seq(&self) -> u64 {
        self.rollback_seq
    }

    /// 回滚前的落盘动作：把目标 epoch 与当前最大代次钉到屏障里。
    ///
    /// 返回 `false` 表示屏障写不进去；调用方必须在**动状态之前**拒绝回滚，
    /// 否则崩在下一帧补写之前会读回未来档。
    pub(crate) fn note_rollback_at(&mut self, epoch: u64) -> bool {
        let Some(dir) = self.save_dir.as_ref() else {
            self.rollback_seq = self.rollback_seq.wrapping_add(1);
            return true;
        };
        let next = self.rollback_seq.wrapping_add(1);
        match dir.mark_rollback(epoch, next) {
            Ok(_) => {
                self.rollback_seq = next;
                true
            }
            Err(_) => false,
        }
    }

    /// 推进一个固定 tick。
    pub fn step(&mut self) {
        self.world.step();
        self.clock.advance();
        // 早退帧（`World::is_idle`）零状态变化 ⇒ 上一份快照仍然有效，别白标脏。
        // 其余帧消费 World 的统一精确变更集：覆盖「同一步内醒→动→再睡」的外部热写
        // 与 NaN 修复体，不再靠活跃/修复两份列表拼补。
        if !self.world.is_idle() {
            let delta = self.world.arenas.delta();
            if !delta.changed.is_empty() {
                let world_len = self.world.bodies.len();
                if self.snapshot_touched.len() < world_len {
                    self.snapshot_touched.resize(world_len, false);
                }
                for &id in delta.changed {
                    if let Some(slot) = self.snapshot_touched.get_mut(id as usize) {
                        *slot = true;
                    }
                }
                self.snapshot_dirty = true;
            }
        }
        debug_assert_eq!(self.clock.tick(), self.world.tick);
    }

    /// **带叙事闸的 tick**：叙事状态被审计判为破损时**一帧都不推进**，世界停在原地等补齐。
    ///
    /// 返回 `Err` 的那条路在 `self.step()` **之前** return，所以时钟、世界、快照三者
    /// 一个都没动 —— “冻结”不只是没映射，是连时间都不消耗。
    ///
    /// 与 [`Self::step`] 的分工：`step` 是物理口径（基准、回放、没有故事的纯模拟都走它）；
    /// 这里是游戏口径 —— 故事崩了，物理世界就不许继续跑，"歪档"连一帧都演不了。
    /// 终态不拦：故事结束不等于世界冻结，玩家驱动另有 [`Self::story_allows_motion`]。
    pub fn step_gated(&mut self) -> Result<(), RuntimeError> {
        let damaged = self.story.damaged();
        if damaged > 0 {
            return Err(RuntimeError::StoryDamaged(damaged));
        }
        let broken = self.audit_world().len();
        if broken > 0 {
            return Err(RuntimeError::WorldBroken(broken));
        }
        self.step();
        Ok(())
    }

    /// **一帧（带自愈）**：叙事被审计判破损时，先退回最近的健康检查点，再推进这一帧。
    ///
    /// 与 [`Self::step_gated`] 的分工：那个是「坏了就冻住、等上层决定」，
    /// 这个是「坏了先自己退到还能演的地方」。一次账本错位（跳拍、少记一拍、
    /// 外部工具改档）不该把玩家永久卡在墙里 —— 退回去还能继续演，才叫试错机制。
    ///
    /// 规矩：
    /// - 只退到**审计全绿**的检查点：退完仍破损就继续退，最多把历史退完；
    /// - 退不动（没检查点、没有配对存档点）就按原地冻结报错，世界与时钟一格不动
    ///   （`rewind` 先定位后动手，失败不留半个状态）；
    /// - 退成功后照常推进一帧，返回退了几个与停在哪个节点。
    pub fn step_recovering(&mut self) -> Result<Tick, RuntimeError> {
        let mut fuel = self.saves.len() as u32 + 1;
        let mut rewound = 0u32;
        loop {
            let damaged = self.story.damaged();
            let broken = self.audit_world().len();
            if damaged == 0 && broken == 0 {
                break;
            }
            if fuel == 0 {
                return Err(if broken > 0 {
                    RuntimeError::WorldBroken(broken)
                } else {
                    RuntimeError::StoryDamaged(damaged)
                });
            }
            fuel -= 1;
            self.rewind()?;
            rewound += 1;
        }
        self.step();
        let at = match self.story() {
            Some(runner) => runner.state().cur(),
            None => BeatId(0),
        };
        Ok(Tick { rewound, at })
    }

    /// **装载后预沉降**：先推进一帧拿到接触集，再把「有真实接触且速度近零」的体置睡，
    /// 返回置睡个数。
    ///
    /// 用途：十万体静态摆放场景要 31 tick 才自然入睡，这 31 帧每帧都在解十万条地面接触
    /// （100–500 ms/帧，合计约 3 秒加载期重帧）；本函数把这段压到**一帧**。
    /// 判据与「不误睡悬空体」的理由见 `World::settle_initial`。
    ///
    /// **默认不调用**：只有调用方确认"场景初始已落定"时才用；落了 `drop` 高度或有初速的场景
    /// 不该调（那些体本来就在空中）。**不取代 `presettle` 之后的正常 `step`** —— tick/时钟照常推进。
    pub fn presettle(&mut self) -> usize {
        self.step();
        self.snapshot_dirty = true; // 置睡改了 `awake`/速度 ⇒ 快照必须重填
        self.snapshot_full = true;
        self.world.settle_initial()
    }

    pub fn clock(&self) -> FixedClock {
        self.clock
    }

    pub fn world(&self) -> &World {
        &self.world
    }

    /// **重置诊断计数器**（分相耗时 + 宽相内部细分）：只清统计，不动任何体状态
    /// ⇒ **不**把快照标脏。基准 / profiler 每帧调用就该走这里，而不是绕 `world_mut`。
    pub fn reset_diagnostics(&mut self) {
        self.world.reset_timings();
        self.world.broad.reset_breakdown_tick();
    }

    /// 可变世界（逃逸口）：拿它就直接改状态，绕过早退判据 ⇒ 快照必须重填。
    pub fn world_mut(&mut self) -> &mut World {
        self.snapshot_dirty = true;
        self.snapshot_full = true;
        &mut self.world
    }

    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// 读取当前帧快照；内部缓冲复用，返回借用直到下一次调用。
    ///
    /// **全睡帧复用**：上一帧走了早退（`World::is_idle`，零状态变化）且缓冲长度没变 ⇒
    /// 体状态与上一份**逐位相同**，只刷 `tick`/`time_s`，跳过重填
    /// （10 万体 0.39 ms / 100 万体 10.9 ms → 0）。快照语义不变，只是不再做无用的拷贝。
    pub fn snapshot(&mut self) -> &Snapshot {
        let tick = self.world.tick;
        let time_s = self.clock.time_s();
        if !self.snapshot_dirty && self.snapshot.bodies.len() == self.bodies.len() {
            self.snapshot.tick = tick;
            self.snapshot.time_s = time_s;
            return &self.snapshot;
        }
        let n = self.bodies.len();
        let world = &self.world;
        let wb = &world.bodies;
        let full = self.snapshot_full
            || self.snapshot.bodies.len() != n
            || self.snapshot_active.len() != n;
        {
            let snapshot = &mut self.snapshot;
            let active = &mut self.snapshot_active;
            snapshot.tick = tick;
            snapshot.time_s = time_s;
            if full {
                snapshot.bodies.clear();
                active.clear();
                for (spec, &body) in self.scene.bodies().iter().zip(&self.bodies) {
                    let i = body as usize;
                    snapshot.bodies.push(BodyState {
                        id: spec.id,
                        position: wb.position[i],
                        rotation: wb.rot(i),
                        linvel: wb.linvel[i],
                        angvel: wb.angvel(i),
                    });
                    active.push(wb.is_dynamic_or_kinematic(i) && wb.awake[i]);
                }
            } else {
                // 增量：静态/睡眠体的状态不可能被物理推进改到；正常 step 只可能
                // 改「本帧清醒」或「上一帧清醒（这一帧刚睡下，末态仍要覆盖）」的行。
                for (row, (&body, _spec)) in self.bodies.iter().zip(self.scene.bodies()).enumerate()
                {
                    let i = body as usize;
                    let now = wb.is_dynamic_or_kinematic(i) && wb.awake[i];
                    let touched = self.snapshot_touched.get(i).copied().unwrap_or(false);
                    if touched || now || active.get(row).copied().unwrap_or(false) {
                        let state = &mut snapshot.bodies[row];
                        state.position = wb.position[i];
                        state.rotation = wb.rot(i);
                        state.linvel = wb.linvel[i];
                        state.angvel = wb.angvel(i);
                    }
                    if let Some(flag) = active.get_mut(row) {
                        *flag = now;
                    }
                }
            }
        }
        self.snapshot_full = false;
        self.snapshot_dirty = false;
        self.snapshot_touched.fill(false);
        &self.snapshot
    }

    /// 接上叙事层；此后玩家驱动要过 [`Self::story_allows_motion`] 的闸。
    pub fn attach_story(&mut self, runner: StoryRunner) {
        self.story.attach(runner);
        // 基点：剧情起点也要有配对的物理存档点，否则「退到第一格」只能退剧情。
        let base = self.capture_save();
        self.push_save(base);
    }

    /// 摘掉叙事层，驱动闸恢复恒放行。
    pub fn detach_story(&mut self) {
        self.story.detach();
    }

    /// 叙事层（只读）；未接入时为 `None`。
    pub fn story(&self) -> Option<&StoryRunner> {
        self.story.runner()
    }

    /// 叙事层（可写）。取出可变引用会让放行缓存失效，下次驱动前重算一次审计。
    pub fn story_mut(&mut self) -> Option<&mut StoryRunner> {
        self.story.runner_mut()
    }

    /// 推进一格叙事。被拒时叙事层已把这次拒绝写进自己的日志，这里只报错。
    pub fn advance_story(&mut self, edge: u32) -> Result<Step, RuntimeError> {
        // 进节点先验**目标节点**的世界条件：不成立就拒绝，叙事层还没动手 ⇒
        // 剧情日志、时钟、世界三者一个都没变，修好物理条件后可以原样重试。
        world_gate::check_entry(self, edge)?;
        // 推进前留底：这份世界状态对应「剧情还停在当前节点」。被拒时丢弃，不占坑。
        let save = self.capture_save();
        let out = self.story.advance(edge);
        if out.is_ok() {
            self.push_save(save);
            // 检查点即**冷接触边界**：warm 冲量属于推进前那条时间线，
            // 不清掉的话「回滚→重演」会带着未来的冲量起步（逐位不一致）。
            // 两边都在同一个冷状态下重新开始，重演才落在同一点。
            self.world_mut().invalidate_warm_start();
        }
        out
    }

    /// 叙事放行闸：未接入时恒 `Ok`；接入后要求审计为空且当前节点不是终态。
    pub fn story_allows_motion(&mut self) -> Result<(), RuntimeError> {
        let broken = self.audit_world().len();
        if broken > 0 {
            return Err(RuntimeError::WorldBroken(broken));
        }
        self.story.ensure_live()
    }

    /// **把场景体绑到剧情节点**：此后只有“当前节点”绑定的体允许被驱动。
    ///
    /// 这是叙事与体号的唯一连接点：剧情没走到“开门”，门那个运动学体就推不动。
    /// 不调用任何绑定 = 不限制（默认、向后兼容）。
    pub fn bind_beat_body(&mut self, beat: BeatId, id: SimId) {
        match self.beat_bodies.iter_mut().find(|(b, _)| *b == beat) {
            Some((_, ids)) => {
                if !ids.contains(&id) {
                    ids.push(id);
                }
            }
            None => self.beat_bodies.push((beat, vec![id])),
        }
    }

    /// 某节点绑定的体（未绑定时为空切片）。
    pub fn beat_bodies(&self, beat: BeatId) -> &[SimId] {
        match self.beat_bodies.iter().find(|(b, _)| *b == beat) {
            Some((_, ids)) => ids,
            None => &[],
        }
    }

    /// 驱动前的绑定闸：没建绑定表恒放行；建了就只放行当前节点绑定的体。
    fn ensure_bound(&self, id: SimId) -> Result<(), RuntimeError> {
        if self.beat_bodies.is_empty() {
            return Ok(());
        }
        let cur = match self.story.runner() {
            Some(runner) => runner.state().cur(),
            // 没有叙事层就没有“当前节点”，绑定表不该限制纯物理驱动。
            None => return Ok(()),
        };
        if self.beat_bodies(cur).contains(&id) {
            Ok(())
        } else {
            Err(RuntimeError::NotBoundToBeat { id, beat: cur })
        }
    }

    /// 速度驱动一个运动学体；非运动学体明确拒绝。
    pub fn set_kinematic_velocity(
        &mut self,
        id: SimId,
        lin: vxl_phys::Vec3,
        ang: vxl_phys::Vec3,
    ) -> Result<(), RuntimeError> {
        self.story.ensure_live()?;
        self.ensure_bound(id)?;
        let body = self.body_of(id)?;
        if self.scene.bodies()[id.0 as usize].kind != BodyKind::Kinematic {
            return Err(RuntimeError::NotKinematic(id));
        }
        self.world.set_kinematic_velocity(body, lin, ang);
        self.snapshot_dirty = true; // 速度是快照字段之一
        Ok(())
    }

    /// 位移驱动一个运动学体：本 tick 末落在目标处；非运动学体明确拒绝。
    pub fn set_kinematic_target(
        &mut self,
        id: SimId,
        target: vxl_phys::Vec3,
    ) -> Result<(), RuntimeError> {
        self.story.ensure_live()?;
        self.ensure_bound(id)?;
        let body = self.body_of(id)?;
        if self.scene.bodies()[id.0 as usize].kind != BodyKind::Kinematic {
            return Err(RuntimeError::NotKinematic(id));
        }
        self.world.set_kinematic_target(body, target);
        self.snapshot_dirty = true; // 下一 tick 末位置就会变，保守标脏
        Ok(())
    }

    fn body_of(&self, id: SimId) -> Result<BodyId, RuntimeError> {
        self.bodies
            .get(id.0 as usize)
            .copied()
            .ok_or(RuntimeError::UnknownBody(id))
    }
}
