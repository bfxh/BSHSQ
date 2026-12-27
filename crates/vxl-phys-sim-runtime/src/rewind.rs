//! rewind：**叙事与物理一起回滚**。
//!
//! `vxl-story` 的检查点只记剧情状态（`cur` / `done` / `flags` / `epoch`）；`World` 仍停在
//! 当前帧。只退剧情不退物理，两边就错位：剧情说「门还没开」，门内的体却已经被推到门后了
//! —— 玩家看到的是「故事退回去了，世界没退」，这比不让退更糟。
//!
//! 这里给每次**被接受的** `advance_story` 配一份物理存档点（与剧情检查点同深、同一次
//! 触发：推进前留底、被拒丢弃），`rewind` / `rewind_to` 让两者一起退。
//!
//! 恢复语义是**配对存档点**：世界回到「剧情仍停在该节点」的那一帧，而不是「退 N 帧」。
//! 后者要每帧存全量世界（10 万体约 12 MB/帧），前者只存每次推进前的那一份。
//!
//! ⚠️ 恢复必须让宽相全量重建（[`vxl_phys::World::invalidate_broadphase`]）：AABB 是增量
//! 维护的，睡着的体在恢复后仍是睡着的，增量分支会直接跳过它们 ⇒ 包围盒停在旧位置。

use std::sync::Arc;

use vxl_phys::World;
use vxl_story::{BeatId, Checkpoint, Violation};

use crate::RuntimeError;

/// 与 `vxl_story::MAX_CHECKPOINTS` 同深：剧情能退多远，物理就能退多远。
pub(crate) const MAX_SAVES: usize = 16;

/// 单体的可变量（回滚要恢复的全部物理量）。`Copy`：整表拷贝不做分配。
///
/// 字段对同 crate 可见：`save_runtime` 要把它们读成字节、再写回来。
#[derive(Clone, Copy, Debug)]
pub(crate) struct BodyPose {
    pub(crate) position: vxl_phys::Vec3,
    pub(crate) rotation: vxl_phys::Quat,
    pub(crate) linvel: vxl_phys::Vec3,
    pub(crate) angvel: vxl_phys::Vec3,
    pub(crate) awake: bool,
    pub(crate) sleep_timer: f32,
}

/// 一份物理存档点：`story_epoch` 指「存档时剧情处于哪个 epoch」。
///
/// `bodies` 用 `Arc<Vec<BodyPose>>` 共享：存档点一旦捕获就不可变，读档历史
/// （以及 `save_image` 冻结的 `history`）之间克隆只增引用计数，不再深拷
/// 每份 5.7 MB 的体表。`Arc<Vec<_>>` 而非 `Arc<[_]>` 是为了让 `capture`
/// 直接移交已建好的 `Vec`，连转换为切片的一次分配+拷贝也省掉。
#[derive(Clone, Debug)]
pub struct SavePoint {
    tick: u64,
    story_epoch: u64,
    beat: BeatId,
    bodies: Arc<Vec<BodyPose>>,
}

impl SavePoint {
    /// 存档时的物理帧号。
    pub fn tick(&self) -> u64 {
        self.tick
    }

    /// 存档时的剧情 epoch（与 `Checkpoint::epoch()` 同源，配对靠它）。
    pub fn story_epoch(&self) -> u64 {
        self.story_epoch
    }

    /// 存档时的剧情当前节点。
    pub fn beat(&self) -> BeatId {
        self.beat
    }

    /// 全体状态（`save_runtime` 落盘用）。
    pub(crate) fn bodies(&self) -> &[BodyPose] {
        &self.bodies
    }

    /// 从字节里读回来的一份存档点（`save_runtime` 用；形状已在校验和与长度账里验过）。
    pub(crate) fn from_parts(
        tick: u64,
        story_epoch: u64,
        beat: BeatId,
        bodies: Vec<BodyPose>,
    ) -> Self {
        Self {
            tick,
            story_epoch,
            beat,
            bodies: Arc::new(bodies),
        }
    }
}

/// 从世界里抄一份全部体状态。`n` 取自世界本身，调用方不必对齐。
fn capture(world: &World, story_epoch: u64, beat: BeatId) -> SavePoint {
    let n = world.bodies.len();
    let mut bodies = Vec::with_capacity(n);
    for i in 0..n {
        bodies.push(BodyPose {
            position: world.bodies.position[i],
            rotation: world.bodies.rot(i),
            linvel: world.bodies.linvel[i],
            angvel: world.bodies.angvel(i),
            awake: world.bodies.awake[i],
            sleep_timer: world.bodies.sleep_timer[i],
        });
    }
    SavePoint {
        tick: world.tick,
        story_epoch,
        beat,
        bodies: Arc::new(bodies),
    }
}

/// 把一份存档点写回世界，返回该存档点的帧号。形状不符直接拒（体数变了 ⇒ 不属于这个世界）。
fn apply(world: &mut World, sp: &SavePoint) -> Result<u64, RuntimeError> {
    apply_parts(world, &sp.bodies, sp.tick)
}

/// 把一整套体状态与帧号写回世界，返回帧号。
///
/// 读档（`save_runtime`）与回滚共用这一条写回路径：睡眠标志、`_raw` 角速度、
/// 清力、宽相重建的口径只有一份，避免两边慢慢走偏。
pub(crate) fn apply_parts(
    world: &mut World,
    bodies: &[BodyPose],
    tick: u64,
) -> Result<u64, RuntimeError> {
    let n = world.bodies.len();
    if bodies.len() != n {
        return Err(RuntimeError::SaveShape {
            expected: bodies.len(),
            found: n,
        });
    }
    for (i, p) in bodies.iter().enumerate() {
        world.bodies.position[i] = p.position;
        world.bodies.set_rot(i, p.rotation);
        world.bodies.linvel[i] = p.linvel;
        // `_raw`：回滚要把**睡着**也一起恢复，不能借道会唤醒的 `set_angvel`。
        world.bodies.set_angvel_raw(i, p.angvel);
        world.bodies.awake[i] = p.awake;
        world.bodies.sleep_timer[i] = p.sleep_timer;
        // 力的累加器是帧内的；跨帧残留会把旧冲量带进新一帧。
        world.bodies.force[i] = vxl_phys::Vec3::ZERO;
        world.bodies.torque[i] = vxl_phys::Vec3::ZERO;
    }
    world.tick = tick;
    // 写回走的是热组写口，标记会在下一步触发全表 NaN 保护扫描；恢复后的所有体状态都由
    // 这里接管且已清理力累加器，消费掉标记即可回到按活跃体集合的快路径。
    world.bodies.take_hot_touched();
    // 宽相必须整份重算（理由见模块文档）；warm-start 冲量也必须清 ——
    // 那是「另一条时间线」的接触历史，留着会让重演轨迹逐位偏移。
    world.invalidate_broadphase();
    world.invalidate_warm_start();
    Ok(tick)
}

impl crate::Runtime {
    /// 抄一份当前世界的物理存档点（浅拷贝，不做分配之外的副作用）。
    ///
    /// `advance_story` 内部自动做这件事；手动调用只在「想自己管回滚点」时需要。
    pub fn capture_save(&self) -> SavePoint {
        let (epoch, beat) = match self.story() {
            Some(runner) => (runner.state().epoch(), runner.state().cur()),
            None => (0, BeatId(0)),
        };
        capture(self.world(), epoch, beat)
    }

    /// 恢复到一份物理存档点（**不动剧情**；配对关系由调用方负责）。
    ///
    /// 世界与时钟一起写回：只退世界不退时钟，下一帧的 `time_s` 就和体位置对不上了。
    pub fn restore_save(&mut self, sp: &SavePoint) -> Result<(), RuntimeError> {
        let tick = apply(self.world_mut(), sp)?;
        self.clock.set_tick(tick);
        Ok(())
    }

    /// 已留存的物理存档点数（与剧情检查点同深，上限 16）。
    pub fn save_points(&self) -> usize {
        self.saves.len()
    }

    /// 清空回滚历史（读档前用：历史从读档处重新开始）。
    pub(crate) fn clear_saves(&mut self) {
        self.saves.clear();
    }

    /// 退一格：**剧情与物理一起退**，返回退到的检查点。
    pub fn rewind(&mut self) -> Result<Checkpoint, RuntimeError> {
        self.rewind_impl(None)
    }

    /// 退到指定剧情节点：**剧情与物理一起退**，一步退回几步前。
    ///
    /// 找不到该节点的检查点、或找不到配对的物理存档点，都**原样不动**（剧情也不退）。
    pub fn rewind_to(&mut self, at: BeatId) -> Result<Checkpoint, RuntimeError> {
        self.rewind_impl(Some(at))
    }

    fn rewind_impl(&mut self, at: Option<BeatId>) -> Result<Checkpoint, RuntimeError> {
        // 1) 先定位「将要恢复的那个检查点」，不先动状态：找不到就一个字节都不改。
        let epoch = {
            let runner = self.story().ok_or(RuntimeError::NoStory)?;
            let cps = runner.checkpoints();
            let idx = match at {
                Some(b) => cps
                    .iter()
                    .rposition(|cp| cp.cur() == b)
                    .ok_or(RuntimeError::StoryRejected(Violation::NoSuchCheckpoint(b)))?,
                None => cps
                    .len()
                    .checked_sub(1)
                    .ok_or(RuntimeError::StoryRejected(Violation::CheckpointShape))?,
            };
            cps[idx].epoch()
        };
        // 2) 配对存档点必须存在（没有它就只能退剧情，那正是本模块要消灭的错位）。
        if !self.saves.iter().any(|s| s.story_epoch == epoch) {
            return Err(RuntimeError::NoSavePoint(at.unwrap_or(BeatId(0))));
        }
        // 3) 先落屏障再动状态：写不进去就整次回滚拒绝，世界与剧情一个字节都不变。
        if !self.note_rollback_at(epoch) {
            return Err(RuntimeError::RollbackBarrier);
        }
        // 4) 先退剧情（叙事层自己的检查点栈），再退物理。
        let cp = match at {
            Some(b) => self
                .story_mut()
                .ok_or(RuntimeError::NoStory)?
                .rollback_to(b)
                .map_err(RuntimeError::StoryRejected)?,
            None => self
                .story_mut()
                .ok_or(RuntimeError::NoStory)?
                .rollback()
                .map_err(RuntimeError::StoryRejected)?,
        };
        // 5) 丢掉比目标更新的存档点（与剧情检查点栈同步收窄），再写回世界。
        if let Some(i) = self.saves.iter().rposition(|s| s.story_epoch == cp.epoch()) {
            // 直接借字段（`world` 与 `saves` 互不重叠），不复制整份体状态。
            let tick = apply(&mut self.world, &self.saves[i])?;
            self.saves.truncate(i + 1);
            self.snapshot_dirty = true;
            self.snapshot_full = true;
            self.clock.set_tick(tick);
        }
        Ok(cp)
    }

    /// 留一张存档点（`advance_story` / `attach_story` 内部用）。
    pub(crate) fn push_save(&mut self, sp: SavePoint) {
        if self.saves.len() >= MAX_SAVES {
            self.saves.remove(0);
        }
        self.saves.push(sp);
    }
}
