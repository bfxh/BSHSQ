//! **世界不变量闸**：把“这一拍故事要求的物理状态”写成可判定的谓词。
//!
//! 叙事层只看得见 DAG（谁要求谁、哪扇门开着），看不见物理世界。两边一旦脱钩，
//! 就会出现「剧情说到终章了，玩家还在墙外」这种**故事线跳掉**的档 —— 引擎不能靠
//! 上层的自觉，必须在底部拒绝它。
//!
//! 口径（与 §4 三值门禁同一条）：**未知 ≠ 放行**。
//! - 体号越界、场景里根本没有这个体 ⇒ 判破损，不是“没条件”；
//! - 进节点时验目标节点的条件（不满足就**拒绝推进**，剧情与世界都不动）；
//! - 每一拍验当前节点的条件（不满足 `step_gated` 一帧不推进，`step_recovering`
//!   退回上一个健康检查点）。
//!
//! 谓词只读世界、不改世界；规则本身也不落进存档：它是**规则**，不是状态。
//! v4 起档尾只带一份“哪些节点挂了规则”的指纹清单，读档时核对有没有漏登记、
//! 规则有没有被改过（`GuardMissing` / `GuardChanged`）；谓词内容仍由上层提供。
//! 读档/回滚之后规则照旧生效，且因为进入节点时验过，退回的那一格必然仍然满足。

use vxl_phys::World;
use vxl_phys_sim::SimId;
use vxl_story::BeatId;

use crate::{Runtime, RuntimeError};

/// 规则登记失败：把“规则写错”从运行期挪到装载期。
///
/// 未知节点、场景里没有的体号、倒置的盒、负数/NaN 阈值 —— 全部当场拒绝。
/// 以前这些会静默挂上，然后在某一帧把世界冻死；错误信息无法指向登记处。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuardError {
    /// 还没接叙事层，无法校验节点号。
    NoStory,
    /// 图里没有这个节点。
    UnknownBeat(BeatId),
    /// 场景里没有这个体。
    UnknownBody(SimId),
    /// 盒的最小角大于最大角（这条谓词永远不成立）。
    InvertedBox,
    /// 阈值不是有限数，或限速上限为负。
    BadNumber,
}

impl std::fmt::Display for GuardError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoStory => write!(f, "no story attached to validate the beat"),
            Self::UnknownBeat(beat) => write!(f, "beat {} is not in the graph", beat.0),
            Self::UnknownBody(id) => write!(f, "body {id:?} is not in the scene"),
            Self::InvertedBox => write!(f, "box min corner is greater than max corner"),
            Self::BadNumber => write!(f, "threshold is not finite or is negative"),
        }
    }
}

impl std::error::Error for GuardError {}

/// 一条世界不变量：只针对单个体的可观测谓词。
///
/// 全部用 `f32` 存阈值，构造期不做归一化；判定逐分量比较，语义直白。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WorldReq {
    /// 体心必须落在轴对齐盒内（含边界）。
    InBox {
        /// 被检查的体。
        body: SimId,
        /// 盒的最小角。
        min: [f32; 3],
        /// 盒的最大角。
        max: [f32; 3],
    },
    /// 线速度模长不得超过上限（用来表达“到这儿得停下”）。
    SpeedBelow {
        /// 被检查的体。
        body: SimId,
        /// 模长上限（米/秒）。
        max: f32,
    },
    /// 体心高度不得低于某值（表达“没掉下去”）。
    AboveY {
        /// 被检查的体。
        body: SimId,
        /// 高度下限。
        min: f32,
    },
}

impl WorldReq {
    /// 这条谓词盯的是哪个体。
    pub const fn body(self) -> SimId {
        match self {
            Self::InBox { body, .. }
            | Self::SpeedBelow { body, .. }
            | Self::AboveY { body, .. } => body,
        }
    }

    /// 谓词当前是否成立。体号越界一律 `false`（未知不算通过）。
    pub fn holds(self, world: &World) -> bool {
        let i = self.body().0 as usize;
        if i >= world.bodies.len() {
            return false;
        }
        self.holds_at(world.bodies.position[i], world.bodies.linvel[i])
    }

    /// 对“还没写进世界”的体状态判定（读档落笔前的预检用）。
    pub(crate) fn holds_parts(self, parts: &[crate::rewind::BodyPose]) -> bool {
        let i = self.body().0 as usize;
        match parts.get(i) {
            Some(p) => self.holds_at(p.position, p.linvel),
            None => false,
        }
    }

    /// 谓词的唯一判定口：位置 + 线速度。
    fn holds_at(self, p: vxl_phys::Vec3, v: vxl_phys::Vec3) -> bool {
        match self {
            Self::InBox { min, max, .. } => {
                p.x >= min[0]
                    && p.x <= max[0]
                    && p.y >= min[1]
                    && p.y <= max[1]
                    && p.z >= min[2]
                    && p.z <= max[2]
            }
            Self::SpeedBelow { max, .. } => v.x * v.x + v.y * v.y + v.z * v.z <= max * max,
            Self::AboveY { min, .. } => p.y >= min,
        }
    }

    /// 一句人话（诊断与日志用，不参与判定）。
    pub fn describe(self) -> &'static str {
        match self {
            Self::InBox { .. } => "体必须在指定盒内",
            Self::SpeedBelow { .. } => "线速度必须低于上限",
            Self::AboveY { .. } => "体不得低于指定高度",
        }
    }
}

/// 一条被违反的世界不变量。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WorldBreak {
    /// 哪个节点的条件。
    pub beat: BeatId,
    /// 该节点第几条（`0` 起）。
    pub req: usize,
    /// 盯的哪个体。
    pub body: SimId,
}

/// 世界不变量闸的 API 面。挂成扩展 trait（而不是继续往 `Runtime` 上加方法）：
/// `Runtime` 的方法数已到 32 的紧界，再加就变成需要登记的上帝对象债务；
/// 这组能力本来就围绕“规则表”独立成域，用 trait 收口也更清楚。
pub trait WorldGuardExt {
    /// 给某节点挂一组世界不变量；同一节点重复挂会**整组替换**。
    ///
    /// 登记即校验：没有叙事层（`NoStory`）、图里没有这个节点（`UnknownBeat`）、
    /// 场景里没有这个体（`UnknownBody`）、盒倒置（`InvertedBox`）、阈值是
    /// NaN/无穷或负数（`BadNumber`）都当场拒绝，规则表保持原样。
    ///
    /// 空组等于没挂。规则本身不随存档走，读档后仍然生效；v4 档尾记一份
    /// “这些节点当时挂着哪套规则”的指纹，读档方漏登记或改规则会被拒载。
    fn guard_beat(
        &mut self,
        beat: BeatId,
        reqs: impl Into<Box<[WorldReq]>>,
    ) -> Result<(), GuardError>;

    /// 摘掉某节点的世界不变量。
    fn clear_guard(&mut self, beat: BeatId);

    /// 某节点挂的世界不变量（没挂为空切片）。
    fn guards(&self, beat: BeatId) -> &[WorldReq];

    /// 指定节点的全部违反项；空 = 这一格的世界是稳的。
    fn audit_world_for(&self, beat: BeatId) -> Vec<WorldBreak>;

    /// **当前节点**的世界是否仍然成立；没接叙事层时恒空。
    fn audit_world(&self) -> Vec<WorldBreak>;

    /// 当前节点世界条件是否全成立（接叙事层时才有意义）。
    fn world_is_sound(&self) -> bool;
}

impl WorldGuardExt for Runtime {
    fn guard_beat(
        &mut self,
        beat: BeatId,
        reqs: impl Into<Box<[WorldReq]>>,
    ) -> Result<(), GuardError> {
        let reqs = reqs.into();
        let runner = self.story.runner().ok_or(GuardError::NoStory)?;
        if runner.graph().beat(beat).is_none() {
            return Err(GuardError::UnknownBeat(beat));
        }
        for req in reqs.iter() {
            check_req(self, req)?;
        }
        match self.guards.iter_mut().find(|(b, _)| *b == beat) {
            Some((_, slot)) => *slot = reqs,
            None => self.guards.push((beat, reqs)),
        }
        Ok(())
    }

    fn clear_guard(&mut self, beat: BeatId) {
        self.guards.retain(|(b, _)| *b != beat);
    }

    fn guards(&self, beat: BeatId) -> &[WorldReq] {
        match self.guards.iter().find(|(b, _)| *b == beat) {
            Some((_, reqs)) => reqs,
            None => &[],
        }
    }

    fn audit_world_for(&self, beat: BeatId) -> Vec<WorldBreak> {
        let mut out = Vec::new();
        for (i, req) in self.guards(beat).iter().enumerate() {
            if !req.holds(&self.world) {
                out.push(WorldBreak {
                    beat,
                    req: i,
                    body: req.body(),
                });
            }
        }
        out
    }

    fn audit_world(&self) -> Vec<WorldBreak> {
        match self.story.runner() {
            Some(runner) => self.audit_world_for(runner.state().cur()),
            None => Vec::new(),
        }
    }

    fn world_is_sound(&self) -> bool {
        self.audit_world().is_empty()
    }
}

/// 进节点前的预检：目标节点的条件不成立就不许进。
///
/// 语义是「故事不许跳过世界」：拒绝发生在叙事层动手之前，剧情、时钟、世界
/// 三者一个都不动；修好物理条件后可以原样重试同一条边。
///
/// 自由函数而不是 `Runtime` 的方法：它是 `advance_story` 的内部步骤，
/// 不值得占一个公开方法位（`Runtime` 的方法数有 32 的紧界）。
pub(crate) fn check_entry(rt: &Runtime, edge: u32) -> Result<(), RuntimeError> {
    let runner = match rt.story.runner() {
        Some(runner) => runner,
        None => return Ok(()),
    };
    let target = match runner.graph().edge(edge) {
        Some(edge) => edge.to,
        // 边号非法交给叙事层报 `Violation`，这里不抢它的错误。
        None => return Ok(()),
    };
    match rt.audit_world_for(target).first() {
        Some(broken) => Err(RuntimeError::WorldRejected(*broken)),
        None => Ok(()),
    }
}

/// 登记期校验一条谓词：体在场景里、盒不倒置、阈值是有限数。
fn check_req(rt: &Runtime, req: &WorldReq) -> Result<(), GuardError> {
    let i = req.body().0 as usize;
    if i >= rt.world.bodies.len() {
        return Err(GuardError::UnknownBody(req.body()));
    }
    match *req {
        WorldReq::InBox { min, max, .. } => {
            for axis in 0..3 {
                let (lo, hi) = (min[axis], max[axis]);
                if !lo.is_finite() || !hi.is_finite() {
                    return Err(GuardError::BadNumber);
                }
                if lo > hi {
                    return Err(GuardError::InvertedBox);
                }
            }
            Ok(())
        }
        WorldReq::SpeedBelow { max, .. } => {
            if !max.is_finite() || max < 0.0 {
                return Err(GuardError::BadNumber);
            }
            Ok(())
        }
        WorldReq::AboveY { min, .. } => {
            if !min.is_finite() {
                return Err(GuardError::BadNumber);
            }
            Ok(())
        }
    }
}

/// 规则指纹：FNV-1a 64，输入是**规范编码**（按节点号升序、每条谓词定长）。
///
/// 只用来判断“读档时的规则是不是当初写档的那一份”，不参与安全判定；
/// 碰撞被当成“规则没变”的后果与“规则变了没发现”同量级，接受。
fn digest_beat(beat: BeatId, reqs: &[WorldReq]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |bytes: &[u8]| {
        for b in bytes {
            hash ^= u64::from(*b);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    eat(&beat.0.to_le_bytes());
    eat(&(reqs.len() as u32).to_le_bytes());
    for req in reqs {
        let (tag, body, words) = match *req {
            WorldReq::InBox { body, min, max } => {
                (0u8, body, [min[0], min[1], min[2], max[0], max[1], max[2]])
            }
            WorldReq::SpeedBelow { body, max } => (1, body, [max, 0.0, 0.0, 0.0, 0.0, 0.0]),
            WorldReq::AboveY { body, min } => (2, body, [min, 0.0, 0.0, 0.0, 0.0, 0.0]),
        };
        eat(&[tag]);
        eat(&body.0.to_le_bytes());
        for word in words {
            eat(&word.to_bits().to_le_bytes());
        }
    }
    hash
}

/// 当前规则表的清单：`(节点, 指纹)`，按节点号升序（与登记顺序无关）。
pub(crate) fn manifest(rt: &Runtime) -> Vec<(u32, u64)> {
    let mut out: Vec<(u32, u64)> = rt
        .guards
        .iter()
        .map(|(beat, reqs)| (beat.0, digest_beat(*beat, reqs)))
        .collect();
    out.sort_unstable_by_key(|(beat, _)| *beat);
    out
}

/// 读档时的规则覆盖检查：档里记的每个节点都必须**已登记且指纹一致**。
///
/// 这条堵的是“读档方忘了重新登记规则”：字节与剧情全对，但没有规则表，
/// 闸等于没挂。缺一条就拒绝装载，而不是静默放行。
pub(crate) fn check_manifest(rt: &Runtime, saved: &[(u32, u64)]) -> Result<(), crate::SaveIoError> {
    let current = manifest(rt);
    for (beat, want) in saved {
        match current.iter().find(|(b, _)| b == beat) {
            None => return Err(crate::SaveIoError::GuardMissing(*beat)),
            Some((_, got)) if got != want => return Err(crate::SaveIoError::GuardChanged(*beat)),
            Some(_) => {}
        }
    }
    Ok(())
}

/// 写档前的最后一道：当前节点的世界不成立就不许生成存档。
///
/// 写一份“注定被读档门跳过”的档不是无害的：它会占掉存档环/盘上的槽位，
/// 把最老的好档挤掉；连续歪几帧就能让玩家一个能读的档都不剩。
/// `encode_save` 仍不检查（诊断与测试需要拿到原始字节），但 `save_to` /
/// `push_autosave` 这两条正常写档路径必须先过这里。
pub(crate) fn require_world_sound(rt: &Runtime) -> Result<(), crate::SaveIoError> {
    let broken = rt.audit_world().len();
    if broken > 0 {
        return Err(crate::SaveIoError::WorldBroken(broken));
    }
    Ok(())
}

/// 读档落笔前，用**当前**规则审一遍目标节点的存档体状态。
///
/// 清单只证明“写档时那套规则还在”，证明不了“新加的规则在旧档里成立”。
/// 少了这一步，读档能成功，但下一帧 `step_gated` 立刻判 `WorldBroken`，
/// 玩家卡在“读得进、动不了”的死角，而且此时已没有更旧的档可退。
/// 所以把审计挪到落笔前：不成立就拒绝装载，世界与叙事都不动。
pub(crate) fn audit_parts(
    rt: &Runtime,
    beat: BeatId,
    parts: &[crate::rewind::BodyPose],
) -> Vec<WorldBreak> {
    let mut out = Vec::new();
    for (i, req) in rt.guards(beat).iter().enumerate() {
        if !req.holds_parts(parts) {
            out.push(WorldBreak {
                beat,
                req: i,
                body: req.body(),
            });
        }
    }
    out
}
