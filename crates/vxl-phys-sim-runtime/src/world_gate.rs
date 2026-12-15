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
//! 谓词只读世界、不改世界；也不落进存档：它是**规则**，不是状态。
//! 读档/回滚之后规则照旧生效，且因为进入节点时验过，退回的那一格必然仍然满足。

use vxl_phys::World;
use vxl_phys_sim::SimId;
use vxl_story::BeatId;

use crate::{Runtime, RuntimeError};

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
        match self {
            Self::InBox { min, max, .. } => {
                let p = world.bodies.position[i];
                p.x >= min[0]
                    && p.x <= max[0]
                    && p.y >= min[1]
                    && p.y <= max[1]
                    && p.z >= min[2]
                    && p.z <= max[2]
            }
            Self::SpeedBelow { max, .. } => {
                let v = world.bodies.linvel[i];
                v.x * v.x + v.y * v.y + v.z * v.z <= max * max
            }
            Self::AboveY { min, .. } => world.bodies.position[i].y >= min,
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
    /// 空组等于没挂。规则不随存档走，读档后仍然生效。
    fn guard_beat(&mut self, beat: BeatId, reqs: impl Into<Box<[WorldReq]>>);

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
    fn guard_beat(&mut self, beat: BeatId, reqs: impl Into<Box<[WorldReq]>>) {
        let reqs = reqs.into();
        match self.guards.iter_mut().find(|(b, _)| *b == beat) {
            Some((_, slot)) => *slot = reqs,
            None => self.guards.push((beat, reqs)),
        }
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
