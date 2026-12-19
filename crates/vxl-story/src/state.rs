//! 叙事状态：当前节点、已完成集合、标志位与单调 epoch。

use crate::beat::BeatId;
use crate::graph::StoryGraph;
use crate::guard::Facts;
use crate::tri::Tri;
use crate::violation::{Step, Violation};

/// 默认标志位容量。超出请用 [`StoryState::with_flags`]。
pub const DEFAULT_FLAGS: usize = 64;

/// 一局叙事的状态机状态。所有字段只能经由本类型的方法改变。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct StoryState {
    cur: BeatId,
    done: Vec<bool>,
    flags: Vec<Tri>,
    epoch: u64,
}

impl StoryState {
    /// 从起点开始，标志位用默认容量。
    pub fn new(graph: &StoryGraph) -> Self {
        Self::with_flags(graph, DEFAULT_FLAGS)
    }

    /// 从起点开始，指定标志位容量。
    pub fn with_flags(graph: &StoryGraph, flags: usize) -> Self {
        let mut done = vec![false; graph.beat_count()];
        let root = graph.root();
        if let Some(slot) = done.get_mut(root.index()) {
            *slot = true;
        }
        Self {
            cur: root,
            done,
            flags: vec![Tri::Blocked; flags],
            epoch: 0,
        }
    }

    /// 当前节点。
    pub fn cur(&self) -> BeatId {
        self.cur
    }

    /// 当前 epoch；每次被接受的推进 +1。
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// 节点是否已完成。
    pub fn is_done(&self, id: BeatId) -> bool {
        matches!(self.done.get(id.index()), Some(true))
    }

    /// 已完成节点数（补演推进的进度守卫：这一数不涨就该收手）。
    pub fn done_count(&self) -> usize {
        self.done.iter().filter(|slot| **slot).count()
    }

    /// 标志位当前值；越界按 `Blocked`。
    pub fn flag(&self, id: u16) -> Tri {
        match self.flags.get(id as usize) {
            Some(value) => *value,
            None => Tri::Blocked,
        }
    }

    /// 设置标志位。`Open` 一旦成立就不可撤销（已发生的事实不能重来）。
    pub fn set_flag(&mut self, id: u16, value: Tri) -> Result<(), Violation> {
        let slot = match self.flags.get_mut(id as usize) {
            Some(slot) => slot,
            None => return Err(Violation::FlagOutOfRange(id)),
        };
        if *slot == Tri::Open && value != Tri::Open {
            return Err(Violation::FlagRegress(id));
        }
        *slot = value;
        Ok(())
    }

    /// 求值用的观测面。
    pub fn facts(&self) -> Facts<'_> {
        Facts {
            flags: &self.flags,
            done: &self.done,
        }
    }

    /// 沿声明边推进一格。任何不满足都返回违规，状态不变。
    pub fn advance(&mut self, graph: &StoryGraph, edge: u32) -> Result<Step, Violation> {
        let declared = match graph.edge(edge) {
            Some(edge) => edge,
            None => return Err(Violation::NoSuchEdge(edge)),
        };
        if declared.from != self.cur {
            return Err(Violation::EdgeNotFromCurrent(edge));
        }
        if graph.is_terminal(self.cur) {
            return Err(Violation::TerminalNoExit(self.cur));
        }
        if let Some(missing) = self.first_missing(graph, declared.to) {
            return Err(Violation::RequiresOpen {
                beat: declared.to,
                missing,
            });
        }
        match declared.guard.eval(&self.facts()) {
            Tri::Open => {}
            Tri::Pending => return Err(Violation::GuardPending(edge)),
            Tri::Blocked => return Err(Violation::GuardBlocked(edge)),
        }
        let from = self.cur;
        self.cur = declared.to;
        if let Some(slot) = self.done.get_mut(declared.to.index()) {
            *slot = true;
        }
        self.epoch = self.epoch.wrapping_add(1);
        Ok(Step {
            from,
            to: declared.to,
            epoch: self.epoch,
        })
    }

    /// 第一个未完成的前置。
    pub fn first_missing(&self, graph: &StoryGraph, target: BeatId) -> Option<BeatId> {
        graph
            .requires(target)
            .iter()
            .copied()
            .find(|need| !self.is_done(*need))
    }

    /// 从外部部件重建（读档/回放用）。只校验形状，不校验闭包；
    /// 闭包由 [`crate::audit::audit`] 判定，破损时走回滚或补演。
    pub fn from_parts(
        cur: BeatId,
        done: Vec<bool>,
        flags: Vec<Tri>,
        epoch: u64,
    ) -> Result<Self, Violation> {
        if done.is_empty() || cur.index() >= done.len() {
            return Err(Violation::BeatOutOfRange(cur.0));
        }
        if flags.is_empty() {
            return Err(Violation::FlagOutOfRange(0));
        }
        Ok(Self {
            cur,
            done,
            flags,
            epoch,
        })
    }

    /// **调试/测试专用**：抹掉一个节点的“已完成”记账，返回是否真的抹了。
    ///
    /// 生产路径没有调用者 —— 它的用途是让伤害**可复现**（QA 手滑、外部工具改档、
    /// 演出脚本跳拍），好在自愈与读档门上做回归。抹完之后审计大概率转红，
    /// 那正是要测的东西。
    pub(crate) fn forget_done(&mut self, id: BeatId) -> bool {
        match self.done.get_mut(id.index()) {
            Some(slot) if *slot => {
                *slot = false;
                true
            }
            _ => false,
        }
    }

    /// 深拷贝当前状态，供回滚使用。
    pub fn checkpoint(&self) -> Checkpoint {
        Checkpoint {
            cur: self.cur,
            done: self.done.to_vec(),
            flags: self.flags.to_vec(),
            epoch: self.epoch,
        }
    }

    /// 回到检查点。长度不一致说明检查点来自另一张图，直接拒绝、不改状态。
    pub fn rollback(&mut self, cp: &Checkpoint) -> Result<(), Violation> {
        if cp.done.len() != self.done.len() || cp.flags.len() != self.flags.len() {
            return Err(Violation::CheckpointShape);
        }
        self.done.copy_from_slice(&cp.done);
        self.flags.copy_from_slice(&cp.flags);
        self.cur = cp.cur;
        self.epoch = cp.epoch;
        Ok(())
    }
}

/// 状态快照。只由 [`StoryState::checkpoint`] 构造。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Checkpoint {
    cur: BeatId,
    done: Vec<bool>,
    flags: Vec<Tri>,
    epoch: u64,
}

impl Checkpoint {
    /// 快照记录的当前节点。
    pub fn cur(&self) -> BeatId {
        self.cur
    }

    /// 快照记录的 epoch。
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// 已完成集合（下标即 `BeatId`）。存档编码用。
    pub fn done(&self) -> &[bool] {
        &self.done
    }

    /// 标志位。存档编码用。
    pub fn flags(&self) -> &[Tri] {
        &self.flags
    }

    /// 读档重建用：形状由调用方（`save`）按图校验过；这里只装填，不做判定。
    pub(crate) fn from_parts(cur: BeatId, done: Vec<bool>, flags: Vec<Tri>, epoch: u64) -> Self {
        Self {
            cur,
            done,
            flags,
            epoch,
        }
    }
}
