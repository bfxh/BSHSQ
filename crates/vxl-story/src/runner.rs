//! 运行时编排：把图、状态、违规日志与检查点绑在一起。
//!
//! 这层是给游戏循环用的门面：`advance` 永不 panic，失败一定留下 `LogEntry`；
//! `rollback` 可回到任一安全点；`repair_plan` 给出补演清单。

use crate::audit::{self, Break};
use crate::beat::BeatId;
use crate::graph::{GraphError, StoryGraph};
use crate::repair;
use crate::state::{Checkpoint, StoryState};
use crate::violation::{Step, Violation};

/// 日志上限（防长局无限增长）。
pub const MAX_LOG: usize = 4096;
/// 检查点上限（超出丢最旧）。
pub const MAX_CHECKPOINTS: usize = 16;

/// 一条日志。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LogEntry {
    /// 推进被接受。
    Accepted {
        /// 边下标。
        edge: u32,
        /// 推进结果。
        step: Step,
    },
    /// 推进被拒绝；状态未变。
    Rejected {
        /// 边下标。
        edge: u32,
        /// 拒绝原因。
        violation: Violation,
        /// 拒绝时的 epoch。
        epoch: u64,
    },
    /// 发生回滚。
    Rolled {
        /// 回滚后 epoch。
        to_epoch: u64,
    },
}

/// 叙事运行时。构造即校验图；之后所有入口都不 panic。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct StoryRunner {
    graph: StoryGraph,
    state: StoryState,
    log: Vec<LogEntry>,
    checkpoints: Vec<Checkpoint>,
    dropped: u32,
}

impl StoryRunner {
    /// 用已校验的图构造初始状态。
    pub fn new(graph: StoryGraph) -> Self {
        let state = StoryState::new(&graph);
        Self::with_state(graph, state)
    }

    /// 用图与既有状态构造。
    ///
    /// **不对外**：直接塞一个未审计的状态正是“歪档跑起来”的入口，公开读档
    /// 一律走 [`crate::load_gate::load`]，它在放行前强制审计。
    pub(crate) fn with_state(graph: StoryGraph, state: StoryState) -> Self {
        Self {
            graph,
            state,
            log: Vec::new(),
            checkpoints: Vec::new(),
            dropped: 0,
        }
    }

    /// 图。
    pub fn graph(&self) -> &StoryGraph {
        &self.graph
    }

    /// 状态。
    pub fn state(&self) -> &StoryState {
        &self.state
    }

    /// 日志。
    pub fn log(&self) -> &[LogEntry] {
        &self.log
    }

    /// 因超限而未记录的条数。
    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// 检查点栈（最近的在后）。存档编码用 —— 把回滚深度一起落盘。
    pub fn checkpoints(&self) -> &[Checkpoint] {
        &self.checkpoints
    }

    /// 读档时恢复检查点栈。只给 `save::decode` 用：形状已在那边校验过。
    pub(crate) fn restore_checkpoints(&mut self, cps: Vec<Checkpoint>) {
        self.checkpoints = cps;
    }

    /// 推进一格；失败也记账。
    ///
    /// **每次被接受的推进都会自动留底**（`MAX_CHECKPOINTS` 份，超出丢最旧）：
    /// 玩家误选、演出跳拍、上层发现剧情不对，随时能 [`Self::rollback`] 回到上一个
    /// 剧情节点 —— 这就是“试错机制”的最小实现，不需要调用方记得手动打点。
    /// 被拒绝的推进状态没变，不留底（留了只会把有用的旧点挤掉）。
    pub fn advance(&mut self, edge: u32) -> Result<Step, Violation> {
        let epoch = self.state.epoch();
        let before = self.state.checkpoint();
        match self.state.advance(&self.graph, edge) {
            Ok(step) => {
                self.push_checkpoint(before);
                self.push(LogEntry::Accepted { edge, step });
                Ok(step)
            }
            Err(violation) => {
                self.push(LogEntry::Rejected {
                    edge,
                    violation,
                    epoch,
                });
                Err(violation)
            }
        }
    }

    /// 设置标志位；失败不记账（它不是叙事推进）。
    pub fn set_flag(&mut self, id: u16, value: crate::tri::Tri) -> Result<(), Violation> {
        self.state.set_flag(id, value)
    }

    /// **调试/测试专用**：抹掉一个节点的“已完成”记账，返回是否真的抹了。
    ///
    /// 生产路径不该有调用者 —— 抹掉已完成节点就是造一份「缺前置」型歪档。
    /// 它存在的理由：伤害必须**可复现**，否则自愈、读档门、回滚这三条路只能靠
    /// 手改二进制来测。抹完不自动留检查点：破的是当前状态，不是历史。
    pub fn damage_done(&mut self, id: BeatId) -> bool {
        self.state.forget_done(id)
    }

    /// 存一个检查点（显式打点；`advance` 已自动打，这个入口留给“非剧情变更前手动留底”）。
    pub fn checkpoint(&mut self) {
        let cp = self.state.checkpoint();
        self.push_checkpoint(cp);
    }

    fn push_checkpoint(&mut self, cp: Checkpoint) {
        if self.checkpoints.len() >= MAX_CHECKPOINTS {
            self.checkpoints.remove(0);
        }
        self.checkpoints.push(cp);
    }

    /// 回到最近的检查点。没有检查点则返回 `None`。
    pub fn rollback(&mut self) -> Result<Checkpoint, Violation> {
        let cp = match self.checkpoints.pop() {
            Some(cp) => cp,
            None => return Err(Violation::CheckpointShape),
        };
        self.state.rollback(&cp)?;
        self.push(LogEntry::Rolled {
            to_epoch: self.state.epoch(),
        });
        Ok(cp)
    }

    /// 回退到指定剧情节点：从最近往前找第一个以 `at` 为当前节点的检查点，
    /// 把它以上的全部弹出后恢复 —— 一次退回几步前，而不是只退一格。
    ///
    /// 找不到就原样返回 `NoSuchCheckpoint`（状态一个字节不改）。
    /// 栈深上限 `MAX_CHECKPOINTS`，所以能退回的范围就是最近 16 个节点。
    pub fn rollback_to(&mut self, at: BeatId) -> Result<Checkpoint, Violation> {
        let pos = self
            .checkpoints
            .iter()
            .rposition(|cp| cp.cur() == at)
            .ok_or(Violation::NoSuchCheckpoint(at))?;
        self.checkpoints.truncate(pos + 1);
        self.rollback()
    }

    /// 到 `target` 的补演清单。
    pub fn repair_plan(&self, target: BeatId) -> Vec<BeatId> {
        repair::plan(&self.graph, &self.state, target)
    }

    /// 状态自洽性审计。
    pub fn audit(&self) -> Vec<Break> {
        audit::audit(&self.graph, &self.state)
    }

    fn push(&mut self, entry: LogEntry) {
        if self.log.len() >= MAX_LOG {
            self.log.remove(0);
            self.dropped = self.dropped.saturating_add(1);
        }
        self.log.push(entry);
    }
}

/// 一次性构建并校验。
pub fn build(
    beats: Vec<crate::beat::Beat>,
    edges: Vec<crate::graph::Edge>,
) -> Result<StoryRunner, GraphError> {
    let graph = StoryGraph::new(beats, edges)?;
    Ok(StoryRunner::new(graph))
}
