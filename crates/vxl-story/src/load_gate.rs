//! 读档门：把「重建 → 审计 → 放行」收成一个入口。
//!
//! 这个模块只为一件事存在：**歪档连一帧都跑不起来**。
//! [`StoryRunner`] 的公开构造入口只有两个 —— 从起点开始的
//! [`StoryRunner::new`]，和这里的 [`load`]。后者在交出运行时之前强制审计；
//! 审计不过就只能拿到 [`Damaged`]：里面有状态、有破损清单，**没有运行时**。
//! 想继续跑，必须先补演到全绿（[`Damaged::salvage`]），否则只能回滚或重开。

use std::fmt;

use crate::audit::{self, Break};
use crate::beat::BeatId;
use crate::graph::StoryGraph;
use crate::repair;
use crate::runner::StoryRunner;
use crate::state::StoryState;
use crate::tri::Tri;
use crate::violation::Violation;

/// 读档失败：要么连形状都不对，要么形状对但状态不自洽。
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum LoadError {
    /// 形状不合法（长度不符、下标越界），连审计都无法进行。
    Shape(Violation),
    /// 形状合法但审计有破损；**不产出运行时**。
    Damaged(Damaged),
}

impl LoadError {
    /// 是否属于“能审、但审出问题”。
    pub fn is_damaged(&self) -> bool {
        matches!(self, Self::Damaged(_))
    }

    /// 取出破损档；形状错误时为 `None`。
    pub fn into_damaged(self) -> Option<Damaged> {
        match self {
            Self::Damaged(damaged) => Some(damaged),
            Self::Shape(_) => None,
        }
    }
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape(violation) => write!(f, "save shape rejected: {violation}"),
            Self::Damaged(damaged) => {
                write!(
                    f,
                    "save audited as damaged: {} break(s)",
                    damaged.breaks.len()
                )
            }
        }
    }
}

impl std::error::Error for LoadError {}

/// 审计不过的存档：有状态、有破损清单，**没有运行时**。
///
/// 它刻意不实现推进接口 —— 类型上就拿不到“带病继续跑”的可能。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Damaged {
    graph: Box<StoryGraph>,
    state: StoryState,
    breaks: Vec<Break>,
}

impl Damaged {
    /// 破损清单（审计原样）。
    pub fn breaks(&self) -> &[Break] {
        &self.breaks
    }

    /// 读进来的状态（只读）。
    pub fn state(&self) -> &StoryState {
        &self.state
    }

    /// 图；补演与回滚都要用它。
    pub fn graph(&self) -> &StoryGraph {
        &self.graph
    }

    /// 合并后的补演清单（只含“缺前置”型破损），按拓扑序去重。
    pub fn plan(&self) -> Vec<BeatId> {
        let targets = self.forward_targets();
        repair::plan_targets(&self.graph, &self.state, &targets)
    }

    /// 是否存在“向前补演也修不了”的破损 —— **判的是能不能补，不是破损叫什么名字**。
    ///
    /// 两条都要看：
    /// - 破损不是 `MissingRequires`（起点/当前节点没记账）⇒ 补演无从下手；
    /// - 就算是缺前置型，从当前节点也必须**真能走到**每个补演目标。抹掉一个已经
    ///   在 `cur` 之前的节点就是“清单非空但路不存在”，补演只会原地打转。
    ///
    /// 为真时上层该走回滚/重开，而不是把补演清单甩给演出层。
    /// （`plan()` 仍可用于展示“缺什么”，但它不代表“补得回来”。）
    pub fn needs_rollback(&self) -> bool {
        if self.breaks.is_empty() {
            return false;
        }
        if self
            .breaks
            .iter()
            .any(|brk| !matches!(brk, Break::MissingRequires { .. }))
        {
            return true;
        }
        let targets = self.forward_targets();
        targets.is_empty()
            || targets
                .iter()
                .any(|goal| !self.graph.reachable(self.state.cur(), *goal))
    }

    /// 沿声明边向前补演，补到审计全绿才交出运行时。
    ///
    /// 补不动（不可达 / 门禁不过 / 破损是回退型）时**原样退回**：状态一个字节不改，
    /// 破损清单仍是读进来那一份。补演不会替玩家通关 —— 每一步都走
    /// [`StoryState::advance`]，门禁与前置照常裁决。
    pub fn salvage(self) -> Result<StoryRunner, Damaged> {
        let Self {
            graph, mut state, ..
        } = self;
        let graph = *graph;
        let base = state.checkpoint();
        let mut fuel = graph.beat_count() + 1;
        while fuel > 0 {
            fuel -= 1;
            let breaks = audit::audit(&graph, &state);
            if breaks.is_empty() {
                return finish(graph, state);
            }
            let targets = targets_of(&breaks);
            if targets.is_empty() {
                return Err(Damaged {
                    graph: Box::new(graph),
                    state,
                    breaks,
                });
            }
            let plan = repair::plan_targets(&graph, &state, &targets);
            let before = state.done_count();
            let mut moved = false;
            for goal in plan.iter() {
                let path = match route(&graph, state.cur(), *goal) {
                    Some(path) if !path.is_empty() => path,
                    _ => continue,
                };
                if walk_path(&graph, &mut state, &path).is_err() {
                    let _rolled = state.rollback(&base);
                    continue;
                }
                moved = true;
                break;
            }
            if !moved || state.done_count() == before {
                let _rolled = state.rollback(&base);
                let breaks = audit::audit(&graph, &state);
                return Err(Damaged {
                    graph: Box::new(graph),
                    state,
                    breaks,
                });
            }
        }
        let _rolled = state.rollback(&base);
        let breaks = audit::audit(&graph, &state);
        Err(Damaged {
            graph: Box::new(graph),
            state,
            breaks,
        })
    }

    fn forward_targets(&self) -> Vec<BeatId> {
        targets_of(&self.breaks)
    }
}

impl fmt::Display for Damaged {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "damaged save at beat {} with {} break(s)",
            self.state.cur().0,
            self.breaks.len()
        )
    }
}

impl std::error::Error for Damaged {}

/// 读档入口。形状对、审计过，才产出 [`StoryRunner`]。
///
/// `done` 的长度必须等于图的节点数，否则连审计都不做，直接 `Shape` 拒绝 ——
/// 长度对不上意味着存档来自另一张图或已被截断。
pub fn load(
    graph: StoryGraph,
    cur: BeatId,
    done: Vec<bool>,
    flags: Vec<Tri>,
    epoch: u64,
) -> Result<StoryRunner, LoadError> {
    if done.len() != graph.beat_count() {
        return Err(LoadError::Shape(Violation::StateShape {
            expected: graph.beat_count(),
            found: done.len(),
        }));
    }
    let state = StoryState::from_parts(cur, done, flags, epoch).map_err(LoadError::Shape)?;
    finish(graph, state).map_err(LoadError::Damaged)
}

/// 唯一的“审计 → 放行”点：读档与补演都从这里出运行时。
fn finish(graph: StoryGraph, state: StoryState) -> Result<StoryRunner, Damaged> {
    let breaks = audit::audit(&graph, &state);
    if breaks.is_empty() {
        Ok(StoryRunner::with_state(graph, state))
    } else {
        Err(Damaged {
            graph: Box::new(graph),
            state,
            breaks,
        })
    }
}

fn targets_of(breaks: &[Break]) -> Vec<BeatId> {
    let mut out = Vec::new();
    for brk in breaks {
        if let Break::MissingRequires { need, .. } = brk {
            if !out.contains(need) {
                out.push(*need);
            }
        }
    }
    out
}

/// 沿一条边路逐步推进；中途被拒就原样返回，回滚由调用方统一做。
fn walk_path(graph: &StoryGraph, state: &mut StoryState, path: &[u32]) -> Result<(), Violation> {
    for edge in path {
        state.advance(graph, *edge)?;
    }
    Ok(())
}

/// 忽略门禁的最短边路：补演先回答“走不走得到”，走不走得通由 `advance` 判。
///
/// `pub(crate)` 只为让 [`StoryGraph::reachable`] 复用这一份 BFS —— 可达判定全库一个口径。
pub(crate) fn route(graph: &StoryGraph, from: BeatId, to: BeatId) -> Option<Vec<u32>> {
    if from.index() == to.index() {
        return Some(Vec::new());
    }
    let n = graph.beat_count();
    let mut prev = vec![u32::MAX; n];
    let mut seen = vec![false; n];
    let mut queue: Vec<usize> = Vec::with_capacity(n);
    let mut head = 0usize;
    if let Some(slot) = seen.get_mut(from.index()) {
        *slot = true;
    }
    queue.push(from.index());
    while head < queue.len() {
        let at = queue[head];
        head += 1;
        let cur = BeatId(at as u32);
        for edge in graph.out_edges(cur).iter().copied() {
            let next = match graph.edge(edge) {
                Some(declared) => declared.to.index(),
                None => continue,
            };
            if seen.get(next) == Some(&true) {
                continue;
            }
            if let Some(slot) = seen.get_mut(next) {
                *slot = true;
            }
            if let Some(slot) = prev.get_mut(next) {
                *slot = edge;
            }
            if next == to.index() {
                return trace(graph, from, to, &prev);
            }
            queue.push(next);
        }
    }
    None
}

fn trace(graph: &StoryGraph, from: BeatId, to: BeatId, prev: &[u32]) -> Option<Vec<u32>> {
    let mut path = Vec::new();
    let mut at = to.index();
    while at != from.index() {
        let edge = *prev.get(at)?;
        if edge == u32::MAX {
            return None;
        }
        path.push(edge);
        at = graph.edge(edge)?.from.index();
    }
    path.reverse();
    Some(path)
}
