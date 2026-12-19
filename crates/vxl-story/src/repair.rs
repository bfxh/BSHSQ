//! 缺环补救：当状态被外部改坏或剧情被跳过时，给出“还差哪些节点”的修复计划。
//!
//! 计划只读状态、不改状态；执行由上层按自己的演出方式补演，避免把“补救”
//! 变成“偷偷替玩家通关”。

use crate::beat::BeatId;
use crate::graph::StoryGraph;
use crate::state::StoryState;

/// 返回到达 `target` 还缺的节点，按拓扑序（先补最早的）。
///
/// 已完成的节点不会出现在结果里；`target` 自己未完成时排最后。
pub fn plan(graph: &StoryGraph, state: &StoryState, target: BeatId) -> Vec<BeatId> {
    plan_targets(graph, state, &[target])
}

/// 多个目标合并的补演清单：按拓扑序、去重，已完成的节点不会出现。
///
/// 读档发现多处破损时用这个一次性算齐，避免逐条补演互相插入。
pub fn plan_targets(graph: &StoryGraph, state: &StoryState, targets: &[BeatId]) -> Vec<BeatId> {
    let mut seen = vec![false; graph.beat_count()];
    let mut out = Vec::new();
    for target in targets {
        walk(*target, graph, state, &mut seen, &mut out);
    }
    out
}

fn walk(
    id: BeatId,
    graph: &StoryGraph,
    state: &StoryState,
    seen: &mut [bool],
    out: &mut Vec<BeatId>,
) {
    if state.is_done(id) {
        return;
    }
    if seen.get(id.index()) != Some(&false) {
        return;
    }
    seen[id.index()] = true;
    for need in graph.requires(id).iter() {
        walk(*need, graph, state, seen, out);
    }
    out.push(id);
}

/// 计划里是否只剩一条“直接补演”的路：即缺的节点只有 `target` 自己。
pub fn is_direct(graph: &StoryGraph, state: &StoryState, target: BeatId) -> bool {
    let missing = plan(graph, state, target);
    missing.len() == 1 && missing.first() == Some(&target)
}
