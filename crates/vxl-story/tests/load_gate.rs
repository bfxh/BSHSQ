//! 读档门的行为对照：干净档放行、歪档拿不到运行时、能补就补、补不动原样退回。
//!
//! 与 `story_guard.rs` 同一约定：测试函数返回 `Result`，不用 panic 宏。

use vxl_story::load_gate::load as load_save;
use vxl_story::{
    all, flag, Beat, BeatId, Break, Edge, Guard, LoadError, StoryGraph, Tri, Violation,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn story() -> Result<StoryGraph, vxl_story::GraphError> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("遇见", [BeatId(0)]),
        Beat::normal("钥匙", [BeatId(1)]),
        Beat::normal("开门", [BeatId(2)]),
        Beat::normal("抉择", [BeatId(3)]),
        Beat::terminal("结局", [BeatId(4)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        Edge::new(BeatId(2), BeatId(3), all([flag(0)])),
        Edge::new(BeatId(3), BeatId(4), Guard::open()),
        Edge::new(BeatId(4), BeatId(5), Guard::open()),
        Edge::new(BeatId(1), BeatId(3), Guard::open()),
    ];
    StoryGraph::new(beats, edges)
}

fn done_of(graph: &StoryGraph, ids: &[u32]) -> Vec<bool> {
    let mut done = vec![false; graph.beat_count()];
    for id in ids {
        if let Some(slot) = done.get_mut(*id as usize) {
            *slot = true;
        }
    }
    done
}

#[test]
fn clean_save_loads_into_runner() -> TestResult {
    let graph = story()?;
    let done = done_of(&graph, &[0, 1]);
    let runner = load_save(graph, BeatId(1), done, vec![Tri::Open; 8], 1)?;
    assert_eq!(runner.state().cur(), BeatId(1));
    assert_eq!(runner.state().epoch(), 1);
    assert!(runner.audit().is_empty());
    Ok(())
}

#[test]
fn damaged_save_never_yields_runner() -> TestResult {
    let graph = story()?;
    // “开门”(3) 被标成已完成，但它的前置“钥匙”(2) 没做：典型的跳关存档。
    let done = done_of(&graph, &[0, 1, 3]);
    let err = load_save(graph, BeatId(1), done, vec![Tri::Blocked; 8], 3)
        .err()
        .ok_or("expected damaged save")?;
    assert!(err.is_damaged());
    let damaged = err.into_damaged().ok_or("expected damaged payload")?;
    assert!(damaged.breaks().contains(&Break::MissingRequires {
        beat: BeatId(3),
        need: BeatId(2),
    }));
    Ok(())
}

#[test]
fn salvage_repairs_forward() -> TestResult {
    let graph = story()?;
    let done = done_of(&graph, &[0, 1, 3]);
    let err = load_save(graph, BeatId(1), done, vec![Tri::Blocked; 8], 3)
        .err()
        .ok_or("expected damaged save")?;
    let damaged = err.into_damaged().ok_or("expected damaged payload")?;
    // cur=1 还在目标前面，路走得通 ⇒ 不是回滚档。
    assert!(!damaged.needs_rollback());
    let runner = damaged.salvage()?;
    assert!(runner.audit().is_empty());
    assert!(runner.state().is_done(BeatId(2)));
    assert_eq!(runner.state().cur(), BeatId(2));
    Ok(())
}

#[test]
fn salvage_refuses_unreachable_break() -> TestResult {
    let graph = story()?;
    // “抉择”(4) 已完成，但“开门”(3) 没做；而 4 之后只剩终态，回不去 3。
    let done = done_of(&graph, &[0, 1, 4]);
    let epoch = 2;
    let err = load_save(graph, BeatId(4), done, vec![Tri::Blocked; 8], epoch)
        .err()
        .ok_or("expected damaged save")?;
    let damaged = err.into_damaged().ok_or("expected damaged payload")?;
    // 清单还是能列（缺 2、3），但**路不存在** ⇒ 这就是“补不动”，必须回滚。
    assert_eq!(damaged.plan(), vec![BeatId(2), BeatId(3)]);
    assert!(damaged.needs_rollback());
    let back = match damaged.salvage() {
        Ok(_) => return Err("salvage should refuse an unreachable break".into()),
        Err(back) => back,
    };
    // 补不动时状态一个字节都不改。
    assert_eq!(back.state().cur(), BeatId(4));
    assert_eq!(back.state().epoch(), epoch);
    assert!(!back.state().is_done(BeatId(2)));
    assert!(!back.state().is_done(BeatId(3)));
    Ok(())
}

#[test]
fn short_save_is_rejected_before_audit() -> TestResult {
    let graph = story()?;
    let expected = graph.beat_count();
    let err = load_save(graph, BeatId(0), vec![true; 3], vec![Tri::Blocked; 8], 0)
        .err()
        .ok_or("expected shape rejection")?;
    assert!(!err.is_damaged());
    match err {
        LoadError::Shape(Violation::StateShape {
            expected: got,
            found,
        }) => {
            assert_eq!(got, expected);
            assert_eq!(found, 3);
        }
        other => return Err(format!("unexpected load error: {other}").into()),
    }
    Ok(())
}

#[test]
fn root_break_demands_rollback() -> TestResult {
    let graph = story()?;
    let done = done_of(&graph, &[1, 2]);
    let err = load_save(graph, BeatId(2), done, vec![Tri::Blocked; 8], 2)
        .err()
        .ok_or("expected damaged save")?;
    let damaged = err.into_damaged().ok_or("expected damaged payload")?;
    assert!(damaged.breaks().contains(&Break::RootNotDone));
    assert!(damaged.needs_rollback());
    Ok(())
}

#[test]
fn clean_load_stays_clean_after_steps() -> TestResult {
    let graph = story()?;
    let done = done_of(&graph, &[0, 1, 2]);
    let mut runner = load_save(graph, BeatId(2), done, vec![Tri::Open; 8], 2)?;
    runner.advance(2)?;
    assert!(runner.audit().is_empty());
    assert!(runner.state().is_done(BeatId(3)));
    Ok(())
}

/// 结构可达的独立对照：`reachable` 少认一条边，好档会被误判成回滚档；
/// 多认一条边，补演就会在到不了的目标上原地打转。两种都是“底层出事”，
/// 所以这里不假设实现正确，直接拿另一份搜索去证伪。
fn stack_reach(graph: &StoryGraph, from: BeatId, to: BeatId) -> bool {
    let mut seen = vec![false; graph.beat_count()];
    let mut stack = vec![from.index()];
    while let Some(at) = stack.pop() {
        if at == to.index() {
            return true;
        }
        if seen.get(at) == Some(&true) {
            continue;
        }
        if let Some(slot) = seen.get_mut(at) {
            *slot = true;
        }
        for edge in graph.out_edges(BeatId(at as u32)).iter().copied() {
            if let Some(declared) = graph.edge(edge) {
                stack.push(declared.to.index());
            }
        }
    }
    false
}

/// 固定种子的线性同余：随机图可复现，失败能照着种子重跑。
struct Lcg(u64);

impl Lcg {
    fn step(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.0 >> 33
    }

    fn below(&mut self, n: usize) -> usize {
        if n == 0 {
            0
        } else {
            (self.step() % n as u64) as usize
        }
    }
}

/// 造一张结构合法、但可以带环的图（图校验只要求 `requires` 无环）。
fn random_graph(seed: u64) -> Result<StoryGraph, Box<dyn std::error::Error>> {
    let mut rng = Lcg(seed);
    let n = 2 + rng.below(4);
    let terminal = n - 1;
    let mut beats = Vec::with_capacity(n);
    beats.push(Beat::root("起点"));
    for i in 1..n {
        if i == terminal {
            beats.push(Beat::terminal("终点", Vec::new()));
        } else {
            beats.push(Beat::normal("节点", Vec::new()));
        }
    }
    let mut edges = Vec::new();
    for j in 1..n {
        // 每个非起点至少一条入边；边的源永远不是终点（终态不得有出边）。
        let mut from = rng.below(terminal);
        if from == j {
            from = 0;
        }
        edges.push(Edge::new(
            BeatId(from as u32),
            BeatId(j as u32),
            Guard::open(),
        ));
    }
    for _ in 0..rng.below(4) {
        let from = rng.below(terminal);
        let to = 1 + rng.below(terminal);
        if from == to {
            continue;
        }
        edges.push(Edge::new(
            BeatId(from as u32),
            BeatId(to as u32),
            Guard::open(),
        ));
    }
    Ok(StoryGraph::new(beats, edges)?)
}

#[test]
fn reachable_agrees_with_stack_search() -> TestResult {
    let mut checked = 0usize;
    for seed in 0..256u64 {
        let graph = random_graph(seed)?;
        for a in 0..graph.beat_count() {
            for b in 0..graph.beat_count() {
                let from = BeatId(a as u32);
                let to = BeatId(b as u32);
                assert_eq!(
                    graph.reachable(from, to),
                    stack_reach(&graph, from, to),
                    "seed {seed}: {a} -> {b}"
                );
                checked += 1;
            }
        }
    }
    assert!(checked >= 1024, "only {checked} pairs checked");
    Ok(())
}

#[test]
fn loop_without_exit_is_not_a_route() -> TestResult {
    // 0 → 1 ⇄ 2 是闭死的环；3 只从 0 进，4 只从 3 进。cur 落在环里的 2 时，4 永远到不了。
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("甲", [BeatId(0)]),
        Beat::normal("乙", [BeatId(1)]),
        Beat::normal("丙", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(3)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        Edge::new(BeatId(2), BeatId(1), Guard::open()),
        Edge::new(BeatId(0), BeatId(3), Guard::open()),
        Edge::new(BeatId(3), BeatId(4), Guard::open()),
    ];
    let graph = StoryGraph::new(beats, edges)?;
    // 环内互达；环外一律到不了 —— 成环时判定既不能发散，也不能瞎认。
    assert!(graph.reachable(BeatId(2), BeatId(1)));
    assert!(!graph.reachable(BeatId(2), BeatId(3)));
    assert!(!graph.reachable(BeatId(2), BeatId(4)));

    // 歪档：结局(4) 被记成已完成，可它的前置 3 根本没做 —— 而 cur 回到环里的 2 之后，
    // 3 只能从 0 进，环里出不去，所以这条路补不回来。
    let done = done_of(&graph, &[0, 1, 2, 4]);
    let err = load_save(graph, BeatId(2), done, vec![Tri::Blocked; 8], 4)
        .err()
        .ok_or("expected damaged save")?;
    let damaged = err.into_damaged().ok_or("expected damaged payload")?;
    assert_eq!(damaged.breaks().len(), 1);
    assert!(damaged.breaks().contains(&Break::MissingRequires {
        beat: BeatId(4),
        need: BeatId(3),
    }));
    assert!(damaged.needs_rollback());
    let back = match damaged.salvage() {
        Ok(_) => return Err("salvage should refuse a loop without exit".into()),
        Err(back) => back,
    };
    assert_eq!(back.state().cur(), BeatId(2));
    assert_eq!(back.state().epoch(), 4);
    assert!(!back.state().is_done(BeatId(3)));
    Ok(())
}
