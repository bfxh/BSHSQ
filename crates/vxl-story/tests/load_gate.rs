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
