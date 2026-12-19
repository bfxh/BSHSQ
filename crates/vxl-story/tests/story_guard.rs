//! 叙事守卫的行为对照：跳步、未知门禁、回滚、补演与坏档审计。
//!
//! 测试函数统一返回 `Result`，失败用 `assert_eq!` 而不是 panic 宏，
//! 与仓库的 todo-gate（`panic!`/`unreachable!` 棘轮）保持一致。

use vxl_story::{
    all, audit, flag, Beat, BeatId, BeatKind, Break, GraphCode, Guard, LogEntry, StoryGraph,
    StoryRunner, StoryState, Tri, Violation,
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
        vxl_story::Edge::new(BeatId(0), BeatId(1), Guard::open()),
        vxl_story::Edge::new(BeatId(1), BeatId(2), Guard::open()),
        vxl_story::Edge::new(BeatId(2), BeatId(3), all([flag(0)])),
        vxl_story::Edge::new(BeatId(3), BeatId(4), Guard::open()),
        vxl_story::Edge::new(BeatId(4), BeatId(5), Guard::open()),
        // 剧情里真实存在的“捷径”：1 直达 3。它会被 3 的前置（2）拦住。
        vxl_story::Edge::new(BeatId(1), BeatId(3), Guard::open()),
    ];
    StoryGraph::new(beats, edges)
}

#[test]
fn build_rejects_orphan_beat() -> TestResult {
    let beats = vec![
        Beat::root("a"),
        Beat::terminal("b", [BeatId(0)]),
        Beat::normal("orphan", []),
    ];
    let edges = vec![vxl_story::Edge::new(BeatId(0), BeatId(1), Guard::open())];
    let err = StoryGraph::new(beats, edges)
        .err()
        .ok_or("expected graph error")?;
    assert_eq!(err.code, GraphCode::OrphanBeat);
    Ok(())
}

#[test]
fn build_rejects_require_cycle() -> TestResult {
    let beats = vec![
        Beat::root("a"),
        Beat::normal("b", [BeatId(2)]),
        Beat::normal("c", [BeatId(1)]),
    ];
    let edges = vec![
        vxl_story::Edge::new(BeatId(0), BeatId(1), Guard::open()),
        vxl_story::Edge::new(BeatId(1), BeatId(2), Guard::open()),
    ];
    let err = StoryGraph::new(beats, edges)
        .err()
        .ok_or("expected graph error")?;
    assert_eq!(err.code, GraphCode::RequireCycle);
    Ok(())
}

#[test]
fn build_rejects_terminal_exit() -> TestResult {
    let beats = vec![Beat::root("a"), Beat::terminal("b", [BeatId(0)])];
    let edges = vec![
        vxl_story::Edge::new(BeatId(0), BeatId(1), Guard::open()),
        vxl_story::Edge::new(BeatId(1), BeatId(0), Guard::open()),
    ];
    let err = StoryGraph::new(beats, edges)
        .err()
        .ok_or("expected graph error")?;
    assert_eq!(err.code, GraphCode::TerminalExit);
    Ok(())
}

#[test]
fn refuses_to_skip_prerequisites() -> TestResult {
    let mut r = StoryRunner::new(story()?);
    r.advance(0)?;
    assert_eq!(
        r.advance(5),
        Err(Violation::RequiresOpen {
            beat: BeatId(3),
            missing: BeatId(2),
        })
    );
    assert_eq!(r.state().cur(), BeatId(1));
    assert_eq!(r.state().epoch(), 1);
    Ok(())
}

#[test]
fn pending_guard_holds_state() -> TestResult {
    let mut r = StoryRunner::new(story()?);
    r.set_flag(0, Tri::Pending)?;
    r.advance(0)?;
    r.advance(1)?;
    assert_eq!(r.advance(2), Err(Violation::GuardPending(2)));
    assert_eq!(r.state().cur(), BeatId(2));
    assert_eq!(r.state().epoch(), 2);
    assert!(matches!(r.log().last(), Some(LogEntry::Rejected { .. })));
    Ok(())
}

#[test]
fn happy_path_reaches_terminal() -> TestResult {
    let mut r = StoryRunner::new(story()?);
    r.set_flag(0, Tri::Open)?;
    for edge in [0u32, 1, 2, 3, 4] {
        r.advance(edge)?;
    }
    assert_eq!(r.state().cur(), BeatId(5));
    assert_eq!(r.state().epoch(), 5);
    assert!(r.audit().is_empty());
    assert_eq!(r.advance(4), Err(Violation::EdgeNotFromCurrent(4)));
    Ok(())
}

#[test]
fn rollback_restores_exact_state() -> TestResult {
    let mut r = StoryRunner::new(story()?);
    r.set_flag(0, Tri::Open)?;
    r.advance(0)?;
    r.checkpoint();
    r.advance(1)?;
    r.advance(2)?;
    assert_eq!(r.state().cur(), BeatId(3));
    // `advance` 现在每次成功都自动留底，所以栈里既有显式点（cur=1）也有自动点（cur=2）。
    // 要验证「精确恢复到显式点」，用 `rollback_to` 指名节点，而不是逐格弹。
    let cp = r.rollback_to(BeatId(1))?;
    assert_eq!(cp.cur(), BeatId(1));
    assert_eq!(r.state().cur(), BeatId(1));
    assert_eq!(r.state().epoch(), 1);
    assert!(!r.state().is_done(BeatId(2)));
    Ok(())
}

#[test]
fn repair_plan_lists_missing_beats() -> TestResult {
    let g = story()?;
    let s = StoryState::new(&g);
    let plan = vxl_story::plan(&g, &s, BeatId(3));
    assert_eq!(plan, vec![BeatId(1), BeatId(2), BeatId(3)]);
    Ok(())
}

#[test]
fn audit_detects_tampered_state() -> TestResult {
    let g = story()?;
    let mut done = vec![false; g.beat_count()];
    done[0] = true;
    done[3] = true;
    let s = StoryState::from_parts(BeatId(3), done, vec![Tri::Blocked; 8], 3)?;
    let breaks = audit(&g, &s);
    assert!(breaks.contains(&Break::MissingRequires {
        beat: BeatId(3),
        need: BeatId(2),
    }));
    Ok(())
}

#[test]
fn open_flag_cannot_regress() -> TestResult {
    let mut s = StoryState::new(&story()?);
    s.set_flag(0, Tri::Open)?;
    assert_eq!(s.set_flag(0, Tri::Blocked), Err(Violation::FlagRegress(0)));
    Ok(())
}

#[test]
fn guard_structs_are_expressible() -> TestResult {
    let g = all([
        flag(0),
        vxl_story::done(BeatId(0)),
        vxl_story::not_done(BeatId(1)),
    ]);
    let mut s = StoryState::new(&story()?);
    s.set_flag(0, Tri::Open)?;
    assert!(g.eval(&s.facts()).is_open());
    let h = vxl_story::any([
        Box::from([flag(3)]),
        Box::from([vxl_story::not_done(BeatId(2))]),
    ]);
    assert!(h.eval(&s.facts()).is_open());
    Ok(())
}

#[test]
fn terminal_kind_is_declared() -> TestResult {
    let g = story()?;
    assert_eq!(g.beat(BeatId(5)).map(|b| b.kind), Some(BeatKind::Terminal));
    assert!(g.is_terminal(BeatId(5)));
    Ok(())
}
