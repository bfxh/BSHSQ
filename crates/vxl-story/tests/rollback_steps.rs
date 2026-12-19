//! **试错机制**：每次被接受的推进自动留底，随时能回滚到上一个（或任意一个）剧情节点。
//!
//! 这层不靠调用方记得打点：`advance` 成功前自己存一份，失败不留（状态没变的点
//! 存了只会把有用的旧点挤掉）。`MAX_CHECKPOINTS` 是深度上限，超出丢最旧。
//!
//! 六条判据：① 逐级回退；② 被拒的推进不占坑；③ 标志位随状态一起回滚；
//! ④ 回滚后重新推进审计仍干净；⑤ `rollback_to` 一次退回指定节点；⑥ 找不到目标时状态不变。

use vxl_story::{all, build, flag, Beat, BeatId, Edge, Guard, Tri};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn demo() -> Result<vxl_story::StoryRunner, Box<dyn std::error::Error>> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("见门", [BeatId(0)]),
        Beat::normal("开门", [BeatId(1)]),
        Beat::terminal("结局", [BeatId(2)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), all([flag(0)])),
        Edge::new(BeatId(2), BeatId(3), Guard::open()),
    ];
    Ok(build(beats, edges)?)
}

#[test]
fn every_accepted_step_can_be_rolled_back() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    if runner.state().cur() != BeatId(2) {
        return Err("did not reach the second beat".into());
    }
    runner.rollback()?;
    if runner.state().cur() != BeatId(1) {
        return Err(format!("first rollback landed on {}", runner.state().cur().0).into());
    }
    runner.rollback()?;
    if runner.state().cur() != BeatId(0) {
        return Err(format!("second rollback landed on {}", runner.state().cur().0).into());
    }
    if runner.rollback().is_ok() {
        return Err("rolled back past the root".into());
    }
    Ok(())
}

#[test]
fn rejected_step_does_not_consume_a_checkpoint() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    let before = runner.state().epoch();
    if runner.advance(1).is_ok() {
        return Err("guard should have rejected this step".into());
    }
    if runner.state().epoch() != before {
        return Err("rejected step changed the epoch".into());
    }
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    runner.rollback()?;
    if runner.state().cur() != BeatId(1) {
        return Err("rejected step shifted the checkpoint stack".into());
    }
    runner.rollback()?;
    if runner.state().cur() != BeatId(0) {
        return Err("rejected step shifted the checkpoint stack".into());
    }
    Ok(())
}

#[test]
fn rollback_restores_flags_with_the_state() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    runner.rollback()?;
    if runner.state().flag(0) != Tri::Open {
        return Err("flag lost on the adjacent checkpoint".into());
    }
    runner.rollback()?;
    if runner.state().flag(0) != Tri::Blocked {
        return Err("flag did not roll back with the state".into());
    }
    Ok(())
}

#[test]
fn rollback_to_lands_on_requested_beat() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    // 一次退回起点，并把上面的点一起弹掉。
    runner.rollback_to(BeatId(0))?;
    if runner.state().cur() != BeatId(0) {
        return Err(format!("rollback_to landed on {}", runner.state().cur().0).into());
    }
    if runner.state().flag(0) != Tri::Blocked {
        return Err("rollback_to did not restore the flag of that beat".into());
    }
    if runner.rollback().is_ok() {
        return Err("rollback_to left stale checkpoints behind".into());
    }
    Ok(())
}

#[test]
fn rollback_to_unknown_beat_keeps_state() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    let before = runner.state().cur();
    if runner.rollback_to(BeatId(99)).is_ok() {
        return Err("unknown beat should not roll back".into());
    }
    if runner.state().cur() != before {
        return Err("failed rollback_to mutated the state".into());
    }
    Ok(())
}

#[test]
fn rollback_then_advance_keeps_audit_clean() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    runner.rollback()?;
    runner.advance(0)?;
    if !runner.audit().is_empty() {
        return Err("audit dirty after rollback + replay".into());
    }
    if runner.state().cur() != BeatId(1) {
        return Err("replay after rollback landed wrong".into());
    }
    Ok(())
}
