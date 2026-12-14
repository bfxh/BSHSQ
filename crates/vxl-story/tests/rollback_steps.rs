//! **试错机制**：每次被接受的推进自动留底，随时能回滚到上一个剧情节点。
//!
//! 这层不靠调用方记得打点：`advance` 成功前自己存一份，失败不留（状态没变的点
//! 存了只会把有用的旧点挤掉）。`MAX_CHECKPOINTS` 是深度上限，超出丢最旧。
//!
//! 四条判据：① 逐级回退；② 被拒的推进不占坑；③ 标志位随状态一起回滚；
//! ④ 回滚后重新推进，审计仍然干净。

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
    // 回一步 → 上一个剧情节点。
    runner.rollback()?;
    if runner.state().cur() != BeatId(1) {
        return Err(format!("first rollback landed on {}", runner.state().cur().0).into());
    }
    // 再回一步 → 起点。
    runner.rollback()?;
    if runner.state().cur() != BeatId(0) {
        return Err(format!("second rollback landed on {}", runner.state().cur().0).into());
    }
    // 没有更多自动检查点了。
    if runner.rollback().is_ok() {
        return Err("rolled back past the root".into());
    }
    Ok(())
}

#[test]
fn rejected_step_does_not_consume_a_checkpoint() -> TestResult {
    let mut runner = demo()?;
    runner.advance(0)?;
    // 门禁没开：这一步必被拒，且不该占用检查点。
    let before = runner.state().epoch();
    if runner.advance(1).is_ok() {
        return Err("guard should have rejected this step".into());
    }
    if runner.state().epoch() != before {
        return Err("rejected step changed the epoch".into());
    }
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    // 两次成功推进 ⇒ 两个检查点：回一次到 1，再回一次到 0。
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
    runner.advance(1)?; // 打点里含 flag=Open
    runner.rollback()?; // 回到 cur=1 的点
    if runner.state().flag(0) != Tri::Open {
        return Err("flag lost on the adjacent checkpoint".into());
    }
    runner.rollback()?; // 回到 cur=0 的点：那时 flag 还是 Blocked
    if runner.state().flag(0) != Tri::Blocked {
        return Err("flag did not roll back with the state".into());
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
