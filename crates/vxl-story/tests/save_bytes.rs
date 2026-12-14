//! 存档字节格式的行为对照：干净档逐位还原、截断/改魔数/改版本被拒、
//! **抹掉一个 done 位就产不出运行时**（这才是"歪档跑不起来"的字节级证据）。
//!
//! 偏移是格式的一部分（见 `save` 模块文档），所以这里直接按头长算：
//! magic 4 + version 2 + flags_len 4 + beat 4 + edge 4 + root 4 + cur 4 + epoch 8 + cps_len 4 = 38，
//! done 位图从第 38 字节起。

use vxl_story::{
    all, build, decode, encode, flag, Beat, BeatId, Edge, Guard, LoadError, SaveError, StoryRunner,
    Tri,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

const BITMAP_AT: usize = 38;

fn demo() -> Result<StoryRunner, Box<dyn std::error::Error>> {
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
    let mut runner = build(beats, edges)?;
    runner.advance(0)?;
    runner.advance(1)?;
    runner.set_flag(0, Tri::Open)?;
    Ok(runner)
}

#[test]
fn roundtrip_preserves_state_and_still_advances() -> TestResult {
    let runner = demo()?;
    let bytes = encode(&runner);
    let mut loaded = decode(&bytes)?;
    if loaded.state().cur() != runner.state().cur() {
        return Err("cur changed across roundtrip".into());
    }
    if loaded.state().epoch() != runner.state().epoch() {
        return Err("epoch changed across roundtrip".into());
    }
    if loaded.state().flag(0) != Tri::Open {
        return Err("flag changed across roundtrip".into());
    }
    if loaded.audit().is_empty() != runner.audit().is_empty() {
        return Err("audit verdict changed across roundtrip".into());
    }
    // 读回来的档必须还能照常推进（不是只读死档）。
    loaded.advance(2)?;
    if loaded.state().cur() != BeatId(3) {
        return Err("loaded runner cannot advance".into());
    }
    Ok(())
}

#[test]
fn roundtrip_keeps_rollback_depth() -> TestResult {
    let mut runner = demo()?;
    let bytes = encode(&runner);
    let mut loaded = decode(&bytes)?;
    let depth = runner.checkpoints().len();
    if loaded.checkpoints().len() != depth {
        return Err(format!(
            "checkpoint stack lost: {depth} -> {}",
            loaded.checkpoints().len()
        )
        .into());
    }
    if depth < 2 {
        return Err("fixture should have at least two checkpoints".into());
    }
    // 读档后回滚能力还在：退一格到「见门」，再退一格回起点。
    loaded.rollback()?;
    if loaded.state().cur() != BeatId(1) {
        return Err(format!("loaded rollback landed on {}", loaded.state().cur().0).into());
    }
    loaded.rollback()?;
    if loaded.state().cur() != BeatId(0) {
        return Err(format!(
            "second loaded rollback landed on {}",
            loaded.state().cur().0
        )
        .into());
    }
    Ok(())
}

#[test]
fn truncated_save_is_short() -> TestResult {
    let runner = demo()?;
    let bytes = encode(&runner);
    let cut = bytes.len().saturating_sub(3);
    let Some(head) = bytes.get(..cut) else {
        return Err("cut out of range".into());
    };
    match decode(head) {
        Err(SaveError::Short) => Ok(()),
        other => Err(format!("expected Short, got {other:?}").into()),
    }
}

#[test]
fn bad_magic_is_rejected() -> TestResult {
    let runner = demo()?;
    let mut bytes = encode(&runner);
    let Some(first) = bytes.first_mut() else {
        return Err("empty save".into());
    };
    *first = b'X';
    match decode(&bytes) {
        Err(SaveError::Magic) => Ok(()),
        other => Err(format!("expected Magic, got {other:?}").into()),
    }
}

#[test]
fn wrong_version_is_rejected() -> TestResult {
    let runner = demo()?;
    let mut bytes = encode(&runner);
    let version_at = bytes.get_mut(4..6).ok_or("version slot")?;
    version_at.copy_from_slice(&7u16.to_le_bytes());
    match decode(&bytes) {
        Err(SaveError::Version(7)) => Ok(()),
        other => Err(format!("expected Version(7), got {other:?}").into()),
    }
}

#[test]
fn erased_root_bit_yields_no_runner() -> TestResult {
    let runner = demo()?;
    let mut bytes = encode(&runner);
    let slot = bytes.get_mut(BITMAP_AT).ok_or("bitmap slot")?;
    *slot &= !1; // 抹掉起点（BeatId(0)）的 done 位
    match decode(&bytes) {
        Ok(_) => Err("a save with a missing root bit produced a runner".into()),
        Err(SaveError::Load(err)) => {
            let damaged = err.into_damaged().ok_or("damaged variant lost")?;
            if !damaged.needs_rollback() {
                return Err("root loss should demand rollback, not salvage".into());
            }
            Ok(())
        }
        Err(other) => Err(format!("expected Load(Damaged), got {other:?}").into()),
    }
}

#[test]
fn erased_middle_bit_survives_no_runner_even_after_salvage() -> TestResult {
    let runner = demo()?;
    let mut bytes = encode(&runner);
    let slot = bytes.get_mut(BITMAP_AT).ok_or("bitmap slot")?;
    *slot &= !(1 << 1); // 抹掉「遇见」（BeatId(1)）：它已经在 cur 之前，向前补演无路
    let damaged = match decode(&bytes) {
        Ok(_) => return Err("a save missing one beat's bit produced a runner".into()),
        Err(SaveError::Load(LoadError::Damaged(damaged))) => damaged,
        Err(other) => return Err(format!("expected Load(Damaged), got {other:?}").into()),
    };
    if damaged.breaks().is_empty() {
        return Err("damaged payload has no breaks".into());
    }
    // 已过的节点补不回来 ⇒ 这就是回滚档，别把清单甩给演出层。
    if !damaged.needs_rollback() {
        return Err("erased past beat should demand rollback".into());
    }
    let before = damaged.state().epoch();
    // 补不动时必须**原样退回**：状态一个字节不改，不能半补。
    let Err(back) = damaged.salvage() else {
        return Err("unreachable break got salvaged".into());
    };
    if back.state().epoch() != before {
        return Err("failed salvage mutated the state".into());
    }
    if back.breaks().is_empty() {
        return Err("failed salvage lost its breaks".into());
    }
    Ok(())
}
