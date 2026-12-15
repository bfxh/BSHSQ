//! **存档环**：坏档不等于进度全丢。
//!
//! 要钉死的三件事（Lean 侧 `VxlStory/Recover.lean` 的 `HealthyAt` 规格）：
//! 1. 没坏档时退到最新那份（`skipped == 0`）；
//! 2. 最新那份坏了就退一格，且**只跳坏档** —— 退到的是最近的好档，不是随便一个能开的；
//! 3. 全坏就退无可退：报错、世界一个字节不动。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Runtime, SaveIoError, SaveRing, WorldGuardExt, WorldReq};
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn scene() -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(6.0, 0.5, 6.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Dynamic,
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(0.0, 3.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    )?;
    Ok(scene)
}

fn story() -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("见门", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(1)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
    ];
    build(beats, edges)
}

fn y(rt: &Runtime) -> f32 {
    rt.world().bodies.position[1].y
}

/// 把某格最后一个字节翻掉：结构仍合法，校验和不再对 ⇒ 这格就是“坏档”。
fn break_slot(ring: &mut SaveRing, index: usize) {
    if let Some(slot) = ring.slot_mut(index) {
        let at = slot.len().saturating_sub(1);
        if let Some(byte) = slot.get_mut(at) {
            *byte ^= 1;
        }
    }
}

#[test]
fn empty_ring_reports_truncated() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    match rt.restore_newest_healthy() {
        Err(SaveIoError::Short) => Ok(()),
        other => Err(format!("空环应报 Short，实际 {other:?}").into()),
    }
}

#[test]
fn newest_slot_wins_when_nothing_is_broken() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.push_autosave()?;
    rt.step();
    rt.step();
    rt.push_autosave()?;
    let want = y(&rt);
    rt.step();
    rt.step();

    let report = rt.restore_newest_healthy()?;
    if report.skipped != 0 {
        return Err(format!("没坏档却跳了 {} 份", report.skipped).into());
    }
    if (y(&rt) - want).abs() > 1e-6 {
        return Err(format!("没退到最新那份：y {} / 期望 {want}", y(&rt)).into());
    }
    Ok(())
}

/// 最新那份坏了 → 退一格；跳过数必须正好是 1，且退到的正是最近的好档。
#[test]
fn broken_newest_falls_back_exactly_one_slot() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.step();
    rt.push_autosave()?;
    let older = y(&rt);
    for _ in 0..4 {
        rt.step();
    }
    rt.push_autosave()?;
    let newest_y = y(&rt);
    if (newest_y - older).abs() < 1e-6 {
        return Err("两格存档的世界状态一样，测不出降级".into());
    }

    let (newest, _) = rt.ring().newest_first().next().ok_or("环里没有档")?;
    break_slot(rt.ring_mut(), newest);

    for _ in 0..6 {
        rt.step();
    }
    let report = rt.restore_newest_healthy()?;
    if report.skipped != 1 {
        return Err(format!("应跳过 1 份坏档，实际 {}", report.skipped).into());
    }
    if (y(&rt) - older).abs() > 1e-6 {
        return Err(format!("应退到上一格 y {older}，实际 {}", y(&rt)).into());
    }
    Ok(())
}

/// 坏档夹在中间：新的坏、旧的坏、中间的好 ⇒ 退到中间那份，少跳一格都不行。
#[test]
fn middle_slot_survives_when_both_ends_are_broken() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.push_autosave()?;
    for _ in 0..4 {
        rt.step();
    }
    rt.push_autosave()?;
    let middle = y(&rt);
    for _ in 0..4 {
        rt.step();
    }
    rt.push_autosave()?;

    let slots: Vec<usize> = rt.ring().newest_first().map(|(id, _)| id).collect();
    let mut ids = slots.iter().copied();
    let (Some(newest), Some(_), Some(oldest)) = (ids.next(), ids.next(), ids.next()) else {
        return Err("环里应有三份档".into());
    };
    break_slot(rt.ring_mut(), newest);
    break_slot(rt.ring_mut(), oldest);

    let report = rt.restore_newest_healthy()?;
    if report.skipped != 1 {
        return Err(format!("中间那份是好的，应只跳 1 份，实际 {}", report.skipped).into());
    }
    if (y(&rt) - middle).abs() > 1e-6 {
        return Err(format!("应退到中间那份 y {middle}，实际 {}", y(&rt)).into());
    }
    Ok(())
}

/// 全坏：报错、世界一个字节不动（不是“回退到开局”）。
#[test]
fn all_broken_leaves_world_untouched() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.push_autosave()?;
    rt.step();
    rt.push_autosave()?;

    let slots: Vec<usize> = rt.ring().newest_first().map(|(id, _)| id).collect();
    for id in slots {
        break_slot(rt.ring_mut(), id);
    }

    let tick = rt.world().tick;
    let pos = y(&rt);
    let cur = rt.story().map(|s| s.state().cur());
    match rt.restore_newest_healthy() {
        Err(SaveIoError::Checksum { .. }) => {}
        other => return Err(format!("全坏应报校验和不符，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || (y(&rt) - pos).abs() > 0.0 {
        return Err("全坏时读档动了世界".into());
    }
    if rt.story().map(|s| s.state().cur()) != cur {
        return Err("全坏时读档动了剧情".into());
    }
    Ok(())
}

/// **歪世界也是坏档**：叙事账本全对、人却在墙外，下一帧就会被 `step_gated` 拒跑。
/// 环必须把它跳过，退到世界仍然成立的那一格。
#[test]
fn world_broken_slots_are_skipped() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    for _ in 0..5 {
        rt.step();
    }
    rt.push_autosave()?;
    let good = rt.world().bodies.position[1];
    if !rt.world_is_sound() {
        return Err("好档的世界条件本应成立".into());
    }

    // 两份“叙事对、世界歪”的档：解得出、审计也过，但人已经在 50 米外。
    // 正常写档路径会拒写歪档，这里走低层 ring 直接塞字节来造现场。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    let bad = rt.encode_save()?;
    rt.ring_mut().push(bad);
    rt.world_mut().bodies.position[1] = Vec3::new(60.0, 60.0, 60.0);
    let bad = rt.encode_save()?;
    rt.ring_mut().push(bad);

    let report = rt.restore_newest_healthy()?;
    if report.skipped != 2 {
        return Err(format!("应跳过 2 份世界歪档，实际 {}", report.skipped).into());
    }
    if (rt.world().bodies.position[1].x - good.x).abs() > 1e-6 {
        return Err("没退到世界仍然成立的那一格".into());
    }
    if !rt.world_is_sound() {
        return Err("胜出的档世界条件仍不成立".into());
    }
    Ok(())
}

/// 全歪：报 `WorldBroken`、世界与剧情一个字节不动（不是“退到开局”）。
#[test]
fn all_world_broken_leaves_world_untouched() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    for _ in 0..3 {
        rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
        let bad = rt.encode_save()?;
        rt.ring_mut().push(bad);
    }

    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];
    let cur = rt.story().map(|s| s.state().cur());
    match rt.restore_newest_healthy() {
        Err(SaveIoError::WorldBroken(n)) => {
            if n != 1 {
                return Err(format!("破损条数应为 1，实际 {n}").into());
            }
        }
        other => return Err(format!("全歪应报 WorldBroken，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || rt.world().bodies.position[1] != pos {
        return Err("全歪时读档动了世界".into());
    }
    if rt.story().map(|s| s.state().cur()) != cur {
        return Err("全歪时读档动了剧情".into());
    }
    Ok(())
}

/// 歪世界时 `push_autosave` 拒写：环份数不变，旧的好档仍能读回来。
#[test]
fn autosave_refuses_broken_world() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    for _ in 0..3 {
        rt.step();
    }
    rt.push_autosave()?;
    let good = rt.world().bodies.position[1];
    let before = rt.ring().len();

    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    match rt.push_autosave() {
        Err(SaveIoError::WorldBroken(1)) => {}
        other => return Err(format!("歪世界应拒写 WorldBroken(1)，实际 {other:?}").into()),
    }
    if rt.ring().len() != before {
        return Err(format!("拒写却改了环份数：{} → {}", before, rt.ring().len()).into());
    }

    let report = rt.restore_newest_healthy()?;
    if report.skipped != 0 || (rt.world().bodies.position[1].x - good.x).abs() > 1e-6 {
        return Err("拒写之后旧的好档读不回来了".into());
    }
    Ok(())
}

/// 环满了覆盖最旧的，`len` 不超过容量。
#[test]
fn ring_drops_oldest_when_full() -> TestResult {
    let mut ring = SaveRing::new(2);
    ring.push(vec![1]);
    ring.push(vec![2]);
    ring.push(vec![3]);
    if ring.capacity() != 2 || ring.len() != 2 {
        return Err(format!("容量 {} / 份数 {}", ring.capacity(), ring.len()).into());
    }
    let order: Vec<Vec<u8>> = ring.newest_first().map(|(_, b)| b.to_vec()).collect();
    if order != vec![vec![3], vec![2]] {
        return Err(format!("覆盖顺序不对：{order:?}").into());
    }
    Ok(())
}
