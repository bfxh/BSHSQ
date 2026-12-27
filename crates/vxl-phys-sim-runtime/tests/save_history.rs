//! **回滚历史一起落盘**（`VXLR` v3）：读档之后还能退好几格，不是只剩一份基点。
//!
//! 要钉死的三件事：
//! 1. 存了三次推进 ⇒ 读回来能连退三格，剧情与世界每一格都对得上（位置逐位相同）；
//! 2. 历史有上限（`SAVE_HISTORY + 1` 份配对），超了就只带最近的，退不回去就明确拒；
//! 3. 没历史的档（v2 或补演过的）照样能读，只是退不动 —— 不假装能退。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, RuntimeError, SAVE_HISTORY};
use vxl_story::{build, Beat, BeatId, Edge, Guard, Violation};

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

/// `n` 拍的开链（0 → 1 → …），全部门禁开放。
fn chain(n: u32) -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let mut beats = vec![Beat::root("序章")];
    for i in 1..n {
        beats.push(Beat::normal("节点", [BeatId(i - 1)]));
    }
    let mut edges = Vec::new();
    for i in 0..n.saturating_sub(1) {
        edges.push(Edge::new(BeatId(i), BeatId(i + 1), Guard::open()));
    }
    build(beats, edges)
}

fn y(rt: &Runtime) -> f32 {
    rt.world().bodies.position[1].y
}

#[test]
fn loaded_save_still_rewinds_three_beats() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(chain(4)?);
    rt.step();
    let y0 = y(&rt);
    rt.advance_story(0)?;
    rt.step();
    let y1 = y(&rt);
    rt.advance_story(1)?;
    rt.step();
    let y2 = y(&rt);
    rt.advance_story(2)?;
    rt.step();
    let bytes = rt.encode_save()?;

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(chain(4)?);
    fresh.decode_save(&bytes)?;
    if fresh.story().map(|s| s.state().cur()) != Some(BeatId(3)) {
        return Err("读档后剧情节点不对".into());
    }

    // 连续退三格：剧情回到 2、1、0，世界逐位回到当时的帧。
    let want = [(BeatId(2), y2), (BeatId(1), y1), (BeatId(0), y0)];
    for (beat, height) in want {
        let cp = fresh.rewind()?;
        if cp.cur() != beat {
            return Err(format!("应退回 {}，实际 {}", beat.0, cp.cur().0).into());
        }
        if (y(&fresh) - height).abs() > 1e-6 {
            return Err(format!(
                "退回 {} 时世界没对齐：期望 {height}，实际 {}",
                beat.0,
                y(&fresh)
            )
            .into());
        }
        if fresh.story().map(|s| s.audit().len()) != Some(0) {
            return Err("回滚后审计不干净".into());
        }
    }
    // 历史退完：明确拒绝，不凭空造状态。
    match fresh.rewind() {
        Err(RuntimeError::StoryRejected(Violation::CheckpointShape)) => {}
        other => return Err(format!("历史退完应报 CheckpointShape，实际 {other:?}").into()),
    }
    Ok(())
}

#[test]
fn depth_zero_writes_a_save_that_cannot_rewind() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(chain(4)?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();
    rt.advance_story(1)?;
    rt.step();
    let bytes = rt.encode_save_with(0)?;

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(chain(4)?);
    fresh.decode_save(&bytes)?;
    if fresh.save_points() != 1 {
        return Err(format!("depth=0 只该有基点，实际 {} 份", fresh.save_points()).into());
    }
    let tick = fresh.world().tick;
    if fresh.rewind().is_ok() {
        return Err("没有历史却退成功了".into());
    }
    // 拒得干净：世界一格不动，剧情节点与审计也不变。
    if fresh.world().tick != tick || fresh.story().map(|s| s.state().cur()) != Some(BeatId(2)) {
        return Err("被拒的回滚动了状态".into());
    }
    Ok(())
}

#[test]
fn depth_one_still_rewinds_one_beat() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(chain(4)?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();
    rt.advance_story(1)?;
    rt.step();
    let bytes = rt.encode_save_with(1)?;

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(chain(4)?);
    fresh.decode_save(&bytes)?;
    if fresh.save_points() != 2 {
        return Err(format!("depth=1 该有 2 份配对，实际 {}", fresh.save_points()).into());
    }
    let cp = fresh.rewind()?;
    if cp.cur() != BeatId(1) || fresh.story().map(|s| s.state().cur()) != Some(BeatId(1)) {
        return Err("depth=1 退到的节点不对".into());
    }
    if fresh.rewind().is_ok() {
        return Err("只带一份历史却退了两格".into());
    }
    Ok(())
}

#[test]
fn history_is_capped_but_still_rewinds() -> TestResult {
    let n = (SAVE_HISTORY as u32 + 5).max(6);
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(chain(n + 1)?);
    rt.step();
    for edge in 0..n {
        rt.advance_story(edge)?;
        rt.step();
    }
    let bytes = rt.encode_save()?;

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(chain(n + 1)?);
    fresh.decode_save(&bytes)?;
    if fresh.save_points() != SAVE_HISTORY + 1 {
        return Err(format!(
            "历史应封顶在 {} 份配对，实际 {}",
            SAVE_HISTORY + 1,
            fresh.save_points()
        )
        .into());
    }
    // 封顶之后仍能退 SAVE_HISTORY 格。
    for _ in 0..SAVE_HISTORY {
        fresh.rewind()?;
        if fresh.story().map(|s| s.audit().len()) != Some(0) {
            return Err("封顶后退档审计不干净".into());
        }
    }
    Ok(())
}
