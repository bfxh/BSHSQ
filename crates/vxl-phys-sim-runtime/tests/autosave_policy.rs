//! **自动存档节流**：每 N 帧写一次环；歪帧跳过且不消耗间隔，下一帧接着试。
//!
//! 节流不是性能优化，是“试错机制”的一部分：写得太密会顶掉好档，
//! 写得太稀会在崩的时候丢掉一大段；而“歪帧也算一次成功”会让玩家
//! 在刚歪了一下之后白等一整个间隔。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Autosave, Runtime, SaveIoError, WorldGuardExt, WorldReq};
use vxl_story::{build, Beat, BeatId, Edge, GraphError, Guard, StoryRunner};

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

fn story() -> Result<StoryRunner, GraphError> {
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

fn guard(rt: &mut Runtime) -> Result<(), Box<dyn std::error::Error>> {
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    Ok(())
}

#[test]
fn writes_every_n_frames() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(2);

    if auto.tick(&mut rt)? != Some(0) {
        return Err("首帧应立即写一份".into());
    }
    rt.step();
    if auto.tick(&mut rt)?.is_some() {
        return Err("间隔未到却写了".into());
    }
    rt.step();
    if auto.tick(&mut rt)? != Some(2) {
        return Err("第 2 个间隔应写一份".into());
    }
    rt.step();
    if auto.tick(&mut rt)?.is_some() {
        return Err("第 3 帧不该写".into());
    }
    if auto.last() != Some(2) || rt.ring().len() != 2 {
        return Err(format!("记账不对：last={:?} len={}", auto.last(), rt.ring().len()).into());
    }
    Ok(())
}

#[test]
fn broken_world_skips_and_retries_within_the_same_frame() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(3);
    if auto.tick(&mut rt)? != Some(0) {
        return Err("首帧应立即写一份".into());
    }
    let good = rt.world().bodies.position[1];

    // 到期那一帧是歪的：跳过、不记账。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    for _ in 0..3 {
        rt.step();
    }
    if auto.tick(&mut rt)?.is_some() {
        return Err("歪世界不该写档".into());
    }
    if auto.last() != Some(0) || rt.ring().len() != 1 {
        return Err("歪帧被算成了一次成功".into());
    }

    // 同一帧修好：立刻补写，不用再等 3 帧。
    rt.world_mut().bodies.position[1] = good;
    if auto.tick(&mut rt)? != Some(3) {
        return Err("修好后应在本帧补写".into());
    }
    if rt.ring().len() != 2 {
        return Err("补写没有进环".into());
    }
    Ok(())
}

#[test]
fn missing_story_still_errors_out() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    let mut auto = Autosave::new(1);
    match auto.tick(&mut rt) {
        Err(SaveIoError::NoStory) => {}
        other => return Err(format!("没接叙事层应报 NoStory，实得 {other:?}").into()),
    }
    if auto.last().is_some() {
        return Err("失败被记成了一次成功".into());
    }
    Ok(())
}
