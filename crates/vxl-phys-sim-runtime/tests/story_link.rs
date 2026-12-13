//! 叙事接入的行为对照：接上叙事层后，剧情卡住“人能推的东西”，不卡物理本身。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Runtime, RuntimeError};
use vxl_story::{Beat, BeatId, Edge, Guard, StoryGraph, StoryRunner, Violation};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn scene() -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(4.0, 0.5, 4.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Kinematic,
        Shape::Box {
            half: Vec3::new(0.4, 0.4, 0.4),
        },
        Vec3::new(0.0, 1.0, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Dynamic,
        Shape::Sphere { radius: 0.4 },
        Vec3::new(0.0, 3.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    )?;
    Ok(scene)
}

fn story() -> Result<StoryRunner, Box<dyn std::error::Error>> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("上路", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(1)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
    ];
    Ok(StoryRunner::new(StoryGraph::new(beats, edges)?))
}

#[test]
fn no_story_keeps_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    assert!(runtime.story().is_none());
    assert_eq!(runtime.story_allows_motion(), Ok(()));
    assert_eq!(
        runtime.set_kinematic_velocity(SimId(1), Vec3::new(0.1, 0.0, 0.0), Vec3::ZERO),
        Ok(())
    );
    Ok(())
}

#[test]
fn fresh_story_allows_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    assert_eq!(runtime.story_allows_motion(), Ok(()));
    assert_eq!(
        runtime.set_kinematic_target(SimId(1), Vec3::new(1.0, 1.0, 0.0)),
        Ok(())
    );
    Ok(())
}

#[test]
fn story_mut_only_dirties_the_cache() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    let runner = runtime.story_mut().ok_or("story attached")?;
    assert_eq!(runner.state().cur(), BeatId(0));
    assert_eq!(runtime.story_allows_motion(), Ok(()));
    Ok(())
}

#[test]
fn terminal_story_freezes_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    runtime.advance_story(0)?;
    runtime.advance_story(1)?;
    assert_eq!(
        runtime.set_kinematic_velocity(SimId(1), Vec3::ZERO, Vec3::ZERO),
        Err(RuntimeError::StoryFrozen(BeatId(2)))
    );
    assert_eq!(
        runtime.set_kinematic_target(SimId(1), Vec3::new(1.0, 1.0, 0.0)),
        Err(RuntimeError::StoryFrozen(BeatId(2)))
    );
    Ok(())
}

#[test]
fn frozen_story_still_steps_physics() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    runtime.advance_story(0)?;
    runtime.advance_story(1)?;
    let before = runtime.snapshot().tick;
    runtime.step();
    runtime.step();
    assert_eq!(runtime.snapshot().tick, before + 2, "物理不因剧情停下");
    Ok(())
}

#[test]
fn detach_restores_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    runtime.advance_story(0)?;
    runtime.advance_story(1)?;
    runtime.detach_story();
    assert!(runtime.story().is_none());
    assert_eq!(
        runtime.set_kinematic_velocity(SimId(1), Vec3::ZERO, Vec3::ZERO),
        Ok(())
    );
    Ok(())
}

#[test]
fn advance_without_story_reports_no_story() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    assert_eq!(runtime.advance_story(0), Err(RuntimeError::NoStory));
    Ok(())
}

#[test]
fn rejected_advance_keeps_state() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    assert_eq!(
        runtime.advance_story(9),
        Err(RuntimeError::StoryRejected(Violation::NoSuchEdge(9)))
    );
    let cur = runtime.story().map(|runner| runner.state().cur());
    assert_eq!(cur, Some(BeatId(0)));
    assert_eq!(runtime.story_allows_motion(), Ok(()));
    Ok(())
}
