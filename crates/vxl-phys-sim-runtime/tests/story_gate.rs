//! **叙事闸卡物理世界**：`step_gated` 在叙事层健康时照常推进，终态后只冻结玩家驱动，
//! 而"歪档"在类型上根本拿不到运行时 —— 这三条一起说明"故事崩了，世界也跑不了"。
//!
//! 注意这里测的第三条不是"破损 runner 被拦住"（`StoryRunner` 的公开构造只有 `new` 与
//! `load_gate::load`，后者必审计，破损根本造不出 runner），而是"破损产物只能停在
//! `Damaged` 里、进不了 runtime"，这才是底层保证的真实形状。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Runtime, RuntimeError};
use vxl_story::{
    all, build, decode, encode, flag, Beat, BeatId, Edge, Guard, LoadError, SaveError, Tri,
};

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
    scene.push(
        BodyKind::Kinematic,
        Shape::Box {
            half: Vec3::splat(0.2),
        },
        Vec3::new(2.0, 1.0, 0.0),
        Quat::IDENTITY,
        0.0,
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
        Edge::new(BeatId(1), BeatId(2), all([flag(0)])),
    ];
    build(beats, edges)
}

#[test]
fn healthy_story_world_still_steps() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    runtime.step_gated()?;
    let after_one = runtime.clock().tick();
    runtime.step_gated()?;
    if runtime.clock().tick() <= after_one {
        return Err("gated tick did not advance the clock".into());
    }
    Ok(())
}

#[test]
fn terminal_story_still_steps_but_refuses_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    let mut runner = story()?;
    runner.advance(0)?;
    runner.set_flag(0, Tri::Open)?;
    runner.advance(1)?;
    runtime.attach_story(runner);
    let before = runtime.clock().tick();
    runtime.step_gated()?;
    if runtime.clock().tick() != before + 1 {
        return Err("terminal story should not freeze the world".into());
    }
    match runtime.set_kinematic_velocity(SimId(2), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO) {
        Err(RuntimeError::StoryFrozen(_)) => Ok(()),
        other => Err(format!("expected StoryFrozen, got {other:?}").into()),
    }
}

#[test]
fn damaged_bytes_never_reach_a_runtime() -> TestResult {
    let runner = story()?;
    let mut bytes = encode(&runner);
    let slot = bytes.get_mut(38).ok_or("bitmap slot")?;
    *slot &= !1; // 抹掉起点的 done 位
    match decode(&bytes) {
        Ok(_) => Err("damaged bytes produced a runner".into()),
        Err(SaveError::Load(LoadError::Damaged(damaged))) => {
            if damaged.breaks().is_empty() {
                return Err("damaged payload has no breaks".into());
            }
            // 拿不到 `StoryRunner` 就没有 `attach_story` 的入参 —— 歪档进不了 runtime。
            Ok(())
        }
        Err(other) => Err(format!("expected Load(Damaged), got {other:?}").into()),
    }
}

#[test]
fn roundtrip_through_bytes_keeps_the_gate() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    let mut runner = story()?;
    runner.advance(0)?;
    let bytes = encode(&runner);
    let loaded = decode(&bytes)?;
    runtime.attach_story(loaded);
    runtime.step_gated()?;
    // 读回来的档照样能推进，且推进后门禁照样生效。
    match runtime.advance_story(1) {
        Err(RuntimeError::StoryRejected(_)) => Ok(()),
        other => Err(format!("expected StoryRejected (flag still blocked), got {other:?}").into()),
    }
}

#[test]
fn bound_body_is_refused_outside_its_beat() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    // 把运动学体绑到「序章」：这一拍玩家能推它。
    runtime.bind_beat_body(BeatId(0), SimId(2));
    runtime.set_kinematic_velocity(SimId(2), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO)?;
    // 推进到「见门」之后，同一只手就推不动了。
    runtime.advance_story(0)?;
    match runtime.set_kinematic_velocity(SimId(2), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO) {
        Err(RuntimeError::NotBoundToBeat { id, beat }) => {
            if id != SimId(2) || beat != BeatId(1) {
                return Err(format!("wrong binding report: {id:?} @ {beat:?}").into());
            }
            Ok(())
        }
        other => Err(format!("expected NotBoundToBeat, got {other:?}").into()),
    }
}

#[test]
fn unbound_runtime_keeps_driving() -> TestResult {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    // 一行绑定都没建 ⇒ 不限制驱动（向后兼容）。
    runtime.set_kinematic_velocity(SimId(2), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO)?;
    if !runtime.beat_bodies(BeatId(0)).is_empty() {
        return Err("unbound runtime reported bindings".into());
    }
    Ok(())
}
