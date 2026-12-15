//! **世界不变量闸**：故事要求的物理状态不成立时，引擎在底部拒绝。
//!
//! 这一组钉四件事：
//! 1. 进节点先验目标节点的条件，不成立就拒绝 —— 剧情、时钟、存档点一个都不动；
//! 2. 当前节点的条件被破坏后，`step_gated` 一帧都不推进（不烧时间）；
//! 3. `step_recovering` 退回上一个健康节点，世界与剧情一起退，然后继续演；
//! 4. 三种谓词（盒内 / 限速 / 高度）都真的在判，体号越界算破损而不是放行。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{GuardError, Runtime, RuntimeError, WorldGuardExt, WorldReq};
use vxl_story::{all, build, flag, Beat, BeatId, Edge, Guard};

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
        Beat::normal("进门", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(1)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), all([flag(0)])),
    ];
    build(beats, edges)
}

/// 一个宽到必然成立的盒子（y 覆盖 0..5，动态盒落定后在里面）。
fn home() -> WorldReq {
    WorldReq::InBox {
        body: vxl_phys_sim::SimId(1),
        min: [-1.0, 0.0, -1.0],
        max: [1.0, 5.0, 1.0],
    }
}

#[test]
fn entry_is_rejected_when_target_world_does_not_hold() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    for _ in 0..5 {
        rt.step();
    }
    let tick = rt.clock().tick();
    let saves = rt.save_points();

    rt.guard_beat(
        BeatId(1),
        [WorldReq::InBox {
            body: vxl_phys_sim::SimId(1),
            min: [100.0, 100.0, 100.0],
            max: [101.0, 101.0, 101.0],
        }],
    )?;
    match rt.advance_story(0) {
        Err(RuntimeError::WorldRejected(broken)) => {
            if broken.beat != BeatId(1) || broken.req != 0 {
                return Err(format!("拒绝项不对：{broken:?}").into());
            }
        }
        other => return Err(format!("应被世界闸拒绝，实得 {other:?}").into()),
    }
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(0)) {
        return Err("被拒后剧情动了".into());
    }
    if rt.clock().tick() != tick || rt.save_points() != saves {
        return Err("被拒后时钟或存档点动了".into());
    }

    // 修好物理条件后，同一条边可以原样重试。
    rt.guard_beat(BeatId(1), [home()])?;
    rt.advance_story(0)?;
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(1)) {
        return Err("条件满足后没进节点".into());
    }
    Ok(())
}

#[test]
fn broken_world_blocks_a_frame_without_burning_time() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(BeatId(1), [home()])?;
    for _ in 0..5 {
        rt.step();
    }
    rt.advance_story(0)?;
    rt.step_gated()?;

    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    let tick = rt.clock().tick();
    if rt.world_is_sound() {
        return Err("明显越界却没判破损".into());
    }
    match rt.step_gated() {
        Err(RuntimeError::WorldBroken(n)) => {
            if n != 1 {
                return Err(format!("破损条数应为 1，实得 {n}").into());
            }
        }
        other => return Err(format!("应被世界闸挡住，实得 {other:?}").into()),
    }
    if rt.clock().tick() != tick {
        return Err("被挡住的那一帧消耗了时钟".into());
    }
    Ok(())
}

#[test]
fn recovering_steps_back_to_the_previous_beat() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(BeatId(1), [home()])?;
    for _ in 0..5 {
        rt.step();
    }
    rt.advance_story(0)?;
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);

    let tick = rt.clock().tick();
    let out = rt.step_recovering()?;
    if out.rewound != 1 || out.at != BeatId(0) {
        return Err(format!("自愈结果不对：rewound={} at={:?}", out.rewound, out.at).into());
    }
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(0)) {
        return Err("剧情没跟着退".into());
    }
    if rt.world().bodies.position[1].x > 10.0 {
        return Err("世界没跟着退回检查点".into());
    }
    if rt.clock().tick() != tick + 1 {
        return Err("自愈之后应当正常推进一帧".into());
    }
    Ok(())
}

#[test]
fn all_three_predicates_are_checked() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.guard_beat(
        BeatId(0),
        [
            home(),
            WorldReq::SpeedBelow {
                body: vxl_phys_sim::SimId(1),
                max: 1.0,
            },
            WorldReq::AboveY {
                body: vxl_phys_sim::SimId(1),
                min: 0.0,
            },
        ],
    )?;
    if !rt.world_is_sound() {
        return Err("宽松条件下不应判破损".into());
    }

    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    rt.world_mut().bodies.linvel[1] = Vec3::new(0.0, -5.0, 0.0);
    let broken = rt.audit_world();
    if broken.len() != 2 {
        return Err(format!("应有 2 条破损（盒外 + 超速），实得 {}", broken.len()).into());
    }
    if broken[0].req != 0 || broken[1].req != 1 {
        return Err("破损项下标记错了".into());
    }

    // 登记期就拒绝：未知节点、越界体号、倒置盒、负限速；规则表保持原样。
    let before = rt.guards(BeatId(0)).len();
    match rt.guard_beat(BeatId(99), [home()]) {
        Err(GuardError::UnknownBeat(BeatId(99))) => {}
        other => return Err(format!("未知节点应报 UnknownBeat，实得 {other:?}").into()),
    }
    match rt.guard_beat(
        BeatId(0),
        [WorldReq::AboveY {
            body: vxl_phys_sim::SimId(99),
            min: 0.0,
        }],
    ) {
        Err(GuardError::UnknownBody(_)) => {}
        other => return Err(format!("越界体号应报 UnknownBody，实得 {other:?}").into()),
    }
    match rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: vxl_phys_sim::SimId(1),
            min: [1.0, 0.0, 0.0],
            max: [0.0, 1.0, 1.0],
        }],
    ) {
        Err(GuardError::InvertedBox) => {}
        other => return Err(format!("倒置盒应报 InvertedBox，实得 {other:?}").into()),
    }
    match rt.guard_beat(
        BeatId(0),
        [WorldReq::SpeedBelow {
            body: vxl_phys_sim::SimId(1),
            max: -1.0,
        }],
    ) {
        Err(GuardError::BadNumber) => {}
        other => return Err(format!("负限速应报 BadNumber，实得 {other:?}").into()),
    }
    if rt.guards(BeatId(0)).len() != before {
        return Err("被拒的登记改动了规则表".into());
    }
    Ok(())
}
