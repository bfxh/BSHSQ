//! **规则清单**：读档时核对“这些节点还挂着写档时那份规则”。
//!
//! 堵的是静默失效：档里世界是在某条规则下存的，读档方若忘了重新登记，
//! 闸等于没挂，歪世界会被放进来。v4 把每个挂规则的节点与规则指纹写进档尾，
//! 读档时缺一条或指纹不符就拒绝装载，世界一个字节不动。
//!
//! 反向不拦：**多登记**规则不算错 —— 新规则从读档之后开始生效，
//! 存档里没记录的节点本来就没有“当时那份规则”可比。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{FileError, Runtime, SaveDir, SaveIoError, WorldGuardExt, WorldReq};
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

fn home(max_y: f32) -> WorldReq {
    WorldReq::InBox {
        body: SimId(1),
        min: [-1.0, 0.0, -1.0],
        max: [1.0, max_y, 1.0],
    }
}

#[test]
fn manifest_requires_the_same_guards_on_load() -> TestResult {
    let mut src = Runtime::new(scene()?)?;
    src.attach_story(story()?);
    src.guard_beat(BeatId(0), [home(5.0)])?;
    for _ in 0..3 {
        src.step();
    }
    let bytes = src.encode_save()?;

    // 同规则：读得回来。
    let mut same = Runtime::new(scene()?)?;
    same.attach_story(story()?);
    same.guard_beat(BeatId(0), [home(5.0)])?;
    same.decode_save(&bytes)?;

    // 忘了登记：拒绝，且世界不动。
    let mut missing = Runtime::new(scene()?)?;
    missing.attach_story(story()?);
    let tick = missing.world().tick;
    let pos = missing.world().bodies.position[1];
    match missing.decode_save(&bytes) {
        Err(SaveIoError::GuardMissing(0)) => {}
        other => return Err(format!("漏登记应报 GuardMissing(0)，实得 {other:?}").into()),
    }
    if missing.world().tick != tick || missing.world().bodies.position[1] != pos {
        return Err("被规则清单拒绝的读档动了世界".into());
    }

    // 规则被改过（盒更高）：指纹不符，同样拒绝。
    let mut changed = Runtime::new(scene()?)?;
    changed.attach_story(story()?);
    changed.guard_beat(BeatId(0), [home(6.0)])?;
    match changed.decode_save(&bytes) {
        Err(SaveIoError::GuardChanged(0)) => {}
        other => return Err(format!("规则变动应报 GuardChanged(0)，实得 {other:?}").into()),
    }
    Ok(())
}

#[test]
fn extra_guards_do_not_block_a_save_without_manifest() -> TestResult {
    let mut src = Runtime::new(scene()?)?;
    src.attach_story(story()?);
    src.step();
    let bytes = src.encode_save()?; // 写档时没有任何规则

    let mut dst = Runtime::new(scene()?)?;
    dst.attach_story(story()?);
    dst.guard_beat(BeatId(0), [home(5.0)])?; // 读档方多登记
    dst.decode_save(&bytes)?; // 反向不拦：新规则从读档之后生效
    Ok(())
}

#[test]
fn stricter_new_guard_rejects_load_before_writing() -> TestResult {
    let mut src = Runtime::new(scene()?)?;
    src.attach_story(story()?);
    for _ in 0..3 {
        src.step();
    }
    let bytes = src.encode_save()?; // 写档时没有规则

    // 读档方新加一条更严的规则：存档里的体（y≈2.99）过不了。
    let mut dst = Runtime::new(scene()?)?;
    dst.attach_story(story()?);
    dst.guard_beat(BeatId(0), [home(1.0)])?;
    let tick = dst.world().tick;
    let pos = dst.world().bodies.position[1];
    let saves = dst.save_points();
    match dst.decode_save(&bytes) {
        Err(SaveIoError::WorldBroken(1)) => {}
        other => return Err(format!("新规则不成立应报 WorldBroken(1)，实得 {other:?}").into()),
    }
    if dst.world().tick != tick || dst.world().bodies.position[1] != pos {
        return Err("被世界审计拒绝的读档动了世界".into());
    }
    if dst.save_points() != saves {
        return Err("被世界审计拒绝的读档动了回滚历史".into());
    }
    Ok(())
}

#[test]
fn disk_keeps_the_save_when_the_guard_is_missing() -> TestResult {
    let dir = std::env::temp_dir().join(format!("vxlr-guard-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let bytes = {
        let mut src = Runtime::new(scene()?)?;
        src.attach_story(story()?);
        src.guard_beat(BeatId(0), [home(5.0)])?;
        src.step();
        src.encode_save()?
    };
    let store = SaveDir::open(&dir, 3)?;
    store.commit(&bytes)?;

    let mut dst = Runtime::new(scene()?)?;
    dst.attach_story(story()?); // 忘了登记
    match dst.load_newest(&store) {
        Err(FileError::Save(SaveIoError::GuardMissing(0))) => {}
        other => return Err(format!("漏登记应报 GuardMissing(0)，实得 {other:?}").into()),
    }
    // 登记问题不是文件损坏：档必须还在正式槽位里，重新登记后还能读。
    if store.entries()?.len() != 1 {
        return Err("规则清单不符的档被隔离了".into());
    }
    dst.guard_beat(BeatId(0), [home(5.0)])?;
    dst.load_newest(&store)?;

    std::fs::remove_dir_all(&dir)?;
    Ok(())
}
