//! **旧档升级**：`VXLR` v1 → 当前版本（v5，补校验和）。
//!
//! v1 与 v2 的差别只有头长度与校验和，体记录一字不差；所以升级必须是**逐位可复现**的
//! 字节搬运 —— 这里用“先降级再升级，结果应与原档逐位相同”来钉死这条。
//!
//! 要钉死的四件事：
//! 1. 升级结果与原 v2 档逐位相同（没有偷偷重排、重算数值）；
//! 2. 升级后的档能被全新运行时读回（帧号与位置对齐）；
//! 3. 非 v1 的版本、错 magic、截断、长度账不平，一律拒，且不产出半个档；
//! 4. 升级不改 v1 原字节（调用方手里的旧档不受影响）。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{upgrade_save_v1, Runtime, SaveIoError};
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

/// 把 v3 档改回 v1 形状：去掉校验和、历史段，版本号写 1。仅测试用。
fn downgrade(v3: &[u8]) -> Vec<u8> {
    let story_len = u32::from_le_bytes([v3[18], v3[19], v3[20], v3[21]]) as usize;
    let bodies = u32::from_le_bytes([v3[14], v3[15], v3[16], v3[17]]) as usize;
    let cut = 30 + story_len + bodies * 57;
    let mut v1 = Vec::with_capacity(cut - 8);
    v1.extend_from_slice(&v3[..4]);
    v1.extend_from_slice(&1u16.to_le_bytes());
    v1.extend_from_slice(&v3[6..22]);
    v1.extend_from_slice(&v3[30..cut]);
    v1
}

#[test]
fn v1_upgrades_to_the_very_same_bytes_and_loads() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    // 只推进世界、不推剧情：这份档没有历史段（v1 本来也没有），升级后才能逐位比对。
    rt.step();
    let v2 = rt.encode_save()?;
    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];

    let v1 = downgrade(&v2);
    let untouched = v1.clone();
    let up = upgrade_save_v1(&v1)?;
    if up != v2 {
        return Err("升级结果与原 v2 档不是逐位相同".into());
    }
    if v1 != untouched {
        return Err("升级改动了传入的旧档字节".into());
    }

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    fresh.decode_save(&up)?;
    if fresh.world().tick != tick {
        return Err(format!("帧号没对齐：{tick} → {}", fresh.world().tick).into());
    }
    let back = fresh.world().bodies.position[1];
    if (back.x - pos.x).abs() > 0.0 || (back.y - pos.y).abs() > 0.0 || (back.z - pos.z).abs() > 0.0
    {
        return Err(format!("位置没对齐：{pos:?} → {back:?}").into());
    }
    Ok(())
}

#[test]
fn upgrade_refuses_anything_that_is_not_a_whole_v1() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let v2 = rt.encode_save()?;

    match upgrade_save_v1(&v2) {
        Err(SaveIoError::Version(5)) => {}
        other => return Err(format!("当前版档应报 Version(5)，实际 {other:?}").into()),
    }
    match upgrade_save_v1(b"XXXX") {
        Err(SaveIoError::Magic) => {}
        other => return Err(format!("错 magic 应报 Magic，实际 {other:?}").into()),
    }
    match upgrade_save_v1(&v2[..3]) {
        Err(SaveIoError::Short) => {}
        other => return Err(format!("截断应报 Short，实际 {other:?}").into()),
    }

    // 长度账不平：合法的 v1 尾巴上多一个字节 ⇒ Corrupt，不是“凑合读”。
    let mut bad = downgrade(&v2);
    bad.push(0);
    match upgrade_save_v1(&bad) {
        Err(SaveIoError::Corrupt(_)) => {}
        other => return Err(format!("长度账不平应报 Corrupt，实际 {other:?}").into()),
    }
    Ok(())
}
