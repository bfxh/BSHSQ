//! **叙事与物理一起回滚**：`rewind*` 退剧情的同时把世界写回配对的那一帧。
//!
//! 这一组要钉死三件事：
//! 1. 回滚之后世界真的回去（位置逐位相等、时钟同 tick），不是只退剧情文本；
//! 2. 恢复会**强制宽相全量重建**（睡着的体不会带着旧 AABB 留在树里）；
//! 3. 没有配对存档点时，退剧情这一步根本不发生（两边绝不单边动）。

use vxl_phys::{Aabb, Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, RuntimeError};
use vxl_story::{all, build, flag, Beat, BeatId, Edge, Guard, Tri, Violation};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/// 地面 + 动态盒（会落到地上）+ 运动学体（恒醒，保证不触发"全睡早退"）。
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

/// 0 → 1 → 2（全是开放门，走到终态）。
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

fn cur(rt: &Runtime) -> Option<BeatId> {
    rt.story().map(|s| s.state().cur())
}

#[test]
fn rewind_restores_world_and_story() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    for _ in 0..8 {
        rt.step();
    }
    let pos = rt.world().bodies.position[1];
    let lin = rt.world().bodies.linvel[1];
    let tick = rt.world().tick;

    rt.advance_story(0)?;
    if cur(&rt) != Some(BeatId(1)) {
        return Err("剧情没推进到节点 1".into());
    }
    for _ in 0..20 {
        rt.step();
    }
    if rt.world().bodies.position[1] == pos {
        return Err("世界这 20 帧没动，测不出回滚".into());
    }

    let cp = rt.rewind()?;
    if cp.epoch() != 0 {
        return Err(format!("回滚到了 epoch {}，应为 0", cp.epoch()).into());
    }
    if cur(&rt) != Some(BeatId(0)) {
        return Err(format!("剧情没退回去：{:?}", cur(&rt)).into());
    }
    if rt.world().bodies.position[1] != pos {
        return Err("世界位置没回到存档点".into());
    }
    if rt.world().bodies.linvel[1] != lin {
        return Err("世界速度没回到存档点".into());
    }
    if rt.world().tick != tick || rt.clock().tick() != tick {
        return Err(format!(
            "时钟没对齐：world {} / clock {} / 期望 {tick}",
            rt.world().tick,
            rt.clock().tick()
        )
        .into());
    }
    Ok(())
}

#[test]
fn rewind_to_beat_restores_that_frame() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    for _ in 0..4 {
        rt.step();
    }
    rt.advance_story(0)?;
    for _ in 0..6 {
        rt.step();
    }
    let at_beat1 = rt.world().bodies.position[1];
    let tick_at_beat1 = rt.world().tick;
    // 边 1 要 flag 0 才放行；flag 属于叙事状态，会随回滚一起退。
    rt.story_mut().ok_or("叙事层不在")?.set_flag(0, Tri::Open)?;
    rt.advance_story(1)?;
    for _ in 0..6 {
        rt.step();
    }
    if cur(&rt) != Some(BeatId(2)) {
        return Err("剧情没走到终态".into());
    }

    rt.rewind_to(BeatId(1))?;
    if cur(&rt) != Some(BeatId(1)) {
        return Err(format!("应停在节点 1，实际 {:?}", cur(&rt)).into());
    }
    if rt.world().bodies.position[1] != at_beat1 {
        return Err("世界没回到「剧情停在节点 1」的那一帧".into());
    }
    if rt.world().tick != tick_at_beat1 {
        return Err("物理帧号没对齐".into());
    }
    Ok(())
}

#[test]
fn rewind_without_checkpoint_is_refused() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let tick = rt.world().tick;
    match rt.rewind() {
        Err(RuntimeError::StoryRejected(Violation::CheckpointShape)) => {}
        other => return Err(format!("空检查点栈应拒，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || cur(&rt) != Some(BeatId(0)) {
        return Err("被拒的回滚动了状态".into());
    }
    Ok(())
}

#[test]
fn save_points_track_accepted_advances() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    if rt.save_points() != 1 {
        return Err(format!("接入后应有 1 个基点，实际 {}", rt.save_points()).into());
    }
    if rt.advance_story(9).is_ok() {
        return Err("不存在的边应被拒".into());
    }
    if rt.save_points() != 1 {
        return Err("被拒的推进占了存档坑".into());
    }
    rt.advance_story(0)?;
    if rt.save_points() != 2 {
        return Err(format!("推进一格后应有 2 个点，实际 {}", rt.save_points()).into());
    }
    Ok(())
}

#[test]
fn restore_save_rejects_shape_mismatch() -> TestResult {
    let a = Runtime::new(scene()?)?;
    let mut one = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    one.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::splat(1.0),
        },
        Vec3::ZERO,
        Quat::IDENTITY,
        0.0,
    )?;
    let mut b = Runtime::new(one)?;
    match b.restore_save(&a.capture_save()) {
        Err(RuntimeError::SaveShape {
            expected: 3,
            found: 1,
        }) => Ok(()),
        other => Err(format!("体数不符应拒，实际 {other:?}").into()),
    }
}

/// **恢复必须让宽相全量重建**：盒子睡在地上 → 被搬到 20 m 高空（AABB 与树内叶子跟着上去）
/// → 恢复回贴地。若只写回位置不重算 AABB，睡着的体在增量分支里被跳过，
/// 树里留着高空包围盒 ⇒ 贴地的盒子在树里根本查不到。
///
/// 判据用**树查询**（`query_aabb`）而不是触点数或候选对数：睡眠对不进 `dyns` 列表、
/// 候选也不参与统计，只有树里的叶子位置能直接说明 AABB 对不对。
#[test]
fn restore_rebuilds_broadphase_aabbs() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    for _ in 0..60 {
        rt.step();
    }
    if rt.world().health().contacts == 0 {
        return Err("前提不成立：盒子落地后没有接触".into());
    }
    // 确定性入睡（不依赖 sleep_time 攒够）：保存点里就是「睡在地上」。
    {
        let w = rt.world_mut();
        w.bodies.awake[1] = false;
        w.bodies.sleep_timer[1] = 0.0;
    }
    let sp = rt.capture_save();
    let grounded = rt.world().bodies.position[1];

    // 搬到高空，让清醒的那一帧把 AABB 与树内叶子更新到高空。
    {
        let w = rt.world_mut();
        w.bodies.position[1] = Vec3::new(0.0, 20.0, 0.0);
        w.bodies.set_linvel(1, Vec3::ZERO);
        w.bodies.set_angvel(1, Vec3::ZERO);
    }
    rt.step();
    {
        let w = rt.world_mut();
        w.bodies.awake[1] = false;
        w.bodies.sleep_timer[1] = 0.0;
    }
    rt.step(); // 睡着 + 高空 ⇒ 本帧被增量分支跳过，叶子停在 20 m

    rt.restore_save(&sp)?;
    if rt.world().bodies.position[1] != grounded {
        return Err("位置没写回".into());
    }
    if rt.world().bodies.awake[1] {
        return Err("睡眠状态没写回（不该被唤醒）".into());
    }
    rt.step();

    // 在贴地处查树：盒子必须在命中集里。
    let probe = Aabb {
        min: grounded - Vec3::splat(0.3),
        max: grounded + Vec3::splat(0.3),
    };
    let mut hits = Vec::new();
    rt.world_mut().broad.query_aabb(&probe, &mut hits);
    if !hits.contains(&1) {
        return Err(format!("恢复后宽相没重建：贴地处查不到盒子（命中 {:?}）", hits).into());
    }
    Ok(())
}
