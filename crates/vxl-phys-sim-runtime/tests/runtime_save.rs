//! **运行时存档 `VXLR`**：剧情与世界写进同一段字节，读回来两边一起复原。
//!
//! 要钉死的四件事：
//! 1. 往返之后世界逐位相等、帧号/时钟/剧情节点/epoch 全对齐；
//! 2. 坏字节（魔数、截断、版本、破损剧情）在世界落笔**之前**就被拒；
//! 3. 体数不符的档不许写进别的场景；
//! 4. 读档把回滚历史重置成一份基点 —— 没有配对的历史宁可拒绝，也不许只退一边。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{seal_save, Runtime, SaveIoError};
use vxl_story::{build, Beat, BeatId, Edge, Guard, Tri};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/// 头部长度（v2 起 30 字节：多了 8 字节校验和）。
const HEAD: usize = 30;

/// 地面 + 动态盒 + 运动学体（恒醒，避免「全睡早退」把帧吞掉）。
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
        Edge::new(BeatId(1), BeatId(2), vxl_story::all([vxl_story::flag(0)])),
    ];
    build(beats, edges)
}

fn cur(rt: &Runtime) -> Option<BeatId> {
    rt.story().map(|s| s.state().cur())
}

fn epoch(rt: &Runtime) -> Option<u64> {
    rt.story().map(|s| s.state().epoch())
}

#[test]
fn round_trip_restores_world_and_story() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    for _ in 0..20 {
        rt.step();
    }
    rt.advance_story(0)?;
    for _ in 0..5 {
        rt.step();
    }
    let bytes = rt.encode_save()?;
    let pos = rt.world().bodies.position[1];
    let lin = rt.world().bodies.linvel[1];
    let tick = rt.world().tick;
    let (want_cur, want_epoch) = (cur(&rt), epoch(&rt));

    // 把世界推远，再读档：必须逐位回到存档那一刻。
    for _ in 0..40 {
        rt.step();
    }
    if rt.world().bodies.position[1] == pos {
        return Err("世界没动，测不出读档".into());
    }
    rt.decode_save(&bytes)?;

    if rt.world().bodies.position[1] != pos || rt.world().bodies.linvel[1] != lin {
        return Err("读档后世界没回到存档那一刻".into());
    }
    if rt.world().tick != tick || rt.clock().tick() != tick {
        return Err(format!(
            "帧号没对齐：world {} / clock {} / 期望 {tick}",
            rt.world().tick,
            rt.clock().tick()
        )
        .into());
    }
    if cur(&rt) != want_cur || epoch(&rt) != want_epoch {
        return Err("读档后剧情节点/epoch 不一致".into());
    }
    if rt.save_points() != 1 {
        return Err(format!("读档后应压成 1 份基点，实际 {}", rt.save_points()).into());
    }
    Ok(())
}

#[test]
fn decode_rejects_bad_magic_version_and_truncation() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let good = rt.encode_save()?;
    let tick = rt.world().tick;

    let mut bad_magic = rt.encode_save()?;
    bad_magic[0] = b'X';
    if !matches!(rt.decode_save(&bad_magic), Err(SaveIoError::Magic)) {
        return Err("魔数不符没被拒".into());
    }

    let mut bad_version = rt.encode_save()?;
    bad_version[4] = 9;
    if !matches!(rt.decode_save(&bad_version), Err(SaveIoError::Version(9))) {
        return Err("版本不符没被拒".into());
    }

    if !matches!(
        rt.decode_save(&good[..good.len() - 1]),
        Err(SaveIoError::Short)
    ) {
        return Err("截断没被拒".into());
    }
    if rt.world().tick != tick {
        return Err("被拒的读档动了世界".into());
    }
    Ok(())
}

/// 剧情段是 `VXLS`：把起点 done 位抹掉 ⇒ 审计出破损 ⇒ 拿不到运行时，世界也不许动。
#[test]
fn decode_rejects_damaged_story_before_touching_world() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];

    // 头部（30 字节）之后是 VXLS；VXLS 自己的 done 位图从第 38 字节起。
    // 这里故意改完再封口：把“内容真坏”和“只是字节被改”分开测。
    let mut bad = rt.encode_save()?;
    bad[HEAD + 38] = 0;
    seal_save(&mut bad)?;
    match rt.decode_save(&bad) {
        Err(SaveIoError::Story(_)) => {}
        other => return Err(format!("破损剧情应被拒，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || rt.world().bodies.position[1] != pos {
        return Err("被拒的读档留下了半个状态".into());
    }
    Ok(())
}

/// 任意**单比特**翻转都必须被拒 —— 包括头里的帧号、体数、校验和自己。
///
/// 这条测的不是“大部分能拦住”，而是穷举：一个档里每个字节的每一位都翻一次，
/// 只要有一次被接受，就等于“歪了也能跑起来”。
#[test]
fn every_single_bit_flip_is_rejected() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    for _ in 0..3 {
        rt.step();
    }
    rt.advance_story(0)?;
    let good = rt.encode_save()?;
    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];

    let mut accepted = Vec::new();
    for at in 0..good.len() {
        for bit in 0..8u32 {
            let mut bad = good.to_vec();
            if let Some(slot) = bad.get_mut(at) {
                *slot ^= 1u8 << bit;
            }
            if rt.decode_save(&bad).is_ok() {
                accepted.push((at, bit));
            }
        }
    }
    if !accepted.is_empty() {
        return Err(format!(
            "有 {} 处单比特翻转被接受（首处 {at}/{bit}），歪档会跑起来",
            accepted.len(),
            at = accepted[0].0,
            bit = accepted[0].1
        )
        .into());
    }
    if rt.world().tick != tick || rt.world().bodies.position[1] != pos {
        return Err("被拒的读档动了世界".into());
    }
    Ok(())
}

/// 有意改档必须重新封口：不封口按篡改拒，封了口（且内容仍合法）就放行。
#[test]
fn edited_save_must_be_resealed() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let mut bytes = rt.encode_save()?;

    // 改第一个体的 pos.x 最低位：结构完全合法，只是数值差了一点点。
    let story_len = u32::from_le_bytes([bytes[18], bytes[19], bytes[20], bytes[21]]) as usize;
    let at = HEAD + story_len;
    if let Some(slot) = bytes.get_mut(at) {
        *slot ^= 1;
    }
    match rt.decode_save(&bytes) {
        Err(SaveIoError::Checksum { .. }) => {}
        other => return Err(format!("未封口的改动应被拒，实际 {other:?}").into()),
    }
    seal_save(&mut bytes)?;
    rt.decode_save(&bytes)?;
    Ok(())
}

#[test]
fn decode_rejects_shape_mismatch() -> TestResult {
    let mut a = Runtime::new(scene()?)?;
    a.attach_story(story()?);
    a.step();
    let bytes = a.encode_save()?;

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
    let tick = b.world().tick;
    match b.decode_save(&bytes) {
        Err(SaveIoError::Shape {
            expected: 3,
            found: 1,
        }) => {}
        other => return Err(format!("体数不符应拒，实际 {other:?}").into()),
    }
    if b.world().tick != tick {
        return Err("被拒的读档动了世界".into());
    }
    Ok(())
}

#[test]
fn encode_without_story_is_refused() -> TestResult {
    let rt = Runtime::new(scene()?)?;
    match rt.encode_save() {
        Err(SaveIoError::NoStory) => Ok(()),
        other => Err(format!("没接叙事层应拒写，实际 {other:?}").into()),
    }
}

/// 读档把回滚历史压成一份基点：**没有配对的世界帧就拒绝回滚**（剧情一个字节不改），
/// 读档之后新推进的那一格照样能退。
#[test]
fn load_resets_rewind_depth_honestly() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();
    let bytes = rt.encode_save()?;
    rt.decode_save(&bytes)?;

    let before = cur(&rt);
    // 档里带着剧情检查点（VXLS v2），但世界帧没跟着落盘 ⇒ 必须拒绝，不能只退剧情。
    if rt.rewind().is_ok() {
        return Err("缺配对世界帧时不该退得动".into());
    }
    if cur(&rt) != before {
        return Err("被拒的回滚动了剧情".into());
    }

    // 读档之后的推进重新形成配对，回滚恢复可用。
    rt.story_mut().ok_or("叙事层不在")?.set_flag(0, Tri::Open)?;
    rt.advance_story(1)?;
    if cur(&rt) != Some(BeatId(2)) {
        return Err("读档后推进失败".into());
    }
    rt.rewind()?;
    if cur(&rt) != Some(BeatId(1)) {
        return Err("读档后形成的配对退不回去".into());
    }
    Ok(())
}
