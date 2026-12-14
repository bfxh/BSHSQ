//! **运行时存档 `VXLR`**：剧情与世界写进同一段字节，读回来两边一起复原。
//!
//! 要钉死的四件事：
//! 1. 往返之后世界逐位相等、帧号/时钟/剧情节点/epoch 全对齐；
//! 2. 坏字节（魔数、截断、版本、破损剧情）在世界落笔**之前**就被拒；
//! 3. 体数不符的档不许写进别的场景；
//! 4. 读档把回滚历史重置成一份基点 —— 没有配对的历史宁可拒绝，也不许只退一边。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{seal_save, LoadOutcome, Runtime, SaveIoError};
use vxl_story::{build, Beat, BeatId, Edge, Guard, Tri};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/// 头部长度（v2 起 30 字节：多了 8 字节校验和）。
const HEAD: usize = 30;
/// `VXLS` 自己的头长度：done 位图从这里起。
const VXLS_HEAD: usize = 38;

/// 四拍链条：序章 → 见门 → 钥匙 → 结局。
fn long_story() -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("见门", [BeatId(0)]),
        Beat::normal("钥匙", [BeatId(1)]),
        Beat::terminal("结局", [BeatId(2)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        Edge::new(BeatId(2), BeatId(3), Guard::open()),
    ];
    build(beats, edges)
}

/// 把 done 位图里第 `beat` 位设成 `on`。位序：第 `38 + beat/8` 字节的第 `beat%8` 位。
fn set_done_bit(bytes: &mut [u8], beat: usize, on: bool) {
    let at = HEAD + VXLS_HEAD + beat / 8;
    let mask = 1u8 << (beat % 8);
    if let Some(byte) = bytes.get_mut(at) {
        if on {
            *byte |= mask;
        } else {
            *byte &= !mask;
        }
    }
}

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
    // v3 把历史一起落盘：这里存档时有 2 份（接档基点 + 推进前那一份），
    // 读回来再加一份「当前帧基点」⇒ 3 份；不再是“读档只剩 1 份”。
    if rt.save_points() != 3 {
        return Err(format!("读档后应有 3 份配对，实际 {}", rt.save_points()).into());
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

    // 截断一位：短到读不全（`Short`）或缺一截被校验和抓到（`Checksum`），都不许放行。
    if rt.decode_save(&good[..good.len() - 1]).is_ok() {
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
/// 读档后的回滚深度：v3 带历史 ⇒ 退得动；v2 没历史 ⇒ 明确拒绝，不假装能退。
#[test]
fn load_resets_rewind_depth_honestly() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let at_start_tick = rt.world().tick;
    rt.advance_story(0)?;
    rt.step();
    let bytes = rt.encode_save()?;
    rt.decode_save(&bytes)?;

    // v3：历史一起落盘，读回来还能退回「推进之前」那一帧。
    let before = cur(&rt);
    let cp = rt.rewind()?;
    if cp.cur() != BeatId(0) {
        return Err(format!("应退回序章，实际 {}", cp.cur().0).into());
    }
    if cur(&rt) != Some(BeatId(0)) || cur(&rt) == before {
        return Err("回滚没把剧情退回去".into());
    }
    if rt.world().tick != at_start_tick {
        return Err(format!(
            "应退回推进前那一帧 {at_start_tick}，实际 {}",
            rt.world().tick
        )
        .into());
    }

    // v2：同一份档把历史段切掉（版本写回 2、重新封口）⇒ 只剩剧情检查点、没有配对世界帧，
    // 回滚必须拒绝，而且剧情一个字节都不动。
    let story_len = u32::from_le_bytes([bytes[18], bytes[19], bytes[20], bytes[21]]) as usize;
    let bodies = u32::from_le_bytes([bytes[14], bytes[15], bytes[16], bytes[17]]) as usize;
    let cut = 30 + story_len + bodies * 57;
    let mut v2 = bytes.get(..cut).ok_or("档比头还短")?.to_vec();
    v2[4] = 2;
    v2[5] = 0;
    vxl_phys_sim_runtime::seal_save(&mut v2)?;

    let mut old = Runtime::new(scene()?)?;
    old.attach_story(story()?);
    old.decode_save(&v2)?;
    let before = cur(&old);
    if old.rewind().is_ok() {
        return Err("缺配对世界帧时不该退得动".into());
    }
    if cur(&old) != before {
        return Err("被拒的回滚动了剧情".into());
    }

    // 读档之后的推进重新形成配对，回滚恢复可用（与档里有没有历史无关）。
    old.story_mut()
        .ok_or("叙事层不在")?
        .set_flag(0, Tri::Open)?;
    old.advance_story(1)?;
    if cur(&old) != Some(BeatId(2)) {
        return Err("读档后推进失败".into());
    }
    old.rewind()?;
    if cur(&old) != Some(BeatId(1)) {
        return Err("读档后形成的配对退不回去".into());
    }
    Ok(())
}

/// 自愈路径：缺前置型歪档能往前走 ⇒ 补演补齐、交运行时，并如实报 `Repaired`。
///
/// 造档方式：正常的 `cur=1、done=[0,1]` 存档，把结局(3)的 done 位强行点亮 ——
/// 结局的前置(2)没做，这就是“跳过一段”的典型歪档；而 2 在 `cur` 之后，路走得通。
#[test]
fn repairing_decode_heals_forward_damage() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();
    let mut bytes = rt.encode_save()?;
    // 先把档里剧情换成“cur=1、done=[0,1]”的正常态：上面刚推进到 1，已是这个态。
    set_done_bit(&mut bytes, 3, true);
    seal_save(&mut bytes)?;

    let tick = rt.world().tick;
    let outcome = rt.decode_save_repairing(&bytes)?;
    match outcome {
        LoadOutcome::Repaired { repaired } => {
            // 补的是“钥匙”(2)：它是结局缺的那个前置，补上之后审计转绿。
            if repaired != vec![BeatId(2)] {
                return Err(format!("补的节点不对：{repaired:?}").into());
            }
        }
        LoadOutcome::Clean => return Err("歪档不该报 Clean".into()),
    }
    // 补演停在“审计转绿”那一刻：它补齐前置（cur 推到 2），不替玩家把结局演完。
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(2)) {
        return Err("补演应停在前置补齐处（cur=2）".into());
    }
    let audit = rt.story().map(|s| s.audit().len()).unwrap_or(1);
    if audit != 0 {
        return Err(format!("补演后审计仍有 {audit} 条破损").into());
    }
    if rt.world().tick != tick {
        return Err("补演读档没把帧号对齐".into());
    }
    Ok(())
}

/// 补不动的那种歪档：目标在 `cur` 之前 ⇒ 拒绝，世界一个字节不动。
#[test]
fn repairing_decode_refuses_unreachable_damage() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    for edge in 0..3u32 {
        rt.advance_story(edge)?;
        rt.step();
    }
    // 现在 cur=3（结局），done 全满；把“钥匙”(2) 的位抹掉 ⇒ 结局缺前置，而 3 之后无路。
    let mut bytes = rt.encode_save()?;
    set_done_bit(&mut bytes, 2, false);
    seal_save(&mut bytes)?;

    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];
    match rt.decode_save_repairing(&bytes) {
        Err(SaveIoError::Story(_)) => {}
        other => return Err(format!("补不动的歪档应被拒，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || rt.world().bodies.position[1] != pos {
        return Err("被拒的自愈读档动了世界".into());
    }
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(3)) {
        return Err("被拒的自愈读档动了剧情".into());
    }
    Ok(())
}
