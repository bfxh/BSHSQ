//! **重放一致性**：同一份场景、同一份配置，跑两遍必须逐位相同。
//!
//! 这条不变量是“退回去再演一遍”的地基：玩家回滚后世界要能重演出同一条轨迹，
//! 否则回滚等于换了个平行世界。它比“看起来差不多”严格 —— 比的是每一位。
//!
//! 也顺带量一下**线程数**的影响：并行求解的归约顺序若与线程数相关，跨配置就不该
//! 承诺逐位一致；这条边界要显式钉住，不能让上层以为“换机器也一样”。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

type TestResult = Result<(), Box<dyn std::error::Error>>;

const TICKS: usize = 90;

fn scene(n: usize) -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    let side = (n as f64).sqrt().ceil() as usize;
    let span = side.saturating_sub(1) as f32 * 1.6;
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(span * 0.5 + 4.0, 0.5, span * 0.5 + 4.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    let origin = -span * 0.5;
    for i in 0..n {
        let x = origin + (i % side) as f32 * 1.6;
        let z = origin + ((i / side) % side) as f32 * 1.6;
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.4),
            },
            Vec3::new(x, 1.2, z),
            Quat::IDENTITY,
            1.0,
        )?;
    }
    Ok(scene)
}

fn run(threads: usize) -> Result<Vec<u32>, Box<dyn std::error::Error>> {
    let config = RuntimeConfig::new().with_threads(threads);
    let mut rt = Runtime::with_config(scene(2000)?, config)?;
    if threads > 1 && rt.world().config.threads < 2 {
        return Err("并行度被钳成串行，这条用例测不到跨线程".into());
    }
    for _ in 0..TICKS {
        rt.step();
    }
    // 逐位比较：把每个体的每个字段都折成 u32（-0.0 与 0.0 在这里不相等，正是要的）。
    let b = &rt.world().bodies;
    let mut out = Vec::with_capacity(b.len() * 14);
    for i in 0..b.len() {
        for word in [
            b.position[i].x,
            b.position[i].y,
            b.position[i].z,
            b.linvel[i].x,
            b.linvel[i].y,
            b.linvel[i].z,
        ] {
            out.push(word.to_bits());
        }
        let q = b.rot(i);
        for word in [q.x, q.y, q.z, q.w] {
            out.push(word.to_bits());
        }
        let w = b.angvel(i);
        for word in [w.x, w.y, w.z] {
            out.push(word.to_bits());
        }
        out.push(u32::from(b.awake[i]));
    }
    Ok(out)
}

#[test]
fn same_config_replay_is_bitwise_identical() -> TestResult {
    let a = run(1)?;
    let b = run(1)?;
    if a != b {
        let at = a.iter().zip(&b).position(|(x, y)| x != y).unwrap_or(0);
        return Err(format!("同配置两遍不一致，首个分歧在第 {at} 个字").into());
    }
    Ok(())
}

#[test]
fn thread_count_does_not_change_the_result() -> TestResult {
    let serial = run(1)?;
    let parallel = run(4)?;
    if serial != parallel {
        let at = serial
            .iter()
            .zip(&parallel)
            .position(|(x, y)| x != y)
            .unwrap_or(0);
        return Err(format!(
            "1 线程与 4 线程结果不同，首个分歧在第 {at} 个字 —— 并行归约顺序进了物理"
        )
        .into());
    }
    Ok(())
}

/// 把世界折成逐位可比的字序列（与上面的 `run` 同一口径）。
fn bits(rt: &Runtime) -> Vec<u32> {
    let b = &rt.world().bodies;
    let mut out = Vec::with_capacity(b.len() * 14);
    for i in 0..b.len() {
        for word in [
            b.position[i].x,
            b.position[i].y,
            b.position[i].z,
            b.linvel[i].x,
            b.linvel[i].y,
            b.linvel[i].z,
        ] {
            out.push(word.to_bits());
        }
        let q = b.rot(i);
        for word in [q.x, q.y, q.z, q.w] {
            out.push(word.to_bits());
        }
        let w = b.angvel(i);
        for word in [w.x, w.y, w.z] {
            out.push(word.to_bits());
        }
        out.push(u32::from(b.awake[i]));
    }
    out
}

/// **读档即冷启动**：同一份档读进「热的」运行时与读进全新运行时，后续轨迹必须逐位一致。
///
/// 现在这条靠 `apply_parts` 顺手清 warm 表；但没有门盯着 —— 谁哪天把那一行删了，
/// 热运行时的旧冲量就会渗进读档后的第一帧，而且只在“读档前打过架”的情况下才显形。
/// 这里把热侧故意跑 20 帧（接触充分演化）再读档，把这条语义钉死。
#[test]
fn load_starts_cold_even_in_a_warm_runtime() -> TestResult {
    use vxl_story::{build, Beat, BeatId, Edge, Guard};

    let mut beats = vec![Beat::root("序章"), Beat::normal("节点", [BeatId(0)])];
    let edges = vec![Edge::new(BeatId(0), BeatId(1), Guard::open())];
    let story = build(beats.drain(..).collect(), edges)?;
    let config = RuntimeConfig::new().with_threads(4);

    // 存档：跑 30 帧后落一份档（这时求解器是热的）。
    let mut author = Runtime::with_config(scene(2000)?, config.clone())?;
    author.attach_story(story.clone());
    for _ in 0..30 {
        author.step();
    }
    let bytes = author.encode_save()?;

    // 热侧：继续跑 20 帧把 warm 表养厚，再读同一份档，然后跑 20 帧。
    let mut warm = Runtime::with_config(scene(2000)?, config.clone())?;
    warm.attach_story(story.clone());
    for _ in 0..50 {
        warm.step();
    }
    warm.decode_save(&bytes)?;
    for _ in 0..20 {
        warm.step();
    }

    // 冷侧：全新运行时直接读档，跑同样 20 帧。
    let mut cold = Runtime::with_config(scene(2000)?, config)?;
    cold.attach_story(story);
    cold.decode_save(&bytes)?;
    for _ in 0..20 {
        cold.step();
    }

    let a = bits(&warm);
    let b = bits(&cold);
    if a != b {
        let at = a.iter().zip(&b).position(|(x, y)| x != y).unwrap_or(0);
        return Err(format!(
            "热运行时读档后与冷运行时不一致，首个分歧在第 {at} 个字 —— warm 表渗进了读档路径"
        )
        .into());
    }
    Ok(())
}

/// **存档也是冷接触边界**：存档后继续跑，与读档后继续跑，必须落在同一条逐位轨迹上。
///
/// 这是玩家“读档等于回到存档那一刻”的精确版本。warm 表不落盘 ⇒ 两侧都必须是冷态：
/// `save_to` 成功提交后清一次 warm（原时间线），`apply_parts` 读档时清一次（读档侧）。
/// 少任何一侧，这条都会红 —— 而且分叉只在“存档前打过架”的世界上显形。
#[test]
fn save_then_continue_matches_load_then_continue() -> TestResult {
    use vxl_phys_sim_runtime::SaveDir;
    use vxl_story::{build, Beat, BeatId, Edge, Guard};

    let mut beats = vec![Beat::root("序章"), Beat::normal("节点", [BeatId(0)])];
    let edges = vec![Edge::new(BeatId(0), BeatId(1), Guard::open())];
    let story = build(beats.drain(..).collect(), edges)?;
    let config = RuntimeConfig::new().with_threads(4);

    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-save-cold-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 2)?;

    // 存档侧：跑 30 帧 → save_to（提交成功即清 warm）→ 再跑 20 帧。
    let mut saved = Runtime::with_config(scene(2000)?, config.clone())?;
    saved.attach_story(story.clone());
    for _ in 0..30 {
        saved.step();
    }
    let gen = saved.save_to(&store)?;
    for _ in 0..20 {
        saved.step();
    }
    let want = bits(&saved);

    // 读档侧：全新运行时按代次读回来 → 再跑 20 帧。
    let mut loaded = Runtime::with_config(scene(2000)?, config)?;
    loaded.attach_story(story);
    loaded.load_from(&store, gen)?;
    for _ in 0..20 {
        loaded.step();
    }
    let got = bits(&loaded);
    let _ = std::fs::remove_dir_all(&dir);
    if got != want {
        let at = got.iter().zip(&want).position(|(x, y)| x != y).unwrap_or(0);
        return Err(format!(
            "存档继续与读档继续不一致，首个分歧在第 {at} 个字 —— 有一侧没从冷态起步"
        )
        .into());
    }
    Ok(())
}

/// **存档环也是冷接触边界**：`push_autosave` 之后继续跑，与 `restore_newest_healthy`
/// 之后继续跑，必须落在同一条逐位轨迹上。
///
/// 内存环这条路以前只靠“`push_autosave` 顺手清 warm”而没有门；这里把“回到自动存档点
/// = 回到存的那一刻”钉死。环读档走 `decode_save → apply_parts`，那一侧本来就清；
/// 只要 `push_autosave` 那一侧漏了，这条就会红。
#[test]
fn autosave_then_continue_matches_ring_restore() -> TestResult {
    use vxl_story::{build, Beat, BeatId, Edge, Guard};

    let mut beats = vec![Beat::root("序章"), Beat::normal("节点", [BeatId(0)])];
    let edges = vec![Edge::new(BeatId(0), BeatId(1), Guard::open())];
    let story = build(beats.drain(..).collect(), edges)?;
    let config = RuntimeConfig::new().with_threads(4);

    let mut rt = Runtime::with_config(scene(2000)?, config)?;
    rt.attach_story(story);
    for _ in 0..30 {
        rt.step();
    }
    rt.push_autosave()?;
    for _ in 0..20 {
        rt.step();
    }
    let want = bits(&rt);
    let tick = rt.world().tick;

    let report = rt.restore_newest_healthy()?;
    if report.slot != 0 || report.skipped != 0 {
        return Err(format!(
            "环恢复落在槽 {}、跳 {}，应为槽 0 不跳",
            report.slot, report.skipped
        )
        .into());
    }
    for _ in 0..20 {
        rt.step();
    }
    let got = bits(&rt);
    if got != want {
        let at = got.iter().zip(&want).position(|(x, y)| x != y).unwrap_or(0);
        return Err(format!(
            "环恢复后重演与存档后继续不一致，首个分歧在第 {at} 个字（帧号 {} vs {}）",
            rt.world().tick,
            tick
        )
        .into());
    }
    Ok(())
}

/// **回滚后重演**：退回去、再走同一条边、再跑同样的帧数，世界必须逐位回到同一点。
///
/// 这是玩家“试错”的最小闭环：改主意就退，重来一次同样的操作不会得到另一个世界。
/// 它同时验证三件事：回滚把睡眠位/角速度也恢复了、剧情 epoch 对齐、
/// 物理本身确定。任何一环漏掉，这里的逐位比较都会红。
#[test]
fn rewind_then_replay_lands_on_the_same_bits() -> TestResult {
    use vxl_story::{build, Beat, BeatId, Edge, Guard};

    let mut beats = vec![Beat::root("序章"), Beat::normal("节点", [BeatId(0)])];
    let edges = vec![Edge::new(BeatId(0), BeatId(1), Guard::open())];
    let story = build(beats.drain(..).collect(), edges)?;

    let config = RuntimeConfig::new().with_threads(4);
    let mut rt = Runtime::with_config(scene(2000)?, config)?;
    rt.attach_story(story);
    for _ in 0..30 {
        rt.step();
    }
    rt.advance_story(0)?;
    for _ in 0..10 {
        rt.step();
    }
    let want = bits(&rt);
    let tick = rt.world().tick;

    rt.rewind()?;
    if rt.story().map(|s| s.state().cur()) != Some(BeatId(0)) {
        return Err("回滚后剧情没回到推进前".into());
    }
    rt.advance_story(0)?;
    for _ in 0..10 {
        rt.step();
    }
    let got = bits(&rt);
    if got != want {
        let at = got.iter().zip(&want).position(|(x, y)| x != y).unwrap_or(0);
        return Err(format!(
            "回滚重演落在第 {at} 个字就不同了（帧号 {} vs {}）",
            rt.world().tick,
            tick
        )
        .into());
    }
    Ok(())
}
