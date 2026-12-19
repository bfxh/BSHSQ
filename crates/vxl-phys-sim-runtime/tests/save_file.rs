//! **存档落盘**：原子写 + 按代次从新到旧。
//!
//! 要钉死的五件事：
//! 1. 提交后再读，世界逐位回来（代次也对得上）；
//! 2. 写到一半留下的 `*.tmp` **永远不会被读**（它就是“崩在 rename 之前”的现场）；
//! 3. 剪枝只删更旧的，刚提交的那份不会被剪掉；
//! 4. 最新那份在盘上坏了 → 跳过它，退到上一份，`skipped` 如实为 1；
//! 5. 最新那份是“缺前置”型歪档 → 就地补演自愈，报 `Repaired`。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{
    FileError, LoadOutcome, Runtime, SaveDir, SaveIoError, StoreError, WorldGuardExt, WorldReq,
};
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/// 每个用例一个独立目录：`<temp>/vxlr-store-<pid>-<tag>`。
fn scratch(tag: &str) -> std::path::PathBuf {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-store-{}-{tag}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    dir
}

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

fn y(rt: &Runtime) -> f32 {
    rt.world().bodies.position[1].y
}

/// 盘上有几份隔离档（`*.vxlr.bad` / `*.vxlr.bad.<n>`）。
fn bad_files(dir: &std::path::Path) -> usize {
    let mut n = 0;
    if let Ok(entries) = std::fs::read_dir(dir) {
        for entry in entries.flatten() {
            if entry.file_name().to_string_lossy().contains(".vxlr.bad") {
                n += 1;
            }
        }
    }
    n
}

#[test]
fn commit_then_load_newest_roundtrips() -> TestResult {
    let dir = scratch("roundtrip");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);

    rt.step();
    let first = rt.save_to(&store)?;
    for _ in 0..5 {
        rt.step();
    }
    let want = y(&rt);
    let second = rt.save_to(&store)?;
    if second <= first {
        return Err(format!("代次没递增：{first} → {second}").into());
    }
    if store.entries()?.len() != 2 {
        return Err("目录里应有两份档".into());
    }

    for _ in 0..6 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.gen != second || loaded.skipped != 0 {
        return Err(format!(
            "应读最新那份 {second}（跳 0），实际 {} 跳 {}",
            loaded.gen, loaded.skipped
        )
        .into());
    }
    if loaded.outcome != LoadOutcome::Clean {
        return Err("干净档不该报 Repaired".into());
    }
    if (y(&rt) - want).abs() > 1e-6 {
        return Err(format!("读回来 y {} ≠ {want}", y(&rt)).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 写到一半崩掉的现场：只剩 `.tmp`，读取路径必须完全看不见它。
#[test]
fn half_written_tmp_is_never_read() -> TestResult {
    let dir = scratch("tmp");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    let gen = rt.save_to(&store)?;
    let want = y(&rt);

    // 伪造一份“崩在 rename 之前”的残留：文件名比已提交的代次更新，内容是垃圾。
    let stray = dir.join("save-0000000000000099.tmp");
    std::fs::write(&stray, b"half a save")?;

    if store.entries()?.len() != 1 {
        return Err("*.tmp 被当成正式档数进去了".into());
    }
    if store.newest_gen()? != Some(gen) {
        return Err("*.tmp 影响了“最新代次”".into());
    }
    for _ in 0..3 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.gen != gen || loaded.skipped != 0 {
        return Err(format!("读到 {:?}，期望 {gen}", loaded).into());
    }
    if (y(&rt) - want).abs() > 1e-6 {
        return Err("读回来的不是那份正式档".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 剪枝只删更旧的：容量 2 连提 4 份，剩下的是最新两份，且都读得出来。
#[test]
fn prune_keeps_newest_and_drops_older() -> TestResult {
    let dir = scratch("prune");
    let store = SaveDir::open(&dir, 2)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);

    let mut gens = Vec::new();
    for _ in 0..4 {
        rt.step();
        gens.push(rt.save_to(&store)?);
    }
    let left = store.entries()?;
    if left.len() != 2 {
        return Err(format!("容量 2 却留下 {} 份", left.len()).into());
    }
    let kept: Vec<u64> = left.iter().map(|(gen, _)| *gen).collect();
    let want = vec![gens[3], gens[2]];
    if kept != want {
        return Err(format!("留下的不是最新两份：{kept:?} ≠ {want:?}").into());
    }
    // 剪掉的旧档确实不在盘上了。
    if std::path::Path::new(&dir.join(format!("save-{0:016}.vxlr", gens[0]))).exists() {
        return Err("最旧那份没被剪掉".into());
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.gen != gens[3] || loaded.skipped != 0 {
        return Err(format!("剪枝后读档异常：{loaded:?}").into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 盘上最新那份坏了（截断）→ 跳过它退到上一份，`skipped` 如实为 1。
#[test]
fn corrupt_newest_on_disk_falls_back() -> TestResult {
    let dir = scratch("fallback");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    let older_gen = rt.save_to(&store)?;
    let older = y(&rt);
    for _ in 0..4 {
        rt.step();
    }
    let newest = rt.save_to(&store)?;

    let path = dir.join(format!("save-{newest:016}.vxlr"));
    let bytes = std::fs::read(&path)?;
    let cut = bytes.len().saturating_sub(1).max(1);
    std::fs::write(&path, &bytes[..cut])?;

    for _ in 0..4 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 1 {
        return Err(format!("应跳过 1 份，实际 {}", loaded.skipped).into());
    }
    if loaded.gen != older_gen {
        return Err(format!("应退到 {older_gen}，实际 {}", loaded.gen).into());
    }
    if (y(&rt) - older).abs() > 1e-6 {
        return Err(format!("应退到上一份 y {older}，实际 {}", y(&rt)).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 坏档不许占坑：读的时候把它挪成 `*.vxlr.bad`，正式槽位只留给能读的档。
#[test]
fn corrupt_slot_is_quarantined_so_it_cannot_crowd_out_good_ones() -> TestResult {
    let dir = scratch("quarantine");
    let store = SaveDir::open(&dir, 2)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    let mut gens = Vec::new();
    for _ in 0..3 {
        rt.step();
        gens.push(rt.save_to(&store)?);
    }
    let victim = gens[2];
    let path = dir.join(format!("save-{victim:016}.vxlr"));
    let bytes = std::fs::read(&path)?;
    let cut = bytes.len().saturating_sub(3).max(1);
    std::fs::write(&path, &bytes[..cut])?;

    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 1 || loaded.quarantined != vec![victim] {
        return Err(format!("应隔离坏档 {victim}：{loaded:?}").into());
    }
    if loaded.gen != gens[1] {
        return Err(format!("应退到 {}，实际 {}", gens[1], loaded.gen).into());
    }
    if path.exists() {
        return Err("坏档还占着正式槽位".into());
    }
    if bad_files(&dir) != 1 {
        return Err(format!("应留 1 份隔离现场，实际 {}", bad_files(&dir)).into());
    }

    // 再存一份：剪枝只数正式档，坏的那份已经不占坑，好档不该被它挤掉。
    rt.step();
    rt.save_to(&store)?;
    let entries = store.entries()?;
    if entries.len() != 2 {
        return Err(format!("槽位 2 应只剩 2 份正式档，实际 {}", entries.len()).into());
    }
    if entries.iter().any(|(gen, _)| *gen == victim) {
        return Err("隔离掉的代次又出现在正式档里".into());
    }
    let again = rt.load_newest(&store)?;
    if again.skipped != 0 {
        return Err(format!("留下的都该能读，却又跳了 {} 份", again.skipped).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 隔离档留证据，但不许无界长：`prune` 只留最新 `slots` 份现场；同名隔离不覆盖上一次。
#[test]
fn quarantine_files_are_bounded_by_slots() -> TestResult {
    let dir = scratch("bad-bounded");
    let store = SaveDir::open(&dir, 2)?;
    for gen in 1..=5u64 {
        std::fs::write(dir.join(format!("save-{gen:016}.vxlr")), b"junk")?;
        if !store.quarantine(gen)? {
            return Err(format!("{gen} 该被隔离却没动").into());
        }
    }
    if bad_files(&dir) != 5 {
        return Err(format!("应有 5 份隔离现场，实际 {}", bad_files(&dir)).into());
    }
    store.prune()?;
    if bad_files(&dir) != 2 {
        return Err(format!("槽位 2 只该留 2 份现场，实际 {}", bad_files(&dir)).into());
    }

    // 同一代次再隔离一次：加 `.1` 后缀，不覆盖上一次的现场。
    std::fs::write(dir.join("save-0000000000000005.vxlr"), b"junk again")?;
    if !store.quarantine(5)? {
        return Err("同名隔离没生效".into());
    }
    if bad_files(&dir) != 3 {
        return Err(format!("同名隔离应另存一份，实际 {}", bad_files(&dir)).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 盘上最新那份是“缺前置”型歪档 → 就地补演自愈，报 `Repaired`、审计归零。
#[test]
fn damaged_newest_heals_on_load() -> TestResult {
    let dir = scratch("heal");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();

    let mut bytes = rt.encode_save()?;
    // 把头 30 字节之外的 VXLS done 位图里第 3 位（结局）点亮：前置 2 没做 ⇒ 缺前置型歪档。
    if let Some(byte) = bytes.get_mut(30 + 38) {
        *byte |= 1u8 << 3;
    }
    vxl_phys_sim_runtime::seal_save(&mut bytes)?;
    let gen = store.commit(&bytes)?;

    let tick = rt.world().tick;
    let loaded = rt.load_newest(&store)?;
    if loaded.gen != gen || loaded.skipped != 0 {
        return Err(format!("应就地读这份歪档：{loaded:?}").into());
    }
    match loaded.outcome {
        LoadOutcome::Repaired { repaired } if !repaired.is_empty() => {
            if !repaired.contains(&BeatId(2)) {
                return Err(format!("补的节点里应有钥匙(2)：{repaired:?}").into());
            }
        }
        other => return Err(format!("应是补演修复，实际 {other:?}").into()),
    }
    if rt.story().map(|s| s.audit().len()) != Some(0) {
        return Err("补演后审计没归零".into());
    }
    if rt.world().tick != tick {
        return Err("自愈读档没把帧号对齐".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 空目录：报 `Empty`，不是悄悄给个默认世界。
#[test]
fn empty_directory_is_reported() -> TestResult {
    let dir = scratch("empty");
    let store = SaveDir::open(&dir, 2)?;
    let mut rt = Runtime::new(scene()?)?;
    match rt.load_newest(&store) {
        Err(FileError::Empty) => {}
        other => return Err(format!("空目录应报 Empty，实际 {other:?}").into()),
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 同一目录混进别的场景的档（换关卡后老档还留在原地）：跳过它，绝不把别人的世界读进来。
#[test]
fn foreign_scene_save_is_skipped_not_loaded() -> TestResult {
    let dir = scratch("foreign");
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    let mine = rt.save_to(&store)?;
    let want = y(&rt);

    // 一个体的场景往同一目录写一份更新的档。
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
    let mut other = Runtime::new(one)?;
    other.attach_story(long_story()?);
    other.step();
    let foreign = other.save_to(&store)?;
    if foreign <= mine {
        return Err("代次没递增".into());
    }

    for _ in 0..3 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 1 {
        return Err(format!("应跳过 1 份跨场景档，实际 {}", loaded.skipped).into());
    }
    if loaded.gen != mine {
        return Err(format!("应退到自己的 {mine}，实际 {}", loaded.gen).into());
    }
    if !loaded.quarantined.is_empty() {
        return Err("别的场景的档是好的，不该被隔离".into());
    }
    if (y(&rt) - want).abs() > 1e-6 {
        return Err("读回来的不是自己场景的档".into());
    }

    // 明确点它读：必须按体数拒，且世界一个字节不动。
    let tick = rt.world().tick;
    let pos = y(&rt);
    let n = rt.world().bodies.len();
    match rt.load_from(&store, foreign) {
        Err(FileError::Save(SaveIoError::Shape { expected: 1, found })) if found == n => {}
        other => return Err(format!("跨场景档应报 Shape，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || (y(&rt) - pos).abs() > 0.0 {
        return Err("被拒的跨场景读档动了世界".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 旧版本的档（版本号不认识）只跳过、**不隔离** —— 旧档不是坏档，别把老进度藏起来。
#[test]
fn older_version_save_is_skipped_but_kept_in_place() -> TestResult {
    let dir = scratch("older-version");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    let mine = rt.save_to(&store)?;
    let want = y(&rt);

    // 手写一份“上一版”的档：magic 与版号对，后面的载荷故意短 —— 解析止于版号。
    let older = mine + 1;
    let path = dir.join(format!("save-{older:016}.vxlr"));
    let mut stub = Vec::new();
    stub.extend_from_slice(b"VXLR");
    stub.extend_from_slice(&1u16.to_le_bytes());
    std::fs::write(&path, &stub)?;

    for _ in 0..3 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 1 || loaded.gen != mine {
        return Err(format!("应跳过旧版档读到 {mine}：{loaded:?}").into());
    }
    if !loaded.quarantined.is_empty() {
        return Err("旧版本档被当成坏档隔离了".into());
    }
    if !path.exists() {
        return Err("旧版本档不见了".into());
    }
    if (y(&rt) - want).abs() > 1e-6 {
        return Err("读回来的不是自己那一份".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 指定代次：读旧档就是旧档，不被“最新”覆盖逻辑带跑。
#[test]
fn load_from_reads_the_requested_generation() -> TestResult {
    let dir = scratch("bygen");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);

    rt.step();
    let old_gen = rt.save_to(&store)?;
    let old_y = y(&rt);
    for _ in 0..5 {
        rt.step();
    }
    let new_gen = rt.save_to(&store)?;
    let new_y = y(&rt);
    if (new_y - old_y).abs() < 1e-6 {
        return Err("两份档世界状态一样，测不出按代次读".into());
    }

    let loaded = rt.load_from(&store, old_gen)?;
    if loaded.gen != old_gen || loaded.skipped != 0 {
        return Err(format!("应按代次读 {old_gen}：{loaded:?}").into());
    }
    if (y(&rt) - old_y).abs() > 1e-6 {
        return Err(format!("应读回旧档 y {old_y}，实际 {}", y(&rt)).into());
    }
    // 再读最新那份，两边都不串。
    rt.load_from(&store, new_gen)?;
    if (y(&rt) - new_y).abs() > 1e-6 {
        return Err("读最新那份时高度不符".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 指定代次读到坏字节：明确报错、世界不动，**并且把这一份就地隔离** ——
/// 不能因为“这次是手动指定”就让坏档继续占着剪枝槽位。
#[test]
fn load_from_quarantines_the_damaged_generation() -> TestResult {
    let dir = scratch("bygen-bad");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.step();
    let gen = rt.save_to(&store)?;
    let good_y = y(&rt);

    let path = dir.join(format!("save-{gen:016}.vxlr"));
    let bytes = std::fs::read(&path)?;
    std::fs::write(&path, &bytes[..bytes.len() / 2])?;

    let tick = rt.world().tick;
    match rt.load_from(&store, gen) {
        Err(FileError::Save(_)) => {}
        other => return Err(format!("坏档应报 Save 错误，实际 {other:?}").into()),
    }
    if rt.world().tick != tick || (y(&rt) - good_y).abs() > 1e-6 {
        return Err("被拒的读档动了世界".into());
    }
    // 隔离：正式槽位里没有它了，现场留着 .bad。
    if store.entries()?.iter().any(|(g, _)| *g == gen) {
        return Err("坏档还占着正式槽位".into());
    }
    let bad_present = std::fs::read_dir(&dir)?
        .filter_map(|e| e.ok())
        .any(|e| e.file_name().to_string_lossy().contains(".bad"));
    if !bad_present {
        return Err("坏档没有留现场（.bad）".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// **盘上的歪世界也是坏档**：`load_newest` 必须跳过它、退到世界仍成立的那一代，
/// 但不隔离（字节与剧情都是好的，挪走只会让以后也找不到这份现场）。
#[test]
fn load_newest_skips_world_broken_generation() -> TestResult {
    let dir = scratch("world-load-newest");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    for _ in 0..5 {
        rt.step();
    }
    let good = rt.world().bodies.position[1];
    let healthy = rt.save_to(&store)?;

    // 正常写档拒写歪档；造“世界歪”的现场走低层编码 + commit。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    let bad_one = store.commit(&rt.encode_save()?)?;
    rt.world_mut().bodies.position[1] = Vec3::new(60.0, 60.0, 60.0);
    let bad_two = store.commit(&rt.encode_save()?)?;
    if bad_two <= bad_one || bad_one <= healthy {
        return Err("代次没有按提交顺序递增".into());
    }

    let load = rt.load_newest(&store)?;
    if load.gen != healthy || load.skipped != 2 {
        return Err(format!(
            "应退到代次 {healthy}（跳过 2 份），实得 gen={} skipped={}",
            load.gen, load.skipped
        )
        .into());
    }
    if !rt.world_is_sound() {
        return Err("胜出的那份世界条件仍不成立".into());
    }
    if (rt.world().bodies.position[1].x - good.x).abs() > 1e-6 {
        return Err("世界没退到那一代的检查点".into());
    }
    if store.entries()?.len() != 3 {
        return Err("世界歪档被挪出了正式槽位".into());
    }
    if bad_files(&dir) != 0 {
        return Err("世界歪档被当成坏字节隔离了".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 指定代次不降级：世界歪了就报 `WorldBroken`，世界/剧情/时钟一格不动，
/// 文件原样留在正式槽位（不隔离）。
#[test]
fn load_from_rejects_world_broken_and_keeps_world() -> TestResult {
    let dir = scratch("world-load-from");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    for _ in 0..3 {
        rt.step();
    }
    let _healthy = rt.save_to(&store)?;
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    let broken_gen = store.commit(&rt.encode_save()?)?;

    let tick = rt.world().tick;
    let pos = rt.world().bodies.position[1];
    let cur = rt.story().map(|s| s.state().cur());
    match rt.load_from(&store, broken_gen) {
        Err(FileError::Save(SaveIoError::WorldBroken(n))) => {
            if n != 1 {
                return Err(format!("破损条数应为 1，实得 {n}").into());
            }
        }
        other => return Err(format!("应报 WorldBroken，实得 {other:?}").into()),
    }
    if rt.world().tick != tick || rt.world().bodies.position[1] != pos {
        return Err("被拒的读档动了世界".into());
    }
    if rt.story().map(|s| s.state().cur()) != cur {
        return Err("被拒的读档动了剧情".into());
    }
    if store.entries()?.len() != 2 || bad_files(&dir) != 0 {
        return Err("世界歪档被挪出了正式槽位".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 当前节点世界不成立时，`save_to` 拒写：不落盘、不占代次。
#[test]
fn save_to_refuses_broken_world() -> TestResult {
    let dir = scratch("write-guard");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    rt.step();
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);

    match rt.save_to(&store) {
        Err(FileError::Save(SaveIoError::WorldBroken(1))) => {}
        other => return Err(format!("歪世界应拒写 WorldBroken(1)，实得 {other:?}").into()),
    }
    if !store.entries()?.is_empty() {
        return Err("拒写仍落了盘".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 屏障之后：捕获序号落后的提交被同门拒绝、一个字节不写；序号不落后的照常拿到新代次。
#[test]
fn commit_seq_refuses_a_save_superseded_by_rollback() -> TestResult {
    let dir = scratch("commit-seq");
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(long_story()?);
    let first = rt.encode_save()?;
    let gen = store.commit(&first)?;
    if gen != 1 {
        return Err(format!("首份应是 gen1，实得 {gen}").into());
    }
    let pinned = store.mark_rollback(0, 7)?;
    if pinned != 1 {
        return Err(format!("屏障 max_gen 应是盘上最大代次 1，实得 {pinned}").into());
    }
    // 捕获序号 6 早于屏障 7：拒绝提交，盘上一个字节都不多。
    match store.commit_seq(&first, 6) {
        Err(StoreError::RolledBack) => {}
        other => return Err(format!("落后序号的提交应被拒，实得 {other:?}").into()),
    }
    if store.entries()?.len() != 1 {
        return Err("被拒的提交仍落了盘".into());
    }
    // 序号不落后：拿到的新代次严格越过屏障，读档不会把它当成未来档。
    let after = store.commit_seq(&first, 7)?;
    if after <= pinned {
        return Err(format!("屏障后的新代次应大于 {pinned}，实得 {after}").into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 坏屏障对普通 `commit` / `commit_seq` 同样 fail-closed：一个字节不写；
/// `quarantine_barrier` 隔离后恢复可写。
#[test]
fn corrupt_barrier_blocks_commit_until_quarantined() -> TestResult {
    let dir = scratch("barrier-commit");
    let store = SaveDir::open(&dir, 3)?;
    let bytes = vec![7u8; 16];
    if store.commit(&bytes)? != 1 {
        return Err("首份应是 gen1".into());
    }
    std::fs::write(dir.join("rollback.bar"), b"junk")?;
    match store.commit(&bytes) {
        Err(StoreError::BarrierCorrupt) => {}
        other => return Err(format!("坏屏障下 commit 应被拒，实得 {other:?}").into()),
    }
    match store.commit_seq(&bytes, u64::MAX) {
        Err(StoreError::BarrierCorrupt) => {}
        other => return Err(format!("坏屏障下 commit_seq 应被拒，实得 {other:?}").into()),
    }
    if store.entries()?.len() != 1 {
        return Err("坏屏障下提交仍落了盘".into());
    }
    if !store.quarantine_barrier()? {
        return Err("坏屏障应被隔离".into());
    }
    if store.commit(&bytes)? != 2 {
        return Err("隔离坏屏障后应恢复可写并拿到 gen2".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 独立 opener（不是共享门的 clone）同开一个目录并发提交：跨实例也必须串行发号，
/// 每份档拿到互不相同的代次，内容不能被别的写入者覆盖。文件锁同时覆盖跨进程。
#[test]
fn independent_openers_commit_distinct_generations() -> TestResult {
    let dir = scratch("openers");
    let workers = 4usize;
    let per = 16usize;
    let slots = workers * per;
    let _seed = SaveDir::open(&dir, slots)?;
    let mut handles = Vec::new();
    for worker in 0..workers {
        let path = dir.to_path_buf();
        handles.push(std::thread::spawn(
            move || -> Result<Vec<(u64, Vec<u8>)>, String> {
                let store = SaveDir::open(&path, slots).map_err(|err| err.to_string())?;
                let mut out = Vec::with_capacity(per);
                for round in 0..per {
                    let mut bytes = vec![0u8; 32];
                    bytes[..8].copy_from_slice(&(worker as u64).to_le_bytes());
                    bytes[8..16].copy_from_slice(&(round as u64).to_le_bytes());
                    let gen = store.commit(&bytes).map_err(|err| err.to_string())?;
                    out.push((gen, bytes));
                }
                Ok(out)
            },
        ));
    }
    let mut all: Vec<(u64, Vec<u8>)> = Vec::with_capacity(slots);
    for handle in handles {
        let joined = handle.join().map_err(|_| "worker panicked")?;
        let got = joined.map_err(|err| format!("worker failed: {err}"))?;
        all.extend(got);
    }
    let mut gens: Vec<u64> = all.iter().map(|(gen, _)| *gen).collect();
    gens.sort_unstable();
    let expected: Vec<u64> = (1..=slots as u64).collect();
    if gens != expected {
        return Err(format!("独立 opener 并发提交撞号或跳号：{gens:?}").into());
    }
    let store = SaveDir::open(&dir, slots)?;
    for (gen, bytes) in &all {
        if &store.read(*gen)? != bytes {
            return Err(format!("gen {gen} 的内容被别的写入者覆盖").into());
        }
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}
