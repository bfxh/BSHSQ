//! **自动存档节流**：每 N 帧写一次环；歪帧跳过且不消耗间隔，下一帧接着试。
//!
//! 节流不是性能优化，是“试错机制”的一部分：写得太密会顶掉好档，
//! 写得太稀会在崩的时候丢掉一大段；而“歪帧也算一次成功”会让玩家
//! 在刚歪了一下之后白等一整个间隔。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{
    Autosave, DiskDone, FileError, Runtime, RuntimeError, SaveDir, SaveDirHealth, SaveIoError,
    StoreError, WorldGuardExt, WorldReq,
};
use vxl_story::{build, Beat, BeatId, Edge, GraphError, Guard, StoryRunner};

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

fn story() -> Result<StoryRunner, GraphError> {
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

fn guard(rt: &mut Runtime) -> Result<(), Box<dyn std::error::Error>> {
    rt.guard_beat(
        BeatId(0),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    Ok(())
}

#[test]
fn writes_every_n_frames() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(2);

    if auto.tick(&mut rt)? != Some(0) {
        return Err("首帧应立即写一份".into());
    }
    if auto.last_cost().is_none() {
        return Err("写档后应记录实测耗时（自适应节拍的输入）".into());
    }
    rt.step();
    if auto.tick(&mut rt)?.is_some() {
        return Err("间隔未到却写了".into());
    }
    rt.step();
    if auto.tick(&mut rt)? != Some(2) {
        return Err("第 2 个间隔应写一份".into());
    }
    rt.step();
    if auto.tick(&mut rt)?.is_some() {
        return Err("第 3 帧不该写".into());
    }
    if auto.last() != Some(2) || rt.ring().len() != 2 {
        return Err(format!("记账不对：last={:?} len={}", auto.last(), rt.ring().len()).into());
    }
    Ok(())
}

/// 大世界把首次写档放到加载之后：推迟期内一份都不写，到点才写第一份。
#[test]
fn defer_first_holds_the_initial_write_until_after_loading() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::adaptive(50).defer_first(3);

    for _ in 0..3 {
        if auto.tick(&mut rt)?.is_some() {
            return Err("推迟期内不该写档".into());
        }
        rt.step();
    }
    if auto.tick(&mut rt)? != Some(3) {
        return Err("到点后首帧应立即写一份".into());
    }
    if auto.last() != Some(3) || rt.ring().len() != 1 {
        return Err(format!(
            "首份写档记账不对：last={:?} len={}",
            auto.last(),
            rt.ring().len()
        )
        .into());
    }
    Ok(())
}

/// 首份盘档只保进度：不带回滚历史，体积约为完整档的 1/4；第二份恢复完整历史。
#[test]
fn light_first_saves_only_the_current_frame() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-light-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    // 推进一格，堆出一份历史；首档若不裁，读回来会有历史段。
    rt.advance_story(0).map_err(|e| e.to_string())?;
    let mut auto = Autosave::new(1).light_first();

    if auto.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("首帧应写首份档".into());
    }
    let first = rt
        .ring()
        .newest_first()
        .next()
        .map(|(_, bytes)| bytes.to_vec())
        .ok_or("首份档没进环")?;
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.decode_save(&first).map_err(|e| e.to_string())?;
    if fresh.save_points() != 1 {
        return Err(format!("首份盘档不该带历史，实际 {} 份", fresh.save_points()).into());
    }

    // 第二份恢复完整历史。
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("第二帧应写第二份".into());
    }
    let second = rt
        .ring()
        .newest_first()
        .next()
        .map(|(_, bytes)| bytes.to_vec())
        .ok_or("第二份档没进环")?;
    let mut fresh2 = Runtime::new(scene()?)?;
    fresh2.attach_story(story()?);
    guard(&mut fresh2)?;
    fresh2.decode_save(&second).map_err(|e| e.to_string())?;
    if fresh2.save_points() <= 1 {
        return Err(format!("第二份应带历史，实际 {} 份", fresh2.save_points()).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 重启后目录里已有档：首档轻量化不能把带历史的档换成浅档。
#[test]
fn light_first_does_not_shrink_an_existing_store() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-light-existing-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    let mut warm = Autosave::new(1);
    if warm.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("暖档应写入".into());
    }
    rt.step();

    let mut auto = Autosave::new(1).light_first();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("重启后的首帧应写档".into());
    }
    let bytes = rt
        .ring()
        .newest_first()
        .next()
        .map(|(_, bytes)| bytes.to_vec())
        .ok_or("重启后的首档没进环")?;
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.decode_save(&bytes).map_err(|e| e.to_string())?;
    if fresh.save_points() <= 1 {
        return Err(format!("已有档的目录不该写浅档，实际 {} 份", fresh.save_points()).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚把 last 清空后，异步首档轻量化不能重新打开。
#[test]
fn light_first_does_not_reopen_after_rewind() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-light-rewind-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    rt.advance_story(1)?;
    let mut auto = Autosave::new(1).light_first();
    if auto.tick_disk_async(&mut rt, &store)?.is_none() {
        return Err("首帧应排档".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("首份应保存，实得 {other:?}").into()),
    }
    let first = rt
        .ring()
        .newest_first()
        .next()
        .map(|(_, bytes)| bytes.to_vec())
        .ok_or("首份档没进环")?;
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.decode_save(&first).map_err(|e| e.to_string())?;
    if fresh.save_points() != 1 {
        return Err("空目录的首份档应是浅档".into());
    }

    rt.rewind()?;
    if auto.tick_disk_async(&mut rt, &store)?.is_none() {
        return Err("回滚后应立刻补写".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("回滚后的补写应成功，实得 {other:?}").into()),
    }
    let second = rt
        .ring()
        .newest_first()
        .next()
        .map(|(_, bytes)| bytes.to_vec())
        .ok_or("补写没进环")?;
    let mut fresh2 = Runtime::new(scene()?)?;
    fresh2.attach_story(story()?);
    guard(&mut fresh2)?;
    fresh2.decode_save(&second).map_err(|e| e.to_string())?;
    if fresh2.save_points() <= 1 {
        return Err(format!("回滚后的补写应带历史，实际 {} 份", fresh2.save_points()).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

#[test]
fn broken_world_skips_and_retries_within_the_same_frame() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(3);
    if auto.tick(&mut rt)? != Some(0) {
        return Err("首帧应立即写一份".into());
    }
    let good = rt.world().bodies.position[1];

    // 到期那一帧是歪的：跳过、不记账。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    for _ in 0..3 {
        rt.step();
    }
    if auto.tick(&mut rt)?.is_some() {
        return Err("歪世界不该写档".into());
    }
    if auto.last() != Some(0) || rt.ring().len() != 1 {
        return Err("歪帧被算成了一次成功".into());
    }

    // 同一帧修好：立刻补写，不用再等 3 帧。
    rt.world_mut().bodies.position[1] = good;
    if auto.tick(&mut rt)? != Some(3) {
        return Err("修好后应在本帧补写".into());
    }
    if rt.ring().len() != 2 {
        return Err("补写没有进环".into());
    }
    Ok(())
}

/// 同一节拍同时写环与盘；进程退出后，新运行时能从盘上读回同一帧。
#[test]
fn disk_and_ring_get_the_same_cadence() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(2);

    if auto.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("首帧应立即写环 + 盘".into());
    }
    if rt.ring().len() != 1 || store.entries()?.len() != 1 {
        return Err("首帧没有同时写环与盘".into());
    }
    rt.step();
    if auto.tick_disk(&mut rt, &store)?.is_some() {
        return Err("间隔未到却写了盘".into());
    }
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(2) {
        return Err("第 2 个间隔应写环 + 盘".into());
    }
    let good = rt.world().bodies.position[1];

    // 到期帧世界歪：两处都不写，last 不动；同帧修好后补写。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    for _ in 0..2 {
        rt.step();
    }
    if auto.tick_disk(&mut rt, &store)?.is_some() {
        return Err("歪世界不该写盘".into());
    }
    if auto.last() != Some(2) || rt.ring().len() != 2 || store.entries()?.len() != 2 {
        return Err("歪帧被算成了一次成功（环或盘被写）".into());
    }
    rt.world_mut().bodies.position[1] = good;
    if auto.tick_disk(&mut rt, &store)? != Some(4) {
        return Err("修好后应在本帧补写".into());
    }
    if rt.ring().len() != 3 || store.entries()?.len() != 3 {
        return Err("补写没有同时落环与盘".into());
    }

    // 模拟进程退出：环在内存里没了，盘上的档还在。
    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if load.skipped != 0 || load.gen != 3 {
        return Err(format!("应读到最新一份（gen 3），实得 {load:?}").into());
    }
    if fresh.world().tick != 4 || fresh.world().bodies.position[1] != good {
        return Err("从盘上读回的不是存档那一帧".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 盘写失败（目录被删/盘满）不许把这一帧丢掉：环照常前进、节拍照走，下一拍补盘。
#[test]
fn disk_failure_keeps_the_frame_in_ring() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-degraded-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);

    // 目录没了：commit 必失败。这一帧仍应进环。
    std::fs::remove_dir_all(&dir)?;
    match auto.tick_disk(&mut rt, &store) {
        Err(FileError::Store(_)) => {}
        other => return Err(format!("盘写失败应报 Store，实得 {other:?}").into()),
    }
    if rt.ring().len() != 1 {
        return Err("盘写失败把这一帧从环里也丢了".into());
    }
    if auto.last() != Some(0) {
        return Err("节拍没记账，下一拍不会重试盘".into());
    }

    // 目录恢复：下一拍应先补盘，环里累计两份、盘上一份。
    std::fs::create_dir_all(&dir)?;
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("目录恢复后该在下一拍补盘".into());
    }
    if rt.ring().len() != 2 || store.entries()?.len() != 1 {
        return Err(format!(
            "补盘形状不对：环 {} 份、盘 {} 份",
            rt.ring().len(),
            store.entries()?.len()
        )
        .into());
    }

    // 盘上那份就是补写时的帧，能被全新运行时读回。
    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if load.skipped != 0 || fresh.world().tick != 1 {
        return Err(format!(
            "盘上补写的不是第 1 帧：{load:?} tick={}",
            fresh.world().tick
        )
        .into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

#[test]
fn missing_story_still_errors_out() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    let mut auto = Autosave::new(1);
    match auto.tick(&mut rt) {
        Err(SaveIoError::NoStory) => {}
        other => return Err(format!("没接叙事层应报 NoStory，实得 {other:?}").into()),
    }
    if auto.last().is_some() {
        return Err("失败被记成了一次成功".into());
    }
    Ok(())
}

fn wait_disk(
    auto: &mut Autosave,
    rt: &mut Runtime,
) -> Result<Result<DiskDone, FileError>, Box<dyn std::error::Error>> {
    for _ in 0..2000 {
        if let Some(result) = auto.poll_disk(rt) {
            return Ok(result);
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    Err("后台存档 2s 内没有结果".into())
}

/// 后台写档：调用当场只冻结状态，编码/落盘不占帧；轮询到结果后才进环记账。
#[test]
fn async_autosave_encodes_and_writes_off_the_frame() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-async-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);

    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应把后台写档排上".into());
    }
    if !rt.ring().is_empty() {
        return Err("编码还没完成就往环里塞了".into());
    }
    if !auto.busy() {
        return Err("排上之后应显示有一份在飞".into());
    }
    if auto.tick_disk_async(&mut rt, &store)?.is_some() {
        return Err("同一时间不该有两份在飞".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(0)) => {}
        other => return Err(format!("首份后台档应完成第 0 帧，实得 {other:?}").into()),
    }
    if rt.ring().len() != 1 || store.entries()?.len() != 1 {
        return Err("后台档完成后没有同时进环与盘".into());
    }
    if auto.last() != Some(0) || auto.last_cost().is_none() {
        return Err("后台档没有记进节拍/耗时".into());
    }

    rt.step();
    if auto.tick_disk_async(&mut rt, &store)? != Some(1) {
        return Err("第 1 帧应再排一份".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(1)) => {}
        other => return Err(format!("第二份后台档应完成第 1 帧，实得 {other:?}").into()),
    }
    if rt.ring().len() != 2 || store.entries()?.len() != 2 {
        return Err("第二份后台档形状不对".into());
    }

    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if load.gen != 2 || fresh.world().tick != 1 {
        return Err(format!("后台档读不回第 1 帧：{load:?}").into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 后台路径的盘失败同样不许丢帧：错误从 poll 冒出来，字节仍进环、节拍照走。
#[test]
fn async_disk_failure_keeps_the_frame_in_ring() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-async-bad-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);

    std::fs::remove_dir_all(&dir)?;
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应把后台写档排上".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Err(FileError::Store(_)) => {}
        other => return Err(format!("盘写失败应报 Store，实得 {other:?}").into()),
    }
    if rt.ring().len() != 1 || auto.last() != Some(0) {
        return Err("后台盘失败把这一帧从环里丢了".into());
    }

    // 目录恢复后下一拍补盘；环里两份、盘上一份。
    std::fs::create_dir_all(&dir)?;
    rt.step();
    if auto.tick_disk_async(&mut rt, &store)? != Some(1) {
        return Err("目录恢复后应再排一份".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(1)) => {}
        other => return Err(format!("补盘应成功，实得 {other:?}").into()),
    }
    if rt.ring().len() != 2 || store.entries()?.len() != 1 {
        return Err("后台补盘形状不对".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 捕获后剧情回滚：这一份不能进环、盘上那代要隔离，下一拍重写当前状态。
#[test]
fn rollback_in_flight_discards_the_save() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-stale-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    // 先推进到“见门”，让后台档捕获 epoch = 1。
    rt.advance_story(0)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应排上后台档".into());
    }

    // 在飞期间退回去：完成时 epoch = 0 < 捕获时的 1。
    rt.rewind()?;
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Stale(0)) => {}
        other => return Err(format!("回滚后的后台档应作废，实得 {other:?}").into()),
    }
    if !rt.ring().is_empty() || auto.last().is_some() {
        return Err("作废的档进了环或记了节拍".into());
    }
    if !store.entries()?.is_empty() {
        return Err("作废的盘档没有被隔离，重启会退回到回滚前".into());
    }

    // 同一帧立刻补写当前（回滚后）状态，恢复环与盘。
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("作废后应能立刻补写".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(0)) => {}
        other => return Err(format!("补写当前状态应成功，实得 {other:?}").into()),
    }
    if rt.ring().len() != 1 || store.entries()?.len() != 1 {
        return Err("补写形状不对".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后重走到同一 epoch（状态已不同）：靠剧情指纹识别，仍作废。
#[test]
fn replay_to_same_epoch_is_still_stale() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-replay-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应排上后台档".into());
    }

    // 退回去，改一个旗标，再走回同一 epoch：节点一样，状态不一样。
    rt.rewind()?;
    rt.story_mut()
        .ok_or("story detached")?
        .set_flag(0, vxl_story::Tri::Open)?;
    rt.advance_story(0)?;
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Stale(0)) => {}
        other => return Err(format!("重走后的后台档应作废，实得 {other:?}").into()),
    }
    if !rt.ring().is_empty() || !store.entries()?.is_empty() {
        return Err("重走后的旧档进了环或留在盘上".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后不能只隔离“刚写的那份”：盘上所有回滚点之后的代次都要清掉。
#[test]
fn rollback_purges_every_future_disk_generation() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-purge-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 4)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    // 回滚点之前的一份安全档：清扫不能把它也带走。
    rt.save_to(&store)?;
    rt.advance_story(0)?;
    rt.save_to(&store)?;
    rt.step();
    rt.save_to(&store)?;
    if store.entries()?.len() != 3 {
        return Err("回滚前应有三份盘档（含回滚点之前的一份）".into());
    }

    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)? != Some(1) {
        return Err("回滚前应排上第三份后台档".into());
    }
    rt.rewind()?;
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Stale(1)) => {}
        other => return Err(format!("回滚后的后台档应作废，实得 {other:?}").into()),
    }
    if store.entries()?.len() != 1 {
        return Err(format!(
            "回滚点之后的盘档没清干净，应只剩回滚点之前 1 份，实剩 {} 份",
            store.entries()?.len()
        )
        .into());
    }

    // 补写回滚后的状态，读档只能读到它。
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("作废后应能立刻补写".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(0)) => {}
        other => return Err(format!("补写当前状态应成功，实得 {other:?}").into()),
    }
    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().epoch()) != Some(0) {
        return Err("读回来的不是回滚后的 epoch".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 统一帧入口：先推进再按推进后的 tick 排档；连续跑不留 pending，重启能读回最后一份。
#[test]
fn frame_entry_runs_and_leaves_no_pending() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-frame-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);

    let first = auto.frame(&mut rt, &store)?;
    if first.tick != 1 || first.queued != Some(1) || first.polled.is_some() {
        return Err(format!("首帧应先推进到 tick 1 再排档，实得 {first:?}").into());
    }

    let mut last_saved = None;
    for _ in 0..100 {
        let report = auto.frame(&mut rt, &store)?;
        if let Some(Ok(DiskDone::Saved(tick))) = report.polled {
            last_saved = Some(tick);
        }
    }
    if let Some(result) = auto.flush_disk(&mut rt) {
        match result {
            Ok(DiskDone::Saved(tick)) => last_saved = Some(tick),
            Ok(DiskDone::Stale(_)) => return Err("正常帧不该把档判作废".into()),
            Err(err) => return Err(format!("flush 失败：{err:?}").into()),
        }
    }
    if auto.busy() {
        return Err("flush 后仍有 pending 泄漏".into());
    }
    if rt.ring().is_empty() || store.entries()?.is_empty() {
        return Err("帧入口跑完环或盘是空的".into());
    }
    let expected = match last_saved {
        Some(tick) => tick,
        None => return Err("100 帧里一份都没写成功".into()),
    };

    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.load_newest(&store)?;
    if fresh.world().tick != expected {
        return Err(format!(
            "重启应读回最后一份 tick {expected}，实得 {}",
            fresh.world().tick
        )
        .into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 自愈回退发生时，回退前的在飞档必须作废；帧内不能把它认成最新。
#[test]
fn self_heal_rewind_rejects_the_in_flight_save() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-selfheal-stale-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    rt.guard_beat(
        BeatId(1),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应排上后台档".into());
    }

    // 在飞期间把当前节点弄坏：帧入口自愈回退，上一份捕获属于未来代次。
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);
    let report = auto.frame(&mut rt, &store)?;
    if report.rewound == 0 || rt.story().map(|r| r.state().cur()) != Some(BeatId(0)) {
        return Err("帧入口没有先自愈回退".into());
    }
    let mut queued = report.queued;
    match report.polled {
        Some(Ok(DiskDone::Stale(_))) => {}
        Some(Ok(DiskDone::Saved(_))) => {
            return Err("回退前的在飞档被认成最新".into());
        }
        Some(Err(err)) => return Err(format!("盘错误：{err}").into()),
        None => match wait_disk(&mut auto, &mut rt)? {
            Ok(DiskDone::Stale(_)) => {}
            other => return Err(format!("在飞档应作废，实得 {other:?}").into()),
        },
    }
    if !rt.ring().is_empty() || !store.entries()?.is_empty() {
        return Err("回退前的档进了环或留在盘上".into());
    }
    if queued.is_none() {
        let again = auto.frame(&mut rt, &store)?;
        if again.rewound != 0 {
            return Err("健康帧不应再回退".into());
        }
        queued = again.queued;
    }
    if queued.is_none() {
        return Err("回退后没有补写当前状态".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("回退后的补写应成功，实得 {other:?}").into()),
    }
    if rt.ring().len() != 1 || store.entries()?.len() != 1 {
        return Err("回退后的补写形状不对".into());
    }

    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.guard_beat(
        BeatId(1),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(0)) || !fresh.world_is_sound() {
        return Err("重启读回的不是回退后的健康帧".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后 tick 会变小：节拍不能停在回滚前的 last，否则补写被压到旧 tick 追上来。
#[test]
fn rollback_resets_the_autosave_schedule() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-rollback-cadence-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应排上后台档".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(0)) => {}
        other => return Err(format!("首份应保存，实得 {other:?}").into()),
    }

    // 往前走到 beat1，再存一份，让 last 落在回滚点之后。
    rt.advance_story(0)?;
    let first = auto.frame(&mut rt, &store)?;
    if first.queued.is_none() {
        return Err("beat1 的首帧应排档".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("beat1 的档应保存，实得 {other:?}").into()),
    }
    // 再排一份在飞档，然后回滚。
    let second = auto.frame(&mut rt, &store)?;
    if second.queued.is_none() {
        return Err("第二帧应排上在飞档".into());
    }
    rt.rewind()?;
    // 不先 wait：在飞档由回滚检测自己收回，再立刻补写。
    if auto.tick_disk_async(&mut rt, &store)? != Some(rt.world().tick) {
        return Err("回滚后应立即补写，而不是等旧 tick 追上来".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("回滚后的补写应成功，实得 {other:?}").into()),
    }
    if auto.last() != Some(rt.world().tick) {
        return Err("回滚后的补写没有落在当前 tick".into());
    }
    if store.entries()?.len() != 2 {
        return Err("回滚前的未来档没有被清掉".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 没有在飞档的外部回滚（直接 rewind）：节拍同样要归零，不能等旧 tick。
#[test]
fn external_rewind_resets_the_schedule_without_a_pending_save() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-external-rewind-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(2);
    if auto.tick_disk_async(&mut rt, &store)? != Some(0) {
        return Err("首帧应排上后台档".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(0)) => {}
        other => return Err(format!("首份应保存，实得 {other:?}").into()),
    }

    rt.advance_story(0)?;
    // 两帧才到一次节拍：第二帧存下 beat1，last 落在 2。
    let first = auto.frame(&mut rt, &store)?;
    if first.queued.is_some() {
        return Err("还没到节拍就排了档".into());
    }
    let second = auto.frame(&mut rt, &store)?;
    if second.queued.is_none() {
        return Err("到节拍应排档".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("beat1 的档应保存，实得 {other:?}").into()),
    }

    // 没有任何在飞档，直接退回 beat0。
    rt.rewind()?;
    let report = auto.frame(&mut rt, &store)?;
    if report.rewound != 0 {
        return Err("这条回滚是调用方做的，帧内不该再退".into());
    }
    if report.queued.is_none() {
        return Err("外部回滚后没有立刻补写".into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("外部回滚后的补写应成功，实得 {other:?}").into()),
    }
    if auto.last() != Some(rt.world().tick) {
        return Err("外部回滚后节拍没有落在当前 tick".into());
    }

    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(0)) {
        return Err("重启没有读回回滚后的节点".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后、下一拍之前又走回同一 epoch：epoch 与上一份档相同，只有回滚序号能证明
/// 回滚发生过 —— 节拍同样要重置并立刻补写，不能被压到旧 tick 追上来。
#[test]
fn replay_to_the_same_epoch_before_the_next_beat_still_resets_the_schedule() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-replay-cadence-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("epoch0 应写一份".into());
    }
    rt.advance_story(0)?;
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("epoch1 应写一份".into());
    }
    // 回滚到 epoch0（世界 tick 也回到检查点），紧接着在下一拍之前又走回 epoch1。
    rt.rewind()?;
    rt.advance_story(0)?;
    if rt.story().map(|r| r.state().epoch()) != Some(1) {
        return Err("应已重走到 epoch 1".into());
    }
    let tick = rt.world().tick;
    let queued = auto.tick_disk_async(&mut rt, &store)?;
    if queued != Some(tick) {
        return Err(format!(
            "回滚后重走到同一 epoch：节拍没重置，应立刻补写 tick {tick}，实得 {queued:?}"
        )
        .into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(saved)) => {
            if saved != tick {
                return Err(format!("补写的应是当前 tick {tick}，实得 {saved}").into());
            }
        }
        other => return Err(format!("回滚后的补写应成功，实得 {other:?}").into()),
    }
    if auto.last() != Some(tick) || rt.ring().is_empty() {
        return Err("回滚后的补写没有记账或没进环".into());
    }

    // 重启读回的是回滚后新写的那份（代次越过屏障 max_gen），不是回滚前的未来档。
    drop(auto);
    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(1)) || fresh.world().tick != tick {
        return Err(format!("重启读回的不对：{load:?} tick={}", fresh.world().tick).into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 屏障写不进去：整次回滚拒绝，剧情与世界都不许动。
#[test]
fn barrier_failure_aborts_rewind_without_touching_state() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-barrier-fail-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    let before = rt.story().ok_or("story detached")?.state().epoch();
    rt.bind_save_dir(&store)?;

    // 把目录换成同名文件：mark_rollback 的 read_dir 必然失败。
    std::fs::remove_dir_all(&dir)?;
    std::fs::write(&dir, b"not a directory")?;
    match rt.rewind() {
        Err(RuntimeError::RollbackBarrier) => {}
        other => return Err(format!("应拒绝回滚，实得 {other:?}").into()),
    }
    if rt.story().ok_or("story detached")?.state().epoch() != before
        || rt.story().map(|r| r.state().cur()) != Some(BeatId(1))
    {
        return Err("屏障失败后剧情被动了".into());
    }
    let _irs = std::fs::remove_file(&dir);
    Ok(())
}

/// 坏屏障不能被当成“没有屏障”：那样未来档会重新变成最新档。
#[test]
fn corrupt_barrier_is_reported_and_blocks_load() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-barrier-bad-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.save_to(&store)?;

    std::fs::write(store.dir().join("rollback.bar"), vec![0u8; 38])?;
    match store.rollback_bar() {
        Err(StoreError::BarrierCorrupt) => {}
        other => return Err(format!("坏屏障应显式报错，实得 {other:?}").into()),
    }
    match rt.load_newest(&store) {
        Err(FileError::Store(StoreError::BarrierCorrupt)) => {}
        other => return Err(format!("坏屏障应挡住读档，实得 {other:?}").into()),
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 坏屏障不静默：`bind_save_dir` 报 `BarrierCorrupt` 并记进健康状态；
/// 同步/异步写档与帧入口都按 fail-closed 拒绝，盘上一份不多。
#[test]
fn corrupt_barrier_surfaces_at_bind_and_fails_closed() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-barrier-health-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.save_to(&store)?;
    if rt.save_dir_health() != SaveDirHealth::Unbound {
        return Err("未绑定时健康状态应是 Unbound".into());
    }
    std::fs::write(store.dir().join("rollback.bar"), b"half")?;

    match rt.bind_save_dir(&store) {
        Err(StoreError::BarrierCorrupt) => {}
        other => return Err(format!("坏屏障应报 BarrierCorrupt，实得 {other:?}").into()),
    }
    if rt.save_dir_health() != SaveDirHealth::BarrierCorrupt {
        return Err(format!(
            "健康状态应是 BarrierCorrupt，实得 {:?}",
            rt.save_dir_health()
        )
        .into());
    }

    let mut auto = Autosave::new(1);
    match auto.tick_disk(&mut rt, &store) {
        Err(FileError::Store(StoreError::BarrierCorrupt)) => {}
        other => return Err(format!("坏屏障下同步写档应被拒，实得 {other:?}").into()),
    }
    match auto.tick_disk_async(&mut rt, &store) {
        Err(FileError::Store(StoreError::BarrierCorrupt)) => {}
        other => return Err(format!("坏屏障下异步写档应被拒，实得 {other:?}").into()),
    }
    if auto.busy() {
        return Err("坏屏障下不该排上后台档".into());
    }
    // 帧入口照常推进，但队列错误如实挂在报告里。
    let report = auto.frame(&mut rt, &store)?;
    match &report.queue_error {
        Some(FileError::Store(StoreError::BarrierCorrupt)) => {}
        other => {
            return Err(format!("帧报告的 queue_error 应是 BarrierCorrupt，实得 {other:?}").into())
        }
    }
    if report.rewound != 0 || rt.save_dir_health() != SaveDirHealth::BarrierCorrupt {
        return Err("坏屏障不该让帧自愈回退，也不该把健康状态洗白".into());
    }
    if store.entries()?.len() != 1 || !rt.ring().is_empty() {
        return Err("坏屏障下写档没有 fail-closed".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 坏屏障的显式恢复：隔离成 `rollback.bar.bad` 保留证据；之后同一个绑定入口重试
/// 即恢复 Ready，写档与读档都能继续。无屏障/好屏障返回 false，不误伤。
#[test]
fn quarantine_barrier_recovers_the_store_and_keeps_evidence() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-barrier-recover-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;
    if store.quarantine_barrier()? {
        return Err("没有屏障时不该隔离任何东西".into());
    }
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.save_to(&store)?;
    let broken = vec![0xABu8; 38];
    std::fs::write(store.dir().join("rollback.bar"), &broken)?;
    match rt.bind_save_dir(&store) {
        Err(StoreError::BarrierCorrupt) => {}
        other => return Err(format!("坏屏障绑定应报 BarrierCorrupt，实得 {other:?}").into()),
    }
    if !store.quarantine_barrier()? {
        return Err("坏屏障应被隔离".into());
    }
    if store.quarantine_barrier()? {
        return Err("隔离之后没有屏障，不该再隔离第二次".into());
    }
    // 证据原样保留，不再参与解析。
    if std::fs::read(store.dir().join("rollback.bar.bad"))? != broken {
        return Err("隔离后的坏屏障字节应原样保留".into());
    }
    if store.rollback_bar()?.is_some() {
        return Err("隔离后目录应回到无屏障状态".into());
    }

    // 不需要额外调 bind：下一次自动存档入口自己重读屏障并恢复。
    let mut auto = Autosave::new(1);
    if auto.tick_disk_async(&mut rt, &store)?.is_none() {
        return Err("隔离坏屏障后应能继续写档".into());
    }
    if rt.save_dir_health() != SaveDirHealth::Ready {
        return Err(format!("恢复后健康状态应是 Ready，实得 {:?}", rt.save_dir_health()).into());
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("恢复后的写档应成功，实得 {other:?}").into()),
    }
    let load = rt.load_newest(&store)?;
    if load.skipped != 0 {
        return Err(format!("恢复后读档不该跳份，实得 {load:?}").into());
    }

    // 完好的屏障不会被 quarantine_barrier 挪走。
    rt.advance_story(0)?;
    rt.rewind()?;
    if store.rollback_bar()?.is_none() {
        return Err("回滚后应有屏障".into());
    }
    if store.quarantine_barrier()? {
        return Err("完好的屏障不该被隔离".into());
    }
    if store.rollback_bar()?.is_none() {
        return Err("好屏障不该被挪走".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后立刻“崩掉”（下一帧补写之前）：盘上的回滚屏障必须挡住未来档。
#[test]
fn crash_after_rewind_does_not_reload_the_future_save() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-barrier-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("epoch0 应写一份".into());
    }
    rt.advance_story(0)?;
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("epoch1 应写一份".into());
    }
    rt.rewind()?;
    let bar = store.rollback_bar()?.ok_or("回滚后应留下屏障")?;
    if bar.epoch != 0 || bar.max_gen != 2 || bar.seq != 1 {
        return Err(format!("屏障形状不对：{bar:?}").into());
    }

    // 模拟进程在下一帧补写之前退出：不做任何 poll/补写。
    drop(auto);
    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if load.gen != 1 || load.skipped != 1 {
        return Err(format!("重启应跳过未来档、读回 gen1，实得 {load:?}").into());
    }
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(0)) {
        return Err("重启读回的不是回滚目标节点".into());
    }

    // 重启后的新 Autosave 必须从屏障恢复序号，否则 worker 会以为自己落后而永远不写。
    let mut auto2 = Autosave::new(1);
    if auto2.tick_disk_async(&mut fresh, &store)?.is_none() {
        return Err("重启后应能继续写档".into());
    }
    match wait_disk(&mut auto2, &mut fresh)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("重启后的档应保存，实得 {other:?}").into()),
    }
    // 回滚后重新推进：新代次必须被接受，即使 epoch 已经大于屏障目标。
    fresh.advance_story(0)?;
    fresh.step();
    if auto2.tick_disk_async(&mut fresh, &store)?.is_none() {
        return Err("回滚后新推进应继续写档".into());
    }
    match wait_disk(&mut auto2, &mut fresh)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("回滚后新推进的档应保存，实得 {other:?}").into()),
    }
    drop(fresh);
    let mut fresh2 = Runtime::new(scene()?)?;
    fresh2.attach_story(story()?);
    guard(&mut fresh2)?;
    let load = fresh2.load_newest(&store)?;
    if load.gen <= 2 || fresh2.story().map(|r| r.state().cur()) != Some(BeatId(1)) {
        return Err(format!("回滚后新推进的档没有被接受：{load:?}").into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 回滚后先推进剧情、再写第一份档：这份新档不能被当成“未来档”跳过。
///
/// 回归：屏障曾把 `max_gen` 预留成“盘上最大 + 1”，回滚后第一份新档正好拿到那一代；
/// 如果这份档的 epoch 已经大于屏障目标（回滚后又推进了一格），读档会把它误判成
/// 回滚前的未来档跳掉，玩家被退回更旧的安全档。
#[test]
fn first_save_after_rewind_and_advance_is_not_mistaken_for_future() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-rewind-advance-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    let mut auto = Autosave::new(1);
    if auto.tick_disk(&mut rt, &store)? != Some(0) {
        return Err("epoch0 应写一份".into());
    }
    rt.advance_story(0)?;
    rt.step();
    if auto.tick_disk(&mut rt, &store)? != Some(1) {
        return Err("epoch1 应写一份".into());
    }
    rt.rewind()?;
    // 下一拍补写之前玩家又推进了一格：回滚后第一份档落在 epoch1。
    rt.advance_story(0)?;
    rt.step();
    rt.step();
    if auto.tick_disk(&mut rt, &store)?.is_none() {
        return Err("回滚并重新推进后应补写一份".into());
    }
    drop(auto);
    drop(rt);

    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    let load = fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(1)) {
        return Err(format!("回滚后新写的档被当成未来档跳过：{load:?}").into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

/// 世界破了：帧入口先自愈回退，再按回退后的状态写档；重启读回的是回退后的帧。
#[test]
fn frame_recovers_a_broken_world_before_saving() -> TestResult {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-auto-recover-{}", std::process::id()));
    let _irs = std::fs::remove_dir_all(&dir);
    let store = SaveDir::open(&dir, 3)?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    guard(&mut rt)?;
    rt.advance_story(0)?;
    // 当前节点也挂同一条世界条件，才能制造“当前帧破损”。
    rt.guard_beat(
        BeatId(1),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    rt.world_mut().bodies.position[1] = Vec3::new(50.0, 50.0, 50.0);

    let mut auto = Autosave::new(1);
    let report = auto.frame(&mut rt, &store)?;
    if report.rewound == 0 {
        return Err("帧入口没有触发自愈回退".into());
    }
    if rt.story().map(|r| r.state().cur()) != Some(BeatId(0)) {
        return Err("自愈后没退到健康检查点".into());
    }
    if !rt.world_is_sound() {
        return Err("自愈后的世界仍不成立".into());
    }
    match report.queued {
        Some(_) => {}
        None => return Err("自愈后没有按回退状态排档".into()),
    }
    match wait_disk(&mut auto, &mut rt)? {
        Ok(DiskDone::Saved(_)) => {}
        other => return Err(format!("自愈后的档应正常保存，实得 {other:?}").into()),
    }

    drop(rt);
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    guard(&mut fresh)?;
    fresh.guard_beat(
        BeatId(1),
        [WorldReq::InBox {
            body: SimId(1),
            min: [-1.0, 0.0, -1.0],
            max: [1.0, 5.0, 1.0],
        }],
    )?;
    fresh.load_newest(&store)?;
    if fresh.story().map(|r| r.state().cur()) != Some(BeatId(0)) || !fresh.world_is_sound() {
        return Err("重启读回的不是自愈后的健康帧".into());
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}
