//! **存档目录独占锁**：两个实例同开一个目录会互相踩，必须只有一个写入者。
//!
//! 要钉死的四件事：
//! 1. 第一个写入者拿到锁，第二个被明确拒绝（`StoreError::Locked`），不排队、不硬写；
//! 2. 放开即释放（drop），下一个能立刻拿到；
//! 3. 不同目录互不干扰；
//! 4. 持锁不影响正常提交与读回 —— 锁是“谁能写”的闸，不是“能不能用”的闸。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, SaveDir, StoreError};
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn scratch(tag: &str) -> std::path::PathBuf {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-lock-{}-{tag}", std::process::id()));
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

#[test]
fn second_writer_is_refused_until_the_first_lets_go() -> TestResult {
    let dir = scratch("exclusive");
    let store = SaveDir::open(&dir, 2)?;

    let first = store.lock()?;
    match store.lock() {
        Err(StoreError::Locked) => {}
        Ok(_) => return Err("第二个写入者居然拿到了锁".into()),
        Err(err) => return Err(format!("应报 Locked，实际 {err}").into()),
    }

    drop(first);
    // 放开之后下一个能立刻拿到：不是“永久锁死”。
    let again = store.lock()?;
    drop(again);
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}

#[test]
fn different_directories_do_not_contend() -> TestResult {
    let a = scratch("a");
    let b = scratch("b");
    let sa = SaveDir::open(&a, 2)?;
    let sb = SaveDir::open(&b, 2)?;
    let la = sa.lock()?;
    let lb = sb.lock()?;
    drop(la);
    drop(lb);
    let _irs = std::fs::remove_dir_all(&a);
    let _irs = std::fs::remove_dir_all(&b);
    Ok(())
}

/// 持锁照常提交、照常读回：锁只挡第二个写入者，不挡自己干活。
#[test]
fn holding_the_lock_does_not_block_commit_or_load() -> TestResult {
    let dir = scratch("work");
    let store = SaveDir::open(&dir, 2)?;
    let guard = store.lock()?;

    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.save_to(&store)?;
    for _ in 0..5 {
        rt.step();
    }
    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 0 {
        return Err(format!("持锁读档不该跳份，实际 {}", loaded.skipped).into());
    }
    if store.newest_gen()?.is_none() {
        return Err("提交之后目录里没有档".into());
    }
    drop(guard);
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}
