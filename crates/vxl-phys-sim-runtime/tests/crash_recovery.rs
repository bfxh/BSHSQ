//! **崩溃恢复**：换个运行时从磁盘读，结果必须和上一个进程里存的一致。
//!
//! 前面的落盘用例都在同一个 `Runtime` 里读写，测不出“进程没了还剩什么”。
//! 这里分两个会话：① 存三份档并记下第二份的现场；② 模拟崩溃（最新那份被截断、
//! 还留着一个写了一半的 `*.tmp`），用**全新的** `Runtime` 从目录恢复。
//!
//! 要钉死的四件事：
//! 1. 恢复落在“最新那份完整档”上，`skipped` 如实为 1；
//! 2. 世界（帧号/位置）、剧情（节点/epoch）、时钟三者与存档那一刻一致；
//! 3. 恢复后能继续跑：`step_gated()` 不报破损，帧号照常前进；
//! 4. 恢复后回滚历史只有一份基点 —— 退不动就明确拒绝，不假装能退。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, SaveDir};
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn scratch(tag: &str) -> std::path::PathBuf {
    let mut dir = std::env::temp_dir();
    dir.push(format!("vxlr-crash-{}-{tag}", std::process::id()));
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

/// 三拍链条，门禁全开：恢复后还能继续推进，才测得出“能继续跑”。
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

/// 存档那一刻的现场快照（用来比对另一个进程读回来的东西）。
struct Snapshot {
    tick: u64,
    y: f32,
    cur: Option<BeatId>,
    epoch: Option<u64>,
}

fn snapshot(rt: &Runtime) -> Snapshot {
    Snapshot {
        tick: rt.world().tick,
        y: rt.world().bodies.position[1].y,
        cur: rt.story().map(|s| s.state().cur()),
        epoch: rt.story().map(|s| s.state().epoch()),
    }
}

#[test]
fn restart_after_crash_lands_on_newest_intact_save() -> TestResult {
    let dir = scratch("restart");
    let store = SaveDir::open(&dir, 3)?;

    // ── 会话 ①：存三份档，记下第二份的现场。
    let want = {
        let mut rt = Runtime::new(scene()?)?;
        rt.attach_story(story()?);
        rt.step();
        rt.save_to(&store)?;

        for _ in 0..4 {
            rt.step();
        }
        rt.advance_story(0)?;
        for _ in 0..3 {
            rt.step();
        }
        let want = snapshot(&rt);
        rt.save_to(&store)?;

        for _ in 0..5 {
            rt.step();
        }
        rt.advance_story(1)?;
        rt.step();
        rt.save_to(&store)?;
        want
    };

    // ── 崩溃现场：最新那份只写了一半，还留着一个写了一半的 tmp。
    let entries = store.entries()?;
    if entries.len() != 3 {
        return Err(format!("应有三份档，实际 {}", entries.len()).into());
    }
    let newest = entries.first().ok_or("目录空")?;
    let bytes = std::fs::read(&newest.1)?;
    let half = bytes.len() / 2;
    std::fs::write(&newest.1, &bytes[..half])?;
    let stray = dir.join("save-0000000000000777.tmp");
    std::fs::write(&stray, b"torn write")?;

    // ── 会话 ②：全新运行时，从目录恢复。
    let mut rt = Runtime::new(scene()?)?;
    let loaded = rt.load_newest(&store)?;
    if loaded.skipped != 1 {
        return Err(format!("应跳过 1 份半截档，实际 {}", loaded.skipped).into());
    }
    let got = snapshot(&rt);
    if got.tick != want.tick {
        return Err(format!("帧号没对齐：{} ≠ {}", got.tick, want.tick).into());
    }
    if (got.y - want.y).abs() > 0.0 {
        return Err(format!("位置没对齐：{} ≠ {}", got.y, want.y).into());
    }
    if got.cur != want.cur {
        return Err(format!("剧情节点没对齐：{:?} ≠ {:?}", got.cur, want.cur).into());
    }
    if got.epoch != want.epoch {
        return Err(format!("epoch 没对齐：{:?} ≠ {:?}", got.epoch, want.epoch).into());
    }
    if rt.story().map(|s| s.audit().len()) != Some(0) {
        return Err("恢复后审计不干净".into());
    }

    // ── 恢复后还能继续跑：闸不报破损，帧号照常前进。
    let tick = rt.world().tick;
    rt.step_gated()?;
    rt.step_gated()?;
    if rt.world().tick != tick + 2 {
        return Err("恢复后 step_gated 没推进".into());
    }

    // ── 恢复后历史**不再只剩一份基点**：v3 把回滚历史一起落盘，读回来还能退一格。
    let before_rewind = rt.world().tick;
    let y_before = rt.world().bodies.position[1].y;
    let cp = rt.rewind()?;
    if cp.cur() != vxl_story::BeatId(0) {
        return Err(format!("应退回序章，实际 {}", cp.cur().0).into());
    }
    if rt.story().map(|s| s.audit().len()) != Some(0) {
        return Err("退档后审计不干净".into());
    }
    if rt.world().tick >= before_rewind {
        return Err(format!("退档没把帧号退回去：{before_rewind} → {}", rt.world().tick).into());
    }
    if (rt.world().bodies.position[1].y - y_before).abs() < 1e-6 {
        return Err("退档没把世界退回去（位置没变）".into());
    }

    // 历史退完就明确拒绝：既不凭空造状态，也不假装能退。
    match rt.rewind() {
        Err(vxl_phys_sim_runtime::RuntimeError::StoryRejected(
            vxl_story::Violation::CheckpointShape,
        )) => {}
        other => return Err(format!("历史退完应报 CheckpointShape，实际 {other:?}").into()),
    }
    let _irs = std::fs::remove_dir_all(&dir);
    Ok(())
}
