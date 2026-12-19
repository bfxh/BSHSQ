//! **全睡帧的快照复用**：上一帧走了早退（零状态变化）时，`snapshot()` 只刷 tick/time，
//! 不重填体状态。
//!
//! 为什么：100 万体的全量快照是 10.9 ms（≈136 MB 的 SoA→AoS 转置），而全睡帧的体状态
//! 与上一帧**逐位相同** —— 这份拷贝是纯浪费。复用的前提是"世界在这一帧真的没动"，
//! 所以任何绕过 `step` 的写法（`world_mut` / 运动学驱动）都必须把快照标脏。
//!
//! 判据：
//! - ① 全睡后连续多帧：`bodies` 逐位相同、缓冲指针不变（真没重填）、`tick` 照常前进；
//! - ② 唤醒后：快照立刻反映新位置（复用不能变成"永远冻在旧值"）；
//! - ③ `world_mut` 直接改位置：快照必须重填（逃逸口不能被当成 idle）。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::{SimId, Snapshot};
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

/// 一排落定的盒子（动态）+ 底板（静态）。
fn settled_scene(n: usize) -> Result<Scene, SceneError> {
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
    for i in 0..n {
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.25),
            },
            Vec3::new(i as f32 * 2.0, 0.25, 0.0),
            Quat::IDENTITY,
            1000.0,
        )?;
    }
    Ok(scene)
}

fn settled_runtime(n: usize) -> Result<Runtime, Box<dyn std::error::Error>> {
    let mut rt = Runtime::new(settled_scene(n)?)?;
    rt.presettle(); // 一帧拿到接触集 + 全部置睡
    Ok(rt)
}

#[test]
fn all_asleep_snapshot_is_reused() -> Result<(), Box<dyn std::error::Error>> {
    let mut rt = settled_runtime(4)?;
    let first = rt.snapshot().clone();
    let ptr = rt.snapshot().bodies.as_ptr();

    for _ in 0..30 {
        rt.step();
        let snap = rt.snapshot();
        assert_eq!(snap.bodies.len(), first.bodies.len(), "体数不能变");
        assert_eq!(snap.bodies, first.bodies, "全睡帧的体状态必须逐位不变");
        assert_eq!(snap.bodies.as_ptr(), ptr, "复用路径不能重新分配缓冲");
    }
    assert_eq!(rt.snapshot().tick, 31, "时钟必须照常前进");
    Ok(())
}

#[test]
fn wake_is_visible_in_next_snapshot() -> Result<(), Box<dyn std::error::Error>> {
    let mut rt = settled_runtime(4)?;
    let before = rt.snapshot().clone();
    let x0 = before.bodies[1].position.x;

    // 直接给体 1 加速度（`bodies` 是公开可变的，绕过 runtime API ⇒ 必须靠 step 标脏）。
    let world = rt.world_mut();
    world.bodies.linvel[1] = Vec3::new(3.0, 0.0, 0.0);
    world.bodies.awake[1] = true;

    for _ in 0..20 {
        rt.step();
    }
    let after = rt.snapshot();
    assert!(
        after.bodies[1].position.x > x0 + 0.3,
        "唤醒后快照必须反映新位置：x {x0} -> {}",
        after.bodies[1].position.x
    );
    Ok(())
}

#[test]
fn incremental_snapshot_matches_full_rebuild() -> Result<(), Box<dyn std::error::Error>> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(4.0, 0.5, 4.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    for i in 0..5 {
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.2),
            },
            Vec3::new(i as f32 * 0.5 - 1.0, 0.3 + i as f32 * 0.4, 0.0),
            Quat::IDENTITY,
            1000.0,
        )?;
    }
    let mut rt = Runtime::new(scene)?;
    for tick in 0..120 {
        rt.step();
        let incremental = rt.snapshot().bodies.clone();
        let _ = rt.world_mut(); // 只置「下一次全量重建」，不改世界
        let full = rt.snapshot().bodies.clone();
        assert_eq!(incremental, full, "tick {tick}: 增量快照必须与全量逐位一致");
    }
    Ok(())
}

#[test]
fn world_mut_marks_snapshot_dirty() -> Result<(), Box<dyn std::error::Error>> {
    let mut rt = settled_runtime(4)?;
    let _ = rt.snapshot(); // 先填一份干净的
    let x1 = rt.snapshot().bodies[1].position.x;

    // 不 step，直接挪位置（逃逸口）：这是全睡帧，但世界已经被改了。
    rt.world_mut().bodies.position[1] = Vec3::new(x1 + 5.0, 0.25, 0.0);

    let snap: &Snapshot = rt.snapshot();
    assert!(
        (snap.bodies[1].position.x - (x1 + 5.0)).abs() < 1e-6,
        "world_mut 之后快照必须重填：{}",
        snap.bodies[1].position.x
    );
    Ok(())
}

#[test]
fn idle_nan_guard_fix_is_visible_in_next_snapshot() -> Result<(), Box<dyn std::error::Error>> {
    let mut rt = settled_runtime(2)?;
    let _ = rt.snapshot(); // 干净的全睡快照
    rt.world_mut().bodies.linvel[1] = Vec3::new(f32::NAN, 0.0, 0.0);
    assert!(
        rt.snapshot().bodies[1].linvel.x.is_nan(),
        "step 前快照应如实反映外部写脏的世界"
    );
    rt.step(); // 全睡帧走 NaN 隔离修复睡眠体
    assert!(
        rt.world().bodies.linvel[1].x.is_finite(),
        "世界里的 NaN 必须已被有限化"
    );
    assert!(
        !rt.world().is_idle(),
        "全睡帧做了 NaN 修复就不能再宣称本帧零状态变化"
    );
    let snap = rt.snapshot();
    assert_eq!(
        snap.bodies[1].linvel,
        Vec3::ZERO,
        "修复后的速度必须进入下一份快照，不能复用修复前的旧快照"
    );
    Ok(())
}

/// 两次 snapshot 调用之间体完成「醒→动→再睡」：末态 awake=false，增量也必须刷到它。
#[test]
fn skipped_snapshots_still_see_awake_then_sleeping_body() -> Result<(), Box<dyn std::error::Error>>
{
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Kinematic,
        Shape::Box {
            half: Vec3::new(4.0, 0.1, 4.0),
        },
        Vec3::new(0.0, -0.1, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Dynamic,
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(0.0, 0.25, 0.0),
        Quat::IDENTITY,
        1000.0,
    )?;
    let mut cfg = RuntimeConfig::new();
    cfg.phys.sleep_time = 0.2;
    let mut rt = Runtime::with_config(scene, cfg)?;
    rt.presettle();
    assert!(
        !rt.world().bodies.awake[1],
        "预沉降后运动学平台上的载荷应已入睡"
    );
    let x0 = rt.snapshot().bodies[1].position.x;

    // 不调用 snapshot，驱动平台把睡着的载荷叫醒并带走，再让它重新睡下。
    rt.set_kinematic_velocity(SimId(0), Vec3::new(0.2, 0.0, 0.0), Vec3::ZERO)?;
    for _ in 0..40 {
        rt.step();
    }
    rt.set_kinematic_velocity(SimId(0), Vec3::ZERO, Vec3::ZERO)?;
    let mut slept = false;
    for _ in 0..300 {
        rt.step();
        if !rt.world().bodies.awake[1] {
            slept = true;
            break;
        }
    }
    assert!(slept, "载荷应重新入睡，才能构造“醒来又睡下”的增量盲区");
    let x_world = rt.world().bodies.position[1].x;
    assert!(
        x_world > x0 + 0.05,
        "载荷确实被平台带走了：x0={x0}, x={x_world}"
    );
    let snap = rt.snapshot();
    assert_eq!(
        snap.bodies[1].position.x, x_world,
        "两次 snapshot 之间醒过又睡下的体必须刷新，不能停在旧快照"
    );
    assert!(
        snap.bodies[1].position.x > x0 + 0.05,
        "快照必须反映位移：x0={x0}, snap={}",
        snap.bodies[1].position.x
    );
    Ok(())
}
