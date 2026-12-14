//! **全睡早退**：没有任何醒着的动态/运动学体、也没有需要逐 tick 推进的域时，整帧管线跳过。
//!
//! 为什么需要这道门：10 万体静态摆放场景在预沉降后，稳态每帧仍有 1.56 ms 的**纯遍历**
//! （fields / broad / ccd / ivel / ipos 各扫一遍，`islands=0`、`manifolds=0`）。早退把这段
//! 压到只剩一次 O(n) 扫描。
//!
//! 判据：
//! - ① 全睡后 `timings` 归零、位置一根不动、`tick` 照常推进（时钟契约不能破）；
//! - ② 唤醒后下一帧立刻恢复（位置真的变，不是"永远冻住"）；
//! - ③ 有运动学体时**不**早退（它的速度是宿主输入，可能随时变）；
//! - ④ 有气动域时**不**早退（静板受风也会有力，气动不在 `BodySet` 里）。

use vxl_phys::{
    AeroExt, BodyBuildExt, HeightField, KinematicExt, PhysConfig, Quat, Shape, Vec3, World,
};

fn boxed_scene(n: usize) -> (World, Vec<usize>) {
    let cfg = PhysConfig {
        threads: 1,
        ..PhysConfig::default()
    };
    let mut w = World::new(cfg);
    w.add_heightfield(HeightField::flat(-3.0, -3.0, 15, 15, 1.0, 0.0));
    let mut ids = Vec::new();
    for i in 0..n {
        let x = i as f32 * 2.0;
        ids.push(w.add_dynamic(
            Shape::Box {
                half: Vec3::splat(0.25),
            },
            Vec3::new(x, 0.25, 0.0),
            Quat::IDENTITY,
            1000.0,
        ) as usize);
    }
    (w, ids)
}

#[test]
fn all_asleep_frame_is_skipped() {
    let (mut w, ids) = boxed_scene(5);
    w.step(); // 先跑一帧拿到接触集
    let slept = w.settle_initial();
    assert!(slept >= 5, "预沉降应当置睡全部 5 个体，实际 {slept}");
    assert_eq!(w.health().awake_bodies, 0, "置睡后不应有醒着的体");

    let pos0 = w.bodies.position[ids[0]];
    let tick0 = w.tick;
    w.reset_timings();
    for _ in 0..50 {
        w.step();
    }
    assert_eq!(
        w.timings().total_us(),
        0,
        "全睡帧不应有任何分段耗时（管线整段跳过）"
    );
    assert_eq!(w.tick, tick0 + 50, "时钟必须照常推进，早退不能吞 tick");
    assert!(
        (w.bodies.position[ids[0]] - pos0).length() == 0.0,
        "全睡帧位置不能动"
    );
}

#[test]
fn wake_after_idle_resumes() {
    let (mut w, ids) = boxed_scene(5);
    w.step();
    w.settle_initial();
    for _ in 0..30 {
        w.step();
    }
    let i = ids[0];
    let x0 = w.bodies.position[i].x;
    // 手工唤醒 + 给初速（等价于外部冲量把它推醒；这里直接写状态避开施力 API 的通道差异）。
    w.bodies.awake[i] = true;
    w.bodies.linvel[i] = Vec3::new(2.0, 0.0, 0.0);
    for _ in 0..20 {
        w.step();
    }
    assert!(
        w.bodies.position[i].x > x0 + 0.1,
        "唤醒后必须真的动：x {} -> {}",
        x0,
        w.bodies.position[i].x
    );
}

#[test]
fn kinematic_body_keeps_pipeline_alive() {
    let (mut w, _ids) = boxed_scene(3);
    w.add_kinematic(
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(0.0, 1.0, 0.0),
        Quat::IDENTITY,
    );
    w.step();
    w.settle_initial();
    w.reset_timings();
    w.step();
    assert!(
        w.timings().total_us() > 0,
        "有运动学体时不能早退（它的速度是宿主输入）"
    );
}

#[test]
fn aero_domain_keeps_pipeline_alive() {
    let (mut w, _ids) = boxed_scene(3);
    w.set_aero(vxl_phys_aero::AeroConfig {
        wind: [4.0, 0.0, 0.0],
        ..vxl_phys_aero::AeroConfig::default()
    });
    w.step();
    w.settle_initial();
    w.reset_timings();
    w.step();
    assert!(
        w.timings().total_us() > 0,
        "有气动域时不能早退（静板受风也会有力）"
    );
}
