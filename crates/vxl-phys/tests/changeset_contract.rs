//! 精确 per-body 变更集 + 单调版本号 + 外部直接搬动睡眠体的宽相刷新。

use vxl_phys::{BodyBuildExt, PhysConfig, Quat, Shape, Vec3, World};

#[test]
fn external_move_of_sleeping_body_while_idle_is_seen_after_wake() {
    let cfg = PhysConfig {
        threads: 1,
        gravity: Vec3::ZERO,
        ..PhysConfig::default()
    };
    let mut w = World::new(cfg);
    let mover = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(2.0, 0.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    ) as usize;
    let obstacle = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(10.0, 0.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    ) as usize;

    // 第一帧建立宽相树（障碍物叶在 x=10）。
    w.step();
    let v0 = w.arenas.versions();
    w.bodies.awake[mover] = false;
    w.bodies.awake[obstacle] = false;
    w.step(); // 全睡早退
    let v1 = w.arenas.versions();
    assert!(
        v1.sleep > v0.sleep,
        "活跃集合变化必须推进 sleep 版本：{v0:?} -> {v1:?}"
    );

    // 全睡期间直接搬动睡眠障碍物：本帧不能宣称零状态变化（快照需刷新），
    // 且待处理位姿变更必须留到下一次真正跑宽相的帧。
    w.bodies.position[obstacle] = Vec3::new(0.7, 0.0, 0.0);
    w.step();
    assert!(!w.is_idle(), "外部搬动必须把本帧标为有变化");
    let v2 = w.arenas.versions();
    assert!(
        v2.pose > v1.pose,
        "外部位姿变更必须推进 pose 版本：{v1:?} -> {v2:?}"
    );

    // 唤醒另一体向障碍物新位置移动：若宽相沿用了旧叶（x=10），二者会穿透不相撞。
    w.bodies.awake[mover] = true;
    w.bodies.linvel[mover] = Vec3::new(-2.5, 0.0, 0.0);
    for _ in 0..45 {
        w.step();
    }
    let pushed_or_awake =
        w.bodies.awake[obstacle] || (w.bodies.position[obstacle].x - 0.7).abs() > 0.05;
    assert!(
        pushed_or_awake,
        "移动后的睡眠障碍物必须参与碰撞：obstacle=({:?}, awake={}), mover=({:?})",
        w.bodies.position[obstacle], w.bodies.awake[obstacle], w.bodies.position[mover]
    );
    assert!(
        w.bodies.position[mover].x > 0.2,
        "mover 不应穿透障碍物：mover={:?}",
        w.bodies.position[mover]
    );
}
