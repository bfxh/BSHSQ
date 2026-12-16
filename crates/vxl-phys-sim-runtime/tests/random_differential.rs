//! 固定种子随机差分门禁：随机驱动运动学体、施加冲量、直接改睡眠/唤醒与
//! 跳过快照调用；逐拍把增量快照与强制全量重建对照，任何漏刷都会立刻红。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::Runtime;

fn next_u32(state: &mut u32) -> u32 {
    let mut x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    x
}

#[test]
fn randomized_runtime_snapshot_matches_full_rebuild() -> Result<(), Box<dyn std::error::Error>> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    // SimId(0): 静态地板
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(6.0, 0.5, 6.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    // SimId(1): 运动学平台
    scene.push(
        BodyKind::Kinematic,
        Shape::Box {
            half: Vec3::new(2.0, 0.1, 2.0),
        },
        Vec3::new(0.0, 0.15, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    for i in 0..6 {
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.2),
            },
            Vec3::new(i as f32 * 0.7 - 2.0, 0.6 + (i % 3) as f32 * 0.4, 0.0),
            Quat::IDENTITY,
            1000.0,
        )?;
    }
    let mut rt = Runtime::new(scene)?;
    let mut rng = 0x1234_5678u32;
    for tick in 0..240u32 {
        // 随机驱动运动学平台。
        if tick % 9 == 0 {
            let r = next_u32(&mut rng);
            let vx = ((r % 401) as f32 / 100.0) - 2.0;
            let vz = (((r >> 9) % 401) as f32 / 100.0) - 2.0;
            rt.set_kinematic_velocity(SimId(1), Vec3::new(vx * 0.4, 0.0, vz * 0.4), Vec3::ZERO)?;
        }
        // 随机直接改动态体状态（逃逸口：会强制下一次快照全量，但中间的拍仍走增量）。
        if tick % 37 == 5 {
            let r = next_u32(&mut rng);
            let body = 2 + (r as usize % 6);
            let world = rt.world_mut();
            if r & 1 == 0 {
                world.bodies.apply_impulse(
                    body,
                    Vec3::new(((r >> 8) % 200) as f32 / 100.0 - 1.0, 1.5, 0.0),
                    Vec3::new(
                        world.bodies.position[body].x,
                        world.bodies.position[body].y - 0.2,
                        0.0,
                    ),
                );
            } else {
                // 直接改动睡眠体（若已睡）并切醒；或反向强制入睡。
                world.bodies.awake[body] = !world.bodies.awake[body];
                world.bodies.linvel[body] = Vec3::new(0.5, 0.0, 0.0);
            }
        }
        // 偶尔直接写睡眠体速度/位置，检验精确变更集不漏行。
        if tick % 23 == 11 {
            let r = next_u32(&mut rng);
            let world = rt.world_mut();
            let body = 2 + (r as usize % 6);
            world.bodies.awake[body] = false;
            world.bodies.linvel[body] = Vec3::new(0.0, 0.0, 0.0);
        }
        rt.step();
        // 跳过部分快照调用：连续多次 step 之间累积的变更必须在下次 snapshot 全刷出来。
        if tick % 7 == 3 {
            continue;
        }
        let inc = rt.snapshot().bodies.clone();
        // 不改世界，只置 snapshot_full 强制全量重建做 oracle。
        let _ = rt.world_mut();
        let full = rt.snapshot().bodies.clone();
        assert_eq!(inc, full, "tick {tick}: 增量快照必须与全量逐位一致");
    }
    Ok(())
}
