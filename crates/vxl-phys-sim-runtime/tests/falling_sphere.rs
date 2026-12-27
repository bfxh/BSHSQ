//! 最小纵向切片：球落到静态盒上，验证 runtime 真的把 BSHSQ 跑起来。

use vxl_phys::Vec3;
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::{Runtime, RuntimeError};

fn falling_sphere_scene() -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Static,
        vxl_phys::Shape::Box {
            half: Vec3::new(4.0, 0.5, 4.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        vxl_phys::Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Dynamic,
        vxl_phys::Shape::Sphere { radius: 0.5 },
        Vec3::new(0.0, 2.0, 0.0),
        vxl_phys::Quat::IDENTITY,
        1000.0,
    )?;
    Ok(scene)
}

#[test]
fn sphere_settles_on_static_box() -> Result<(), Box<dyn std::error::Error>> {
    let mut runtime = Runtime::new(falling_sphere_scene()?)?;
    for _ in 0..240 {
        runtime.step();
    }
    let snapshot = runtime.snapshot();
    assert_eq!(snapshot.tick, 240);
    let sphere = snapshot
        .body(SimId(1))
        .ok_or_else(|| std::io::Error::other("sphere snapshot"))?;
    assert!(
        sphere.position.y > 0.3 && sphere.position.y < 0.8,
        "球应停在盒顶附近，实得 y = {}",
        sphere.position.y
    );
    assert!(sphere.position.is_finite());
    assert!(sphere.linvel.is_finite());
    assert!(snapshot
        .bodies
        .iter()
        .all(|b| b.position.is_finite() && b.linvel.is_finite()));
    Ok(())
}

#[test]
fn snapshot_is_in_scene_order_and_reuses_buffer() -> Result<(), Box<dyn std::error::Error>> {
    let mut runtime = Runtime::new(falling_sphere_scene()?)?;
    runtime.step();
    let a = runtime.snapshot().bodies.as_ptr();
    let ids: Vec<_> = runtime.snapshot().bodies.iter().map(|b| b.id).collect();
    assert_eq!(ids, vec![SimId(0), SimId(1)]);
    runtime.step();
    let b = runtime.snapshot().bodies.as_ptr();
    assert_eq!(a, b, "快照缓冲应复用，不应每 tick 重新分配");
    Ok(())
}

#[test]
fn kinematic_body_rejects_wrong_driver() -> Result<(), Box<dyn std::error::Error>> {
    let mut runtime = Runtime::new(falling_sphere_scene()?)?;
    let result = runtime.set_kinematic_velocity(SimId(1), Vec3::ZERO, Vec3::ZERO);
    assert_eq!(result, Err(RuntimeError::NotKinematic(SimId(1))));
    Ok(())
}
