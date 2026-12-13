//! `RuntimeConfig` 的接线测试：配置必须真的进 `World`，重力必须只认场景。

use vxl_phys::{PhysConfig, Preset, Quat, Shape, Vec3};
use vxl_phys_sim::{BodyKind, Scene};
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

fn static_box_scene() -> Result<Scene, vxl_phys_sim::SceneError> {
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
    Ok(scene)
}

#[test]
fn runtime_uses_explicit_config() -> Result<(), Box<dyn std::error::Error>> {
    let scene = static_box_scene()?;
    let gravity = scene.gravity();
    let mut cfg = RuntimeConfig::from_preset(Preset::Arcade)
        .with_threads(2)
        .with_substeps(4)
        .with_velocity_iterations(8)
        .with_contact_skin(0.01)
        .with_ccd_speed_threshold(3.0);
    // 配置里的重力必须被场景覆盖，不能出现第二个重力真源。
    cfg.phys.gravity = Vec3::new(1.0, 2.0, 3.0);

    let runtime = Runtime::with_config(scene, cfg)?;
    let applied = &runtime.world().config;
    assert_eq!(applied.gravity, gravity);
    assert_eq!(applied.substeps, 4);
    assert_eq!(applied.velocity_iterations, 8);
    assert_eq!(applied.contact_skin, 0.01);
    assert_eq!(applied.ccd_speed_threshold, 3.0);

    let par = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    assert_eq!(applied.threads, 2.min(par));
    Ok(())
}

#[test]
fn default_runtime_stays_serial() -> Result<(), Box<dyn std::error::Error>> {
    let runtime = Runtime::new(static_box_scene()?)?;
    assert_eq!(runtime.world().config.threads, 1);
    assert_eq!(runtime.world().config, PhysConfig::default());
    Ok(())
}
