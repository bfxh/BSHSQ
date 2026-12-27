//! **W1.3 法向风压的门面接线判据**（`world_step::wind::drive_liquids` 的第二条腿）。
//!
//! 纯函数测过 ≠ 接上线了：本文件钉的是"**门面真的把 `AeroConfig::pressure_coefficient`
//! 下发到流体**"这件事。三档同场景同 tick：
//!
//! - **A 不开气动**（不调 `set_aero`）—— 基线；
//! - **B 开气动但两条腿都关**（`Cd = 0` / `Cp = 0`）—— 必须与 A **逐位相同**（默认档零影响，
//!   即使 `set_aero` 被调用）；
//! - **C 只开法向风压**（`Cd = 0` / `Cp = 1`）—— 必须与 B **不同**，且表面被推向下风（+x）。
//!
//! **反证**：把 `drive_liquids` 里那一行 `surface_pressure` 删掉 ⇒ C 与 B 逐位相同 ⇒ 本文件必红。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()`（新文件零基线）。
use vxl_phys::{AeroExt, BodyBuildExt, FluidExt, PhysConfig, Vec3, World};
use vxl_phys_aero::AeroConfig;
use vxl_phys_fluid::{FluidConfig, FluidSystem};

const WIND: [f32; 3] = [4.0, 0.0, 0.0];

/// 零重力 8³ 水块（没有重力/边界 ⇒ 不引入别的位移源，只留表面风压这一个自由度）。
fn scene(aero: Option<AeroConfig>) -> World {
    let mut w = World::new(PhysConfig::default());
    let cfg = FluidConfig {
        gravity: Vec3::ZERO,
        ..FluidConfig::default()
    };
    let sys = FluidSystem::new(cfg, Vec3::splat(-0.2), [8, 8, 8], 0.05);
    w.add_fluid(sys, &[]);
    if let Some(c) = aero {
        w.set_aero(c);
    }
    w
}

/// 跑 `settle + ticks` tick，返回末态位置（位模式）与自由表面粒子的平均 Δx。
fn run(aero: Option<AeroConfig>, settle: usize, ticks: usize) -> (Vec<[u32; 3]>, f32) {
    let mut w = scene(aero);
    for _ in 0..settle {
        w.step();
    }
    let (pos0, dens0) = {
        let f = &w.fluids()[0].0;
        (f.positions().to_vec(), f.densities().to_vec())
    };
    for _ in 0..ticks {
        w.step();
    }
    let f = &w.fluids()[0].0;
    let surface = 0.9 * f.config().rest_density;
    let (mut sum, mut n) = (0.0f32, 0usize);
    for i in 0..f.len() {
        if dens0[i] < surface {
            sum += f.positions()[i].x - pos0[i].x;
            n += 1;
        }
    }
    assert!(n > 0, "场景分辨力金丝雀：自由表面组必须非空");
    let bits = f
        .positions()
        .iter()
        .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
        .collect();
    (bits, sum / n as f32)
}

fn legs(cd: f32, cp: f32) -> Option<AeroConfig> {
    Some(AeroConfig {
        drag_coefficient: cd,
        pressure_coefficient: cp,
        wind: WIND,
        ..AeroConfig::default()
    })
}

#[test]
fn pressure_coefficient_defaults_to_off() {
    assert_eq!(
        AeroConfig::default().pressure_coefficient,
        0.0,
        "默认档必须关（否则既有金样会被改动）"
    );
}

#[test]
fn both_legs_off_reproduces_the_no_aero_state_bitwise() {
    let (a, _) = run(None, 5, 20);
    let (b, _) = run(legs(0.0, 0.0), 5, 20);
    assert_eq!(
        a, b,
        "set_aero 开着但两条腿都关 ⇒ 流体状态必须与不开气动逐位相同"
    );
}

#[test]
fn pressure_leg_reaches_the_fluid_through_the_facade() {
    let (b, surf_b) = run(legs(0.0, 0.0), 5, 20);
    let (c, surf_c) = run(legs(0.0, 1.0), 5, 20);
    assert_ne!(b, c, "只开法向风压必须改变末态（接线被删 ⇒ 本条必红）");
    assert!(
        surf_b.abs() < 1e-4,
        "两条腿都关时表面不许漂移（金丝雀）：{surf_b}"
    );
    assert!(
        surf_c > 1e-4,
        "只开法向风压：表面必须被推向下风（+x）：{surf_c}"
    );
}
