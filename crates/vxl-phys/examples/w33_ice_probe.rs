//! **W3.3 冰面摩擦探针**（仪表，只打印不断言）。
//!
//! 斜面用**倾斜重力**而不是转坡面：水平板 + 重力偏转 θ 与「坡面转 θ + 竖直重力」在坡面系里
//! 完全等价，但 `sinθ = t/√(1+t²)` 只用 `sqrt` ⇒ 冻结链上**无 `sin`/`cos`/`atan`** ⇒ 跨平台逐位可复现。
//!
//! 量三件事：
//! 1. **平板动摩擦**：`μ_eff = Δv/(g·t)`（每 tick 清角速度并复位姿态，隔离俯仰）；
//! 2. **斜面临界角**：二分 `tanθ/μ`，沿坡位移 < -1e-3 m 判"滑"；
//! 3. **折损随接触点数/力臂的变化**：球（单接触点）vs 盒（半底边 0.05…1.0）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w33_ice_probe`
use vxl_phys::{BodyBuildExt, FrictionModel, Material, PhysConfig, Quat, Shape, Vec3, World};

struct Scene {
    w: World,
    block: usize,
}

struct Knob {
    substeps: u32,
    iters: u32,
    skin: f32,
    density: f32,
    half_x: f32,
}

impl Default for Knob {
    fn default() -> Self {
        Self {
            substeps: 2,
            iters: 3,
            skin: 0.02,
            density: 500.0,
            half_x: 0.5,
        }
    }
}

/// 水平板（顶面 y = 0）+ 其上的盒；`tan_theta` = 坡度，重力按它偏转（下滑方向 −x）。
fn scene_box(mu: f32, tan_theta: f32, k: &Knob) -> Scene {
    let inv = 1.0 / (1.0 + tan_theta * tan_theta).sqrt();
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        substeps: k.substeps,
        velocity_iterations: k.iters,
        contact_skin: k.skin,
        gravity: Vec3::new(-9.81 * tan_theta * inv, -9.81 * inv, 0.0),
        ..PhysConfig::default()
    });
    let ground = w.add_static(
        Shape::Box {
            half: Vec3::new(30.0, 0.5, 30.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
    );
    let mat = w.add_material(Material::new(FrictionModel::Coulomb { mu }, 0.0));
    w.bodies.set_material(ground as usize, mat);
    let block = w.add_dynamic(
        Shape::Box {
            half: Vec3::new(k.half_x, 0.1, k.half_x),
        },
        Vec3::new(0.0, 0.101, 0.0),
        Quat::IDENTITY,
        k.density,
    );
    w.bodies.set_material(block as usize, mat);
    Scene {
        w,
        block: block as usize,
    }
}

/// 球（**单接触点** ⇒ 没有四角扭转分量）：同一量法的对照。
fn scene_sphere(mu: f32, k: &Knob) -> Scene {
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        substeps: k.substeps,
        velocity_iterations: k.iters,
        contact_skin: k.skin,
        ..PhysConfig::default()
    });
    let ground = w.add_static(
        Shape::Box {
            half: Vec3::new(30.0, 0.5, 30.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
    );
    let mat = w.add_material(Material::new(FrictionModel::Coulomb { mu }, 0.0));
    w.bodies.set_material(ground as usize, mat);
    let block = w.add_dynamic(
        Shape::Sphere { radius: 0.5 },
        Vec3::new(0.0, 0.501, 0.0),
        Quat::IDENTITY,
        k.density,
    );
    w.bodies.set_material(block as usize, mat);
    Scene {
        w,
        block: block as usize,
    }
}

/// 斜面：沿坡位移的 x 分量（先坐稳 10 tick 再开始量；负值 = 下滑）。
fn slide(mu: f32, tan_theta: f32, k: &Knob, ticks: usize) -> f32 {
    let mut s = scene_box(mu, tan_theta, k);
    for _ in 0..10 {
        s.w.step();
    }
    let x0 = s.w.bodies.position[s.block].x;
    for _ in 0..ticks {
        s.w.step();
    }
    s.w.bodies.position[s.block].x - x0
}

/// 纯滑动摩擦极限：`μ_eff = (v0 − v1)/(g·t)`（每 tick 清角速度并复位姿态）。
fn kinetic(mu: f32, k: &Knob, ticks: usize, sphere: bool) -> f32 {
    let mut s = if sphere {
        scene_sphere(mu, k)
    } else {
        scene_box(mu, 0.0, k)
    };
    for _ in 0..30 {
        s.w.step();
    }
    let v0 = 4.0f32;
    s.w.bodies.linvel[s.block] = Vec3::new(v0, 0.0, 0.0);
    for _ in 0..ticks {
        s.w.step();
        s.w.bodies.set_angvel_raw(s.block, Vec3::ZERO);
        s.w.bodies.set_rot(s.block, Quat::IDENTITY);
    }
    let v1 = s.w.bodies.linvel[s.block].x;
    let t = ticks as f32 * s.w.config.dt;
    (v0 - v1) / (9.81 * t)
}

/// 二分临界 `tanθ/μ`：位移 < -1e-3 m 判"滑"。
fn crit_ratio(mu: f32, k: &Knob, ticks: usize) -> f32 {
    let (mut lo, mut hi) = (0.4f32, 1.6f32);
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if slide(mu, mu * mid, k, ticks) < -1e-3 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(120);
    println!("W3.3 冰面摩擦探针（量窗 {ticks} tick；倾斜重力夹具，冻结链上无三角函数）");

    println!("-- 平板动摩擦 k = μ_eff/μ");
    for mu in [0.02f32, 0.05, 0.1, 0.2, 0.5] {
        let kb = kinetic(mu, &Knob::default(), 24, false);
        let ks = kinetic(mu, &Knob::default(), 24, true);
        println!(
            "   μ = {mu:<5} ⇒ 盒(半底边 0.5) k = {:.4}｜球(单点) k = {:.4}",
            kb / mu,
            ks / mu
        );
    }

    println!("-- 斜面临界比 tanθ_c/μ（盒，半底边 0.5）");
    for mu in [0.02f32, 0.05, 0.1, 0.2, 0.5] {
        let r = crit_ratio(mu, &Knob::default(), ticks);
        println!("   μ = {mu:<5} ⇒ tanθ_c/μ = {r:.4}");
    }

    println!("-- 折损随底面尺寸（平板动摩擦，μ = 0.2）");
    for hx in [0.05f32, 0.1, 0.2, 0.5, 1.0] {
        let k = Knob {
            half_x: hx,
            ..Knob::default()
        };
        let m = kinetic(0.2, &k, 24, false);
        println!("   半底边 {hx:<5} ⇒ k = {:.4}", m / 0.2);
    }

    println!("-- (子步 × 迭代) 网格（平板动摩擦，μ = 0.2）");
    for (sub, iters) in [(1u32, 3u32), (1, 8), (2, 3), (2, 16), (4, 8)] {
        let k = Knob {
            substeps: sub,
            iters,
            ..Knob::default()
        };
        let m = kinetic(0.2, &k, 24, false);
        println!("   子步 {sub:<2} 迭代 {iters:<2} ⇒ k = {:.4}", m / 0.2);
    }
}
