//! **W3.3 冰面摩擦金样**（模型 `vxl-phys-core::ice`；判据 `crates/vxl-phys/tests/w33_ice_contracts.rs`）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w33_ice_friction -- 120`
//!
//! 场景：水平板 + **倾斜重力**（`sinθ = t/√(1+t²)` 只用 `sqrt` ⇒ 冻结链上没有 `sin`/`cos`/`atan`），
//! 冰侧材质由 [`IceTier::material_for_pair`] **钉住对 μ**（引擎按 `√(μ₁·μ₂)` 组合，所以对侧挂
//! `OTHER_MU`、冰侧反解），载荷是半底边 0.5 的扁盒（或单接触点的球）。
//!
//! 冻结 12 项位模式：四档各自的 `k_sphere`（单接触点）/ `k_box`（多点）/ 斜面临界比 `tanθ_c/μ`，
//! **外加**三条结构断言（单点精确、多点折损、临界角两侧粘/滑分明）。
//!
//! 引擎实测缺口如实登记：各向同性摩擦在**单接触点**精确（k = 1.0000），**多点接触**下四角接触点
//! 带着净和相消的扭转分量、共享预算的圆锥把它们记在账上而挤掉主轴额度 ⇒ 盒（半底边 0.5）实测
//! k ≈ 0.8675，与 μ / 子步 / 迭代 / 接触刚度 / 质量无关（见 `vxl-phys-solver/src/helpers.rs`）。
//! **本片不修引擎**（修它会动冻结哈希）⇒ 换代按 ADR-0004 记旧值/新值/理由。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use vxl_phys::{BodyBuildExt, FrictionModel, Material, PhysConfig, Quat, Shape, Vec3, World};
use vxl_phys_core::ice::{body_mu_for_pair, pair_mu, IceTier};

/// 门禁配方（斜面量窗的 tick 数）。
const GATE_TICKS: usize = 120;
/// 动摩擦量窗（`v0 = 4 m/s`、`μ = 0.2` 时 2 s 内不会停住 ⇒ 固定 24 tick）。
const KIN_TICKS: usize = 24;
const SETTLE_TICKS: usize = 30;
/// 坐稳后再量位移的 tick 数。
const REST_TICKS: usize = 10;
const OTHER_MU: f32 = 0.9;
const V0: f32 = 4.0;
const G: f32 = 9.81;
const HALF_X: f32 = 0.5;
const HALF_Y: f32 = 0.1;
const DENSITY: f32 = 500.0;
const BISECT_ROUNDS: usize = 24;
const BISECT_LO: f32 = 0.004;
const BISECT_HI: f32 = 0.64;
/// 位移低于 `-SLIDE_EPS` 判"滑"。
const SLIDE_EPS: f32 = 1e-3;
const K_TOL: f32 = 0.005;

/// 一档的三项读数 + 临界角两侧的位移。
struct Reading {
    k_sphere: f32,
    k_box: f32,
    crit_ratio: f32,
    hold: f32,
    go: f32,
}

/// 冻结基线（`f32` 位模式；顺序 = `IceTier::ALL`）。
struct Frozen {
    k_sphere: [u32; 4],
    k_box: [u32; 4],
    crit_ratio: [u32; 4],
}

/// 只认门禁配方；其余返回 `None` ⇒ 打印"跳过"（本二进制仍可自由做实验）。
///
/// 存 `f32` 位模式（不是十进制）：判定逐位，十进制往返要凑够 9 位有效数字才等价。
/// 顺序 = `IceTier::ALL`（Cold / Temperate / Wet / Frosted）。
fn frozen(ticks: usize) -> Option<Frozen> {
    (ticks == GATE_TICKS).then_some(Frozen {
        k_sphere: [0x3f7f_ff67, 0x3f80_0075, 0x3f80_01b1, 0x3f7f_ffe1],
        k_box: [0x3f5e_12ab, 0x3f5e_12a0, 0x3f5e_0bb2, 0x3f5e_12dd],
        crit_ratio: [0x3f5d_7a86, 0x3f5d_6676, 0x3f5c_eb40, 0x3f5d_6390],
    })
}

/// 坡度 `tanθ` 对应的重力（下滑方向 −x）。
fn slope_gravity(tan_theta: f32) -> Vec3 {
    let inv = 1.0 / (1.0 + tan_theta * tan_theta).sqrt();
    Vec3::new(-G * tan_theta * inv, -G * inv, 0.0)
}

/// 水平板（顶面 y = 0）+ 载荷；冰侧挂 `ice_mu`、载荷挂 `OTHER_MU`。
fn scene(ice_mu: f32, tan_theta: f32, sphere: bool) -> (World, usize) {
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: slope_gravity(tan_theta),
        ..PhysConfig::default()
    });
    let ground = w.add_static(
        Shape::Box {
            half: Vec3::new(30.0, 0.5, 30.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
    );
    let ice = w.add_material(Material::new(FrictionModel::Coulomb { mu: ice_mu }, 0.0));
    w.bodies.set_material(ground as usize, ice);
    let (shape, y) = if sphere {
        (Shape::Sphere { radius: 0.5 }, 0.501)
    } else {
        (
            Shape::Box {
                half: Vec3::new(HALF_X, HALF_Y, HALF_X),
            },
            0.101,
        )
    };
    let load = w.add_dynamic(shape, Vec3::new(0.0, y, 0.0), Quat::IDENTITY, DENSITY);
    let other = w.add_material(Material::new(FrictionModel::Coulomb { mu: OTHER_MU }, 0.0));
    w.bodies.set_material(load as usize, other);
    (w, load as usize)
}

/// 纯滑动摩擦极限 `μ_eff = (v0 − v1)/(g·t)`；每 tick 清角速度并复位姿态（隔离俯仰）。
fn kinetic(ice_mu: f32, sphere: bool) -> f32 {
    let (mut w, b) = scene(ice_mu, 0.0, sphere);
    for _ in 0..SETTLE_TICKS {
        w.step();
    }
    w.bodies.linvel[b] = Vec3::new(V0, 0.0, 0.0);
    for _ in 0..KIN_TICKS {
        w.step();
        w.bodies.set_angvel_raw(b, Vec3::ZERO);
        w.bodies.set_rot(b, Quat::IDENTITY);
    }
    let t = KIN_TICKS as f32 * w.config.dt;
    (V0 - w.bodies.linvel[b].x) / (G * t)
}

/// 沿坡位移的 x 分量（负值 = 下滑）。
fn slide(ice_mu: f32, tan_theta: f32, ticks: usize) -> f32 {
    let (mut w, b) = scene(ice_mu, tan_theta, false);
    for _ in 0..REST_TICKS {
        w.step();
    }
    let x0 = w.bodies.position[b].x;
    for _ in 0..ticks {
        w.step();
    }
    w.bodies.position[b].x - x0
}

/// 二分临界 `tanθ`。
fn crit_tan(ice_mu: f32, ticks: usize) -> f32 {
    let (mut lo, mut hi) = (BISECT_LO, BISECT_HI);
    for _ in 0..BISECT_ROUNDS {
        let mid = 0.5 * (lo + hi);
        if slide(ice_mu, mid, ticks) < -SLIDE_EPS {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

/// 量一档的全部读数。
fn read(tier: IceTier, ticks: usize) -> Reading {
    let ice_mu = body_mu_for_pair(tier.mu(), OTHER_MU);
    let pair = pair_mu(ice_mu, OTHER_MU);
    let crit = crit_tan(ice_mu, ticks);
    Reading {
        k_sphere: kinetic(ice_mu, true) / pair,
        k_box: kinetic(ice_mu, false) / pair,
        crit_ratio: crit / pair,
        hold: slide(ice_mu, crit * 0.95, ticks),
        go: slide(ice_mu, crit * 1.05, ticks),
    }
}

/// 判词（把内联 `if/else` 从 `main` 里挪出来 ⇒ 圈复杂度留在软阈内）。
fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);

    println!(
        "w33_ice_friction：倾斜重力斜面，冰侧钉对 μ（对侧 μ = {OTHER_MU}），量窗 {ticks} tick"
    );
    let mut rs: Vec<Reading> = Vec::new();
    let mut single_ok = true;
    let mut soft_ok = true;
    let mut sides_ok = true;
    for tier in IceTier::ALL.iter() {
        let r = read(*tier, ticks);
        println!(
            "  {tier:?}: k_球={:.6} k_盒={:.6} tanθc/μ={:.6}｜0.95× 位移 {:+.6}｜1.05× 位移 {:+.6}",
            r.k_sphere, r.k_box, r.crit_ratio, r.hold, r.go
        );
        println!(
            "      位模式 k_球={:#010x} k_盒={:#010x} tanθc/μ={:#010x}",
            r.k_sphere.to_bits(),
            r.k_box.to_bits(),
            r.crit_ratio.to_bits()
        );
        single_ok &= (r.k_sphere - 1.0).abs() <= K_TOL;
        soft_ok &= r.k_box < 1.0;
        sides_ok &= r.hold > -SLIDE_EPS && r.go < -SLIDE_EPS;
        rs.push(r);
    }

    let Some(fz) = frozen(ticks) else {
        println!("（本配方无冻结基线 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    };
    let mut bad: Vec<String> = Vec::new();
    for (i, r) in rs.iter().enumerate() {
        let name = format!("{:?}", IceTier::ALL[i]);
        if r.k_sphere.to_bits() != fz.k_sphere[i] {
            bad.push(format!(
                "{name} k_球 {:.9}（{:#010x}）≠ 基线 {:#010x}",
                r.k_sphere,
                r.k_sphere.to_bits(),
                fz.k_sphere[i]
            ));
        }
        if r.k_box.to_bits() != fz.k_box[i] {
            bad.push(format!(
                "{name} k_盒 {:.9}（{:#010x}）≠ 基线 {:#010x}",
                r.k_box,
                r.k_box.to_bits(),
                fz.k_box[i]
            ));
        }
        if r.crit_ratio.to_bits() != fz.crit_ratio[i] {
            bad.push(format!(
                "{name} tanθc/μ {:.9}（{:#010x}）≠ 基线 {:#010x}",
                r.crit_ratio,
                r.crit_ratio.to_bits(),
                fz.crit_ratio[i]
            ));
        }
    }
    if !(single_ok && soft_ok && sides_ok) {
        eprintln!(
            "❌ 金样基线 FAIL（w33_ice_friction / {ticks} tick）：单点精确 {} · 多点折损 {} · 临界两侧 {}",
            verdict(single_ok, "成立", "不成立"),
            verdict(soft_ok, "成立", "不成立"),
            verdict(sides_ok, "分明", "不分")
        );
        std::process::exit(1);
    }
    if !bad.is_empty() {
        eprintln!(
            "❌ 金样基线 FAIL（w33_ice_friction / {ticks} tick）：{}",
            bad.join("；")
        );
        std::process::exit(1);
    }
    println!(
        "✅ 金样基线 PASS（w33_ice_friction / {ticks} tick）：四档 k_球/k_盒/tanθc/μ 位模式全对"
    );
}
