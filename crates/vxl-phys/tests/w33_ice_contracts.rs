//! **W3.3 冰面摩擦契约**（模型 `vxl-phys-core::ice`；路线图 `docs/WEATHER-ROADMAP.md` §3）。
//!
//! 斜面用**倾斜重力**而不是转坡面：水平板 + 重力偏转 θ 与「坡面转 θ + 竖直重力」在坡面系里等价，
//! 而 `sinθ = t/√(1+t²)` 只用 `sqrt` ⇒ 判据链上没有 `sin`/`cos`/`atan`。
//!
//! | 判据 | 钉住的行为 |
//! |---|---|
//! | 1 档位与区间 | 档位 μ 落在登记区间内；Wet < Temperate < Cold < Frosted |
//! | 2 反解闭环 | `pair_mu(body_mu_for_pair(t, o), o) == t` |
//! | 3 守卫 | NaN/负/零/无穷输入不 panic、不产出 NaN |
//! | 4 表面状态映射 | 温度/融水/霜的边界与优先级 |
//! | 5 单点精确 | 球（单接触点）`μ_eff/μ = 1` —— 引擎库仑摩擦本身没问题 |
//! | 6 折损与 μ 无关 | 盒（多点）`k = μ_eff/μ` 跨 25 倍 μ 离散 ≤ 0.01，且 `k < 1`（缺口如实登记） |
//! | 7 折损随力臂 | 半底边 0.05→1.0，`k` 单调不增 |
//! | 8 反解端到端 | 不同对侧 μ 下钉住同一对 μ ⇒ 实测 `μ_eff` 一致 |
//! | 9 斜面双向 | 临界角两侧：低于 ⇒ 粘住、高于 ⇒ 下滑；且临界比 = 平板动摩擦比（两种量法互证） |
//! | 10 临界比与 μ 无关 | 斜面临界 `tanθ_c/μ` 跨 25 倍 μ 离散 ≤ 0.01 |
//! | 11 真实档位上坡 | `IceTier::Temperate` 钉对 μ 后：缓坡粘住、陡坡下滑 |
//!
//! ⚠️ 判据 6/9/10 断言的是**结构**（与 μ 无关、与力臂单调、两种量法一致），精确读数冻结在金样
//! `w33_ice_friction`；**引擎各向同性摩擦在多点接触下比标称软 13.25%** 这一缺口如实登记，
//! 不在本片修（修它会动冻结哈希）。
use vxl_phys::{BodyBuildExt, FrictionModel, Material, PhysConfig, Quat, Shape, Vec3, World};
use vxl_phys_core::ice::{body_mu_for_pair, pair_mu, slip_angle_rad, IceTier};

/// 夹具旋钮（默认值 = 引擎默认档，只多关一项睡眠）。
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

/// 坡度 `tanθ` 对应的重力：水平板 + 偏转重力（下滑方向 −x）。
fn slope_gravity(tan_theta: f32) -> Vec3 {
    let inv = 1.0 / (1.0 + tan_theta * tan_theta).sqrt();
    Vec3::new(-9.81 * tan_theta * inv, -9.81 * inv, 0.0)
}

fn world(gravity: Vec3, k: &Knob) -> World {
    World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        substeps: k.substeps,
        velocity_iterations: k.iters,
        contact_skin: k.skin,
        gravity,
        ..PhysConfig::default()
    })
}

/// 水平板（顶面 y = 0）+ 扁盒；两个体各挂自己的逐体 μ。
fn scene_box(ground_mu: f32, block_mu: f32, tan_theta: f32, k: &Knob) -> (World, usize) {
    let mut w = world(slope_gravity(tan_theta), k);
    let ground = w.add_static(
        Shape::Box {
            half: Vec3::new(30.0, 0.5, 30.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
    );
    let g = w.add_material(Material::new(FrictionModel::Coulomb { mu: ground_mu }, 0.0));
    w.bodies.set_material(ground as usize, g);
    let block = w.add_dynamic(
        Shape::Box {
            half: Vec3::new(k.half_x, 0.1, k.half_x),
        },
        Vec3::new(0.0, 0.101, 0.0),
        Quat::IDENTITY,
        k.density,
    );
    let b = w.add_material(Material::new(FrictionModel::Coulomb { mu: block_mu }, 0.0));
    w.bodies.set_material(block as usize, b);
    (w, block as usize)
}

/// 球（**单接触点** ⇒ 没有四角扭转分量）。
fn scene_sphere(ground_mu: f32, block_mu: f32, k: &Knob) -> (World, usize) {
    let mut w = world(Vec3::new(0.0, -9.81, 0.0), k);
    let ground = w.add_static(
        Shape::Box {
            half: Vec3::new(30.0, 0.5, 30.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
    );
    let g = w.add_material(Material::new(FrictionModel::Coulomb { mu: ground_mu }, 0.0));
    w.bodies.set_material(ground as usize, g);
    let block = w.add_dynamic(
        Shape::Sphere { radius: 0.5 },
        Vec3::new(0.0, 0.501, 0.0),
        Quat::IDENTITY,
        k.density,
    );
    let b = w.add_material(Material::new(FrictionModel::Coulomb { mu: block_mu }, 0.0));
    w.bodies.set_material(block as usize, b);
    (w, block as usize)
}

/// 纯滑动摩擦极限 `μ_eff = (v0 − v1)/(g·t)`；每 tick 清角速度并复位姿态（隔离俯仰）。
fn kinetic(ground_mu: f32, block_mu: f32, k: &Knob, sphere: bool, ticks: usize) -> f32 {
    let (mut w, b) = if sphere {
        scene_sphere(ground_mu, block_mu, k)
    } else {
        scene_box(ground_mu, block_mu, 0.0, k)
    };
    for _ in 0..30 {
        w.step();
    }
    let v0 = 4.0f32;
    w.bodies.linvel[b] = Vec3::new(v0, 0.0, 0.0);
    for _ in 0..ticks {
        w.step();
        w.bodies.set_angvel_raw(b, Vec3::ZERO);
        w.bodies.set_rot(b, Quat::IDENTITY);
    }
    let t = ticks as f32 * w.config.dt;
    (v0 - w.bodies.linvel[b].x) / (9.81 * t)
}

/// 沿坡位移的 x 分量（先坐稳 10 tick 再量；负值 = 下滑）。
fn slide(ground_mu: f32, block_mu: f32, tan_theta: f32, k: &Knob, ticks: usize) -> f32 {
    let (mut w, b) = scene_box(ground_mu, block_mu, tan_theta, k);
    for _ in 0..10 {
        w.step();
    }
    let x0 = w.bodies.position[b].x;
    for _ in 0..ticks {
        w.step();
    }
    w.bodies.position[b].x - x0
}

/// 二分临界 `tanθ`：量窗内位移 < -1e-3 m 判"滑"。
fn crit_tan(ground_mu: f32, block_mu: f32, k: &Knob, ticks: usize) -> f32 {
    let (mut lo, mut hi) = (0.004f32, 0.64f32);
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if slide(ground_mu, block_mu, mid, k, ticks) < -1e-3 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

/// 判据 1：档位值落在登记区间内，且顺序 Wet < Temperate < Cold < Frosted。
#[test]
fn tier_values_sit_inside_their_documented_ranges() {
    for t in IceTier::ALL {
        let (lo, hi) = t.mu_range();
        let mu = t.mu();
        println!("{:?}: μ = {mu:.2} ∈ [{lo:.2}, {hi:.2}]", t);
        assert!(
            lo <= mu && mu <= hi,
            "{t:?} 的 μ = {mu} 不在区间 [{lo}, {hi}] 内"
        );
    }
    let (w, t, c, f) = (
        IceTier::Wet.mu(),
        IceTier::Temperate.mu(),
        IceTier::Cold.mu(),
        IceTier::Frosted.mu(),
    );
    assert!(
        w < t && t < c && c < f,
        "档位顺序应为 Wet < Temperate < Cold < Frosted"
    );
    assert_eq!(
        IceTier::ALL.len(),
        4,
        "档位表被改动（判据/金样按 4 档遍历）"
    );
}

/// 判据 2：`body_mu_for_pair` 反解后经引擎组合律还原出目标对 μ。
#[test]
fn pair_inverse_reproduces_the_target_pair_mu() {
    for target in [0.02f32, 0.05, 0.1, 0.2, 0.5] {
        for other in [0.3f32, 0.5, 0.9, 1.0] {
            let ice = body_mu_for_pair(target, other);
            let got = pair_mu(ice, other);
            let err = (got - target).abs() / target;
            assert!(
                err <= 1e-6,
                "目标对 μ = {target}、对侧 {other} ⇒ 反解冰侧 {ice} ⇒ 组合回 {got}（相对误差 {err}）"
            );
        }
    }
    println!("反解闭环：20 组 (目标对 μ × 对侧 μ) 还原误差全部 ≤ 1e-6");
}

/// 判据 3：病态输入不 panic、不产出 NaN。
#[test]
fn guards_never_panic_and_never_produce_nan() {
    let bad = [f32::NAN, -1.0, 0.0, f32::INFINITY, f32::NEG_INFINITY];
    for a in bad {
        for b in bad {
            assert!(
                pair_mu(a, b).is_finite(),
                "pair_mu({a}, {b}) 产出了非有限值"
            );
            assert!(
                body_mu_for_pair(a, b).is_finite(),
                "body_mu_for_pair({a}, {b}) 产出了非有限值"
            );
        }
        assert!(
            slip_angle_rad(a).is_finite(),
            "slip_angle_rad({a}) 产出了非有限值"
        );
    }
    assert_eq!(pair_mu(f32::NAN, 0.5), 0.0);
    assert_eq!(body_mu_for_pair(0.2, 0.0), 0.0, "对侧 μ = 0 ⇒ 不能除零");
    assert_eq!(slip_angle_rad(-0.1), 0.0);
    assert_eq!(
        IceTier::from_surface_state(f32::NAN, false, false),
        IceTier::Temperate
    );
    println!("守卫：NaN/负/零/±∞ 组合全部有限；除零路径返回 0");
}

/// 判据 4：表面状态 → 档位的边界与优先级。
#[test]
fn surface_state_maps_to_the_documented_tier() {
    let cases = [
        (-20.0f32, false, false, IceTier::Cold),
        (-15.0, false, false, IceTier::Cold),
        (-14.9, false, false, IceTier::Temperate),
        (-5.0, false, false, IceTier::Temperate),
        (0.0, false, false, IceTier::Wet),
        (-5.0, true, false, IceTier::Wet),
        (-30.0, true, true, IceTier::Frosted),
        (-20.0, false, true, IceTier::Frosted),
    ];
    for (t, m, f, want) in cases {
        let got = IceTier::from_surface_state(t, m, f);
        assert_eq!(
            got, want,
            "from_surface_state({t}, {m}, {f}) 应为 {want:?}，实得 {got:?}"
        );
    }
    println!("表面状态映射：8 组边界全部命中（霜 > 融水/零上 > 干冷 > 路冰）");
}

/// 判据 5：单接触点下引擎库仑摩擦**精确**（`μ_eff/μ = 1`）。
#[test]
fn single_contact_friction_matches_the_analytic_value() {
    for mu in [0.02f32, 0.05, 0.2, 0.5] {
        let m = kinetic(mu, mu, &Knob::default(), true, 24);
        let k = m / mu;
        println!("球（单点）μ = {mu:<5} ⇒ μ_eff = {m:.6}，k = {k:.6}");
        assert!(
            (k - 1.0).abs() <= 0.005,
            "单接触点的库仑摩擦应精确（k = 1），μ = {mu} 实得 k = {k}"
        );
    }
}

/// 判据 6：多点接触的折损 `k = μ_eff/μ` 与 μ 无关，且 `k < 1`（缺口如实登记）。
#[test]
fn multi_point_squeeze_is_independent_of_mu() {
    let mut ks = Vec::new();
    for mu in [0.02f32, 0.05, 0.2, 0.5] {
        let k = kinetic(mu, mu, &Knob::default(), false, 24) / mu;
        println!("盒（半底边 0.5）μ = {mu:<5} ⇒ k = {k:.6}");
        ks.push(k);
    }
    let (lo, hi) = (
        ks.iter().cloned().fold(f32::INFINITY, f32::min),
        ks.iter().cloned().fold(f32::NEG_INFINITY, f32::max),
    );
    assert!(
        hi - lo <= 0.01,
        "折损系数应与 μ 无关（跨 25 倍 μ），实得 k ∈ [{lo}, {hi}]"
    );
    assert!(
        hi < 1.0,
        "多点接触下各向同性摩擦被扭转分量挤占 ⇒ k 应 < 1（实测 {hi}）；若 k = 1 说明引擎已修，本判据要更新"
    );
}

/// 判据 7：折损随接触点力臂单调增大。
#[test]
fn squeeze_grows_with_the_contact_lever_arm() {
    let mut prev = f32::INFINITY;
    for hx in [0.05f32, 0.1, 0.2, 0.5, 1.0] {
        let k = Knob {
            half_x: hx,
            ..Knob::default()
        };
        let got = kinetic(0.2, 0.2, &k, false, 24) / 0.2;
        println!("半底边 {hx:<5} ⇒ k = {got:.6}");
        assert!(
            got <= prev + 1e-6,
            "k 应随力臂单调不增：{prev} → {got}（半底边 {hx}）"
        );
        prev = got;
    }
    assert!(prev < 0.9, "最大底面的折损应明显（实测 {prev}）");
}

/// 判据 8：反解端到端——不同对侧 μ 下钉住同一对 μ，实测 `μ_eff` 必须一致。
#[test]
fn inverse_pins_the_measured_pair_friction() {
    let target = 0.2f32;
    let mut ms = Vec::new();
    for other in [0.3f32, 0.9, 1.0] {
        let ice = body_mu_for_pair(target, other);
        let m = kinetic(ice, other, &Knob::default(), false, 24);
        println!("对侧 μ = {other:<4}、冰侧钉 {ice:.6} ⇒ 实测 μ_eff = {m:.6}");
        ms.push(m);
    }
    let (lo, hi) = (
        ms.iter().cloned().fold(f32::INFINITY, f32::min),
        ms.iter().cloned().fold(f32::NEG_INFINITY, f32::max),
    );
    assert!(
        (hi - lo) / lo <= 0.01,
        "钉住对 μ = {target} 后实测 μ_eff 应与对侧无关，实得 [{lo}, {hi}]"
    );
}

/// 判据 9：斜面双向——临界角两侧粘/滑分明，且临界比 = 平板动摩擦比（两种独立量法互证）。
#[test]
fn slope_holds_below_and_slides_above_the_critical_angle() {
    let k = Knob::default();
    let mu = 0.2f32;
    let crit = crit_tan(mu, mu, &k, 120);
    let hold = slide(mu, mu, crit * 0.95, &k, 120);
    let go = slide(mu, mu, crit * 1.05, &k, 120);
    println!(
        "临界 tanθ_c = {crit:.6}（μ = {mu}）｜0.95× ⇒ 位移 {hold:+.6} m｜1.05× ⇒ 位移 {go:+.6} m"
    );
    assert!(hold > -1e-3, "低于临界角应粘住，实得位移 {hold}");
    assert!(go < -1e-3, "高于临界角应下滑，实得位移 {go}");
    let k_kin = kinetic(mu, mu, &k, false, 24) / mu;
    let k_slope = crit / mu;
    assert!(
        (k_slope - k_kin).abs() <= 0.01,
        "斜面临界比 {k_slope} 应与平板动摩擦比 {k_kin} 一致（两种独立量法互证）"
    );
}

/// 判据 10：斜面临界比 `tanθ_c/μ` 与 μ 无关。
#[test]
fn critical_angle_ratio_is_independent_of_mu() {
    let k = Knob::default();
    let mut rs = Vec::new();
    for mu in [0.02f32, 0.05, 0.2, 0.5] {
        let r = crit_tan(mu, mu, &k, 120) / mu;
        println!("μ = {mu:<5} ⇒ tanθ_c/μ = {r:.6}");
        rs.push(r);
    }
    let (lo, hi) = (
        rs.iter().cloned().fold(f32::INFINITY, f32::min),
        rs.iter().cloned().fold(f32::NEG_INFINITY, f32::max),
    );
    assert!(hi - lo <= 0.01, "临界比应与 μ 无关，实得 [{lo}, {hi}]");
}

/// 判据 11：真实档位上坡——`IceTier::Temperate` 钉对 μ 后，缓坡粘住、陡坡下滑。
#[test]
fn ice_tier_on_a_slope_holds_and_slides() {
    let k = Knob::default();
    let other = 0.9f32;
    let tier = IceTier::Temperate;
    let ice = tier.material_for_pair(other);
    let pair = pair_mu(
        match ice.friction {
            FrictionModel::Coulomb { mu } => mu,
            _ => 0.0,
        },
        other,
    );
    assert!(
        (pair - tier.mu()).abs() <= 1e-6,
        "material_for_pair 应把对 μ 钉在档位值 { }，实得 {pair}",
        tier.mu()
    );
    let hold = slide(
        match ice.friction {
            FrictionModel::Coulomb { mu } => mu,
            _ => 0.0,
        },
        other,
        0.03,
        &k,
        120,
    );
    let go = slide(
        match ice.friction {
            FrictionModel::Coulomb { mu } => mu,
            _ => 0.0,
        },
        other,
        0.08,
        &k,
        120,
    );
    println!(
        "{tier:?} 钉对 μ = {:.3}：tanθ = 0.03 ⇒ 位移 {hold:+.6} m；tanθ = 0.08 ⇒ 位移 {go:+.6} m",
        tier.mu()
    );
    assert!(hold > -1e-3, "缓坡（tanθ = 0.03 < k·μ）应粘住，实得 {hold}");
    assert!(go < -1e-3, "陡坡（tanθ = 0.08 > k·μ）应下滑，实得 {go}");
}
