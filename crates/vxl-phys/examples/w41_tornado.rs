//! **W4.1 龙卷风金样**（模型 `vxl_phys::world_step::tornado`；判据 `crates/vxl-phys/tests/w41_tornado.rs`）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w41_tornado -- 120`
//!
//! 场景：Rankine 涡 + 抛物线上升气流 + 由连续性推得的径向流，碎片（半径 5 cm、ρ = 100 kg/m³）受
//! 二次阻力与旋衡压强梯度力。全场只用 `+ − × ÷` 与 `sqrt`（周期用 **+x 轴穿越时刻**量，不用
//! `atan2`）⇒ 冻结链上跨平台逐位可复现。
//!
//! 冻结 12 项位模式：钉住竖直的核内平衡半径 `r₁` 与两条独立周期（穿越法 / 瞬时角速度）、越过
//! 分离线后的核外平衡 `r₃` 与其周期、连续性残差、整层净径向通量、阻力与压强梯度力大小、体耦合
//! 注入的 `force.x`、布耦合的 `Δv.y`、真实引擎 120 tick 后的高度。
//!
//! **结构断言**（基线之外同样判红）：`r₁` 收敛到解析值 ±1%、两条周期与 `2πR/V` ±15%、`r₃` 收敛到
//! `4K'` ±2%、外层周期与 `2πr₃²/(V·R)` ±15%、末态与场共转、连续性残差与净通量在尺度内、三维引擎
//! 里碎片离开不动点。
//!
//! **如实登记**：轨道区要求入流 ≈ 切向速度（`r₁` 处 11.06 vs 11.13 m/s），不是典型龙卷风核；
//! 真实核参数（V ≈ 50–100、W ≈ 20–50、h ≈ 100–1000 m）下 `K' ≫ 0.4048·R` ⇒ 根本不存在径向平衡。
//! 本金样只钉"模型自洽 + 解析一致"，不主张"真实龙卷风碎片轨道"。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`/`.clone()`。
use vxl_phys::world_step::tornado::{Tornado, AIR_DENSITY};
use vxl_phys::{BodyBuildExt, PhysConfig, Quat, Shape, Vec3, World};
use vxl_phys_soft::{ClothSheet, Stiffness};

/// 门禁配方（引擎腿的 tick 数）。
const GATE_TICKS: usize = 120;
const R: f32 = 30.0;
const V: f32 = 30.0;
const W: f32 = 60.0;
const H: f32 = 45.0;
const RHO_B: f32 = 100.0;
const RADIUS: f32 = 0.05;
const CD: f32 = 1.0;
/// 钉住竖直时所在的高度（`u = 0.2`）。
const Y_PIN: f32 = 9.0;
const G: f32 = 9.81;
const DT: f32 = 1e-3;
const SETTLE_SECONDS: f32 = 60.0;
const WINDOW_SECONDS: f32 = 40.0;
const PI: f32 = std::f32::consts::PI;
const TAU: f32 = std::f32::consts::TAU;
/// `g(r)` 峰值位置 `R·√(2/5) ≈ 0.6325·R`。
const PEAK: f32 = 0.6325;
/// 量连续性残差 / 净通量的代表点。
const PROBE_R: f32 = 20.0;
const PROBE_Y: f32 = 40.0;
/// 体 / 布耦合的代表点。
const COUPLE_P: Vec3 = Vec3::new(12.0, 15.0, -4.0);
const COUPLE_V: Vec3 = Vec3::new(-3.0, 2.5, 6.0);
/// 净通量中点法的区间数。
const FLUX_N: usize = 64;

/// 十二项读数（外加末态共转的相对偏差，不进冻结集）。
struct Reading {
    r_inner: f32,
    t_cross_inner: f32,
    t_inst_inner: f32,
    r_outer: f32,
    t_cross_outer: f32,
    div_res: f32,
    net_flux: f32,
    drag_mag: f32,
    press_mag: f32,
    body_fx: f32,
    cloth_dy: f32,
    eng_y: f32,
    /// 末态切向速度与场切向速度的**相对**偏差（`(v_t − v_θ(r))/v_θ(r)`）。
    corotate_err: f32,
}

/// 冻结基线（`f32` 位模式）。
struct Frozen {
    r_inner: u32,
    t_cross_inner: u32,
    t_inst_inner: u32,
    r_outer: u32,
    t_cross_outer: u32,
    div_res: u32,
    net_flux: u32,
    drag_mag: u32,
    press_mag: u32,
    body_fx: u32,
    cloth_dy: u32,
    eng_y: u32,
}

/// 只认门禁配方；其余返回 `None` ⇒ 打印"跳过"（本二进制仍可自由做实验）。
///
/// 存 `f32` 位模式（不是十进制）：判定逐位，十进制往返要凑够 9 位有效数字才等价。
fn frozen(ticks: usize) -> Option<Frozen> {
    (ticks == GATE_TICKS).then_some(Frozen {
        r_inner: 0x4131_d6c0,
        t_cross_inner: 0x40c9_0edb,
        t_inst_inner: 0x40c9_0a9b,
        r_outer: 0x421a_32af,
        t_cross_outer: 0x4125_ffc3,
        div_res: 0xb680_0000,
        net_flux: 0x37a0_0000,
        drag_mag: 0x4057_13cb,
        press_mag: 0x3c02_36f3,
        body_fx: 0xbf33_04b4,
        cloth_dy: 0x3d0a_1588,
        eng_y: 0x4240_a9c0,
    })
}

fn volume() -> f32 {
    4.0 / 3.0 * PI * RADIUS * RADIUS * RADIUS
}

fn area() -> f32 {
    PI * RADIUS * RADIUS
}

fn mass() -> f32 {
    RHO_B * volume()
}

/// 钉住竖直时的径向平衡常数 `K' = 2(ρ_b−ρ_a)·V_b·V²·h² / (ρ_a·C_d·A·W²·(1−u)²·R²)`。
fn k_prime() -> f32 {
    let u = Y_PIN / H;
    2.0 * (RHO_B - AIR_DENSITY) * volume() * V * V * H * H
        / (AIR_DENSITY * CD * area() * W * W * (1.0 - u) * (1.0 - u) * R * R)
}

/// `g(r) = r·(1 − r²/(2R²))²`。
fn g(r: f32) -> f32 {
    let q = 1.0 - 0.5 * (r / R) * (r / R);
    r * q * q
}

fn bisect(lo: f32, hi: f32, f: impl Fn(f32) -> f32) -> f32 {
    let (mut a, mut b) = (lo, hi);
    for _ in 0..80 {
        let m = 0.5 * (a + b);
        if f(a) * f(m) <= 0.0 {
            b = m;
        } else {
            a = m;
        }
    }
    0.5 * (a + b)
}

/// 核内稳定平衡（`g` 升支）。
fn r_inner_analytic() -> f32 {
    bisect(0.0, PEAK * R, |r| g(r) - k_prime())
}

/// 核内不稳定平衡（`g` 降支 = 分离线）。
fn r_separatrix() -> f32 {
    bisect(PEAK * R, R, |r| g(r) - k_prime())
}

/// 核外稳定平衡 `r₃ = 4K'`（闭式）。
fn r_outer_analytic() -> f32 {
    4.0 * k_prime()
}

/// 钉住竖直自由度的水平状态。
#[derive(Clone, Copy)]
struct Pinned {
    p: Vec3,
    v: Vec3,
}

fn pinned_start(tor: &Tornado, r0: f32) -> Pinned {
    Pinned {
        p: Vec3::new(r0, Y_PIN, 0.0),
        v: Vec3::new(0.0, 0.0, tor.tangential_speed(r0)),
    }
}

/// 推进一步：阻力只取**水平**相对风（钉住竖直），压强梯度力照常。
fn pinned_step(tor: &Tornado, s: &mut Pinned, dt: f32) {
    let air = tor.velocity_at(s.p);
    let rel = Vec3::new(air.x - s.v.x, 0.0, air.z - s.v.z);
    let drag = rel * (0.5 * AIR_DENSITY * CD * area() * rel.length());
    let acc = (drag + tor.pressure_force(volume(), s.p)) * (1.0 / mass());
    s.v.x += acc.x * dt;
    s.v.z += acc.z * dt;
    s.p.x += s.v.x * dt;
    s.p.z += s.v.z * dt;
}

fn pinned_run(tor: &Tornado, start: Pinned, seconds: f32) -> Pinned {
    let mut s = start;
    let steps = (seconds / DT) as usize;
    for _ in 0..steps {
        pinned_step(tor, &mut s, DT);
    }
    s
}

fn radius_of(s: &Pinned) -> f32 {
    (s.p.x * s.p.x + s.p.z * s.p.z).sqrt()
}

fn tangential_of(s: &Pinned) -> f32 {
    (s.p.x * s.v.z - s.p.z * s.v.x) / radius_of(s)
}

/// 瞬时周期 `2π/Ω`，`Ω = (x·v_z − z·v_x)/r²`（无三角函数）。
fn instant_period(s: &Pinned) -> f32 {
    let r = radius_of(s);
    TAU * r * r / (s.p.x * s.v.z - s.p.z * s.v.x)
}

/// 从 `start` 出发跑 `seconds` 秒，用 **+x 轴穿越时刻**（线性插值）量平均周期。
fn crossing_period(tor: &Tornado, start: Pinned, seconds: f32) -> f32 {
    let mut s = start;
    let steps = (seconds / DT) as usize;
    let mut crossings: Vec<f32> = Vec::new();
    let mut z_prev = s.p.z;
    for n in 1..=steps {
        pinned_step(tor, &mut s, DT);
        if z_prev <= 0.0 && s.p.z > 0.0 && s.p.x > 0.0 {
            let frac = -z_prev / (s.p.z - z_prev);
            crossings.push((n as f32 - 1.0 + frac) * DT);
        }
        z_prev = s.p.z;
    }
    if crossings.len() < 2 {
        return 0.0;
    }
    let (first, last) = (crossings[0], crossings[crossings.len() - 1]);
    (last - first) / (crossings.len() - 1) as f32
}

/// 连续性残差 `(1/r)·∂(r·u_r)/∂r + ∂w/∂y`（中心差分）。
fn divergence(tor: &Tornado, r: f32, y: f32) -> (f32, f32) {
    let (dr, dy) = (0.05f32, 0.05f32);
    let rad = |rr: f32| tor.radial_at(rr, y);
    let radial_term = ((r + dr) * rad(r + dr) - (r - dr) * rad(r - dr)) / (2.0 * dr * r);
    let vert_term = (tor.updraft_at(r, y + dy) - tor.updraft_at(r, y - dy)) / (2.0 * dy);
    (
        radial_term + vert_term,
        radial_term.abs().max(vert_term.abs()),
    )
}

/// 整层净径向质量通量 `∫₀^{2h} u_r dy`（被积函数对 y 线性 ⇒ 中点法精确）。
fn net_flux(tor: &Tornado, r: f32) -> f32 {
    let dy = 2.0 * H / FLUX_N as f32;
    let mut flux = 0.0f32;
    for i in 0..FLUX_N {
        flux += tor.radial_at(r, (i as f32 + 0.5) * dy) * dy;
    }
    flux
}

/// 水平 2×2 布（`y = 10`、边长 2 m）；返回 `(点, 三角)`。
fn sheet() -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let mut pts = Vec::new();
    for iz in 0..=2 {
        for ix in 0..=2 {
            pts.push(Vec3::new(-1.0 + ix as f32, 10.0, -1.0 + iz as f32));
        }
    }
    let mut tris = Vec::new();
    for iz in 0..2u32 {
        for ix in 0..2u32 {
            let a = iz * 3 + ix;
            tris.push([a, a + 3, a + 1]);
            tris.push([a + 1, a + 3, a + 4]);
        }
    }
    (pts, tris)
}

/// 体耦合注入的 `force.x`（口径 `F·dt/h_sub`）。
fn body_force_x(tor: &Tornado) -> f32 {
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::ZERO,
        ..PhysConfig::default()
    });
    let b = w.add_dynamic(
        Shape::Sphere { radius: RADIUS },
        COUPLE_P,
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    w.bodies.linvel[b] = COUPLE_V;
    let h_sub = w.config.dt / w.config.substeps as f32;
    tor.apply_bodies(&mut w.bodies, w.config.dt, h_sub, CD);
    w.bodies.force[b].x
}

/// 布耦合后中心顶点的 `Δv.y`（口径 `F·inv_mass·dt`，必须在 `ClothSheet::step` 之前注入）。
fn cloth_dv_y(tor: &mut Tornado) -> f32 {
    let (pts, tris) = sheet();
    let mut sc = ClothSheet::new(pts, tris, 1000.0, 0.01, Stiffness::Standard);
    let before = sc.vel[4].y;
    tor.apply_cloth(&mut sc, DT, CD);
    sc.vel[4].y - before
}

/// 真实引擎（重力 + 子步）跑 `ticks` tick 后的高度。
fn engine_height(tor: &Tornado, ticks: usize) -> f32 {
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::new(0.0, -G, 0.0),
        ..PhysConfig::default()
    });
    let b = w.add_dynamic(
        Shape::Sphere { radius: RADIUS },
        Vec3::new(r_inner_analytic(), Y_PIN, 0.0),
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    let h_sub = w.config.dt / w.config.substeps as f32;
    for _ in 0..ticks {
        tor.apply_bodies(&mut w.bodies, w.config.dt, h_sub, CD);
        w.step();
    }
    w.bodies.position[b].y
}

/// 判词（把内联 `if/else` 从 `main` 里挪出来 ⇒ 圈复杂度留在软阈内）。
fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

/// 比 `want` 的相对偏差是否在 `tol` 内。
fn within(got: f32, want: f32, tol: f32) -> bool {
    (got - want).abs() <= tol * want.abs()
}

/// 解析周期（核内 `2πR/V`，与 `r` 无关）。
fn want_t_inner() -> f32 {
    TAU * R / V
}

/// 解析周期（核外 `2πr₃²/(V·R)`）。
fn want_t_outer() -> f32 {
    let r3 = r_outer_analytic();
    TAU * r3 * r3 / (V * R)
}

/// 量一整套读数；附带连续性残差的尺度。
fn measure(tor: &mut Tornado, ticks: usize) -> (Reading, f32) {
    let inner = pinned_run(tor, pinned_start(tor, 15.0), SETTLE_SECONDS);
    let outer = pinned_run(tor, pinned_start(tor, r_separatrix() + 0.5), SETTLE_SECONDS);
    let (div_res, div_scale) = divergence(tor, PROBE_R, PROBE_Y);
    let drag = tor.drag_force(area(), CD, COUPLE_P, COUPLE_V);
    let r_in = radius_of(&inner);
    let v_t = tor.tangential_speed(r_in);
    let r = Reading {
        r_inner: r_in,
        t_cross_inner: crossing_period(tor, inner, WINDOW_SECONDS),
        t_inst_inner: instant_period(&inner),
        r_outer: radius_of(&outer),
        t_cross_outer: crossing_period(tor, outer, WINDOW_SECONDS),
        div_res,
        net_flux: net_flux(tor, PROBE_R),
        drag_mag: drag.length(),
        press_mag: tor.pressure_force(volume(), COUPLE_P).length(),
        body_fx: body_force_x(tor),
        cloth_dy: cloth_dv_y(tor),
        eng_y: engine_height(tor, ticks),
        corotate_err: (tangential_of(&inner) - v_t) / v_t,
    };
    (r, div_scale)
}

/// 打印读数与位模式。
fn report(r: &Reading, ticks: usize, div_scale: f32) {
    println!(
        "  r₁ 实测 {:.6}（解析 {:.6}）",
        r.r_inner,
        r_inner_analytic()
    );
    println!(
        "  周期 穿越 {:.6} / 瞬时 {:.6}（解析 {:.6}）",
        r.t_cross_inner,
        r.t_inst_inner,
        want_t_inner()
    );
    println!(
        "  r₃ 实测 {:.6}（解析 {:.6}）",
        r.r_outer,
        r_outer_analytic()
    );
    println!(
        "  外层周期 穿越 {:.6}（解析 {:.6}）",
        r.t_cross_outer,
        want_t_outer()
    );
    println!("  连续性残差 {:+.3e}（尺度 {:.6}）", r.div_res, div_scale);
    println!("  整层净通量 {:+.3e}", r.net_flux);
    println!("  阻力 {:.9}｜压强梯度力 {:.9}", r.drag_mag, r.press_mag);
    println!("  体 force.x {:.9}｜布 Δv.y {:.9}", r.body_fx, r.cloth_dy);
    println!("  引擎 {ticks} tick 后高度 {:.9}", r.eng_y);
    println!("  末态共转相对偏差 {:+.3e}", r.corotate_err);
    println!(
        "  位模式 r₁={:#010x} T穿={:#010x} T瞬={:#010x} r₃={:#010x} T外={:#010x}",
        r.r_inner.to_bits(),
        r.t_cross_inner.to_bits(),
        r.t_inst_inner.to_bits(),
        r.r_outer.to_bits(),
        r.t_cross_outer.to_bits()
    );
    println!(
        "  位模式 残差={:#010x} 通量={:#010x} 阻力={:#010x} 压强={:#010x} 力x={:#010x} 布y={:#010x} 高度={:#010x}",
        r.div_res.to_bits(),
        r.net_flux.to_bits(),
        r.drag_mag.to_bits(),
        r.press_mag.to_bits(),
        r.body_fx.to_bits(),
        r.cloth_dy.to_bits(),
        r.eng_y.to_bits()
    );
}

/// 五条结构断言：平衡半径 / 周期 / 末态共转 / 连续性与净通量 / 三维离开不动点。
fn structural(r: &Reading, div_scale: f32) -> [bool; 5] {
    [
        within(r.r_inner, r_inner_analytic(), 0.01) && within(r.r_outer, r_outer_analytic(), 0.02),
        within(r.t_cross_inner, want_t_inner(), 0.15)
            && within(r.t_inst_inner, want_t_inner(), 0.15)
            && within(r.t_cross_outer, want_t_outer(), 0.15),
        r.corotate_err.abs() <= 0.01,
        r.div_res.abs() <= 5e-3 * div_scale + 1e-5 && r.net_flux.abs() <= 1e-4 * W * PROBE_R,
        r.eng_y > 3.0 * Y_PIN,
    ]
}

/// 逐项比对冻结位模式；返回不符项。
fn compare(r: &Reading, fz: &Frozen) -> Vec<String> {
    let got = [
        r.r_inner.to_bits(),
        r.t_cross_inner.to_bits(),
        r.t_inst_inner.to_bits(),
        r.r_outer.to_bits(),
        r.t_cross_outer.to_bits(),
        r.div_res.to_bits(),
        r.net_flux.to_bits(),
        r.drag_mag.to_bits(),
        r.press_mag.to_bits(),
        r.body_fx.to_bits(),
        r.cloth_dy.to_bits(),
        r.eng_y.to_bits(),
    ];
    let want = [
        fz.r_inner,
        fz.t_cross_inner,
        fz.t_inst_inner,
        fz.r_outer,
        fz.t_cross_outer,
        fz.div_res,
        fz.net_flux,
        fz.drag_mag,
        fz.press_mag,
        fz.body_fx,
        fz.cloth_dy,
        fz.eng_y,
    ];
    let names = [
        "r₁", "T穿", "T瞬", "r₃", "T外", "残差", "通量", "阻力", "压强", "力x", "布y", "高度",
    ];
    let mut bad: Vec<String> = Vec::new();
    for i in 0..got.len() {
        if got[i] != want[i] {
            bad.push(format!(
                "{} {:#010x} ≠ 基线 {:#010x}",
                names[i], got[i], want[i]
            ));
        }
    }
    bad
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);

    let Some(mut tor) = Tornado::new(Vec3::ZERO, R, V, W, H) else {
        println!("（参数被拒 ⇒ 跳过基线判定）");
        return;
    };
    println!("w41_tornado：Rankine 涡 + 连续性径向流，碎片 {RADIUS} m / {RHO_B} kg/m³，引擎腿 {ticks} tick");

    let (r, div_scale) = measure(&mut tor, ticks);
    report(&r, ticks, div_scale);

    let Some(fz) = frozen(ticks) else {
        println!("（本配方无冻结基线 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    };
    let ok = structural(&r, div_scale);
    if ok.iter().any(|b| !b) {
        eprintln!(
            "❌ 金样基线 FAIL（w41_tornado / {ticks} tick）：平衡半径 {} · 周期 {} · 共转 {} · 连续性 {} · 三维离开不动点 {}",
            verdict(ok[0], "成立", "不成立"),
            verdict(ok[1], "成立", "不成立"),
            verdict(ok[2], "成立", "不成立"),
            verdict(ok[3], "成立", "不成立"),
            verdict(ok[4], "成立", "不成立")
        );
        std::process::exit(1);
    }
    let bad = compare(&r, &fz);
    if !bad.is_empty() {
        eprintln!(
            "❌ 金样基线 FAIL（w41_tornado / {ticks} tick）：{}",
            bad.join("；")
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w41_tornado / {ticks} tick）：12 项读数位模式全对");
}
