//! **W4.1 龙卷风判据**（模型在 `crates/vxl-phys/src/world_step/tornado.rs`）。
//!
//! 判据（对应 `docs/WEATHER-ROADMAP.md` 的 W4.1 行「碎片在涡核半径内的稳态轨道周期与解析一致
//! ±15%」；**改判**见该行与 `CHANGES.md`）：
//! 1. 构造拒绝：NaN / 非正半径 / 非正高度 / 无穷 ⇒ `None`。
//! 2. Rankine 切向：核内线性、核外反比、核壁连续、轴心为零；`period_s` 核内 = `2πR/V`（与 `r`
//!    无关）、核外 = `2πr²/(V·R)`；`r ≤ 0` 或 `V = 0` ⇒ `None`。
//! 3. 上升气流抛物线：`w(0,h) = W`、`w(0,0) = w(0,2h) = 0`、峰值在 `u = 1`、核外为零、核壁连续。
//! 4. **连续性**：`(1/r)·∂(r·u_r)/∂r + ∂w/∂y = 0`（核内 / 核外 / `u ≥ 2` 三段，中心差分）；
//!    附一条反证 —— 把径向系数减半，同一检查必须报红；外加整层净径向质量通量为零
//!    （`∫₀^{2h} u_r dy = 0`）。
//! 5. 入流 / 出流翻转：`u < 1` 入流、`u = 1` 零、`u > 1` 出流；轴心为零；`u ≥ 2` 整段为零
//!    （`u = 2` 处的剪切间断如实登记）。
//! 6. 阻力律：`drag_force` 与独立实现一致（三维相对风）；相对风为零 ⇒ 力为零。
//! 7. 压强梯度力：指向轴心、大小 `V_b·ρ_a·v_θ²/r`、轴心为零、核外按 `r⁻³` 衰减。
//! 8. **钉住竖直的平衡半径**：核内五个起点全部收敛到解析 `r₁`（平衡方程二分，±1%）。
//! 9. **轨道周期**：收敛后实测周期 vs `2πR/V`（±15%，穿越法 + 瞬时角速度两条独立测量），且末态
//!    与场共转。
//! 10. **分离线**：`r > r₂`（不稳定根）出发 ⇒ 越出核外并停在解析外层平衡 `r₃ = 4K'`（±2%）；
//!     周期 vs `2πr₃²/(V·R)`（±15%）。
//! 11. **无稳定三维稳态轨道**（结构判据）：`u ≥ 1` 层无入流 ⇒ 径向净力向外；`u < 1` 层
//!     `∂w/∂y > 0` ⇒ 竖直不稳定。两者互斥。
//! 12. **三维端到端**：真实引擎（重力 + 子步）里从 `(r₁, y_pin)` 出发 ⇒ 碎片离开不动点。
//! 13. 体耦合口径：`force = F·dt/h_sub`（差一个 `substeps` 因子即红）；均匀场 ⇒ 不写 `torque`；
//!     静态 / 休眠 / 不支持的形状跳过。
//! 14. 布耦合口径：写 `cloth.vel`、`Δv = F·inv_mass·dt`；面积按三角三分之一摊（Σ = 布总面积）；
//!     钉住顶点不动。
//! 15. 零场逐位不动：`V = 0、W = 0` + 静止体 / 静止布 ⇒ `force` / `torque` / `vel` 逐位不变。
//! 16. 形状覆盖：`Sphere` / `Box` / `Cylinder` / `Capsule` 的体积与迎风投影面积；其余跳过。
//!
//! 新文件 ⇒ `unwrap` / `expect` / `panic!` / `todo!` / `.clone()` 一律不用（各棘轮门对新文件零基线）。
//! 构造若失败，判据 1 会先报红 ⇒ 其余判据的 `else { return }` 不会造成空转通过。
use vxl_phys::world_step::tornado::{projected_area, volume_of, Tornado, AIR_DENSITY};
use vxl_phys::{BodyBuildExt, World};
use vxl_phys_core::{PhysConfig, Quat, Shape, Vec3};
use vxl_phys_soft::{ClothSheet, Stiffness};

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
/// 收敛段 / 周期量窗（秒）。
const SETTLE_SECONDS: f32 = 60.0;
const WINDOW_SECONDS: f32 = 40.0;
const PI: f32 = std::f32::consts::PI;
const TAU: f32 = std::f32::consts::TAU;
/// `g(r)` 峰值位置 `R·√(2/5) ≈ 0.6325·R`（核内单调升 / 单调降的分界）。
const PEAK: f32 = 0.6325;

fn tornado() -> Option<Tornado> {
    Tornado::new(Vec3::ZERO, R, V, W, H)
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

fn bits(v: Vec3) -> (u32, u32, u32) {
    (v.x.to_bits(), v.y.to_bits(), v.z.to_bits())
}

/// 钉住竖直时的径向平衡常数 `K' = 2(ρ_b−ρ_a)·V_b·V²·h² / (ρ_a·C_d·A·W²·(1−u)²·R²)`。
fn k_prime() -> f32 {
    let u = Y_PIN / H;
    2.0 * (RHO_B - AIR_DENSITY) * volume() * V * V * H * H
        / (AIR_DENSITY * CD * area() * W * W * (1.0 - u) * (1.0 - u) * R * R)
}

/// `g(r) = r·(1 − r²/(2R²))²`（核内；`g(0) = 0`、峰值 `0.4048·R`、`g(R) = R/4`）。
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

/// 核内**稳定**平衡半径（`g` 升支上的根）。
fn r_inner() -> f32 {
    bisect(0.0, PEAK * R, |r| g(r) - k_prime())
}

/// 核内**不稳定**平衡半径（`g` 降支上的根 = 分离线）。
fn r_outer() -> f32 {
    bisect(PEAK * R, R, |r| g(r) - k_prime())
}

/// 核外**稳定**平衡半径（`u_r = k·R²/(2r)` ⇒ `r₃ = 4K'`，闭式）。
fn r_beyond() -> f32 {
    4.0 * k_prime()
}

/// 钉住竖直自由度的水平状态（`p.y` 恒为 `Y_PIN`）。
#[derive(Clone, Copy)]
struct Pinned {
    p: Vec3,
    v: Vec3,
}

/// 从半径 `r0` 出发、与场共转。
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

/// 跑 `seconds` 秒，返回末态。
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

/// 末态切向速度（`v_θ` 分量，逆时针为正）。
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

/// 连续性残差 `(1/r)·∂(r·u_r)/∂r + ∂w/∂y`（中心差分；`scale` = 径向系数，用于反证）。
fn divergence(tor: &Tornado, r: f32, y: f32, scale: f32) -> (f32, f32) {
    let (dr, dy) = (0.05f32, 0.05f32);
    let rad = |rr: f32| scale * tor.radial_at(rr, y);
    let radial_term = ((r + dr) * rad(r + dr) - (r - dr) * rad(r - dr)) / (2.0 * dr * r);
    let vert_term = (tor.updraft_at(r, y + dy) - tor.updraft_at(r, y - dy)) / (2.0 * dy);
    (
        radial_term + vert_term,
        radial_term.abs().max(vert_term.abs()),
    )
}

/// 水平 2×2 布（`y = 10`、边长 2 m）；返回 `(点, 三角, 钉住的点索引)`。
fn sheet() -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<usize>) {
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
    (pts, tris, vec![0])
}

/// 判据 1：病态输入被拒绝。
#[test]
fn new_rejects_bad_input() {
    assert!(tornado().is_some(), "基准参数必须构造成功");
    assert!(Tornado::new(Vec3::ZERO, 0.0, V, W, H).is_none(), "核半径 0");
    assert!(
        Tornado::new(Vec3::ZERO, -1.0, V, W, H).is_none(),
        "负核半径"
    );
    assert!(
        Tornado::new(Vec3::ZERO, f32::NAN, V, W, H).is_none(),
        "NaN 核半径"
    );
    assert!(
        Tornado::new(Vec3::ZERO, R, f32::NAN, W, H).is_none(),
        "NaN 切向"
    );
    assert!(
        Tornado::new(Vec3::ZERO, R, V, -1.0, H).is_none(),
        "负上升气流"
    );
    assert!(Tornado::new(Vec3::ZERO, R, V, W, 0.0).is_none(), "零标高");
    assert!(
        Tornado::new(Vec3::ZERO, R, V, W, f32::INFINITY).is_none(),
        "无穷标高"
    );
    assert!(
        Tornado::new(Vec3::new(f32::NAN, 0.0, 0.0), R, V, W, H).is_none(),
        "NaN 中心"
    );
}

/// 判据 2：Rankine 切向与周期。
#[test]
fn rankine_profile_and_period() {
    let Some(tor) = tornado() else { return };
    assert_eq!(tor.tangential_speed(0.0), 0.0, "轴心切向为零");
    for r in [3.0f32, 11.0, 20.0, 29.0] {
        assert!(
            (tor.tangential_speed(r) - V * r / R).abs() < 1e-4,
            "核内应线性：r = {r}"
        );
    }
    for r in [35.0f32, 60.0, 120.0] {
        assert!(
            (tor.tangential_speed(r) - V * R / r).abs() < 1e-4,
            "核外应反比：r = {r}"
        );
    }
    let (lo, hi) = (
        tor.tangential_speed(R - 1e-3),
        tor.tangential_speed(R + 1e-3),
    );
    assert!(
        (lo - V).abs() < 1e-2 && (hi - V).abs() < 1e-2,
        "核壁连续：{lo} / {hi}"
    );
    for r in [3.0f32, 11.0, 25.0] {
        let t = tor.period_s(r).unwrap_or(0.0);
        assert!(
            (t - TAU * R / V).abs() < 1e-4,
            "核内周期 = 2πR/V，与 r 无关：{t}"
        );
    }
    let t_out = tor.period_s(60.0).unwrap_or(0.0);
    assert!(
        (t_out - TAU * 3600.0 / (V * R)).abs() < 1e-3,
        "核外周期 = 2πr²/(VR)"
    );
    assert!(tor.period_s(0.0).is_none(), "轴心无周期");
    assert!(tor.period_s(-1.0).is_none(), "负半径无周期");
    let Some(quiet) = Tornado::new(Vec3::ZERO, R, 0.0, W, H) else {
        return;
    };
    assert!(quiet.period_s(10.0).is_none(), "V = 0 ⇒ 无周期");
}

/// 判据 3：上升气流抛物线。
#[test]
fn updraft_parabola() {
    let Some(tor) = tornado() else { return };
    assert_eq!(tor.updraft_at(0.0, 0.0), 0.0, "涡底为零");
    assert_eq!(tor.updraft_at(0.0, 2.0 * H), 0.0, "u = 2 处归零");
    assert!(
        (tor.updraft_at(0.0, H) - W).abs() < 1e-4,
        "u = 1 处峰值 = W"
    );
    assert!(tor.updraft_at(0.0, 2.5 * H) <= 0.0, "u > 2 处为零");
    for u in [0.25f32, 0.5, 0.9] {
        let (lo, hi) = (
            tor.updraft_at(0.0, u * H),
            tor.updraft_at(0.0, (u + 0.05) * H),
        );
        assert!(hi > lo, "u < 1 段应递增：u = {u}");
    }
    for u in [1.1f32, 1.5, 1.9] {
        let (lo, hi) = (
            tor.updraft_at(0.0, u * H),
            tor.updraft_at(0.0, (u + 0.05) * H),
        );
        assert!(hi < lo, "u > 1 段应递减：u = {u}");
    }
    assert_eq!(tor.updraft_at(R, H), 0.0, "核壁为零");
    assert_eq!(tor.updraft_at(1.5 * R, H), 0.0, "核外为零");
    assert!(
        (tor.updraft_at(0.5 * R, H) - W * 0.75).abs() < 1e-4,
        "径向按 (1 − r²/R²) 衰减"
    );
}

/// 判据 4：连续性（核内 / 核外 / `u ≥ 2`），整层净径向通量为零，外加一条"系数减半必须报红"的反证。
#[test]
fn continuity_holds() {
    let Some(tor) = tornado() else { return };
    for (r, y) in [
        (3.0f32, 4.5f32),
        (11.0, 20.0),
        (20.0, 40.0),
        (27.0, 4.5),
        (35.0, 20.0),
        (60.0, 40.0),
        (11.0, 85.5),
        (11.0, 100.0),
        (60.0, 100.0),
    ] {
        let (res, scale) = divergence(&tor, r, y, 1.0);
        assert!(
            res.abs() <= 5e-3 * scale + 1e-5,
            "连续性残差过大：r = {r} y = {y} 残差 = {res}（尺度 {scale}）"
        );
    }
    // 整层净径向质量通量 ∫₀^{2h} u_r dy 必须为零（被积函数对 y 线性 ⇒ 中点法精确）。
    for r in [3.0f32, 11.0, 20.0, 27.0, 45.0] {
        let n = 64usize;
        let dy = 2.0 * H / n as f32;
        let mut flux = 0.0f32;
        for i in 0..n {
            flux += tor.radial_at(r, (i as f32 + 0.5) * dy) * dy;
        }
        let scale = W * r;
        assert!(
            flux.abs() <= 1e-4 * scale,
            "整层净径向通量应为零：r = {r}，通量 = {flux}"
        );
    }
    let (bad, scale) = divergence(&tor, 20.0, 40.0, 0.5);
    assert!(
        bad.abs() > 0.1 * scale,
        "反证失效：系数减半后残差 {bad} 仍小于尺度 {scale} 的 10%"
    );
}

/// 判据 5：入流 / 出流翻转；`u ≥ 2` 整段为零（`u = 2` 处剪切间断）。
#[test]
fn inflow_outflow_flip() {
    let Some(tor) = tornado() else { return };
    assert_eq!(tor.radial_at(0.0, 10.0), 0.0, "轴心无径向流");
    for r in [3.0f32, 11.0, 20.0, 27.0, 45.0] {
        assert!(tor.radial_at(r, 0.5 * H) < 0.0, "u < 1 应入流：r = {r}");
        assert_eq!(tor.radial_at(r, H), 0.0, "u = 1 应无径向流：r = {r}");
        assert!(tor.radial_at(r, 1.5 * H) > 0.0, "u > 1 应出流：r = {r}");
        assert!(
            tor.radial_at(r, 1.99 * H) > 0.0,
            "u = 1.99 仍应出流：r = {r}"
        );
        assert_eq!(tor.radial_at(r, 2.0 * H), 0.0, "u = 2 起为零：r = {r}");
        assert_eq!(tor.radial_at(r, 3.0 * H), 0.0, "u > 2 应为零：r = {r}");
    }
    assert_eq!(tor.radial_at(11.0, 0.0), 0.0, "涡底为零");
    assert_eq!(tor.radial_at(11.0, -5.0), 0.0, "涡底以下为零");
    let (lo, hi) = (tor.radial_at(20.0, 0.2 * H), tor.radial_at(20.0, 0.8 * H));
    assert!(lo.abs() > hi.abs(), "入流随高度上升而减弱：{lo} → {hi}");
}

/// 判据 6：阻力律与独立实现一致；相对风为零 ⇒ 力为零。
#[test]
fn drag_law_matches_independent_impl() {
    let Some(tor) = tornado() else { return };
    let p = Vec3::new(12.0, 15.0, -4.0);
    let v = Vec3::new(-3.0, 2.5, 6.0);
    let rel = tor.velocity_at(p) - v;
    let want = rel * (0.5 * AIR_DENSITY * CD * area() * rel.length());
    let got = tor.drag_force(area(), CD, p, v);
    assert!(
        (got - want).length() <= 1e-5 * want.length().max(1.0),
        "阻力应等于 ½ρ_a·C_d·A·|u_rel|·u_rel：{got:?} vs {want:?}"
    );
    assert!(got.dot(rel) > 0.0, "阻力应沿相对风方向");
    let still = tor.drag_force(area(), CD, p, tor.velocity_at(p));
    assert_eq!(
        still,
        Vec3::ZERO,
        "相对风为零 ⇒ 阻力为零（钉的是 u_rel 不是 u_air）"
    );
}

/// 判据 7：压强梯度力指向轴心。
#[test]
fn pressure_force_points_to_axis() {
    let Some(tor) = tornado() else { return };
    assert_eq!(
        tor.pressure_force(volume(), Vec3::ZERO),
        Vec3::ZERO,
        "轴心为零"
    );
    let p = Vec3::new(9.0, 20.0, 12.0);
    let f = tor.pressure_force(volume(), p);
    let r = (p.x * p.x + p.z * p.z).sqrt();
    let want = volume() * AIR_DENSITY * tor.tangential_speed(r).powi(2) / r;
    assert!(
        (f.length() - want).abs() <= 1e-5 * want,
        "大小 = V_b·ρ_a·v_θ²/r"
    );
    assert!(f.dot(Vec3::new(p.x, 0.0, p.z)) < 0.0, "应指向轴心");
    assert_eq!(f.y, 0.0, "压强梯度力无竖直分量");
    let f1 = tor
        .pressure_force(volume(), Vec3::new(40.0, 0.0, 0.0))
        .length();
    let f2 = tor
        .pressure_force(volume(), Vec3::new(80.0, 0.0, 0.0))
        .length();
    assert!(
        (f1 / f2 - 8.0).abs() < 1e-3,
        "核外按 r⁻³ 衰减：比值 {}",
        f1 / f2
    );
}

/// 判据 8：钉住竖直时五个起点全部收敛到解析 `r₁`。
#[test]
fn pinned_vertical_converges_to_analytic_radius() {
    let Some(tor) = tornado() else { return };
    let r1 = r_inner();
    assert!(r1 > 0.0 && r1 < PEAK * R, "r₁ 应落在升支：{r1}");
    for r0 in [5.0f32, 9.0, 11.0, 15.0, 20.0] {
        let s = pinned_run(&tor, pinned_start(&tor, r0), SETTLE_SECONDS);
        let r = radius_of(&s);
        assert!(
            (r - r1).abs() <= 0.01 * r1,
            "r₀ = {r0} 应收敛到 r₁ = {r1}，实得 {r}"
        );
    }
}

/// 判据 9：轨道周期与解析一致（roadmap 判据，钉住竖直口径），且末态与场共转。
#[test]
fn pinned_orbit_period_matches_analytic() {
    let Some(tor) = tornado() else { return };
    let r1 = r_inner();
    let s = pinned_run(&tor, pinned_start(&tor, 15.0), SETTLE_SECONDS);
    let want = TAU * R / V;
    let by_crossing = crossing_period(&tor, s, WINDOW_SECONDS);
    let by_instant = instant_period(&s);
    assert!(
        (by_crossing - want).abs() <= 0.15 * want,
        "穿越法周期应在 ±15% 内：实测 {by_crossing} vs 解析 {want}"
    );
    assert!(
        (by_instant - want).abs() <= 0.15 * want,
        "瞬时周期应在 ±15% 内：实测 {by_instant} vs 解析 {want}"
    );
    let vt = tangential_of(&s);
    assert!(
        (vt - tor.tangential_speed(radius_of(&s))).abs() <= 0.01 * tor.tangential_speed(r1),
        "末态应与场共转：v_t = {vt}"
    );
    assert!((radius_of(&s) - r1).abs() <= 0.01 * r1, "同一条轨道");
}

/// 判据 10：越过分离线 ⇒ 被甩出核外并停在解析外层平衡 `r₃ = 4K'`。
#[test]
fn beyond_separatrix_is_ejected_to_outer_orbit() {
    let Some(tor) = tornado() else { return };
    let r2 = r_outer();
    let r3 = r_beyond();
    assert!(r2 > PEAK * R && r2 < R, "r₂ 应落在降支：{r2}");
    assert!(r3 > R, "r₃ 应在核外：{r3}");
    for r0 in [r2 + 0.5, 28.5, 32.0, 45.0] {
        let s = pinned_run(&tor, pinned_start(&tor, r0), SETTLE_SECONDS);
        let r = radius_of(&s);
        assert!(r > R, "r₀ = {r0} 应越出核外，实得 {r}");
        assert!(
            (r - r3).abs() <= 0.02 * r3,
            "r₀ = {r0} 应停在外层平衡 r₃ = {r3}，实得 {r}"
        );
        let want = TAU * r3 * r3 / (V * R);
        let by_crossing = crossing_period(&tor, s, WINDOW_SECONDS);
        assert!(
            (by_crossing - want).abs() <= 0.15 * want,
            "外层周期应在 ±15% 内：实测 {by_crossing} vs 解析 {want}"
        );
    }
}

/// 判据 11：不存在稳定的三维稳态轨道（结构判据）。
#[test]
fn no_stable_3d_steady_orbit() {
    let Some(tor) = tornado() else { return };
    let centrifugal =
        |r: f32| (RHO_B - AIR_DENSITY) * volume() * tor.tangential_speed(r).powi(2) / r;
    for r in [3.0f32, 11.0, 20.0, 27.0] {
        for u in [1.0f32, 1.25, 1.5, 1.9] {
            let y = u * H;
            let ur = tor.radial_at(r, y);
            assert!(ur >= 0.0, "u = {u} 层不应有入流：r = {r}，u_r = {ur}");
            // 与场共转时阻力径向分量 = ½ρ_a·C_d·A·|u_r|·u_r（出流为正）⇒ 净径向力恒向外。
            let net = centrifugal(r) + 0.5 * AIR_DENSITY * CD * area() * ur.abs() * ur;
            assert!(net > 0.0, "u = {u} 层径向净力应向外：r = {r}，net = {net}");
        }
        for u in [0.1f32, 0.3, 0.5, 0.9] {
            let (lo, hi) = (tor.updraft_at(r, u * H), tor.updraft_at(r, (u + 0.05) * H));
            assert!(hi > lo, "u < 1 层 ∂w/∂y > 0 ⇒ 竖直不稳定：r = {r}，u = {u}");
        }
    }
}

/// 判据 12：真实引擎里的三维行为 —— 碎片离开不动点。
#[test]
fn engine_3d_leaves_the_fixed_point() {
    let Some(tor) = tornado() else { return };
    let r1 = r_inner();
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::new(0.0, -G, 0.0),
        ..PhysConfig::default()
    });
    let b = w.add_dynamic(
        Shape::Sphere { radius: RADIUS },
        Vec3::new(r1, Y_PIN, 0.0),
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    let h_sub = w.config.dt / w.config.substeps as f32;
    let mut y_max = Y_PIN;
    for _ in 0..600 {
        tor.apply_bodies(&mut w.bodies, w.config.dt, h_sub, CD);
        w.step();
        y_max = y_max.max(w.bodies.position[b].y);
    }
    let p = w.bodies.position[b];
    let r_end = (p.x * p.x + p.z * p.z).sqrt();
    assert!(
        y_max > 3.0 * Y_PIN,
        "应被托到远高于钉住高度：最高 {y_max}（起点 {Y_PIN}）"
    );
    assert!(
        (r_end - r1).abs() > 5.0 || (p.y - Y_PIN).abs() > 20.0,
        "三维下不应停在不动点：末态 r = {r_end}（r₁ = {r1}），y = {}",
        p.y
    );
}

/// 判据 13：体耦合口径 —— `force = F·dt/h_sub`，不写 `torque`，静态 / 休眠 / 不支持形状跳过。
#[test]
fn body_coupling_uses_tick_impulse_over_h_sub() {
    let Some(tor) = tornado() else { return };
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::ZERO,
        ..PhysConfig::default()
    });
    let p0 = Vec3::new(12.0, 15.0, -4.0);
    let b = w.add_dynamic(Shape::Sphere { radius: RADIUS }, p0, Quat::IDENTITY, RHO_B) as usize;
    w.bodies.linvel[b] = Vec3::new(-3.0, 2.5, 6.0);
    let fixed = w.add_static(Shape::Sphere { radius: RADIUS }, p0, Quat::IDENTITY) as usize;
    let asleep =
        w.add_dynamic(Shape::Sphere { radius: RADIUS }, p0, Quat::IDENTITY, RHO_B) as usize;
    w.bodies.awake[asleep] = false;
    let cone = w.add_dynamic(
        Shape::Cone {
            half_height: 0.05,
            radius: 0.05,
        },
        p0,
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    let (dt, h_sub) = (w.config.dt, w.config.dt / w.config.substeps as f32);
    let touched = tor.apply_bodies(&mut w.bodies, dt, h_sub, CD);
    assert_eq!(touched, 1, "只应触及那一个醒着的受支持体");
    let rel = tor.velocity_at(p0) - w.bodies.linvel[b];
    let per_tick =
        rel * (0.5 * AIR_DENSITY * CD * area() * rel.length()) + tor.pressure_force(volume(), p0);
    let want = per_tick * (dt / h_sub);
    let got = w.bodies.force[b];
    assert!(
        (got - want).length() <= 1e-5 * want.length(),
        "force 应 = F·dt/h_sub：{got:?} vs {want:?}"
    );
    assert_eq!(w.bodies.torque[b], Vec3::ZERO, "均匀场近似 ⇒ 不写 torque");
    assert_eq!(w.bodies.force[fixed], Vec3::ZERO, "静态体不受力");
    assert_eq!(w.bodies.force[asleep], Vec3::ZERO, "休眠体不受力");
    assert_eq!(w.bodies.force[cone], Vec3::ZERO, "不支持的形状跳过");
    let wrong = want * (1.0 / w.config.substeps as f32);
    assert!(
        (got - wrong).length() > 0.1 * want.length(),
        "反证失效：少一个 substeps 因子也应判红"
    );
}

/// 判据 14：布耦合口径 —— 写 `cloth.vel`、面积按三角三分之一摊、钉住顶点不动。
#[test]
fn cloth_coupling_writes_velocity() {
    let Some(mut tor) = tornado() else { return };
    let (pts, tris, pinned) = sheet();
    let mut sc = ClothSheet::new(pts, tris, 1000.0, 0.01, Stiffness::Standard);
    for i in &pinned {
        sc.set_pinned(*i, true);
    }
    // 独立实现的逐顶点面积表（三角面积的三分之一）与布总面积。
    let mut area_of = vec![0.0f32; sc.pos.len()];
    for t in &sc.tris {
        let (a, b, c) = (
            sc.pos[t[0] as usize],
            sc.pos[t[1] as usize],
            sc.pos[t[2] as usize],
        );
        let share = (b - a).cross(c - a).length() / 6.0;
        area_of[t[0] as usize] += share;
        area_of[t[1] as usize] += share;
        area_of[t[2] as usize] += share;
    }
    let total: f32 = area_of.iter().sum();
    assert!(
        (total - 4.0).abs() < 1e-5,
        "2×2 格、边长 2 m ⇒ 总面积 4 m²：{total}"
    );
    let before = sc.vel.to_vec();
    let touched = tor.apply_cloth(&mut sc, DT, CD);
    assert_eq!(touched, sc.pos.len() - pinned.len(), "钉住顶点不计入");
    let mut moved = 0usize;
    for i in 0..sc.pos.len() {
        let dv = sc.vel[i] - before[i];
        if sc.inv_mass[i] == 0.0 {
            assert_eq!(dv, Vec3::ZERO, "钉住顶点 {i} 不应动");
            continue;
        }
        moved += 1;
        let rel = tor.velocity_at(sc.pos[i]) - before[i];
        let want =
            rel * (0.5 * AIR_DENSITY * CD * area_of[i] * rel.length()) * (sc.inv_mass[i] * DT);
        assert!(
            (dv - want).length() <= 1e-5 * want.length().max(1e-9),
            "顶点 {i} 的 Δv 应 = F·inv_mass·dt：{dv:?} vs {want:?}"
        );
    }
    assert!(moved > 0, "应有自由顶点被推");
}

/// 判据 15：零场逐位不动。
#[test]
fn zero_field_is_bitwise_inert() {
    let Some(mut quiet) = Tornado::new(Vec3::ZERO, R, 0.0, 0.0, H) else {
        return;
    };
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::ZERO,
        ..PhysConfig::default()
    });
    let b = w.add_dynamic(
        Shape::Sphere { radius: RADIUS },
        Vec3::new(12.0, 15.0, -4.0),
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    let touched = quiet.apply_bodies(&mut w.bodies, w.config.dt, w.config.dt, CD);
    assert_eq!(touched, 1, "仍应触及该体");
    assert_eq!(
        bits(w.bodies.force[b]),
        (0, 0, 0),
        "零场 + 静止体 ⇒ force 逐位为零"
    );
    assert_eq!(bits(w.bodies.torque[b]), (0, 0, 0), "torque 逐位为零");
    let (pts, tris, _) = sheet();
    let mut sc = ClothSheet::new(pts, tris, 1000.0, 0.01, Stiffness::Standard);
    let before = sc.vel.to_vec();
    quiet.apply_cloth(&mut sc, DT, CD);
    for i in 0..sc.pos.len() {
        assert_eq!(bits(sc.vel[i]), bits(before[i]), "零场布顶点 {i} 不应动");
    }
}

/// 判据 16：形状覆盖 —— 体积与迎风投影面积。
#[test]
fn shape_area_and_volume_coverage() {
    let sphere = Shape::Sphere { radius: RADIUS };
    assert!((volume_of(sphere).unwrap_or(0.0) - volume()).abs() < 1e-12);
    assert!((projected_area(sphere, Quat::IDENTITY, Vec3::X).unwrap_or(0.0) - area()).abs() < 1e-9);
    let cube = Shape::Box {
        half: Vec3::splat(RADIUS),
    };
    assert!((volume_of(cube).unwrap_or(0.0) - 8.0 * RADIUS.powi(3)).abs() < 1e-12);
    let face = projected_area(cube, Quat::IDENTITY, Vec3::X).unwrap_or(0.0);
    assert!(
        (face - 4.0 * RADIUS * RADIUS).abs() < 1e-9,
        "正对一面 = 4a²"
    );
    let diag = Vec3::new(1.0, 1.0, 1.0).normalize();
    let slant = projected_area(cube, Quat::IDENTITY, diag).unwrap_or(0.0);
    assert!(
        (slant - 12.0 * RADIUS * RADIUS / 1.732_050_8).abs() < 1e-6,
        "斜向 = 4√3·a²"
    );
    let cyl = Shape::Cylinder {
        half_height: RADIUS,
        radius: RADIUS,
    };
    assert!((volume_of(cyl).unwrap_or(0.0) - 2.0 * PI * RADIUS.powi(3)).abs() < 1e-12);
    let side = projected_area(cyl, Quat::IDENTITY, Vec3::X).unwrap_or(0.0);
    assert!(
        (side - 4.0 * RADIUS * RADIUS).abs() < 1e-9,
        "圆柱侧向投影 = 4a²"
    );
    let cap = Shape::Capsule {
        half_height: RADIUS,
        radius: RADIUS,
    };
    assert!(
        volume_of(cap).unwrap_or(0.0) > volume_of(cyl).unwrap_or(0.0),
        "胶囊比圆柱多两半球"
    );
    let cone = Shape::Cone {
        half_height: 0.05,
        radius: 0.05,
    };
    assert!(volume_of(cone).is_none(), "圆锥跳过");
    assert!(
        projected_area(cone, Quat::IDENTITY, Vec3::X).is_none(),
        "圆锥跳过"
    );
}
