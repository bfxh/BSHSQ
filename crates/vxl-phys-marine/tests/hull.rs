//! **W4.2 船体湿表面压强采样判据**（`vxl_phys_marine::wave::StokesWave::apply_bodies`）。
//!
//! 判据（全部 `BodySet` 直接立盒体、`apply_bodies` 逐项对照）：
//! 1. **阿基米德（全浸没静水）**：`A = 0`、盒体全浸 ⇒ 合力 `F_y = ρ·g·V`（中点求积对线性压强精确）、
//!    `F_x = F_z = 0`、力矩 ≈ 0；
//! 2. **半浸没静水**：盒心在静水面 ⇒ 浮力恰好一半体积重（`n = 4` 的 y 网格对称）、力矩 ≈ 0；
//! 3. **全出水**：`p < 0` 处不施力（水不抗拉）⇒ 力与力矩逐位为 0；
//! 4. **力矩符号跟波面斜率走**：`slope > 0` 的相位 ⇒ `τ_z > 0`；`slope < 0` ⇒ `τ_z < 0`；
//! 5. **`dt / h_sub` 口径**：`scale = dt / h_sub`（同 W4.1 `Tornado::apply_bodies`）；`dt ≤ 0` /
//!    `h_sub ≤ 0` / `samples == 0` / 空集合 / 非盒形 / 休眠 / 静态 ⇒ 不触碰；写的是 `+=`（累加）；
//! 6. **确定性**：同输入两次 ⇒ 力与力矩位模式逐位相同。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()` / glob `use`（新文件零基线）。
use vxl_phys_core::{BodySet, Quat, Shape, Vec3};
use vxl_phys_marine::wave::StokesWave;

const G: f32 = 9.81;
const RHO: f32 = 1000.0;
const DT: f32 = 1.0 / 60.0;
/// 夹具盒：0.2 m × 0.1 m × 1.0 m（半长 0.1 / 0.05 / 0.5），体积 0.02 m³。
const HALF: Vec3 = Vec3::new(0.1, 0.05, 0.5);

fn still_water() -> Option<StokesWave> {
    StokesWave::new(0.0, 0.15, G, RHO)
}

/// 主判据波（同 `tests/wave.rs`）：`k = 0.15`、`A = 2.0` ⇒ `ε = 0.3`。
fn main_wave() -> Option<StokesWave> {
    StokesWave::new(2.0, 0.15, G, RHO)
}

fn box_body(half: Vec3, pos: Vec3, density: f32) -> BodySet {
    let mut b = BodySet::new();
    b.push_dynamic(Shape::Box { half }, pos, Quat::IDENTITY, density);
    b
}

#[test]
fn archimedes_fully_submerged_in_still_water() -> Result<(), String> {
    let w = still_water().ok_or_else(|| "静水波应当构造成功".to_string())?;
    let mut b = box_body(HALF, Vec3::new(0.0, -0.5, 0.0), 1000.0);
    let touched = w.apply_bodies(&mut b, 0.0, DT, DT, 4);
    assert_eq!(touched, 1, "应触及 1 个体");
    let vol = 0.2 * 0.1 * 1.0;
    let want = RHO * G * vol;
    assert!(
        (b.force[0].y - want).abs() <= 0.05,
        "全浸浮力应为 ρgV = {want} N，实测 {}",
        b.force[0].y
    );
    assert!(b.force[0].x.abs() <= 1.0e-3, "F_x 应为 0：{}", b.force[0].x);
    assert!(b.force[0].z.abs() <= 1.0e-3, "F_z 应为 0：{}", b.force[0].z);
    assert!(
        b.torque[0].length() <= 1.0e-2,
        "居中盒的力矩应 ≈ 0：{:?}",
        b.torque[0]
    );
    Ok(())
}

#[test]
fn half_submerged_gives_half_displacement_and_zero_torque() -> Result<(), String> {
    let w = still_water().ok_or_else(|| "静水波应当构造成功".to_string())?;
    // 盒心在静水面 y = 0 ⇒ 恰好半浸（density 500 的平衡吃水 = 半高）。
    let mut b = box_body(HALF, Vec3::ZERO, 500.0);
    let touched = w.apply_bodies(&mut b, 0.0, DT, DT, 4);
    assert_eq!(touched, 1, "应触及 1 个体");
    let half_weight = 0.5 * RHO * G * 0.02;
    assert!(
        (b.force[0].y - half_weight).abs() <= 0.05,
        "半浸浮力应为 ½ρgV = {half_weight} N，实测 {}",
        b.force[0].y
    );
    assert!(b.force[0].x.abs() <= 1.0e-3, "F_x 应为 0：{}", b.force[0].x);
    assert!(b.force[0].z.abs() <= 1.0e-3, "F_z 应为 0：{}", b.force[0].z);
    assert!(
        b.torque[0].length() <= 1.0e-2,
        "对称半浸的力矩应 ≈ 0：{:?}",
        b.torque[0]
    );
    Ok(())
}

#[test]
fn fully_above_water_gets_no_force() -> Result<(), String> {
    let w = still_water().ok_or_else(|| "静水波应当构造成功".to_string())?;
    let mut b = box_body(HALF, Vec3::new(0.0, 0.5, 0.0), 500.0);
    let touched = w.apply_bodies(&mut b, 0.0, DT, DT, 4);
    assert_eq!(touched, 1, "体被检查过（返回触及数含零力体）");
    assert_eq!(b.force[0], Vec3::ZERO, "全出水不应受力");
    assert_eq!(b.torque[0], Vec3::ZERO, "全出水不应受力矩");
    Ok(())
}

#[test]
fn torque_sign_follows_wave_slope() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "主判据波应当构造成功".to_string())?;
    let k = w.wave_number();
    // θ = −π/2：sinθ = −1、cosθ = 0 ⇒ slope = +kA > 0（波面沿 +x 升高）。
    let x_pos = -core::f32::consts::FRAC_PI_2 / k;
    let eta_pos = w.elevation(x_pos, 0.0);
    let slope_pos = w.slope(x_pos, 0.0);
    assert!(slope_pos > 0.0, "夹具相位应 slope > 0：{slope_pos}");
    let mut b = box_body(HALF, Vec3::new(x_pos, eta_pos, 0.0), 500.0);
    let _ = w.apply_bodies(&mut b, 0.0, DT, DT, 8);
    assert!(
        b.torque[0].z > 0.0,
        "slope > 0 时 τ_z 应 > 0，实测 {}",
        b.torque[0].z
    );
    // θ = +π/2 ⇒ slope < 0（波面沿 +x 降低）。
    let x_neg = core::f32::consts::FRAC_PI_2 / k;
    let eta_neg = w.elevation(x_neg, 0.0);
    let slope_neg = w.slope(x_neg, 0.0);
    assert!(slope_neg < 0.0, "夹具相位应 slope < 0：{slope_neg}");
    let mut c = box_body(HALF, Vec3::new(x_neg, eta_neg, 0.0), 500.0);
    let _ = w.apply_bodies(&mut c, 0.0, DT, DT, 8);
    assert!(
        c.torque[0].z < 0.0,
        "slope < 0 时 τ_z 应 < 0，实测 {}",
        c.torque[0].z
    );
    Ok(())
}

#[test]
fn dt_over_h_sub_scaling_and_noop_guards() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "主判据波应当构造成功".to_string())?;
    let pos = Vec3::new(0.0, 0.0, 0.0);
    // 基准：scale = 1（dt = h_sub）。
    let mut a = box_body(HALF, pos, 500.0);
    let _ = w.apply_bodies(&mut a, 0.0, 1.0, 1.0, 4);
    // 双倍 dt ⇒ 力与力矩翻倍（整 tick 冲量 ÷ h_sub 的口径）。
    let mut b = box_body(HALF, pos, 500.0);
    let _ = w.apply_bodies(&mut b, 0.0, 2.0, 1.0, 4);
    assert!(
        (b.force[0].y - 2.0 * a.force[0].y).abs() <= 1.0e-3 * a.force[0].y.abs(),
        "dt 翻倍 ⇒ 力翻倍：{} vs 2×{}",
        b.force[0].y,
        a.force[0].y
    );
    assert!(
        (b.torque[0].z - 2.0 * a.torque[0].z).abs() <= 1.0e-3 * a.torque[0].z.abs().max(1.0),
        "dt 翻倍 ⇒ 力矩翻倍"
    );
    // 累加（+=）：预置一个力，调用后应为其和。
    let mut c = box_body(HALF, pos, 500.0);
    let pre = Vec3::new(1.0, 2.0, 3.0);
    c.force[0] = pre;
    let _ = w.apply_bodies(&mut c, 0.0, 1.0, 1.0, 4);
    assert!(
        (c.force[0].y - (pre.y + a.force[0].y)).abs() <= 1.0e-3,
        "force 应为 +=：{}",
        c.force[0].y
    );
    // 退化输入：全 0 返回且不触碰。
    let mut d = box_body(HALF, pos, 500.0);
    assert_eq!(w.apply_bodies(&mut d, 0.0, 0.0, 1.0, 4), 0, "dt = 0 应空转");
    assert_eq!(
        w.apply_bodies(&mut d, 0.0, 1.0, 0.0, 4),
        0,
        "h_sub = 0 应空转"
    );
    assert_eq!(
        w.apply_bodies(&mut d, 0.0, 1.0, 1.0, 0),
        0,
        "samples = 0 应空转"
    );
    assert_eq!(d.force[0], Vec3::ZERO, "空转不应写力");
    assert_eq!(d.torque[0], Vec3::ZERO, "空转不应写力矩");
    // 空集合 / 非盒形 / 休眠 / 静态 ⇒ 不触碰。
    let mut empty = BodySet::new();
    assert_eq!(
        w.apply_bodies(&mut empty, 0.0, 1.0, 1.0, 4),
        0,
        "空集合应空转"
    );
    let mut sph = BodySet::new();
    sph.push_dynamic(
        Shape::Sphere { radius: 0.1 },
        Vec3::ZERO,
        Quat::IDENTITY,
        500.0,
    );
    assert_eq!(w.apply_bodies(&mut sph, 0.0, 1.0, 1.0, 4), 0, "球应跳过");
    assert_eq!(sph.force[0], Vec3::ZERO, "球不应写力");
    let mut sleepy = box_body(HALF, pos, 500.0);
    sleepy.awake[0] = false;
    assert_eq!(
        w.apply_bodies(&mut sleepy, 0.0, 1.0, 1.0, 4),
        0,
        "休眠应跳过"
    );
    let mut stat = BodySet::new();
    stat.push_static(Shape::Box { half: HALF }, pos, Quat::IDENTITY);
    assert_eq!(w.apply_bodies(&mut stat, 0.0, 1.0, 1.0, 4), 0, "静态应跳过");
    Ok(())
}

#[test]
fn same_call_gives_identical_bits() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "主判据波应当构造成功".to_string())?;
    let pos = Vec3::new(0.3, -0.1, 0.2);
    let mut a = box_body(HALF, pos, 500.0);
    let mut b = box_body(HALF, pos, 500.0);
    let _ = w.apply_bodies(&mut a, 0.4, DT, DT, 8);
    let _ = w.apply_bodies(&mut b, 0.4, DT, DT, 8);
    let fa = [a.force[0].x, a.force[0].y, a.force[0].z];
    let fb = [b.force[0].x, b.force[0].y, b.force[0].z];
    let ta = [a.torque[0].x, a.torque[0].y, a.torque[0].z];
    let tb = [b.torque[0].x, b.torque[0].y, b.torque[0].z];
    for i in 0..3 {
        assert_eq!(
            fa[i].to_bits(),
            fb[i].to_bits(),
            "force 第 {i} 分量位模式应相同"
        );
        assert_eq!(
            ta[i].to_bits(),
            tb[i].to_bits(),
            "torque 第 {i} 分量位模式应相同"
        );
    }
    Ok(())
}
