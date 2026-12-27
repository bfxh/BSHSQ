//! **W4.2 波列模型（`vxl_phys_marine::wave`）判据**（纯模型层；门面端到端金样另立）。
//!
//! 判据（每一条都对着 Lean 验证锚点 `D:/KF/BSHSQ-lean` 的结论）：
//! 1. `sin_cos` 多项式 vs `f32::sin/cos` 全量程（`|x| ≤ 50`）误差 ≤ 3e-5，且 `s² + c² = 1` 到 5e-7；
//! 2. `poly_exp` vs `f32::exp`（`|x| ≤ 0.3`）相对误差 ≤ 3e-6，`poly_exp(0) == 1`；
//! 3. 色散 `ω² = g·k` 与非法输入拒绝（负振幅 / 零波数 / 非正 g、ρ / 非有限）；
//! 4. 自由面：波峰 `η(0,0) = A + ½kA²`、波谷 `η(π/k,0) = −A + ½kA²`；
//! 5. 斜率 `slope` 与 `elevation` 的中心差分一致（`h = 1e-3`，绝对差 ≤ 2e-3）；
//! 6. 线性极限（ε = 0.003）：`max|slope|/(kA) ≈ 1`（±1e-3）；
//! 7. **主判据（ε = 3/10）**：`max|slope|/(kA) ∈ [1.136, 1.137]`（Lean 见证 1.13649）且
//!    `|max/(kA) − 1| < 0.2`（「与线性理论差 < 20%」成立）；
//! 8. Bernoulli 压强：`y = 0` 处 `p = ρg(Ac − ½kA²)`；自由面 `y = η` 处 `|p| ≤ 0.08·ρgA`
//!    （Lean `corrected_pressure_surface_third_order`：到二阶为 0）；`A = 0` 退化为静水 `−ρg·y`；
//! 9. 同输入两次 ⇒ 位模式逐位相同。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()` / glob `use`（新文件零基线）。
use vxl_phys_marine::wave::{poly_exp, sin_cos, StokesWave};

const G: f32 = 9.81;
const RHO: f32 = 1000.0;

/// 主判据波：`k = 0.15`（λ ≈ 41.9 m）、`A = 2.0` ⇒ 波陡 `ε = k·A = 0.3`。
fn main_wave() -> Option<StokesWave> {
    StokesWave::new(2.0, 0.15, G, RHO)
}

#[test]
fn sin_cos_poly_matches_libm_and_unit_circle() {
    let n = 4000usize;
    let (mut max_err, mut max_id) = (0.0f32, 0.0f32);
    for i in 0..=n {
        let x = -50.0 + 100.0 * (i as f32) / (n as f32);
        let (s, c) = sin_cos(x);
        let es = (s - x.sin()).abs();
        let ec = (c - x.cos()).abs();
        if es > max_err {
            max_err = es;
        }
        if ec > max_err {
            max_err = ec;
        }
        let id = (s * s + c * c - 1.0).abs();
        if id > max_id {
            max_id = id;
        }
    }
    assert!(max_err <= 3.0e-5, "sin_cos 最大误差 {max_err:e} > 3e-5");
    assert!(max_id <= 5.0e-7, "s²+c²−1 最大误差 {max_id:e} > 5e-7");
    assert_eq!(sin_cos(0.0), (0.0, 1.0), "sin_cos(0) 应为精确的 (0, 1)");
}

#[test]
fn poly_exp_matches_exp_within_domain() {
    let n = 600usize;
    let mut max_rel = 0.0f32;
    for i in 0..=n {
        let x = -0.3 + 0.6 * (i as f32) / (n as f32);
        let rel = ((poly_exp(x) - x.exp()) / x.exp()).abs();
        if rel > max_rel {
            max_rel = rel;
        }
    }
    assert!(
        max_rel <= 3.0e-6,
        "poly_exp 最大相对误差 {max_rel:e} > 3e-6"
    );
    assert_eq!(poly_exp(0.0), 1.0, "poly_exp(0) 应为精确的 1");
}

#[test]
fn dispersion_relation_and_input_validation() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let w2 = w.omega() * w.omega();
    let gk = G * w.wave_number();
    assert!((w2 - gk).abs() <= 1.0e-5 * gk, "色散 ω²={w2} vs g·k={gk}");
    assert!((w.steepness() - 0.3).abs() <= 1.0e-6, "波陡应恰为 0.3");
    // 非法输入一律 None。
    assert!(StokesWave::new(-1.0, 0.15, G, RHO).is_none(), "负振幅应拒");
    assert!(StokesWave::new(2.0, 0.0, G, RHO).is_none(), "零波数应拒");
    assert!(StokesWave::new(2.0, 0.15, 0.0, RHO).is_none(), "零重力应拒");
    assert!(StokesWave::new(2.0, 0.15, G, -1.0).is_none(), "负密度应拒");
    assert!(
        StokesWave::new(f32::NAN, 0.15, G, RHO).is_none(),
        "NaN 应拒"
    );
    assert!(
        StokesWave::new(2.0, f32::INFINITY, G, RHO).is_none(),
        "∞ 波数应拒"
    );
    Ok(())
}

#[test]
fn elevation_crest_and_trough() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let a = 2.0f32;
    let k = 0.15f32;
    let second = 0.5 * k * a * a; // ½·k·A²
    assert!(
        (w.elevation(0.0, 0.0) - (a + second)).abs() <= 1.0e-4,
        "波峰 η(0,0) 应为 A + ½kA² = {}，实测 {}",
        a + second,
        w.elevation(0.0, 0.0)
    );
    let x_trough = core::f32::consts::PI / k;
    assert!(
        (w.elevation(x_trough, 0.0) - (-a + second)).abs() <= 1.0e-4,
        "波谷 η(π/k,0) 应为 −A + ½kA² = {}，实测 {}",
        -a + second,
        w.elevation(x_trough, 0.0)
    );
    // 时间推进：t = T/2（T = 2π/ω）⇒ 波峰变波谷。
    let t_half = core::f32::consts::PI / w.omega();
    assert!(
        (w.elevation(0.0, t_half) - w.elevation(x_trough, 0.0)).abs() <= 2.0e-3,
        "半周期后应到波谷：{} vs {}",
        w.elevation(0.0, t_half),
        w.elevation(x_trough, 0.0)
    );
    Ok(())
}

#[test]
fn slope_matches_central_difference_of_elevation() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let h = 1.0e-3f32;
    let mut worst = 0.0f32;
    for i in 0..64 {
        let x = 0.4 * (i as f32) * 0.1;
        let t = 0.37 * (i as f32) * 0.05;
        let fd = (w.elevation(x + h, t) - w.elevation(x - h, t)) / (2.0 * h);
        let d = (fd - w.slope(x, t)).abs();
        if d > worst {
            worst = d;
        }
    }
    assert!(worst <= 2.0e-3, "斜率 vs 中心差分最大差 {worst:e} > 2e-3");
    Ok(())
}

#[test]
fn linear_limit_slope_ratio_is_one() -> Result<(), String> {
    // ε = 0.003：Stokes 二阶的非线性偏差 O(ε) 应 ≤ 1e-3。
    let w =
        StokesWave::new(0.02, 0.15, G, RHO).ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let ka = w.wave_number() * w.amplitude();
    let n = 4000usize;
    let mut mx = 0.0f32;
    let lambda = core::f32::consts::TAU / w.wave_number();
    for i in 0..n {
        let x = lambda * (i as f32) / (n as f32);
        let v = w.slope(x, 0.0).abs() / ka;
        if v > mx {
            mx = v;
        }
    }
    assert!(
        (mx - 1.0).abs() <= 1.0e-3,
        "线性极限 max|slope|/(kA) 应 ≈ 1，实测 {mx}"
    );
    Ok(())
}

#[test]
fn steepness_three_tenths_max_slope_matches_lean_bound() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let ka = w.wave_number() * w.amplitude(); // 0.3
    let n = 20000usize;
    let mut mx = 0.0f32;
    let lambda = core::f32::consts::TAU / w.wave_number();
    for i in 0..n {
        let x = lambda * (i as f32) / (n as f32);
        let v = w.slope(x, 0.0).abs() / ka;
        if v > mx {
            mx = v;
        }
    }
    // Lean：ε = 3/10 的最大归一化斜率 = 367952/323761 ≈ 1.13649（见证几乎取等）。
    assert!(
        (1.136..=1.137).contains(&mx),
        "ε=0.3 的 max|slope|/(kA) 应落在 [1.136, 1.137]，实测 {mx}"
    );
    // 「与线性理论差 < 20%」：上界 6/5 由 Lean 主定理保证，这里钉住实际偏差远小于 0.2。
    assert!(
        (mx - 1.0) < 0.2,
        "与线性理论差应 < 20%，实测 {}",
        (mx - 1.0) * 100.0
    );
    Ok(())
}

#[test]
fn pressure_is_bernoulli_consistent_and_vanishes_at_surface() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let a = w.amplitude();
    let k = w.wave_number();
    let rho_g_a = RHO * G * a;

    // y = 0：E = 1 ⇒ p = ρg(A·c − ½kA²)（直接由 sin_cos 算 c 对照）。
    let theta = w.phase(0.7, 0.2);
    let (_, c) = sin_cos(theta);
    let expect0 = RHO * G * (a * c - 0.5 * k * a * a);
    let got0 = w.pressure(0.7, 0.0, 0.2);
    assert!(
        (got0 - expect0).abs() <= 1.0e-2 * rho_g_a,
        "y=0 处压强应为 ρg(Ac − ½kA²)：得 {got0}，期 {expect0}"
    );

    // 自由面 y = η(x,t)：|p| ≤ 0.08·ρgA（到二阶为 0；三阶残差 ≈ 1.5·|c(c²−1)|·ε²·ρgA ≈ 0.052）。
    let lambda = core::f32::consts::TAU / k;
    let mut worst = 0.0f32;
    for i in 0..2000 {
        let x = lambda * (i as f32) / 2000.0;
        let eta = w.elevation(x, 0.0);
        let p = w.pressure(x, eta, 0.0).abs();
        if p > worst {
            worst = p;
        }
    }
    assert!(
        worst <= 0.08 * rho_g_a,
        "自由面处 |p| 应 ≤ 0.08·ρgA，实测 {} vs {}",
        worst,
        0.08 * rho_g_a
    );
    Ok(())
}

#[test]
fn zero_amplitude_is_pure_hydrostatic() -> Result<(), String> {
    let w = StokesWave::new(0.0, 0.15, G, RHO).ok_or_else(|| "零振幅应当合法".to_string())?;
    for (x, y) in [(0.0f32, -1.0f32), (1.3, 0.0), (2.7, 0.5), (-4.0, -0.25)] {
        let p = w.pressure(x, y, 0.3);
        let expect = -RHO * G * y;
        assert!(
            (p - expect).abs() <= 1.0e-3,
            "零振幅应退化为静水：p={p} vs {expect}"
        );
        assert_eq!(w.elevation(x, 0.3), 0.0, "零振幅 η 应为 0");
        assert_eq!(w.slope(x, 0.3), 0.0, "零振幅斜率应为 0");
    }
    Ok(())
}

#[test]
fn same_input_gives_identical_bits() -> Result<(), String> {
    let w = main_wave().ok_or_else(|| "合法参数应当构造成功".to_string())?;
    let (x, y, t) = (1.234_5f32, 0.567_8f32, 2.345_6f32);
    assert_eq!(
        w.elevation(x, t).to_bits(),
        w.elevation(x, t).to_bits(),
        "elevation 两次位模式应相同"
    );
    assert_eq!(
        w.slope(x, t).to_bits(),
        w.slope(x, t).to_bits(),
        "slope 两次位模式应相同"
    );
    assert_eq!(
        w.pressure(x, y, t).to_bits(),
        w.pressure(x, y, t).to_bits(),
        "pressure 两次位模式应相同"
    );
    Ok(())
}
