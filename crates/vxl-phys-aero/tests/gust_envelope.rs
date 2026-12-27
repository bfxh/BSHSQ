//! **W1.1 时变风场（阵风）** 的判据（`docs/WEATHER-ROADMAP.md` §1 风场 + §5 每项都要有的测试）。
//!
//! 判据链：
//! ① **默认档逐位不变**：`gust = None` 与 `WindGust::OFF` ⇒ `wind_at_time` 与 `wind_at` 同比特；
//! ② **包络对拍**（W1.1 正文判据）：静止平板在正弦阵风下的**力矩**时间序列，其峰值/谷值
//!    与解析包络 `½·ρ·Cd·A·(U±A)²`（关于体原点的力臂已折进 `A_eq`）一致，**±5%**；
//! ③ **反证**：同一条 ±5% 判据喂给"关掉阵风"的那条序列必须**红**（>5%）——门只证明它跑到的那一支；
//! ④ **确定性**：同一 `(seed, t)` 双跑逐位一致；换 seed 换波形、不换统计量；
//! ⑤ **只改幅值不改风向**：阵风不许把风拧出基准方向。
//!
//! 平板口径：法线 +X（⊥ 风 ⇒ `face_force_with_lift` 的升力项精确短路 ⇒ 纯阻力可对拍），
//! 板在 `y ∈ [0, 1]`、`z ∈ [−0.5, 0.5]`，两个三角面各 0.5 m²，面心 `r_y = 2/3 与 1/3`
//! （合计 1.0 m）⇒ `|τ_z| = ½·ρ·Cd·A_face·(Σr_y)·w²`。风沿 X ⇒ `τ_x = τ_y = 0`。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()`（新文件零基线）。
use vxl_phys_aero::{face_force_tri, AeroConfig, AeroState, WindGust};
use vxl_phys_core::Vec3;

const RHO: f32 = 1.225;
const CD: f32 = 1.0;
/// 每个三角面的面积（整板 1 m² = 2 面）。
const FACE_AREA: f32 = 0.5;
/// 两个面心的 y 之和（力臂合计，m）：`2/3 + 1/3`。
const LEVER_SUM: f32 = 1.0;
const BASE: f32 = 8.0;
const AMP: f32 = 3.0;
const PERIOD: f32 = 12.0;
const SAMPLES: u32 = 4096;
const TOL: f32 = 0.05;

const fn v(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// 逐位比较用的比特组（`Vec3` 只实现 `PartialEq`，浮点相等判据一律走比特）。
fn bits(p: Vec3) -> (u32, u32, u32) {
    (p.x.to_bits(), p.y.to_bits(), p.z.to_bits())
}

/// 平板两个三角面（环绕序使法线为 +X）。
const PLATE: [(Vec3, Vec3, Vec3); 2] = [
    (v(0.0, 0.0, -0.5), v(0.0, 1.0, -0.5), v(0.0, 1.0, 0.5)),
    (v(0.0, 0.0, -0.5), v(0.0, 1.0, 0.5), v(0.0, 0.0, 0.5)),
];

fn air() -> AeroState {
    AeroState::new(AeroConfig {
        air_density: RHO,
        drag_coefficient: CD,
        lift_slope: 5.0,
        wind: [BASE, 0.0, 0.0],
        air_mass: 0.0,
        pressure_coefficient: 0.0, // W1.3 法向风压：关
    })
}

/// 静止平板在时刻 `t` 受到的合力矩（关于体原点）。
fn torque_at(st: &AeroState, gust: Option<WindGust>, t: f32) -> Vec3 {
    let mut tau = Vec3::ZERO;
    for (a, b, c) in PLATE {
        let r = (a + b + c) * (1.0 / 3.0); // 面心 = 力作用点（三角面质心）
        let w = st.wind_at_time(r, t, gust);
        let f = match face_force_tri(a, b, c, Vec3::ZERO, w, &st.cfg) {
            Some(f) => f,
            None => Vec3::ZERO,
        };
        tau += r.cross(f);
    }
    tau
}

/// 力矩幅值在一个周期内的包络（峰、谷、峰出现的时刻）。
struct Envelope {
    peak: f32,
    trough: f32,
    t_peak: f32,
}

fn envelope(st: &AeroState, gust: Option<WindGust>) -> Envelope {
    let mut env = Envelope {
        peak: f32::NEG_INFINITY,
        trough: f32::INFINITY,
        t_peak: 0.0,
    };
    let mut i = 0u32;
    while i <= SAMPLES {
        let t = PERIOD * i as f32 / SAMPLES as f32;
        let m = torque_at(st, gust, t).length();
        if m > env.peak {
            env.peak = m;
            env.t_peak = t;
        }
        if m < env.trough {
            env.trough = m;
        }
        i += 1;
    }
    env
}

/// 解析包络：`τ(w) = ½ρCd·A_face·(Σr_y)·w²`（本几何下力矩只在 Z 上）。
const fn analytic(speed: f32) -> f32 {
    0.5 * RHO * CD * FACE_AREA * LEVER_SUM * speed * speed
}

#[test]
fn gust_off_is_bit_identical_to_the_steady_wind() {
    let st = air();
    let pts = [v(0.0, 0.0, 0.0), v(0.5, 1.25, -3.0), v(-2.0, 0.0, 9.5)];
    for t in [0.0f32, 1.7, 6.0, 11.99, 12.0, 37.25] {
        for p in pts {
            assert_eq!(
                bits(st.wind_at_time(p, t, None)),
                bits(st.wind_at(p)),
                "gust=None 必须逐位等于 wind_at（t={t}）"
            );
            assert_eq!(
                bits(st.wind_at_time(p, t, Some(WindGust::OFF))),
                bits(st.wind_at(p)),
                "WindGust::OFF 必须逐位等于 wind_at（t={t}）"
            );
        }
    }
    // 关掉阵风 ⇒ 力矩是一条水平线（没有包络可言）
    let a = torque_at(&st, None, 0.0);
    for t in [1.7f32, 6.0, 11.99, 37.25] {
        let b = torque_at(&st, None, t);
        assert_eq!(bits(b), bits(a), "常量风下的力矩不许随 t 变（t={t}）");
    }
}

/// W1.1 正文判据：包络幅度 ±5%。
#[test]
fn stationary_plate_moment_matches_the_analytic_envelope() {
    let st = air();
    let gust = Some(WindGust::sine(AMP, PERIOD, 0.0));
    let env = envelope(&st, gust);
    let want_peak = analytic(BASE + AMP);
    let want_trough = analytic(BASE - AMP);
    let ep = (env.peak - want_peak).abs() / want_peak;
    let et = (env.trough - want_trough).abs() / want_trough;
    assert!(
        ep < TOL,
        "峰值包络应 = ½ρCdA(U+A)²={want_peak}，实测 {}（rel={ep:.4}）",
        env.peak
    );
    assert!(
        et < TOL,
        "谷值包络应 = ½ρCdA(U−A)²={want_trough}，实测 {}（rel={et:.4}）",
        env.trough
    );
    // 相位也对得上：sin 峰在 t = T/4
    let dt = (env.t_peak - PERIOD * 0.25).abs();
    assert!(
        dt <= PERIOD / SAMPLES as f32,
        "峰应在 t=T/4，实测 t={}",
        env.t_peak
    );
    // 力矩只在 Z 上（风沿 X、板在 Y–Z 面）⇒ 分量口径没跑偏
    let tau = torque_at(&st, gust, PERIOD * 0.25);
    assert!(
        tau.x.abs() < 1e-3 * tau.length(),
        "τ_x 应为 0，实测 {:?}",
        tau
    );
    assert!(
        tau.y.abs() < 1e-3 * tau.length(),
        "τ_y 应为 0（两面 rz 相消），实测 {:?}",
        tau
    );
}

/// 反证（§5.2）：把阵风关掉，同一条 ±5% 判据必须**红**——否则这条判据什么都没测。
#[test]
fn turning_the_gust_off_breaks_the_envelope_criterion() {
    let st = air();
    let calm = envelope(&st, None);
    let want_peak = analytic(BASE + AMP);
    let rel = (calm.peak - want_peak).abs() / want_peak;
    assert!(
        rel > TOL,
        "关掉阵风后力矩是常量 ½ρCdAU²={}，与 (U+A)² 包络差应 >{:.0}%，实测 rel={rel:.4} ⇒ 判据没在测东西",
        calm.peak,
        TOL * 100.0
    );
}

/// 确定性（§0.2）：同参数双跑逐位一致；换 seed 换波形、不换幅值上界。
#[test]
fn pink_gust_is_deterministic_and_seed_sensitive() {
    let a = WindGust::pink(2.0, 1.0, 4, 0x5EED);
    let b = WindGust::pink(2.0, 1.0, 4, 0x0DDD);
    let mut run1 = Vec::new();
    let mut run2 = Vec::new();
    let mut i = 0u32;
    while i < 512 {
        let t = i as f32 * 0.37;
        run1.push(a.speed_delta_at(t).to_bits());
        run2.push(a.speed_delta_at(t).to_bits());
        i += 1;
    }
    assert_eq!(run1, run2, "同一 (seed, t) 必须逐位复现");
    let spread1: Vec<f32> = run1.iter().map(|b2| f32::from_bits(*b2)).collect();
    let lo = spread1.iter().copied().fold(f32::INFINITY, f32::min);
    let hi = spread1.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    assert!(hi - lo > 0.5, "1/f 噪声得真的在动，否则是常数：{lo}..{hi}");
    assert!(
        hi <= 2.001 && lo >= -2.001,
        "幅值应被 pink_amp 界住，实测 {lo}..{hi}"
    );
    let mut differs = 0usize;
    for (i, &want) in run1.iter().enumerate() {
        let t = i as f32 * 0.37;
        if b.speed_delta_at(t).to_bits() != want {
            differs += 1;
        }
    }
    assert!(
        differs > 400,
        "换 seed 应换波形，实测 {differs}/512 个点不同"
    );
}

/// 只改幅值不改风向（⑤）：`base` 沿 X，阵风不许在 Y/Z 上无中生有。
#[test]
fn gust_scales_the_speed_without_turning_the_wind() {
    let g = WindGust {
        sine_amp: 6.0,
        period_s: 5.0,
        phase: 0.7,
        pink_amp: 1.0,
        octaves: 5,
        base_cell_s: 0.5,
        seed: 99,
    };
    let base = v(BASE, 0.0, 0.0);
    let mut i = 0u32;
    while i < 256 {
        let t = i as f32 * 0.11;
        let w = g.wind_at(base, t);
        assert_eq!((w.y, w.z), (0.0, 0.0), "风向被拧动了（t={t}）：{w:?}");
        assert!(w.x >= 0.0, "幅值钳到 ≥0，不许反号：{w:?}");
        assert!(w.cross(base).length() < 1e-6, "方向必须平行于基准风：{w:?}");
        i += 1;
    }
}
