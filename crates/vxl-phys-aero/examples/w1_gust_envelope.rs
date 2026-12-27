//! **W1.1 时变风（阵风）金样** —— 静止平板在正弦阵风下的**力矩包络**（`docs/WEATHER-ROADMAP.md` §1）。
//!
//! 判据（正文那条）：`τ(t)` 的峰/谷与解析包络 `½·ρ·Cd·A_face·(Σr_y)·(U±A)²` 差 **≤ 5%**。
//! 冻结读数走 **`f32` 位模式**（口径同 `m4_cantilever` / `m6_float_sail`：十进制往返对 7 位
//! 有效数字会失真），所以本 example 同时钉住两件事——
//! ① 数值本身没漂（位级），② 数值与解析式相符（±5%，防"位级一致但公式错了"）。
//!
//! 几何：板在 `y ∈ [0,1]`、`z ∈ [−0.5,0.5]`，法线 +X（⊥ 风 ⇒ 升力项精确短路），
//! 两三角面各 0.5 m²、面心 `r_y = 2/3 与 1/3` ⇒ `|τ_z| = ½ρCd·0.5·1.0·w²`。
//!
//! 运行：`cargo run --release -q -p vxl-phys-aero --example w1_gust_envelope`
use vxl_phys_aero::{face_force_tri, AeroConfig, AeroState, WindGust};
use vxl_phys_core::Vec3;

const RHO: f32 = 1.225;
const CD: f32 = 1.0;
const LIFT_SLOPE: f32 = 5.0;
const BASE: f32 = 8.0;
const AMP: f32 = 3.0;
const PERIOD: f32 = 12.0;
const SAMPLES: u32 = 4096;
const TOL: f32 = 0.05;

const PLATE: [(Vec3, Vec3, Vec3); 2] = [
    (
        Vec3::new(0.0, 0.0, -0.5),
        Vec3::new(0.0, 1.0, -0.5),
        Vec3::new(0.0, 1.0, 0.5),
    ),
    (
        Vec3::new(0.0, 0.0, -0.5),
        Vec3::new(0.0, 1.0, 0.5),
        Vec3::new(0.0, 0.0, 0.5),
    ),
];

fn air() -> AeroState {
    AeroState::new(AeroConfig {
        air_density: RHO,
        drag_coefficient: CD,
        lift_slope: LIFT_SLOPE,
        wind: [BASE, 0.0, 0.0],
        air_mass: 0.0,
        pressure_coefficient: 0.0, // W1.3 法向风压：关
    })
}

fn torque_at(st: &AeroState, gust: Option<WindGust>, t: f32) -> Vec3 {
    let mut tau = Vec3::ZERO;
    for (a, b, c) in PLATE {
        let r = (a + b + c) * (1.0 / 3.0);
        let w = st.wind_at_time(r, t, gust);
        let f = match face_force_tri(a, b, c, Vec3::ZERO, w, &st.cfg) {
            Some(f) => f,
            None => Vec3::ZERO,
        };
        tau += r.cross(f);
    }
    tau
}

/// 一个周期的力矩幅值包络（峰、谷、峰时刻）。
struct Env {
    peak: f32,
    trough: f32,
    t_peak: f32,
}

fn envelope(st: &AeroState, gust: Option<WindGust>) -> Env {
    let mut e = Env {
        peak: f32::NEG_INFINITY,
        trough: f32::INFINITY,
        t_peak: 0.0,
    };
    let mut i = 0u32;
    while i <= SAMPLES {
        let t = PERIOD * i as f32 / SAMPLES as f32;
        let m = torque_at(st, gust, t).length();
        if m > e.peak {
            e.peak = m;
            e.t_peak = t;
        }
        if m < e.trough {
            e.trough = m;
        }
        i += 1;
    }
    e
}

const fn analytic(speed: f32) -> f32 {
    0.5 * RHO * CD * 0.5 * 1.0 * speed * speed
}

/// 冻结读数（`f32` 位模式）。真值来源：`SAMPLES = 4096` 的实测，两次独立运行逐位相同。
struct Frozen {
    peak: u32,
    trough: u32,
    t_peak: u32,
    calm: u32,
}

fn frozen() -> Frozen {
    Frozen {
        peak: 0x4214_399a,   // 37.056251526 = ½ρCd·0.5·1.0·(8+3)²（1 ULP 内）
        trough: 0x40f5_0001, // 7.656250477 = ½ρCd·0.5·1.0·(8−3)²
        t_peak: 0x4040_0000, // 3.0 = T/4（sin 峰）
        calm: 0x419c_ccce,   // 19.600002 = 关阵风的常量力矩（对照，不是判据的那一支）
    }
}

fn main() {
    let st = air();
    let gust = Some(WindGust::sine(AMP, PERIOD, 0.0));
    let e = envelope(&st, gust);
    let calm = envelope(&st, None);
    println!(
        "  [阵风 U={BASE} A={AMP} T={PERIOD}] τ 峰={:.9} @ t={:.9}  谷={:.9}",
        e.peak, e.t_peak, e.trough
    );
    println!(
        "  [解析包络        ] 峰={:.9}  谷={:.9}",
        analytic(BASE + AMP),
        analytic(BASE - AMP)
    );
    println!(
        "  [关阵风对照      ] τ={}（常量，应为 ½ρCd·0.5·U²={:.9}）",
        calm.peak,
        analytic(BASE)
    );
    let ep = (e.peak - analytic(BASE + AMP)).abs() / analytic(BASE + AMP);
    let et = (e.trough - analytic(BASE - AMP)).abs() / analytic(BASE - AMP);
    let f = frozen();
    let ok = e.peak.to_bits() == f.peak
        && e.trough.to_bits() == f.trough
        && e.t_peak.to_bits() == f.t_peak
        && calm.peak.to_bits() == f.calm
        && ep <= TOL
        && et <= TOL;
    if !ok {
        eprintln!(
            "❌ 金样基线 FAIL（w1_gust_envelope / {SAMPLES} 采样）\n   \
             期望 peak=0x{peak:08x} trough=0x{trough:08x} t_peak=0x{tp:08x} calm=0x{calm:08x} \
             且包络误差 ≤{tol:.2}\n   \
             实测 peak=0x{gp:08x} trough=0x{gt:08x} t_peak=0x{gtp:08x} calm=0x{gc:08x} \
             误差 peak={ep:.6} trough={et:.6}",
            peak = f.peak,
            trough = f.trough,
            tp = f.t_peak,
            calm = f.calm,
            tol = TOL,
            gp = e.peak.to_bits(),
            gt = e.trough.to_bits(),
            gtp = e.t_peak.to_bits(),
            gc = calm.peak.to_bits(),
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w1_gust_envelope / {SAMPLES} 采样，误差 {ep:.6}/{et:.6}）");
}
