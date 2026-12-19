//! **W1.2 空间剪切风金样** —— Rankine 涡轨道闭合 + 高度分层剖面（`docs/WEATHER-ROADMAP.md` §1）。
//!
//! 判据（正文那条）：单个粒子在给定涡场里**无阻尼**走满一个解析周期 ⇒ 轨迹闭合误差 **< 1%**。
//! 冻结读数走 **`f32` 位模式**（口径同 `w1_gust_envelope` / `m4_cantilever`：十进制往返对 7 位
//! 有效数字会失真），所以本 example 同时钉住两件事——
//! ① 数值本身没漂（位级），② 数值与解析式相符（< 1%，防"位级一致但公式错了"）。
//!
//! 积分器用**中点法 + f64 累加**（只用 `+ − × ÷ sqrt`，Rust 不做隐式 FMA 融合 ⇒ 跨平台逐位
//! 可复算），因此闭合误差读数里**只有场本身的误差**，不是积分器的误差。
//!
//! 运行：`cargo run --release -q -p vxl-phys-aero --example w12_shear_vortex`
use vxl_phys_aero::shear::{RankineVortex, ShearWind};
use vxl_phys_aero::{AeroConfig, AeroState};
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

const CORE: f32 = 50.0;
const MAX_SPEED: f32 = 20.0;
const RATE: f32 = 0.02;
const REFERENCE: f32 = 100.0;
const WIND: [f32; 3] = [1.0, 0.0, -0.5];
const PROFILE_HEIGHT: f32 = 1000.0;
const STEPS: usize = 4096;
const TOL: f64 = 0.01;

fn air() -> AeroState {
    AeroState::new(AeroConfig {
        wind: WIND,
        ..AeroConfig::default()
    })
}

fn refuse(message: &str) -> ! {
    eprintln!("❌ 金样基线 FAIL（w12_shear_vortex）：{message}");
    std::process::exit(1);
}

fn vortex() -> RankineVortex {
    match RankineVortex::new(Vec3::ZERO, CORE, MAX_SPEED) {
        Some(vortex) => vortex,
        None => refuse("合法涡参数被拒绝"),
    }
}

fn shear_field() -> ShearWind {
    match ShearWind::new(air()).with_shear(Vec3::new(RATE, 0.0, 0.0), REFERENCE) {
        Some(field) => field,
        None => refuse("合法剪切参数被拒绝"),
    }
}

fn sample_velocity(vortex: &RankineVortex, p: [f64; 3]) -> [f64; 3] {
    let u = vortex.velocity_at(Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32));
    [f64::from(u.x), f64::from(u.y), f64::from(u.z)]
}

fn advance(vortex: &RankineVortex, p: [f64; 3], dt: f64) -> [f64; 3] {
    let k1 = sample_velocity(vortex, p);
    let mid = [
        p[0] + 0.5 * dt * k1[0],
        p[1] + 0.5 * dt * k1[1],
        p[2] + 0.5 * dt * k1[2],
    ];
    let k2 = sample_velocity(vortex, mid);
    [p[0] + dt * k2[0], p[1] + dt * k2[1], p[2] + dt * k2[2]]
}

/// 一个解析周期的轨道读数（相对量，量纲 1）。
struct Orbit {
    period: f32,
    closure: f64,
    drift: f64,
    half_x: f64,
    quarter_z: f64,
}

fn orbit(r: f32) -> Orbit {
    let vortex = vortex();
    let period = match vortex.period_s(r) {
        Some(period) => period,
        None => refuse("轨道周期未定义"),
    };
    let radius = f64::from(r);
    let dt = f64::from(period) / STEPS as f64;
    let start = [radius, 3.0, 0.0];
    let mut p = start;
    let mut drift = 0.0f64;
    let mut half = [0.0f64; 3];
    let mut quarter = [0.0f64; 3];
    for index in 0..STEPS {
        p = advance(&vortex, p, dt);
        let now = (p[0] * p[0] + p[2] * p[2]).sqrt();
        drift = drift.max((now - radius).abs() / radius);
        if index + 1 == STEPS / 4 {
            quarter = p;
        }
        if index + 1 == STEPS / 2 {
            half = p;
        }
    }
    Orbit {
        period,
        closure: ((p[0] - start[0]).powi(2) + (p[2] - start[2]).powi(2)).sqrt() / radius,
        drift,
        half_x: half[0] / radius,
        quarter_z: quarter[2] / radius,
    }
}

/// 冻结读数（`f32` 位模式）。真值来源：本 example 的实测，两次独立运行逐位相同。
struct Frozen {
    period_core: u32,
    period_out: u32,
    speed_out: u32,
    profile_x: u32,
    closure_core: u32,
    closure_out: u32,
}

fn frozen() -> Frozen {
    Frozen {
        period_core: 0x417b_53d2,  // 15.707963943 = 2πR/V（核内 r=25，f32 TAU 口径）
        period_out: 0x42b4_f4ac,   // 90.477874756 = 2πr²/(V·R)（核外 r=120）
        speed_out: 0x4105_5555,    // 8.333333015 = V·R/r
        profile_x: 0x4198_0000,    // 19.0 = base 1.0 + 0.02·(1000 − 100)
        closure_core: 0x3655_63db, // 3.179759684e-6（相对 r，限 1%）
        closure_out: 0x3511_7a20,  // 5.419442235e-7（相对 r，限 1%）
    }
}

fn main() {
    let vortex = vortex();
    let inside = orbit(25.0);
    let outside = orbit(120.0);
    let field = shear_field();
    let profile = field.sample(Vec3::new(0.0, PROFILE_HEIGHT, 0.0)).velocity;
    let analytic_profile = WIND[0] + RATE * (PROFILE_HEIGHT - REFERENCE);

    // 关档对照：`ShearWind::new` 不叠任何项 ⇒ 与基准介质档逐位相同。
    let base = air();
    let identity = ShearWind::new(base.clone());
    let probe = Vec3::new(60.0, 250.0, -30.0);
    let identity_bits = identity.sample(probe).velocity.x.to_bits();
    let base_bits = base.sample(probe).velocity.x.to_bits();

    println!(
        "  [涡 R={CORE} V={MAX_SPEED}] 核内 r=25  T={:.9}  闭合={:.9e}  半径漂移={:.9e}  \
         半周期 x/r={:.9}  四分之一 z/r={:.9}",
        inside.period, inside.closure, inside.drift, inside.half_x, inside.quarter_z
    );
    println!(
        "  [                ] 核外 r=120 T={:.9}  闭合={:.9e}  半径漂移={:.9e}  \
         半周期 x/r={:.9}  四分之一 z/r={:.9}",
        outside.period, outside.closure, outside.drift, outside.half_x, outside.quarter_z
    );
    println!(
        "  [解析周期        ] 核内 2πR/V={:.9}  核外 2πr²/(V·R)={:.9}",
        std::f64::consts::TAU * f64::from(CORE) / f64::from(MAX_SPEED),
        std::f64::consts::TAU * 14400.0 / (f64::from(MAX_SPEED) * f64::from(CORE)),
    );
    println!(
        "  [分层剖面 y={PROFILE_HEIGHT}] v_x={:.9}（解析 base+rate·(y−y0)={:.9}）",
        profile.x, analytic_profile
    );
    println!(
        "  [关档对照        ] identity=0x{identity_bits:08x} base=0x{base_bits:08x} \
         is_identity={}",
        identity.is_identity()
    );

    let measured = [
        inside.period.to_bits(),
        outside.period.to_bits(),
        vortex.tangential_speed(120.0).to_bits(),
        profile.x.to_bits(),
        (inside.closure as f32).to_bits(),
        (outside.closure as f32).to_bits(),
    ];
    println!("  [实测位模式      ] {measured:08x?}");

    let f = frozen();
    let expected = [
        f.period_core,
        f.period_out,
        f.speed_out,
        f.profile_x,
        f.closure_core,
        f.closure_out,
    ];
    let profile_error =
        (f64::from(profile.x) - f64::from(analytic_profile)).abs() / f64::from(analytic_profile);
    let ok = measured == expected
        && identity_bits == base_bits
        && identity.is_identity()
        && inside.closure <= TOL
        && outside.closure <= TOL
        && inside.drift <= TOL
        && outside.drift <= TOL
        && inside.half_x <= -1.0 + TOL
        && outside.half_x <= -1.0 + TOL
        && inside.quarter_z >= 1.0 - TOL
        && outside.quarter_z >= 1.0 - TOL
        && profile_error <= 1.0e-6;
    if !ok {
        eprintln!(
            "❌ 金样基线 FAIL（w12_shear_vortex / {STEPS} 步）\n   \
             期望位模式 {expected:08x?}，实测 {measured:08x?}\n   \
             闭合 核内={ic:.9e} 核外={oc:.9e}（限 {TOL}）\n   \
             漂移 核内={id:.9e} 核外={od:.9e}（限 {TOL}）\n   \
             半周期 x/r 核内={ih:.9} 核外={oh:.9}（应 ≤ −{lim:.2}）\n   \
             四分之一 z/r 核内={iq:.9} 核外={oq:.9}（应 ≥ {lim:.2}）\n   \
             剖面误差={pe:.9e}（限 1e-6）；关档逐位一致={same}",
            ic = inside.closure,
            oc = outside.closure,
            id = inside.drift,
            od = outside.drift,
            ih = inside.half_x,
            oh = outside.half_x,
            iq = inside.quarter_z,
            oq = outside.quarter_z,
            lim = 1.0 - TOL,
            pe = profile_error,
            same = identity_bits == base_bits,
        );
        std::process::exit(1);
    }
    println!(
        "✅ 金样基线 PASS（w12_shear_vortex / {STEPS} 步，闭合 {ic:.3e}/{oc:.3e}，漂移 \
         {id:.3e}/{od:.3e}，剖面误差 {pe:.3e}）",
        ic = inside.closure,
        oc = outside.closure,
        id = inside.drift,
        od = outside.drift,
        pe = profile_error,
    );
}
