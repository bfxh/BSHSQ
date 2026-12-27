//! **W1.3 风生增水金样**（气动 × 液面自由表面；vxl-only 通道）。
//!
//! 场景：解析水槽（`1×1 m` 底、5 个半空间面）+ 满铺水池 `20×4×20`（间距 0.05、1600 粒），
//! 静置 300 tick 后开风（`AeroState` 真介质；门面同款**每子步一次** ⇒ 每 tick 两次、每次
//! `dt/2`）跑 600 tick。**两条腿都开**（`Cd = 1` / `Cp = 1`）—— 切向阻力出增水，法向风压
//! 是 W1.3 新增的那一半。
//!
//! **判据**（全部按 `f32` 位模式冻结，口径同 `m5_dam_break`）：
//! ① 粒子数（守恒）；② **风生增水斜率** `dη/dx`（柱顶高度对 x 的最小二乘斜率，末 300 tick 平均）
//! 在 `U = 0 / 4 / 8` 三档；③ `U = 8` 档**法向风压腿**注入的净动量 `Jx`（钉住这一腿真的在跑）。
//! 外加运行期断言：斜率**随风速单调**、且 `U = 8` 为正（下风壅高）。
//!
//! **为什么判增水而不判波高**：本求解器在 5 cm 分辨率下自由表面**不静**（`|v|` 峰值 ~1.45 m/s、
//! 表面 RMS ~2 cm，见 `docs/OPEN-PROBLEMS.md` 的"小水槽里 WCSPH 不静"），均方波高的噪声底
//! ~3.5e-4 比理论风生波信号高两个量级 ⇒ **不可判**。增水斜率是**均值型**读数（400 根柱的最小
//! 二乘），噪声被平均掉，实测与解析式 `τ/(ρ_w·g·D)` 同量级（`U = 8` 实测 ≈ 解析的 0.5 倍）。
//! 波高那一半**没有消失、只是不判**：本文件每次运行都打印「波高残差 RMS」（扣掉增水后的柱顶
//! 残差）⇒ 那三档读数就是"为什么不可判"的**可复算证据**（登记于 `docs/OPEN-PROBLEMS.md` P25）。
//!
//! ⚠️ **不是稳态断言**：水池本身有未衰减的晃荡，本档只钉"同配方下读数可复现 + 随风速单调"。
//!
//! 运行：`cargo run --release -p vxl-phys --example w13_wind_setup -- [ticks]`
//! 门禁配方：`600`（见 `scripts/gate_gold.sh`）。
//! 新文件：`glob-gate` 对新增文件零基线 ⇒ 显式导入（不用 `use vxl_phys::*`）。
use vxl_phys_core::interop::{InteropContact, ProviderColliders};
use vxl_phys_core::{Aabb, Quat, Vec3};
use vxl_phys_fluid::fluid_access::wind::{surface_drag, SurfaceDrag};
use vxl_phys_fluid::fluid_access::wind_pressure::{surface_pressure, SurfacePressure};
use vxl_phys_fluid::{FluidConfig, FluidSystem};

const SPACING: f32 = 0.05;
const N: usize = 20;
const HALF: f32 = 0.5;
const SETTLE: usize = 300;
const GATE_TICKS: usize = 600;
const DT: f32 = 1.0 / 60.0;
const AVG_TICKS: usize = 300;
const COLS: usize = 10;
const CP: f32 = 1.0;
const CD: f32 = 1.0;

/// 解析水槽（与 `crates/vxl-phys-fluid/src/tests.rs` 的 `Tank` 同款半空间面）。
struct Tank;

impl Tank {
    const FACES: [(usize, f32, f32); 5] = [
        (1, 0.0, 1.0),
        (0, -HALF, 1.0),
        (0, HALF, -1.0),
        (2, -HALF, 1.0),
        (2, HALF, -1.0),
    ];
}

impl ProviderColliders for Tank {
    fn bounds(&self, _id: u32) -> Option<Aabb> {
        Some(Aabb {
            min: Vec3::new(-50.0, -50.0, -50.0),
            max: Vec3::new(50.0, 50.0, 50.0),
        })
    }
    // 单行签名 + `#[rustfmt::skip]`：args-gate 按"逗号数+1"计形参，竖排 + 尾逗号会多算一个（7 读成 8）。
    #[rustfmt::skip]
    fn contacts_box(&self, _id: u32, _half: Vec3, _pos: Vec3, _rot: Quat, _skin: f32, _out: &mut Vec<InteropContact>) -> bool {
        false
    }
    fn contacts_point(&self, _id: u32, p: Vec3, probe: f32, out: &mut Vec<InteropContact>) -> bool {
        for &(axis, plane, sign) in &Self::FACES {
            let comp = [p.x, p.y, p.z][axis];
            let sdf = (comp - plane) * sign;
            if sdf > 2.0 * probe {
                continue;
            }
            let point = match axis {
                0 => Vec3::new(plane, p.y, p.z),
                1 => Vec3::new(p.x, plane, p.z),
                _ => Vec3::new(p.x, p.z, plane),
            };
            let normal = match axis {
                0 => Vec3::new(sign, 0.0, 0.0),
                1 => Vec3::new(0.0, sign, 0.0),
                _ => Vec3::new(0.0, 0.0, sign),
            };
            out.push(InteropContact {
                point,
                normal,
                depth: probe - sdf,
                feature: 0,
            });
        }
        true
    }
}

/// 柱顶高度（`COLS×COLS` 根柱；空柱留 `NEG_INFINITY`）。
fn column_tops(pos: &[Vec3]) -> Vec<f32> {
    let col_w = (N as f32 * SPACING) / COLS as f32;
    let mut top = vec![f32::NEG_INFINITY; COLS * COLS];
    for p in pos {
        let ix = ((p.x + HALF) / col_w).floor() as i64;
        let iz = ((p.z + HALF) / col_w).floor() as i64;
        if ix < 0 || iz < 0 || ix >= COLS as i64 || iz >= COLS as i64 {
            continue;
        }
        let c = ix as usize * COLS + iz as usize;
        if p.y > top[c] {
            top[c] = p.y;
        }
    }
    top
}

/// 柱顶高度对 `x` 的最小二乘拟合 ⇒ `(斜率 dη/dx, 残差 RMS)`（空柱跳过）。`f64` 累加 ⇒ 读数只有场的误差。
///
/// 残差 RMS = **扣掉增水之后的波高那一半**（含求解器自由表面噪声）⇒ **只做读数展示**、不进冻结判据
/// （噪声底 ~2 cm，比理论风生波信号高两个量级，见头注）。第二遍循环**不碰**矩累加器 ⇒ 斜率逐位不变。
fn fit(pos: &[Vec3]) -> (f32, f32) {
    let col_w = (N as f32 * SPACING) / COLS as f32;
    let top = column_tops(pos);
    let (mut sx, mut sy, mut sxx, mut sxy, mut n) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for (c, v) in top.iter().enumerate() {
        if !v.is_finite() {
            continue;
        }
        let x = f64::from((c / COLS) as f32 + 0.5) * f64::from(col_w) - f64::from(HALF);
        let y = f64::from(*v);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        n += 1.0;
    }
    let den = n * sxx - sx * sx;
    if n < 2.0 || den.abs() <= 0.0 {
        return (0.0, 0.0);
    }
    let slope = (n * sxy - sx * sy) / den;
    let (mx, my) = (sx / n, sy / n);
    let mut r2 = 0.0f64;
    for (c, v) in top.iter().enumerate() {
        if !v.is_finite() {
            continue;
        }
        let x = f64::from((c / COLS) as f32 + 0.5) * f64::from(col_w) - f64::from(HALF);
        let d = f64::from(*v) - (my + slope * (x - mx));
        r2 += d * d;
    }
    (slope as f32, (r2 / n).sqrt() as f32)
}

/// 跑一档风速 ⇒ `(粒子数, 末 AVG_TICKS 平均增水斜率, 法向风压腿净注入动量 x, 波高残差 RMS)`。
fn run(wind: f32, ticks: usize) -> (usize, f32, f32, f32) {
    let mut f = FluidSystem::new(
        FluidConfig::default(),
        Vec3::new(-HALF, 0.05, -HALF),
        [N, 4, N],
        SPACING,
    );
    f.set_boundaries(&[0]);
    for _ in 0..SETTLE {
        f.step(DT, &Tank);
    }
    let mut air = vxl_phys_aero::AeroState::new(vxl_phys_aero::AeroConfig {
        wind: [wind, 0.0, 0.0],
        pressure_coefficient: CP,
        ..vxl_phys_aero::AeroConfig::default()
    });
    let drag = SurfaceDrag {
        cd: CD,
        ..Default::default()
    };
    let press = SurfacePressure {
        cp: CP,
        ..Default::default()
    };
    let mut j_press = Vec3::ZERO;
    let mut slope = 0.0f64;
    let mut rms = 0.0f64;
    let mut n_avg = 0usize;
    for t in 0..ticks {
        // 门面口径：`aero_pass` 每子步一次（`PhysConfig::substeps = 2`）⇒ 每 tick 两次、每次 `dt/2`。
        for _ in 0..2 {
            surface_drag(&mut f, &mut air, drag, DT / 2.0);
            j_press += surface_pressure(&mut f, &mut air, press, DT / 2.0);
        }
        f.step(DT, &Tank);
        if t + AVG_TICKS >= ticks {
            let (s, r) = fit(f.positions());
            slope += f64::from(s);
            rms += f64::from(r);
            n_avg += 1;
        }
    }
    let n = f.len();
    if n_avg == 0 {
        return (n, 0.0, j_press.x, 0.0);
    }
    let k = n_avg as f64;
    (n, (slope / k) as f32, j_press.x, (rms / k) as f32)
}

/// 冻结基线（配方 = `600` tick）。**存 `f32` 位模式**（判定是逐位的，见头注）。
struct Frozen {
    n: usize,
    tilt: [u32; 3],
    jx8: u32,
}

fn frozen(ticks: usize) -> Option<Frozen> {
    (ticks == GATE_TICKS).then_some(Frozen {
        n: 1600,
        tilt: [0xbb89_fd17, 0x3bec_89fb, 0x3ccf_cc4e],
        jx8: 0x402d_6185,
    })
}

fn main() {
    let ticks = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);

    let (n0, s0, _, r0) = run(0.0, ticks);
    let (_, s4, _, r4) = run(4.0, ticks);
    let (n8, s8, j8, r8) = run(8.0, ticks);
    println!("W13-WIND-SETUP ticks={ticks} settle={SETTLE} 粒子={n0}/{n8}");
    println!("  增水斜率 U=0 {s0:+.6}  U=4 {s4:+.6}  U=8 {s8:+.6}   法向风压 Jx(U=8)={j8:+.6e}");
    println!("  波高残差 RMS（report-only，不进判据） U=0 {r0:.6}  U=4 {r4:.6}  U=8 {r8:.6}");
    println!(
        "  位模式 tilt=[{:#010x},{:#010x},{:#010x}] jx8={:#010x}",
        s0.to_bits(),
        s4.to_bits(),
        s8.to_bits(),
        j8.to_bits()
    );

    let mut bad: Vec<String> = Vec::new();
    if !(s0 < s4 && s4 < s8) {
        bad.push(format!(
            "增水斜率必须随风速单调：{s0:+.6} < {s4:+.6} < {s8:+.6} 不成立"
        ));
    }
    if s8.is_nan() || s8 <= 0.0 {
        bad.push(format!("U=8 的下风壅高必须为正：{s8:+.6}"));
    }
    if j8.is_nan() || j8 <= 0.0 {
        bad.push(format!("法向风压腿必须真的注入 +x 动量：{j8:+.6e}"));
    }

    let Some(fz) = frozen(ticks) else {
        println!("（本配方无冻结基线 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    };
    if n0 != fz.n || n8 != fz.n {
        bad.push(format!("粒子数 {n0}/{n8} ≠ 基线 {}", fz.n));
    }
    for (k, (g, w)) in [s0, s4, s8].iter().zip(fz.tilt.iter()).enumerate() {
        if g.to_bits() != *w {
            bad.push(format!(
                "斜率[{k}] {g:+.6}（{:#010x}）≠ 基线 {w:#010x}",
                g.to_bits()
            ));
        }
    }
    if j8.to_bits() != fz.jx8 {
        bad.push(format!(
            "法向风压 Jx {j8:+.6e}（{:#010x}）≠ 基线 {:#010x}",
            j8.to_bits(),
            fz.jx8
        ));
    }
    if bad.is_empty() {
        println!(
            "✅ 金样基线 PASS（w13_wind_setup / {ticks} tick）：粒子 {n0}，斜率 {s0:+.6} / {s4:+.6} / {s8:+.6}，Jx(U=8) {j8:+.6e}"
        );
    } else {
        println!(
            "❌ 金样基线 FAIL（w13_wind_setup / {ticks} tick）：{}",
            bad.join("；")
        );
        std::process::exit(1);
    }
}
