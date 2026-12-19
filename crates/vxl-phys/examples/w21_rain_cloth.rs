//! **W2.1 雨滴金样**（vxl-only 通道）—— `docs/WEATHER-ROADMAP.md` W2.1 行的出口判据
//! 「布面在给定雨强下的下沉量与解析（质量通量）一致 ±10%」。
//!
//! 两条腿（整条路径只有加减乘除与开方、`terminal_speed` 显式给常数 ⇒ 判据链上无 `exp`
//! ⇒ 跨平台逐位可复现）：
//! - **A 动量通量**：全钉住的水平 1×1 m 布面上实测 `ΔJ_y/(A·T)` 对解析 `ρ_w·R·v_impact`
//!   （±10%），实测读数与命中数冻成位模式 / 整数；
//! - **B 下沉量**：四角钉住的同一张布，**雨滴通道** vs **独立实现**的等效压强通道（按
//!   **水平投影面积**分给三角顶点，与雨滴代码零共用），两者的附加下沉量相对差 ±10%，
//!   两条读数都冻成位模式。
//!
//! 为什么不把下沉量直接对着解析式判：布是 XPBD 位置式求解，下沉量没有闭式解；能对着解析
//! 判的是**动量通量**（腿 A）。腿 B 用"同一份动量通量走另一条实现"当参照——它同时钉住
//! 「雨滴交付的确实是面积上的均匀动量通量」与「没有漏掉重心权拆分」两件事。
//!
//! 运行：`cargo run --release -p vxl-phys --example w21_rain_cloth -- [ticks]`
//! 门禁配方：`600`（见 `scripts/gate_gold.sh`）。
// 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use vxl_phys::world_step::rain::{drop_mass_of, mm_per_hour, RainSystem};
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::Vec3;
use vxl_phys_soft::{ClothSheet, Stiffness};

const GATE_TICKS: usize = 600;
const DT: f32 = 1.0 / 60.0;
const G: f32 = 9.81;
const RHO_W: f32 = 1000.0;
/// 终端速度（显式常数 ⇒ 判据链上无 `exp`）。
const VT: f32 = 6.5;
/// 雨滴直径 4 mm（`ρ_w·π/6·D³ ≈ 3.35e-5 kg`）。
const DIAMETER: f32 = 0.004;
/// 生成高度到布面的落差（m）。
const FALL: f32 = 5.0;
/// 布边长（m）与每边格数。
const SIDE: f32 = 1.0;
const N: usize = 12;
/// 雨强（mm/h；300 mm/h 是特大暴雨档，动量通量 ≈ 0.51 Pa）。
const RATE_MM_H: f32 = 300.0;

fn gravity() -> Vec3 {
    Vec3::new(0.0, -G, 0.0)
}

/// 二次拖曳的解析末速：相对空气静止下落 `h` 后的速度 `v_t·sqrt(1 − exp(−2g·h/v_t²))`。
/// 只用于**容差**判据（`exp` 的平台差异 ~1e-7，远小于 10%），不进任何冻结读数。
fn impact_speed(vt: f32, g: f32, h: f32) -> f32 {
    vt * (1.0 - (-2.0 * g * h / (vt * vt)).exp()).sqrt()
}

/// 解析动量通量 `ρ_w·R·v_impact`（Pa）。
fn analytic_flux() -> f32 {
    RHO_W * mm_per_hour(RATE_MM_H) * impact_speed(VT, G, FALL)
}

/// 水平方布：`N × N` 格、边长 `SIDE`、`y = 0`；`pin_all` = 全部钉住，否则只钉四角。
fn sheet(pin_all: bool) -> ClothSheet {
    let (mut pts, mut tris) = (Vec::new(), Vec::new());
    let step = SIDE / N as f32;
    for iz in 0..=N {
        for ix in 0..=N {
            pts.push(Vec3::new(step * ix as f32, 0.0, step * iz as f32));
        }
    }
    let row = (N + 1) as u32;
    for iz in 0..N as u32 {
        for ix in 0..N as u32 {
            let a = iz * row + ix;
            tris.push([a, a + row, a + 1]);
            tris.push([a + 1, a + row, a + row + 1]);
        }
    }
    let mut cloth = ClothSheet::new(pts, tris, 40.0, 1e-3, Stiffness::Standard);
    let corners = [0, N, (N + 1) * N, (N + 1) * (N + 1) - 1];
    for i in 0..cloth.pos.len() {
        if pin_all || corners.contains(&i) {
            cloth.set_pinned(i, true);
        }
    }
    cloth
}

/// 覆盖整张布的雨：`SIDE × SIDE` 撒落区、生成高度 `FALL`、雨强 `RATE_MM_H`。
fn rain_over() -> RainSystem {
    let mut rain = RainSystem::new(mm_per_hour(RATE_MM_H), drop_mass_of(DIAMETER), VT);
    rain.origin = Vec3::new(0.0, FALL, 0.0);
    rain.extent = Vec3::new(SIDE, 0.0, SIDE);
    rain.floor_y = -1.0;
    rain.substeps = 4;
    rain
}

/// 独立参照通道：均匀向下压强 `p`（Pa），按**水平投影面积**分给三角顶点。
/// 与雨滴代码零共用；投影面积口径 = 雨滴按水平面积交付动量通量。
fn apply_pressure(cloth: &mut ClothSheet, p: f32, dt: f32) {
    let mut dv = vec![Vec3::ZERO; cloth.pos.len()];
    for t in &cloth.tris {
        let (i0, i1, i2) = (t[0] as usize, t[1] as usize, t[2] as usize);
        let (p0, p1, p2) = (cloth.pos[i0], cloth.pos[i1], cloth.pos[i2]);
        let proj = 0.5 * (p1 - p0).cross(p2 - p0).y.abs();
        let f = Vec3::new(0.0, -p * proj, 0.0) * (dt / 3.0);
        dv[i0] += f * cloth.inv_mass[i0];
        dv[i1] += f * cloth.inv_mass[i1];
        dv[i2] += f * cloth.inv_mass[i2];
    }
    for (v, d) in cloth.vel.iter_mut().zip(dv.iter()) {
        *v += *d;
    }
}

/// 自由顶点的平均 `y`（钉住的顶点 `inv_mass = 0`，不参与）。
fn mean_y(cloth: &ClothSheet) -> f32 {
    let (mut s, mut n) = (0.0f32, 0.0f32);
    for i in 0..cloth.pos.len() {
        if cloth.inv_mass[i] > 0.0 {
            s += cloth.pos[i].y;
            n += 1.0;
        }
    }
    s / n.max(1.0)
}

/// 腿 A：全钉住的布上，统计窗内交付的动量通量（Pa）与命中滴数。
fn flux_leg(ticks: usize) -> (f32, u64) {
    let half = ticks / 2;
    let mut cloth = sheet(true);
    let mut rain = rain_over();
    let g = gravity();
    for _ in 0..half {
        rain.step(DT, g);
        rain.strike_cloth(&mut cloth);
    }
    let (j0, h0) = (rain.cloth_impulse.y, rain.cloth_hits);
    for _ in 0..(ticks - half) {
        rain.step(DT, g);
        rain.strike_cloth(&mut cloth);
    }
    let window = (ticks - half) as f32 * DT;
    let flux = (rain.cloth_impulse.y - j0).abs() / (SIDE * SIDE * window);
    (flux, rain.cloth_hits - h0)
}

/// 腿 B：四角钉住的布上，末 10% tick 平均的**附加下沉量**（雨滴通道 / 等效压强通道）。
fn sag_leg(ticks: usize) -> (f32, f32) {
    let avg = (ticks / 10).max(1);
    let p = analytic_flux();
    let (mut base, mut with_rain, mut with_press) = (sheet(false), sheet(false), sheet(false));
    for c in [&mut base, &mut with_rain, &mut with_press] {
        c.damping = 0.98;
    }
    let mut rain = rain_over();
    let g = gravity();
    let (mut s_base, mut s_rain, mut s_press) = (0.0f32, 0.0f32, 0.0f32);
    for t in 0..ticks {
        rain.step(DT, g);
        rain.strike_cloth(&mut with_rain);
        apply_pressure(&mut with_press, p, DT);
        for c in [&mut base, &mut with_rain, &mut with_press] {
            c.step(DT, g, &NoProviders, 0, &[]);
        }
        if t + 1 > ticks - avg {
            s_base += mean_y(&base);
            s_rain += mean_y(&with_rain);
            s_press += mean_y(&with_press);
        }
    }
    let n = avg as f32;
    (s_base / n - s_rain / n, s_base / n - s_press / n)
}

/// 冻结读数。真值来源：`GATE_TICKS = 600` 在 Windows 上实测（两次独立运行逐位相同）。
struct Frozen {
    flux: f32,
    hits: u64,
    sag_rain: f32,
    sag_press: f32,
}

fn frozen() -> Frozen {
    // 用位模式写浮点字面量：十进制写法容易超过 `f32` 有效位而触发 `clippy::excessive_precision`。
    Frozen {
        flux: f32::from_bits(0x3f03_bf8e),
        hits: 12434,
        sag_rain: f32::from_bits(0x3c54_76d4),
        sag_press: f32::from_bits(0x3c60_ca50),
    }
}

/// 四项判据：两条腿的位模式 + 两条腿的解析/参照一致性（±10%）。
fn judge(flux: f32, hits: u64, sag_rain: f32, sag_press: f32, f: &Frozen) -> bool {
    let bits = flux.to_bits() == f.flux.to_bits()
        && hits == f.hits
        && sag_rain.to_bits() == f.sag_rain.to_bits()
        && sag_press.to_bits() == f.sag_press.to_bits();
    let flux_phys = (flux / analytic_flux() - 1.0).abs() <= 0.10;
    let sag_phys = sag_press > 0.0 && ((sag_rain - sag_press) / sag_press).abs() <= 0.10;
    bits && flux_phys && sag_phys
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);
    let (flux, hits) = flux_leg(ticks);
    let (sag_rain, sag_press) = sag_leg(ticks);
    let want = analytic_flux();
    println!(
        "  腿A 动量通量 实测={flux:.9} Pa 解析={want:.9} Pa 命中={hits} | 位模式 0x{:08x}",
        flux.to_bits()
    );
    println!(
        "  腿B 附加下沉 雨滴={sag_rain:.9} m 压强={sag_press:.9} m | 位模式 0x{:08x} / 0x{:08x}",
        sag_rain.to_bits(),
        sag_press.to_bits()
    );
    let f = frozen();
    if !judge(flux, hits, sag_rain, sag_press, &f) {
        eprintln!(
            "❌ 金样基线 FAIL（w21_rain_cloth / {ticks} tick）\n   \
             期望 flux=0x{:08x} hits={} sag_rain=0x{:08x} sag_press=0x{:08x}（位模式）\n   \
             实测 flux=0x{:08x} hits={hits} sag_rain=0x{:08x} sag_press=0x{:08x}\n   \
             且 flux 须贴解析 ±10%（{want:.6}）、下沉两通道须一致 ±10%",
            f.flux.to_bits(),
            f.hits,
            f.sag_rain.to_bits(),
            f.sag_press.to_bits(),
            flux.to_bits(),
            sag_rain.to_bits(),
            sag_press.to_bits(),
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w21_rain_cloth / {ticks} tick）");
}
