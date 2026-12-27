//! **W4.2 波列 → 浮体横摇金样**（模型 `vxl_phys_marine::wave::StokesWave`；判据
//! `crates/vxl-phys-marine/tests/wave.rs` 10 条 + `crates/vxl-phys-marine/tests/hull.rs` 6 条）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w42_wave_roll -- 1200`
//!
//! 场景：深水 Stokes 二阶规则波（`k = 0.15` ⇒ λ ≈ 41.9 m、`A = 2.0` ⇒ 波陡 `kA = 0.3`；
//! ρ = 1000、g = 9.81、色散 `ω = √(gk)`）；浮体 = `0.2 × 0.1 × 1.0 m` 盒（ρ_b = 500 ⇒ 半浸），
//! 长轴沿 z（横摇绕 z），初始在波峰处（`y₀ = η(0,0) = A + ½kA² = 2.3`）直立静止。
//! 每 tick：门面注入 `StokesWave::apply_bodies`（**整 tick 冲量 ÷ `h_sub`**，同 W4.1 口径）+
//! 线性阻尼（辐射/黏性阻尼的替身，如实登记：`C_LIN = 196 N·s/m`、`C_ANG = 0.73 N·m·s`，
//! 对横摇 ζ ≈ 0.7、对垂荡 ζ ≈ 0.7）→ `World::step`。
//!
//! **判据口径（Lean 锚点 `D:/KF/BSHSQ-lean`）**：
//! · 横摇角用 `tanφ = |u_x|/u_y`（`u` = 体本地 +y 的世界系方向）量 —— 全代数、无 `atan2`；
//!   稳态窗口（后一半 tick）内取 max 得 `tan_amp`；
//! · 线性理论参考 = `kA`（长波准静态极限：`kL ≪ 1`、`ω ≪ ω_n`、DAF ≤ 25/24）；
//! 判据 = `|tan_amp / kA − 1| < 0.2`；
//! · 非线性偏差 = 实测相对偏差（`dev = tan_amp/kA − 1`）；波面侧读数是 `slope_ratio` =
//!   max|s + 2εsc| = 1.1365（Lean `witness_three_tenths` 的 367952/323761，kA = 3/10 档，网格 20000 点）；
//!   实测浮体响应夹在 `kA` 与 `kA·slope_ratio` 之间（有限角恢复刚度变硬把斜率跟随预测压低 ≈9%）。
//!
//! 冻结 5 项位模式：`tan_amp` / `slope_ratio` / 末态 `u_x` / `u_y` / `y`；外加结构断言
//! （判据 < 20%、非线性偏差为正、`slope_ratio ∈ [1.136, 1.137]`、`tan_amp` 更靠近解析最大
//! 斜率而不是线性参考）。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`/`.clone()`。
use vxl_phys::{BodyBuildExt, PhysConfig, Quat, Shape, Vec3, World};
use vxl_phys_marine::wave::StokesWave;

/// 门禁配方 tick 数（1200 tick = 20 s ≈ 3.86 个波周期；前一半为稳态等待，后一半量幅值）。
const GATE_TICKS: usize = 1200;
const K: f32 = 0.15;
const A: f32 = 2.0;
const G: f32 = 9.81;
const RHO: f32 = 1000.0;
const RHO_B: f32 = 500.0;
/// 盒体半长：0.2 m × 0.1 m × 1.0 m（长轴沿 z）。
const HALF: Vec3 = Vec3::new(0.1, 0.05, 0.5);
/// 每面每边的采样数（6 面 × 64 中点 = 384 点/体/tick）。
const SAMPLES: u32 = 8;
/// 线性阻尼系数（辐射/黏性阻尼替身）：平动 N·s/m、转动 N·m·s。
const C_LIN: f32 = 20.0;
const C_ANG: f32 = 0.12;
const UP: Vec3 = Vec3::new(0.0, 1.0, 0.0);
/// 波陡（判据的线性理论参考 `kA`）。
const KA: f32 = K * A;

struct Reading {
    tan_amp: f32,
    slope_ratio: f32,
    end_ux: f32,
    end_uy: f32,
    end_y: f32,
}

struct Frozen {
    tan_amp: u32,
    slope_ratio: u32,
    end_ux: u32,
    end_uy: u32,
    end_y: u32,
}

/// 冻结基线（`f32` 位模式；门禁配方 `1200`）。
fn frozen(ticks: usize) -> Option<Frozen> {
    (ticks == GATE_TICKS).then_some(Frozen {
        tan_amp: 0x3e9f_6459,
        slope_ratio: 0x3f91_78b9,
        end_ux: 0x3e61_0d6c,
        end_uy: 0x3f79_bda4,
        end_y: 0xbf33_667e,
    })
}

/// 同一波列的解析最大斜率比 `max_θ |s + 2εsc|`（网格 20000 点；kA 归一化）。
fn max_slope_ratio(w: &StokesWave) -> f32 {
    let ka = w.steepness();
    let lambda = std::f32::consts::TAU / w.wave_number();
    let n = 20000usize;
    let mut mx = 0.0f32;
    for i in 0..n {
        let x = lambda * (i as f32) / (n as f32);
        let v = w.slope(x, 0.0).abs() / ka;
        if v > mx {
            mx = v;
        }
    }
    mx
}

/// 跑满配方 tick，返回读数。
fn run(ticks: usize) -> Reading {
    let Some(wave) = StokesWave::new(A, K, G, RHO) else {
        return Reading {
            tan_amp: 0.0,
            slope_ratio: 0.0,
            end_ux: 0.0,
            end_uy: 0.0,
            end_y: 0.0,
        };
    };
    let mut w = World::new(PhysConfig {
        sleep_time: f32::INFINITY,
        gravity: Vec3::new(0.0, -G, 0.0),
        ..PhysConfig::default()
    });
    let y0 = wave.elevation(0.0, 0.0);
    let b = w.add_dynamic(
        Shape::Box { half: HALF },
        Vec3::new(0.0, y0, 0.0),
        Quat::IDENTITY,
        RHO_B,
    ) as usize;
    let dt = w.config.dt;
    let h_sub = dt / w.config.substeps as f32;
    let scale = dt / h_sub;
    let settle = ticks / 2;
    let (mut tan_amp, mut t) = (0.0f32, 0.0f32);
    let mut last_u = UP;
    for tick in 0..ticks {
        wave.apply_bodies(&mut w.bodies, t, dt, h_sub, SAMPLES);
        let f_damp = w.bodies.linvel[b] * (C_LIN * scale);
        let t_damp = w.bodies.angvel(b) * (C_ANG * scale);
        w.bodies.force[b] -= f_damp;
        w.bodies.torque[b] -= t_damp;
        w.step();
        t += dt;
        let u = w.bodies.rot(b).rotate_vec3(UP);
        last_u = u;
        if tick >= settle {
            let v = (u.x / u.y).abs();
            if v > tan_amp {
                tan_amp = v;
            }
        }
    }
    Reading {
        tan_amp,
        slope_ratio: max_slope_ratio(&wave),
        end_ux: last_u.x,
        end_uy: last_u.y,
        end_y: w.bodies.position[b].y,
    }
}

fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

/// 结构断言（与冻结位模式无关的物理判据）。
fn structural(r: &Reading) -> [bool; 4] {
    let dev = r.tan_amp / KA - 1.0;
    let pred_tan = KA * r.slope_ratio;
    [
        dev.abs() < 0.2,
        dev > 0.0,
        (1.136..=1.137).contains(&r.slope_ratio),
        r.tan_amp > KA && r.tan_amp < pred_tan,
    ]
}

fn same_bits(a: f32, b: u32) -> bool {
    a.to_bits() == b
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);
    let r = run(ticks);
    let dev = r.tan_amp / KA - 1.0;
    println!(
        "w42_wave_roll：k={K} A={A}（kA={KA}）、{} tick（稳态窗口取后一半）；tan_amp = {:.6}（位模式 0x{:08x}），dev = {:+.4}%",
        ticks,
        r.tan_amp,
        r.tan_amp.to_bits(),
        dev * 100.0
    );
    println!(
        "  slope_ratio = {:.6}（0x{:08x}，解析预测 tan_amp = {:.6}）；末态 u = ({:.6}, {:.6})（0x{:08x}, 0x{:08x}），y = {:.6}（0x{:08x}）",
        r.slope_ratio,
        r.slope_ratio.to_bits(),
        KA * r.slope_ratio,
        r.end_ux,
        r.end_uy,
        r.end_ux.to_bits(),
        r.end_uy.to_bits(),
        r.end_y,
        r.end_y.to_bits()
    );

    let ok = structural(&r);
    let Some(fz) = frozen(ticks) else {
        println!("（本配方无冻结基线 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    };
    let bits = same_bits(r.tan_amp, fz.tan_amp)
        && same_bits(r.slope_ratio, fz.slope_ratio)
        && same_bits(r.end_ux, fz.end_ux)
        && same_bits(r.end_uy, fz.end_uy)
        && same_bits(r.end_y, fz.end_y);
    if !(bits && ok.iter().all(|&b| b)) {
        eprintln!(
            "❌ 金样基线 FAIL（w42_wave_roll / {ticks} tick）：读数 {} · 判据<20% {} · 偏差为正 {} · slope_ratio 带内 {} · 幅值落在 (kA, kA·slope_ratio) 带内 {}",
            verdict(bits, "对", "不符"),
            verdict(ok[0], "成立", "不成立"),
            verdict(ok[1], "是", "否"),
            verdict(ok[2], "是", "否"),
            verdict(ok[3], "是", "否")
        );
        eprintln!(
            "   实测 tan_amp=0x{:08x} slope_ratio=0x{:08x} end_ux=0x{:08x} end_uy=0x{:08x} end_y=0x{:08x}",
            r.tan_amp.to_bits(),
            r.slope_ratio.to_bits(),
            r.end_ux.to_bits(),
            r.end_uy.to_bits(),
            r.end_y.to_bits()
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w42_wave_roll / {ticks} tick）");
}
