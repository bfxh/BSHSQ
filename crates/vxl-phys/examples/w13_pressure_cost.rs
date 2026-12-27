//! **W1.3 法向风压的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w13_pressure_cost`
//!
//! 口径同 `vxl-phys-aero/examples/w1_gust_cost.rs`：warmup 20 + 120 tick + 3 跑取最小。
//! 场景：`20×4×20` 自由水块（`NoProviders` ⇒ 不引入边界代价；粒子数与 `w13_wind_setup` 金样同）。
//! 四档：两条腿都关 / 只切向阻力 / 只法向风压 / 两条腿都开。
//!
//! ⚠️ 绝对值**机器相关**；结论只看**比例**（法向风压相对切向阻力贵多少、关档是否零成本）。
//! 新文件：`glob-gate` 对新增文件零基线 ⇒ 显式导入。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::Vec3;
use vxl_phys_fluid::fluid_access::wind::{surface_drag, SurfaceDrag};
use vxl_phys_fluid::fluid_access::wind_pressure::{surface_pressure, SurfacePressure};
use vxl_phys_fluid::{FluidConfig, FluidSystem};

const SPACING: f32 = 0.05;
const N: usize = 20;
const WARMUP: usize = 20;
const TICKS: usize = 120;
const REPS: usize = 3;
const DT: f32 = 1.0 / 60.0;

fn air() -> vxl_phys_aero::AeroState {
    vxl_phys_aero::AeroState::new(vxl_phys_aero::AeroConfig {
        wind: [8.0, 0.0, 0.0],
        pressure_coefficient: 1.0,
        ..vxl_phys_aero::AeroConfig::default()
    })
}

/// 一档的 ms/tick（3 跑取最小）；返回累加器防死代码消除。
fn bench(cd: f32, cp: f32) -> (f64, f32) {
    let mut best = f64::INFINITY;
    let mut sink = 0.0f32;
    for _ in 0..REPS {
        let mut f = FluidSystem::new(
            FluidConfig::default(),
            Vec3::new(-0.5, 0.05, -0.5),
            [N, 4, N],
            SPACING,
        );
        let mut a = air();
        let drag = SurfaceDrag {
            cd,
            ..Default::default()
        };
        let press = SurfacePressure {
            cp,
            ..Default::default()
        };
        for _ in 0..WARMUP {
            f.step(DT, &NoProviders);
        }
        let t0 = Instant::now();
        for _ in 0..TICKS {
            for _ in 0..2 {
                sink += black_box(surface_drag(&mut f, &mut a, drag, DT / 2.0)).x;
                sink += black_box(surface_pressure(&mut f, &mut a, press, DT / 2.0)).x;
            }
            f.step(DT, &NoProviders);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        if ms < best {
            best = ms;
        }
    }
    (best, sink)
}

fn main() {
    let (base, sink) = bench(0.0, 0.0);
    let rows = [
        ("两条腿都关（纯流体）", base),
        ("只切向阻力 Cd=1", bench(1.0, 0.0).0),
        ("只法向风压 Cp=1", bench(0.0, 1.0).0),
        ("两条腿都开", bench(1.0, 1.0).0),
    ];
    println!(
        "液面风驱动（{N}x4x{N} = {} 粒 × {TICKS} tick，release，3 跑取最小）",
        N * 4 * N
    );
    for (name, ms) in rows {
        println!(
            "  {name:22} {ms:8.3} ms/tick ｜ 相对纯流体 {:+7.2}%",
            (ms - base) / base * 100.0
        );
    }
    println!("  累加器（防死代码消除）：{sink:+.4e}");
}
