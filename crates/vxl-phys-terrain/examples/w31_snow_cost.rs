//! **W3.1 积雪层的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys-terrain --example w31_snow_cost`
//!
//! 口径同 `w13_pressure_cost` / `w21_rain_cost`：warmup 20 + 120 tick + 3 跑取最小。
//! 场景：64×64、间距 0.05 m 的平地（与金样 `w31_snow_pile` 同规模）。
//! 两档：关 = 层存在但不做雪功（只读一个量防死代码消除）；开 = 每 tick 点源沉积 + 松弛 1 遍
//! （点源而非均匀沉积 ⇒ 堆会塌、**真的发生搬运**；均匀薄层没有坡度，松弛是空转，量出来会偏小）。
//!
//! ⚠️ 绝对值**机器相关**；结论只看绝对值与量级。**省的是指令不是带宽**：整层就 4096 个 f32，
//! 每遍松弛是 8 邻域的两次扫描，没有任何带宽压力。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys_terrain::snow::SnowLayer;
use vxl_phys_terrain::HeightField;

const N: u32 = 64;
const SPACING: f32 = 0.05;
const DENSITY: f32 = 300.0;
const REPOSE_TAN: f32 = 0.7;
const WARMUP: usize = 20;
const TICKS: usize = 120;
const REPS: usize = 3;
/// 每 tick 压到中心列的质量（kg）——与金样 `40 kg / 600 tick` 同量级。
const MASS_PER_TICK: f32 = 40.0 / 600.0;

/// 一 tick 的工作量；返回累加器防死代码消除。
fn step(s: &mut SnowLayer, cx: f32, cz: f32, with_snow: bool) -> f32 {
    if with_snow {
        s.deposit_at(cx, cz, MASS_PER_TICK);
        let passes = s.settle(1);
        black_box(s.max_slope_tan()) + passes as f32
    } else {
        black_box(s.total_mass())
    }
}

/// 一档的 ms/tick（3 跑取最小）。
fn bench(with_snow: bool) -> (f64, f32) {
    let mut best = f64::INFINITY;
    let mut sink = 0.0f32;
    for _ in 0..REPS {
        let base = HeightField::flat(0.0, 0.0, N, N, SPACING, 0.0);
        let (cx, cz) = (
            base.origin_x + base.spacing * (N / 2) as f32,
            base.origin_z + base.spacing * (N / 2) as f32,
        );
        let mut s = SnowLayer::with_repose_tan(&base, DENSITY, REPOSE_TAN);
        for _ in 0..WARMUP {
            sink += step(&mut s, cx, cz, with_snow);
        }
        let t0 = Instant::now();
        for _ in 0..TICKS {
            sink += step(&mut s, cx, cz, with_snow);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        best = best.min(ms);
    }
    (best, sink)
}

fn main() {
    let (off, sink_off) = bench(false);
    let (on, sink_on) = bench(true);
    println!(
        "积雪层（{N}x{N} = {} 列 × {TICKS} tick，release，3 跑取最小）",
        N * N
    );
    println!("  关（层存在、不做雪功）  {off:8.4} ms/tick");
    println!(
        "  开（点源沉积 + 松弛 1 遍） {on:8.4} ms/tick ｜ 每列 {:.2} ns/tick",
        on * 1e6 / (N * N) as f64
    );
    println!("  累加器（防死代码消除）：off {sink_off:+.4e} / on {sink_on:+.4e}");
}
