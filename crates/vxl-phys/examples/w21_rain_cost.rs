//! **W2.1 雨滴的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w21_rain_cost`
//!
//! 口径同 `w13_pressure_cost.rs`：warmup 20 + 120 tick + 3 跑取最小。
//! 场景与 `w21_rain_cloth` 金样同款：12×12 四角钉住的 1 m 布 + 覆盖全布的雨（300 mm/h）。
//! 两档：**雨关**（`rate = 0` ⇒ 零滴 ⇒ `strike_cloth` 首行短路）与**雨开**。
//!
//! ⚠️ 绝对值**机器相关**；结论只看**比例**与"关档是否零成本"。
//! 新文件：`glob-gate` 对新增文件零基线 ⇒ 显式导入。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys::world_step::rain::{drop_mass_of, mm_per_hour, RainSystem};
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::Vec3;
use vxl_phys_soft::{ClothSheet, Stiffness};

const DT: f32 = 1.0 / 60.0;
const G: f32 = 9.81;
const VT: f32 = 6.5;
const DIAMETER: f32 = 0.004;
const FALL: f32 = 5.0;
const SIDE: f32 = 1.0;
const N: usize = 12;
const WARMUP: usize = 20;
const TICKS: usize = 120;
const REPS: usize = 3;

fn sheet() -> ClothSheet {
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
        if corners.contains(&i) {
            cloth.set_pinned(i, true);
        }
    }
    cloth
}

fn rain(rate_mm_h: f32) -> RainSystem {
    let mut rain = RainSystem::new(mm_per_hour(rate_mm_h), drop_mass_of(DIAMETER), VT);
    rain.origin = Vec3::new(0.0, FALL, 0.0);
    rain.extent = Vec3::new(SIDE, 0.0, SIDE);
    rain.floor_y = -1.0;
    rain.substeps = 4;
    rain
}

/// 一档的 `(ms/tick, 命中滴数, 累加器)`（3 跑取最小）。
fn bench(rate_mm_h: f32) -> (f64, u64, f32) {
    let g = Vec3::new(0.0, -G, 0.0);
    let mut best = f64::INFINITY;
    let mut hits = 0u64;
    let mut sink = 0.0f32;
    for _ in 0..REPS {
        let mut cloth = sheet();
        cloth.damping = 0.98;
        let mut rain = rain(rate_mm_h);
        for _ in 0..WARMUP {
            rain.step(DT, g);
            rain.strike_cloth(&mut cloth);
            cloth.step(DT, g, &NoProviders, 0, &[]);
        }
        hits = 0;
        let t0 = Instant::now();
        for _ in 0..TICKS {
            rain.step(DT, g);
            hits += black_box(rain.strike_cloth(&mut cloth)) as u64;
            cloth.step(DT, g, &NoProviders, 0, &[]);
            sink += black_box(rain.cloth_impulse.y);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        if ms < best {
            best = ms;
        }
    }
    (best, hits, sink)
}

fn main() {
    let (off, hits_off, sink) = bench(0.0);
    let (on, hits_on, _) = bench(300.0);
    println!(
        "雨滴（12x12 布 + 300 mm/h，{TICKS} tick，release，3 跑取最小）\n  \
         雨关 {off:8.3} ms/tick（命中 {hits_off}）\n  \
         雨开 {on:8.3} ms/tick（命中 {hits_on}）｜ 相对关档 {:+7.2}%\n  \
         累加器（防死代码消除）：{sink:+.4e}",
        (on - off) / off * 100.0
    );
}
