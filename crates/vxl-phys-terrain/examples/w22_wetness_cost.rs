//! **W2.2 地面湿度的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys-terrain --example w22_wetness_cost`
//!
//! 口径同 `w13_pressure_cost.rs` / `w21_rain_cost.rs`：warmup 20 + 120 tick + 3 跑取最小。
//! 场景：64×64 栅格（4096 格），按列非均匀雨强 `[300,120,60,30,15,6,4,1]` mm/h 循环铺满，
//! 每 tick `rain_field` + `evaporate(2 mm/h)`。
//! 两档：**开**（真雨 + 真蒸发）与**关**（全零雨强 + 零蒸发 ⇒ `positive()` 首行短路）。
//! ⚠️ 绝对值**机器相关**；结论只看比例与"关档是否零成本"。
//! 默认档另外**结构上**零影响：`WetnessGrid` 是调用方驱动的独立类型，门面不调用它。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid};

const NX: usize = 64;
const NZ: usize = 64;
const DT: f32 = 1.0 / 60.0;
const EVAP_MM_PER_H: f32 = 2.0;
const WARMUP: usize = 20;
const TICKS: usize = 120;
const REPS: usize = 3;
/// 每格内存（字节）：水深 4 + 三本账 24 + 两个余量 8 + 相态 0.25。
const BYTES_PER_CELL: f64 = 4.0 + 3.0 * 8.0 + 2.0 * 4.0 + 0.25;

fn cfg() -> WetnessConfig {
    WetnessConfig {
        wet_q: 4,
        flood_q: 12,
        pond_q: 20,
    }
}

/// 按列铺满雨强（行主序，八档循环）。
fn rates(open: bool) -> Vec<f32> {
    const BASE: [f32; 8] = [300.0, 120.0, 60.0, 30.0, 15.0, 6.0, 4.0, 1.0];
    let mut v = Vec::with_capacity(NX * NZ);
    for _ in 0..NZ {
        for ix in 0..NX {
            v.push(if open { BASE[ix % BASE.len()] } else { 0.0 });
        }
    }
    v
}

/// 一档的 `(ms/tick, 防死代码消除累加器)`（3 跑取最小）。
fn bench(open: bool) -> (f64, u64) {
    let mut best = f64::INFINITY;
    let mut sink = 0u64;
    let evap = if open { EVAP_MM_PER_H } else { 0.0 };
    for _ in 0..REPS {
        let mut g = WetnessGrid::new(NX, NZ, cfg());
        let field = rates(open);
        for _ in 0..WARMUP {
            g.rain_field(&field, DT);
            g.evaporate(evap, DT);
        }
        let t0 = Instant::now();
        for _ in 0..TICKS {
            g.rain_field(&field, DT);
            g.evaporate(evap, DT);
            sink += black_box(g.ledger(0, 0).inflow_q);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        if ms < best {
            best = ms;
        }
    }
    (best, sink)
}

fn main() {
    let (off, _) = bench(false);
    let (on, sink) = bench(true);
    let g = WetnessGrid::new(NX, NZ, cfg());
    let cells = (NX * NZ) as f64;
    println!(
        "地面湿度（{NX}x{NZ} 栅格 = {cells:.0} 格，{TICKS} tick，release，3 跑取最小）\n  \
         关档 {off:8.4} ms/tick（零雨强 + 零蒸发 ⇒ 首行短路）\n  \
         开档 {on:8.4} ms/tick（按列八档雨强 + 蒸发 {EVAP_MM_PER_H} mm/h）｜ 相对关档 {:+7.2}%\n  \
         累加器（防死代码消除）：{sink}\n  \
         内存口径：相态 2 bit/格 ⇒ ⌈格数/4⌉ = {} 字节；整型账 + 余量共 {BYTES_PER_CELL} B/格 ⇒ 合计 {:.1} KiB",
        (on - off) / off * 100.0,
        g.packed_bytes().len(),
        cells * BYTES_PER_CELL / 1024.0
    );
}
