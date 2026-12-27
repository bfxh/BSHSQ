//! **W2.3 积水 → 流体（跨两仓）的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w23_pond_cost`
//!
//! 口径同 `w21_rain_cost.rs` / `w22_wetness_cost.rs`：warmup 20 + 120 tick + 3 跑取最小。
//! 两段都**只切 W2.3 自己的开关** `quanta_per_particle`（雨与蒸发两档照跑）⇒ 两档之差就是本片的开销：
//! · **A 地形侧交接**：64×64 栅格（4096 格），按列八档雨强 + 蒸发 2 mm/h，每 tick 扫一遍
//!   `PondSpawner::drain`（关档 = `quanta_per_particle == 0` ⇒ 首行短路、一粒不生成、栅格不动）。
//!   台架步长取 1 s（不是 1/60 s）：让每格每 tick 的入账量级够大、真能凑出整粒与债务。
//! · **B 流体侧**：门面夹具（2×1 格、3 m × 2 m × 0.2 m 的地面），每 tick `drain` → 摊位置 →
//!   `spawn_fluid_particles`（关档 ⇒ 输出为空 ⇒ 插入早退、流体前缀恒为 0 粒）。**两个读数**：
//!   只测交接（不含 `sys.step`）与整链（含 `sys.step`）—— 关档整链是真零（`pbf::substep` 首行
//!   在 `n_fluid == 0` 时早退），所以整链两档不给百分比、只给绝对值。
//! ⚠️ 绝对值**机器相关**；结论只看比例与"关档是否零成本"。
//! 默认档另外**结构上**零影响：`PondSpawner` 调用方驱动，门面不调用它。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`/`.clone()`。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::{Quat, Shape, Vec3};
use vxl_phys_fluid::fluid_access::pond_layer::spawn_fluid_particles;
use vxl_phys_fluid::{BodyPose, FluidConfig, FluidFamily, FluidSystem};
use vxl_phys_terrain::pond::{PondConfig, PondSpawner};
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid};

const WARMUP: usize = 20;
const TICKS: usize = 120;
const REPS: usize = 3;

// —— A 段：地形侧交接 ——
const AX: usize = 64;
const AZ: usize = 64;
const A_DT: f32 = 1.0;
const A_EVAP: f32 = 2.0;
const A_SPAWN_Q: u32 = 20;
const A_QPP: u32 = 50;
/// 生成器每格内存（字节）：债务 4 + 抽走账 8 + 生成账 8。
const SPAWNER_BYTES_PER_CELL: f64 = 4.0 + 2.0 * 8.0;

// —— B 段：流体侧插入 + 推进（与门面判据同夹具）——
const BX: usize = 2;
const BZ: usize = 1;
const B_CELL: f32 = 0.5;
const SPACING: f32 = 0.05;
const PER_SIDE: usize = 10;
const B_QPP: u32 = 500;
const B_SPAWN_Q: u32 = 1000;
const B_WET_Q: u32 = 100;
const B_FLOOD_Q: u32 = 1000;
const B_POND_Q: u32 = 1_000_000;
const B_DT: f32 = 1.0 / 60.0;
const B_EVAP: f32 = 2.0;
const B_RATES: [f32; 2] = [3600.0, 1800.0];
const GROUND_HALF_Y: f32 = 0.1;
const GROUND_HALF_XZ: (f32, f32) = (1.5, 1.0);

fn wet_cfg() -> WetnessConfig {
    WetnessConfig {
        wet_q: B_WET_Q,
        flood_q: B_FLOOD_Q,
        pond_q: B_POND_Q,
    }
}

/// A 段雨强：按列八档循环铺满（行主序）。
fn a_rates() -> Vec<f32> {
    const BASE: [f32; 8] = [300.0, 120.0, 60.0, 30.0, 15.0, 6.0, 4.0, 1.0];
    let mut v = Vec::with_capacity(AX * AZ);
    for _ in 0..AZ {
        for ix in 0..AX {
            v.push(BASE[ix % BASE.len()]);
        }
    }
    v
}

/// A 段的 `(ms/tick, 防死代码消除累加器)`（3 跑取最小）。
fn bench_terrain(open: bool) -> (f64, u64) {
    let field = a_rates();
    let mut best = f64::INFINITY;
    let mut sink = 0u64;
    for _ in 0..REPS {
        let mut g = WetnessGrid::new(AX, AZ, wet_cfg());
        let mut sp = PondSpawner::new(
            AX,
            AZ,
            PondConfig {
                spawn_q: A_SPAWN_Q,
                quanta_per_particle: if open { A_QPP } else { 0 },
            },
        );
        let mut out: Vec<(usize, u32)> = Vec::new();
        for _ in 0..WARMUP {
            g.rain_field(&field, A_DT);
            g.evaporate(A_EVAP, A_DT);
            sp.drain(&mut g, &mut out);
        }
        let t0 = Instant::now();
        for _ in 0..TICKS {
            g.rain_field(&field, A_DT);
            g.evaporate(A_EVAP, A_DT);
            let total = sp.drain(&mut g, &mut out);
            sink += black_box(total as u64);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        if ms < best {
            best = ms;
        }
    }
    (best, sink)
}

/// 地面：3 m × 2 m × 0.2 m 的盒，顶面在 y = 0（两层 Akinci 边界粒子）。
fn ground() -> (u32, Shape, BodyPose) {
    (
        1u32,
        Shape::Box {
            half: Vec3::new(GROUND_HALF_XZ.0, GROUND_HALF_Y, GROUND_HALF_XZ.1),
        },
        BodyPose {
            pos: Vec3::new(0.5, -GROUND_HALF_Y, 0.25),
            rot: Quat::IDENTITY,
            linvel: Vec3::ZERO,
            angvel: Vec3::ZERO,
        },
    )
}

fn b_rates() -> Vec<f32> {
    let mut v = Vec::with_capacity(BX * BZ);
    for _ in 0..BZ {
        for ix in 0..BX {
            v.push(B_RATES[ix % B_RATES.len()]);
        }
    }
    v
}

/// 把 `(格索引, 粒子数)` 摊到格内子晶格：槽位起点 = 该格累计已生成数 − 本批数（各批不重合）。
fn place(out: &[(usize, u32)], spawner: &PondSpawner, pos: &mut Vec<Vec3>) {
    for &(i, k) in out {
        let (ix, iz) = (i % BX, i / BX);
        let base = (spawner.spawned(ix, iz) - u64::from(k)) as usize;
        for j in base..base + k as usize {
            let layer = j / (PER_SIDE * PER_SIDE);
            let rem = j % (PER_SIDE * PER_SIDE);
            let (sx, sz) = (rem % PER_SIDE, rem / PER_SIDE);
            pos.push(Vec3::new(
                ix as f32 * B_CELL + (sx as f32 + 0.5) * SPACING,
                (layer as f32 + 0.5) * SPACING,
                iz as f32 * B_CELL + (sz as f32 + 0.5) * SPACING,
            ));
        }
    }
}

/// B 段的 `(ms/tick, 末态流体粒子数, 防死代码消除累加器)`（3 跑取最小）；`with_step = false` 只测交接。
fn bench_fluid(open: bool, with_step: bool) -> (f64, usize, u64) {
    let rates = b_rates();
    let mut best = f64::INFINITY;
    let mut sink = 0u64;
    let mut fluid_len = 0usize;
    for _ in 0..REPS {
        let mut grid = WetnessGrid::new(BX, BZ, wet_cfg());
        let mut sp = PondSpawner::new(
            BX,
            BZ,
            PondConfig {
                spawn_q: B_SPAWN_Q,
                quanta_per_particle: if open { B_QPP } else { 0 },
            },
        );
        let cfg = FluidConfig {
            family: FluidFamily::CpuPbf,
            ..FluidConfig::default()
        };
        let mut sys = FluidSystem::new(cfg, Vec3::ZERO, [0, 0, 0], SPACING);
        let nb = sys.set_boundary_particles(&[ground()]);
        assert!(nb > 0, "地面应当造出边界粒子");
        let mut out: Vec<(usize, u32)> = Vec::new();
        let mut pos: Vec<Vec3> = Vec::new();
        for _ in 0..WARMUP {
            grid.rain_field(&rates, B_DT);
            grid.evaporate(B_EVAP, B_DT);
            sp.drain(&mut grid, &mut out);
            if !out.is_empty() {
                pos.clear();
                place(&out, &sp, &mut pos);
                spawn_fluid_particles(&mut sys, &pos);
            }
            if with_step {
                sys.step(B_DT, &NoProviders);
            }
        }
        let t0 = Instant::now();
        for _ in 0..TICKS {
            grid.rain_field(&rates, B_DT);
            grid.evaporate(B_EVAP, B_DT);
            sp.drain(&mut grid, &mut out);
            if !out.is_empty() {
                pos.clear();
                place(&out, &sp, &mut pos);
                spawn_fluid_particles(&mut sys, &pos);
            }
            if with_step {
                sys.step(B_DT, &NoProviders);
            }
            sink += black_box(sys.len() as u64);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        if ms < best {
            best = ms;
        }
        fluid_len = sys.len();
    }
    (best, fluid_len, sink)
}

fn main() {
    let (a_off, _) = bench_terrain(false);
    let (a_on, a_sink) = bench_terrain(true);
    let (h_off, _, _) = bench_fluid(false, false);
    let (h_on, _, _) = bench_fluid(true, false);
    let (b_off, b_len_off, _) = bench_fluid(false, true);
    let (b_on, b_len_on, b_sink) = bench_fluid(true, true);
    let cells = (AX * AZ) as f64;
    println!(
        "W2.3 积水→流体（{TICKS} tick，release，3 跑取最小；两档只切 quanta_per_particle）\n  \
         A 地形侧交接（{AX}x{AZ} 栅格 = {cells:.0} 格，按列八档雨强 + 蒸发 {A_EVAP} mm/h，步长 {A_DT} s）\n    \
         关档 {a_off:8.4} ms/tick（首行短路、一粒不生成）\n    \
         开档 {a_on:8.4} ms/tick（阈值 {A_SPAWN_Q} 量子 / 每粒 {A_QPP} 量子）｜ 相对关档 {:+7.2}%\n    \
         开档累加器（防死代码消除）：{a_sink}\n    \
         内存口径：生成器 {SPAWNER_BYTES_PER_CELL} B/格 ⇒ {cells:.0} 格 = {:.1} KiB（栅格自身的账见 w22_wetness_cost）\n  \
         B 流体侧（{BX}x{BZ} 格、3 m × 2 m × 0.2 m 地面，步长 1/60 s）\n    \
         交接（drain + 摊位置 + insert，不含推进）：关档 {h_off:8.4} ms/tick ｜ 开档 {h_on:8.4} ms/tick\n    \
         整链（含 `sys.step`）：关档 {b_off:8.4} ms/tick（末态流体 {b_len_off} 粒）｜ 开档 {b_on:8.4} ms/tick（末态流体 {b_len_on} 粒）\n    \
         ⚠️ 整链两档不给出百分比：关档流体前缀为空 ⇒ `pbf::substep` 首行早退（边界粒子不单独驱动），\
         关档读数是**真零**而不是「很小」；开档的代价主要来自流体推进本身（邻域网格含全部边界格点），\
         交接只占其中极小一部分 —— 这正是本片「省的是指令不是带宽」的另一半口径。\n    \
         整链开档累加器（防死代码消除）：{b_sink}",
        (a_on - a_off) / a_off * 100.0,
        cells * SPAWNER_BYTES_PER_CELL / 1024.0
    );
}
