//! **W23 积水 → 流体金样**（地形侧 `vxl-phys-terrain::pond` + 流体侧
//! `vxl-phys-fluid::fluid_access::pond_layer`；门面是唯一同时看得见两者的那一层）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w23_pond_layer 1200`
//!
//! 场景：4×2 格（格边 0.5 m ⇒ 2 m × 1 m 地面）、按列雨强 `[2000, 800, 300, 100]` mm/h
//! （≈ 33 / 13 / 5 / 1.7 mm/min；前两档是实测过的短时极端暴雨量级），每 tick 雨 + 蒸发
//! 2 mm/h + 排水成粒子；地面是一块 **6 m × 3 m** 的边界盒（顶面 y = 0），比 2 m × 1 m 的积水区
//! 四周各宽 1~2 m —— **板边不留余量的话，摊开的水会从板边滑出去**（实测 2 m × 1 m 的板：
//! 54 粒里 48~50 粒从 x = −0.05 / z = −0.08 这类板外位置掉下去，与「穿隧」无关）。
//!
//! **托住的判据口径**（两条都改过，别再按直觉写）：
//! · 静止薄层的平衡位置**在表面以下**（Akinci 两层边界粒子在 y = −0.025 / −0.075，即表面之内
//!   ⇒ 水停在 y ≈ −0.03 ~ −0.05）⇒ 「不穿透」判的是**没有粒子掉到地面底面（y = −0.2）以下**；
//! · `boundary_reactions()` 是**体受到的力** ⇒ 托住水的地面被**往下压**（y 分量为负），
//!   静平衡时它的量级就是水的重量（冻结读数：54 粒 ⇒ 反作用 −63.023285 N / 水重 65.576500 N / 托举比 0.9611）。
//!
//! **换算口径（物理上自洽的那一条）**：粒子体积 `spacing³ = 1.25e-4 m³` 摊在 `0.25 m²` 的格上
//! = `5e-4 m = 500 µm` ⇒ `quanta_per_particle = 500`；阈值 `spawn_q = 1000 µm`（1 mm 积水），
//! 即"格里的水超过 1 mm 的部分变成流体粒子"。
//!
//! 冻结读数：累计生成粒子数 / 末态流体粒子数 / 三态格数 / 合计入账·蒸发·径流 / 地面反作用 y /
//! 末态最低 y / 位置 FNV-1a（两个 `f32` 存**位模式**——十进制往返对 7 位有效数字会失真）；
//! 外加五条物理判据：栅格三项恒等、生成器守恒、粒子数 = 生成数、没有粒子掉到地面底面以下、
//! 地面反作用（向下）顶住 ≥ 90% 的水重。换代按 ADR-0004：改引擎动了读数 ⇒ 记旧值/新值/理由。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`/`.clone()`。
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::{Quat, Shape, Vec3};
use vxl_phys_fluid::fluid_access::pond_layer::spawn_fluid_particles;
use vxl_phys_fluid::{BodyPose, FluidConfig, FluidFamily, FluidSystem};
use vxl_phys_terrain::pond::{PondConfig, PondSpawner};
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid, DRY, WET};

const NX: usize = 4;
const NZ: usize = 2;
/// 格边（m）：4×2 格 ⇒ 2 m × 1 m 地面。
const GRID_EDGE: f32 = 0.5;
/// 流体晶格间距（m）。
const SPACING: f32 = 0.05;
/// 每格每层的槽位数（`GRID_EDGE / SPACING`）。
const PER_SIDE: usize = 10;
/// 一个粒子折合多少量子（`spacing³ / GRID_EDGE² = 5e-4 m = 500 µm`）。
const QPP: u32 = 500;
/// 生成阈值（量子）= 积水阈值：超过 1 mm 的水变成粒子。
const SPAWN_Q: u32 = 1000;
const WET_Q: u32 = 100;
const FLOOD_Q: u32 = 1000;
const POND_Q: u32 = 1_000_000;
const DT: f32 = 1.0 / 60.0;
const EVAP_MM_PER_H: f32 = 2.0;
/// 按列雨强（mm/h）。
const RATES: [f32; 4] = [2000.0, 800.0, 300.0, 100.0];
/// 地面盒的半厚（m）：顶面 y = 0、底面 y = −0.2。
const GROUND_HALF_Y: f32 = 0.1;
/// 地面盒的半长 / 半宽（m）：比积水区四周各宽 2 m / 1 m，摊开的水不会从板边滑出去。
const GROUND_HALF_XZ: (f32, f32) = (3.0, 1.5);
/// 重力加速度（m/s²，与 `FluidConfig::default().gravity` 同值）。
const G: f32 = 9.81;
/// 「地面托住了水」的最低托举比：反作用（向下）至少顶住 90% 的水重。
const SUPPORT_MIN_FRAC: f32 = 0.9;

struct Frozen {
    spawned: u64,
    fluid_len: usize,
    dry: usize,
    wet: usize,
    flooded: usize,
    inflow: u64,
    evap: u64,
    runoff: u64,
    reaction_y: f32,
    min_y: f32,
    pos_fnv: u64,
}

/// 冻结基线（配方 `1200`）：两个 `f32` 存位模式，避免十进制往返失真。
fn frozen() -> Frozen {
    Frozen {
        spawned: 54,
        fluid_len: 54,
        dry: 0,
        wet: 2,
        flooded: 6,
        inflow: 35552,
        evap: 88,
        runoff: 28376,
        reaction_y: f32::from_bits(0xc27c_17d8),
        min_y: f32::from_bits(0xbd04_0463),
        pos_fnv: 0x4405_4f3a_6171_a19a,
    }
}

struct Readings {
    spawned: u64,
    fluid_len: usize,
    dry: usize,
    wet: usize,
    flooded: usize,
    inflow: u64,
    evap: u64,
    runoff: u64,
    reaction_y: f32,
    min_y: f32,
    pos_fnv: u64,
    grid_conserved: bool,
    spawner_conserved: bool,
    count_matches: bool,
    on_ground: bool,
    held_by_ground: bool,
    weight: f32,
}

/// 按列铺满雨强（行主序）。
fn column_rates() -> Vec<f32> {
    let mut v = Vec::with_capacity(NX * NZ);
    for _ in 0..NZ {
        for ix in 0..NX {
            v.push(RATES[ix % RATES.len()]);
        }
    }
    v
}

/// 地面：6 m × 3 m 的盒，顶面在 y = 0（两层 Akinci 边界粒子）。
fn ground() -> (u32, Shape, BodyPose) {
    (
        1u32,
        Shape::Box {
            half: Vec3::new(GROUND_HALF_XZ.0, GROUND_HALF_Y, GROUND_HALF_XZ.1),
        },
        BodyPose {
            pos: Vec3::new(1.0, -GROUND_HALF_Y, 0.5),
            rot: Quat::IDENTITY,
            linvel: Vec3::ZERO,
            angvel: Vec3::ZERO,
        },
    )
}

/// 把 `(格索引, 粒子数)` 摊到格内子晶格：层内行主序铺满一层再往上叠。
///
/// **槽位起点是"该格累计已生成数 − 本批数"**：同一格在多个 tick 里陆续生成，
/// 若每批都从槽 0 重新铺，新粒子会与旧粒子**完全重合** ⇒ 核内 r = 0 ⇒ 密度奇异。
fn place(out: &[(usize, u32)], spawner: &PondSpawner, pos: &mut Vec<Vec3>) {
    for &(i, k) in out {
        let (ix, iz) = (i % NX, i / NX);
        let base = (spawner.spawned(ix, iz) - u64::from(k)) as usize;
        for j in base..base + k as usize {
            let layer = j / (PER_SIDE * PER_SIDE);
            let rem = j % (PER_SIDE * PER_SIDE);
            let (sx, sz) = (rem % PER_SIDE, rem / PER_SIDE);
            pos.push(Vec3::new(
                ix as f32 * GRID_EDGE + (sx as f32 + 0.5) * SPACING,
                (layer as f32 + 0.5) * SPACING,
                iz as f32 * GRID_EDGE + (sz as f32 + 0.5) * SPACING,
            ));
        }
    }
}

fn fnv_pos(pos: &[Vec3]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for p in pos {
        for c in [p.x, p.y, p.z] {
            for b in c.to_bits().to_le_bytes() {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
    }
    h
}

/// 跑满配方 tick，返回全部读数。
fn run(ticks: usize) -> Readings {
    let mut grid = WetnessGrid::new(
        NX,
        NZ,
        WetnessConfig {
            wet_q: WET_Q,
            flood_q: FLOOD_Q,
            pond_q: POND_Q,
        },
    );
    let mut spawner = PondSpawner::new(
        NX,
        NZ,
        PondConfig {
            spawn_q: SPAWN_Q,
            quanta_per_particle: QPP,
        },
    );
    let cfg = FluidConfig {
        family: FluidFamily::CpuPbf,
        ..FluidConfig::default()
    };
    let mut sys = FluidSystem::new(cfg, Vec3::ZERO, [0, 0, 0], SPACING);
    let nb = sys.set_boundary_particles(&[ground()]);
    assert!(nb > 0, "地面应当造出边界粒子");
    let rates = column_rates();
    let mut out: Vec<(usize, u32)> = Vec::new();
    let mut pos: Vec<Vec3> = Vec::new();
    let mut spawned = 0u64;
    for _ in 0..ticks {
        grid.rain_field(&rates, DT);
        grid.evaporate(EVAP_MM_PER_H, DT);
        spawned += spawner.drain(&mut grid, &mut out) as u64;
        if !out.is_empty() {
            pos.clear();
            place(&out, &spawner, &mut pos);
            spawn_fluid_particles(&mut sys, &pos);
        }
        sys.step(DT, &NoProviders);
    }

    let (mut dry, mut wet, mut flooded) = (0usize, 0usize, 0usize);
    let (mut inflow, mut evap, mut runoff) = (0u64, 0u64, 0u64);
    let mut grid_conserved = true;
    let mut spawner_conserved = true;
    for iz in 0..NZ {
        for ix in 0..NX {
            let l = grid.ledger(ix, iz);
            let d = grid.depth_q(ix, iz);
            inflow += l.inflow_q;
            evap += l.evap_q;
            runoff += l.runoff_q;
            if l.inflow_q != u64::from(d) + l.evap_q + l.runoff_q {
                grid_conserved = false;
            }
            if spawner.taken_q(ix, iz)
                != spawner.spawned(ix, iz) * u64::from(QPP) + u64::from(spawner.debt_q(ix, iz))
            {
                spawner_conserved = false;
            }
            match grid.phase(ix, iz) {
                DRY => dry += 1,
                WET => wet += 1,
                _ => flooded += 1,
            }
        }
    }
    let fpos = sys.positions();
    let min_y = fpos.iter().fold(f32::MAX, |a, p| a.min(p.y));
    let reaction_y = sys
        .boundary_reactions()
        .first()
        .map(|r| r.1.y)
        .unwrap_or(0.0);
    let weight = sys.len() as f32 * sys.particle_mass() * G;
    Readings {
        spawned,
        fluid_len: sys.len(),
        dry,
        wet,
        flooded,
        inflow,
        evap,
        runoff,
        reaction_y,
        min_y,
        pos_fnv: fnv_pos(fpos),
        grid_conserved,
        spawner_conserved,
        count_matches: spawned as usize == sys.len(),
        on_ground: min_y > -2.0 * GROUND_HALF_Y,
        held_by_ground: reaction_y < 0.0 && -reaction_y > SUPPORT_MIN_FRAC * weight,
        weight,
    }
}

fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

fn matches(r: &Readings, f: &Frozen) -> bool {
    r.spawned == f.spawned
        && r.fluid_len == f.fluid_len
        && r.dry == f.dry
        && r.wet == f.wet
        && r.flooded == f.flooded
        && r.inflow == f.inflow
        && r.evap == f.evap
        && r.runoff == f.runoff
        && r.reaction_y.to_bits() == f.reaction_y.to_bits()
        && r.min_y.to_bits() == f.min_y.to_bits()
        && r.pos_fnv == f.pos_fnv
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(1200);
    let r = run(ticks);

    println!(
        "w23_pond_layer：{NX}x{NZ} 格（格边 {GRID_EDGE} m）、按列雨强 {RATES:?} mm/h + 蒸发 {EVAP_MM_PER_H} mm/h / {ticks} tick"
    );
    println!(
        "  生成粒子 {} / 末态流体粒子 {}（每粒 {QPP} 量子，阈值 {SPAWN_Q} 量子）",
        r.spawned, r.fluid_len
    );
    println!(
        "  三态格数：干 {} / 湿 {} / 积水 {}；合计 入账 {} / 蒸发 {} / 径流 {}",
        r.dry, r.wet, r.flooded, r.inflow, r.evap, r.runoff
    );
    println!(
        "  地面反作用 y = {:.6} N（位模式 0x{:08x}；水重 {:.6} N，托举比 {:.4}）",
        r.reaction_y,
        r.reaction_y.to_bits(),
        r.weight,
        -r.reaction_y / r.weight
    );
    println!(
        "  末态最低 y = {:.6} m（位模式 0x{:08x}），位置 FNV-1a 0x{:016x}",
        r.min_y,
        r.min_y.to_bits(),
        r.pos_fnv
    );

    let f = frozen();
    let bits = matches(&r, &f);
    if !(bits
        && r.grid_conserved
        && r.spawner_conserved
        && r.count_matches
        && r.on_ground
        && r.held_by_ground)
    {
        eprintln!(
            "❌ 金样基线 FAIL（w23_pond_layer / {ticks} tick）：读数 {} · 栅格守恒 {} · 生成器守恒 {} · 粒子数对账 {} · 不穿透 {} · 地面托住 {}",
            verdict(bits, "对", "不符"),
            verdict(r.grid_conserved, "误差 0", "不守恒"),
            verdict(r.spawner_conserved, "误差 0", "不守恒"),
            verdict(r.count_matches, "对", "不符"),
            verdict(r.on_ground, "是", "否"),
            verdict(r.held_by_ground, "是", "否")
        );
        eprintln!(
            "   实测 spawned={} len={} dry={} wet={} flooded={} inflow={} evap={} runoff={} react_y=0x{:08x} min_y=0x{:08x} fnv=0x{:016x}",
            r.spawned,
            r.fluid_len,
            r.dry,
            r.wet,
            r.flooded,
            r.inflow,
            r.evap,
            r.runoff,
            r.reaction_y.to_bits(),
            r.min_y.to_bits(),
            r.pos_fnv
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w23_pond_layer / {ticks} tick）");
}
