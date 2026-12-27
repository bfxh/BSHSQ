//! **W2.3 积水 → 流体（门面端到端）判据**（地形侧 `vxl_phys_terrain::pond` × 流体侧
//! `vxl_phys_fluid::fluid_access::pond_layer`——只有门面这一层同时看得见两者）。
//!
//! 判据：
//! 1. **关档整条链零影响**：`quanta_per_particle == 0` ⇒ 一粒不生成、流体侧空转（`len() == 0`、
//!    边界粒子数不变），且栅格的打包字节与三本账与**从没接过生成器**的对照组逐位相同。
//! 2. **生成的全部到了流体里**：累计生成数 == 末态流体粒子数（跨仓交接不丢粒）。
//! 3. **守恒链跨两仓同时成立**：逐格 `抽走 == 生成 × 每粒量子 + 债务`（生成器侧）与
//!    `入账 == 在格 + 蒸发 + 径流`（栅格侧）——两者都是整数 ⇒ 零容差。
//! 4. **水留在地面上**：没有粒子掉到表面以下 0.1 m，且地面反作用**向下**（被压的是地面）
//!    并顶住至少一半水重。⚠️ 薄层的平衡位置在**表面以下**（Akinci 两层边界粒子在表面之内，
//!    水停在 y ≈ −0.03 ~ −0.05）⇒ 不许按 `y > 0` 判。
//! 5. **确定性**：同配方跑两次 ⇒ 粒子数 / 位置位模式 / 账本逐位相同。
//!
//! 夹具刻意比金样小（2×1 格、3 m × 2 m × 0.2 m 的地面、240 tick）：判据不依赖规模，
//! 只要真的生成粒子。**为什么地面要「又薄又宽」**（实测口径，别再按直觉改）：
//! · 托不托得住 = 水面粒子从边界层拿到的密度 = 边界粒子质量 × 核半径内**够得着的层数**；
//! · 薄板（半厚 0.1）顶面两层在 y = −0.025 / −0.075，底面两层在 −0.125 / −0.175 —— 底面那两层
//!   离水面只有 0.07 m，**在水核半径内**，给水面补了一份密度；加厚到半厚 0.5 反而把底面推到
//!   −1 m 之外，边界质量比升到 0.990 却丢了这份补充 ⇒ 单粒子照样沉穿（实测 6 粒只留 1 粒）；
//! · 长宽也要够：Akinci 自洽标定 `V_b = 1 / mean(Σ_b W)` 取**全身平均**，棱边粒子同时看得见
//!   顶面与侧面两套格点 ⇒ `Σ_b W` 偏大 ⇒ `V_b` 偏小 ⇒ 边界质量偏小。半长宽 (1.0, 0.75) 只有
//!   0.851 ⇒ 托不住（6 粒只留 2 粒）；(1.5, 1.0) 升到 0.904 ⇒ 6/6 全留、反作用 ≈ 水重。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()` / glob `use`（新文件零基线）。
use std::sync::OnceLock;
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::{Quat, Shape, Vec3};
use vxl_phys_fluid::fluid_access::pond_layer::spawn_fluid_particles;
use vxl_phys_fluid::{BodyPose, FluidConfig, FluidFamily, FluidSystem};
use vxl_phys_terrain::pond::{PondConfig, PondSpawner};
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid};

const NX: usize = 2;
const NZ: usize = 1;
/// 格边（m）：2×1 格 ⇒ 1 m × 0.5 m 积水区。
const GRID_EDGE: f32 = 0.5;
/// 流体晶格间距（m）。
const SPACING: f32 = 0.05;
/// 每格每层的槽位数（`GRID_EDGE / SPACING`）。
const PER_SIDE: usize = 10;
/// 一个粒子折合多少量子（`spacing³ / GRID_EDGE² = 500 µm`）。
const QPP: u32 = 500;
/// 生成阈值（量子）= 积水阈值：超过 1 mm 的水变成粒子。
const SPAWN_Q: u32 = 1000;
const WET_Q: u32 = 100;
const FLOOD_Q: u32 = 1000;
const POND_Q: u32 = 1_000_000;
const DT: f32 = 1.0 / 60.0;
const EVAP_MM_PER_H: f32 = 2.0;
/// 按列雨强（mm/h）：夹具只为在 240 tick 里攒出几粒水，量级本身不参与任何判据。
const RATES: [f32; 2] = [3600.0, 1800.0];
const TICKS: usize = 240;
/// 地面盒的半厚（m）：顶面 y = 0、底面 y = −0.2（**薄板**：底面两层在水核半径内，见文件头）。
const GROUND_HALF_Y: f32 = 0.1;
/// 地面盒的半长 / 半宽（m）：3 m × 2 m，比 1 m × 0.5 m 的积水区四周各宽 1.0 / 0.75 m
/// （摊开的水不会从板边滑出去；也是实测能托住薄层的那一档）。
const GROUND_HALF_XZ: (f32, f32) = (1.5, 1.0);
/// 「不穿透」的深度阈值（m）：没有粒子掉到表面以下这么深。
const MAX_SINK: f32 = 0.1;
/// 重力加速度（m/s²，与 `FluidConfig::default().gravity` 同值）。
const G: f32 = 9.81;

/// 一次端到端跑的全部读数（关档与开档共用）。
struct Outcome {
    spawned: u64,
    fluid_len: usize,
    boundary_count: usize,
    /// 位置位模式（每粒 x/y/z 三项）。
    pos_bits: Vec<u32>,
    /// 栅格相态打包字节。
    grid_bytes: Vec<u8>,
    /// 逐格 `(入账, 蒸发, 径流, 在格水深)`。
    ledger: Vec<(u64, u64, u64, u32)>,
    spawner_conserved: bool,
    grid_conserved: bool,
    min_y: f32,
    reaction_y: f32,
    /// 末态水的重量（N）。
    weight: f32,
}

fn wet_cfg() -> WetnessConfig {
    WetnessConfig {
        wet_q: WET_Q,
        flood_q: FLOOD_Q,
        pond_q: POND_Q,
    }
}

fn rates() -> Vec<f32> {
    let mut v = Vec::with_capacity(NX * NZ);
    for _ in 0..NZ {
        for ix in 0..NX {
            v.push(RATES[ix % RATES.len()]);
        }
    }
    v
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

/// 把 `(格索引, 粒子数)` 摊到格内子晶格：槽位起点 = 该格累计已生成数 − 本批数（各批不重合）。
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

fn ledger_of(grid: &WetnessGrid) -> Vec<(u64, u64, u64, u32)> {
    let mut v = Vec::with_capacity(NX * NZ);
    for iz in 0..NZ {
        for ix in 0..NX {
            let l = grid.ledger(ix, iz);
            v.push((l.inflow_q, l.evap_q, l.runoff_q, grid.depth_q(ix, iz)));
        }
    }
    v
}

/// 跑满配方；`qpp == 0` 即关档。
fn run(qpp: u32) -> Outcome {
    let mut grid = WetnessGrid::new(NX, NZ, wet_cfg());
    let mut spawner = PondSpawner::new(
        NX,
        NZ,
        PondConfig {
            spawn_q: SPAWN_Q,
            quanta_per_particle: qpp,
        },
    );
    let cfg = FluidConfig {
        family: FluidFamily::CpuPbf,
        ..FluidConfig::default()
    };
    let mut sys = FluidSystem::new(cfg, Vec3::ZERO, [0, 0, 0], SPACING);
    let nb = sys.set_boundary_particles(&[ground()]);
    assert!(nb > 0, "地面应当造出边界粒子");
    let rates = rates();
    let mut out: Vec<(usize, u32)> = Vec::new();
    let mut pos: Vec<Vec3> = Vec::new();
    let mut spawned = 0u64;
    for _ in 0..TICKS {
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

    let mut spawner_conserved = true;
    let mut grid_conserved = true;
    for iz in 0..NZ {
        for ix in 0..NX {
            let l = grid.ledger(ix, iz);
            if l.inflow_q != u64::from(grid.depth_q(ix, iz)) + l.evap_q + l.runoff_q {
                grid_conserved = false;
            }
            if spawner.taken_q(ix, iz)
                != spawner.spawned(ix, iz) * u64::from(qpp) + u64::from(spawner.debt_q(ix, iz))
            {
                spawner_conserved = false;
            }
        }
    }

    let fpos = sys.positions();
    let mut pos_bits = Vec::with_capacity(fpos.len() * 3);
    for p in fpos {
        pos_bits.push(p.x.to_bits());
        pos_bits.push(p.y.to_bits());
        pos_bits.push(p.z.to_bits());
    }
    let min_y = fpos.iter().fold(f32::MAX, |a, p| a.min(p.y));
    let reaction_y = sys
        .boundary_reactions()
        .first()
        .map(|r| r.1.y)
        .unwrap_or(0.0);
    Outcome {
        spawned,
        fluid_len: sys.len(),
        boundary_count: sys.boundary_count(),
        pos_bits,
        grid_bytes: grid.packed_bytes().to_vec(),
        ledger: ledger_of(&grid),
        spawner_conserved,
        grid_conserved,
        min_y,
        reaction_y,
        weight: sys.len() as f32 * sys.particle_mass() * G,
    }
}

/// 开档配方只跑一次（其余判据共用这份读数）。
fn shared() -> &'static Outcome {
    static ON: OnceLock<Outcome> = OnceLock::new();
    ON.get_or_init(|| run(QPP))
}

/// 关档：栅格与"从没接过生成器"的对照组逐位相同，流体侧一粒不生。
#[test]
fn off_switch_leaves_grid_and_fluid_untouched() {
    let off = run(0);
    assert_eq!(off.spawned, 0, "关档不该生成粒子");
    assert_eq!(off.fluid_len, 0, "关档不该有流体粒子");
    assert!(off.pos_bits.is_empty(), "关档不该留下任何流体位置");
    assert_eq!(
        off.boundary_count,
        shared().boundary_count,
        "关档不该动边界粒子"
    );
    // 对照组：同配方下雨 + 蒸发，全程不接生成器。
    let mut control = WetnessGrid::new(NX, NZ, wet_cfg());
    let rates = rates();
    for _ in 0..TICKS {
        control.rain_field(&rates, DT);
        control.evaporate(EVAP_MM_PER_H, DT);
    }
    assert_eq!(
        off.grid_bytes,
        control.packed_bytes().to_vec(),
        "关档改动了相态打包字节"
    );
    assert_eq!(
        off.ledger,
        ledger_of(&control),
        "关档改动了栅格三本账或在格水深"
    );
}

/// 生成的全部到了流体里（跨仓交接不丢粒）。
#[test]
fn every_spawned_particle_reaches_the_fluid() {
    let on = shared();
    assert!(on.spawned > 0, "夹具必须真的生成粒子（否则下面全是空断言）");
    assert_eq!(
        on.fluid_len, on.spawned as usize,
        "累计生成 {} 粒，末态流体只有 {} 粒",
        on.spawned, on.fluid_len
    );
}

/// 守恒链跨两仓同时成立（整数 ⇒ 零容差）。
#[test]
fn conservation_chain_holds_across_both_crates() {
    let on = shared();
    assert!(
        on.spawner_conserved,
        "生成器侧不守恒：抽走 ≠ 生成 × 每粒量子 + 债务"
    );
    assert!(on.grid_conserved, "栅格侧不守恒：入账 ≠ 在格 + 蒸发 + 径流");
}

/// 水留在地面上：没有粒子掉到表面以下 0.1 m，地面反作用向下（托住水的是被压的地面）。
#[test]
fn water_stays_on_the_ground() {
    let on = shared();
    assert!(
        on.min_y > -MAX_SINK,
        "有粒子沉到表面以下 {:.3} m：min_y = {}",
        MAX_SINK,
        on.min_y
    );
    assert!(
        on.reaction_y < 0.0,
        "地面反作用应向下（负 y），实测 {}",
        on.reaction_y
    );
}

/// 地面确实在托着水：反作用（向下）至少顶住一半水重。
#[test]
fn ground_carries_at_least_half_the_water_weight() {
    let on = shared();
    assert!(
        -on.reaction_y > 0.5 * on.weight,
        "地面只托住 {:.3} N / 水重 {:.3} N",
        -on.reaction_y,
        on.weight
    );
}

/// 同配方两次 ⇒ 逐位相同。
#[test]
fn same_recipe_gives_identical_outcome() {
    let a = shared();
    let b = run(QPP);
    assert_eq!(a.spawned, b.spawned, "两次生成数不同");
    assert_eq!(a.fluid_len, b.fluid_len, "两次流体粒子数不同");
    assert_eq!(a.pos_bits, b.pos_bits, "两次位置位模式不同");
    assert_eq!(a.grid_bytes, b.grid_bytes, "两次相态打包字节不同");
    assert_eq!(a.ledger, b.ledger, "两次栅格账本不同");
    assert_eq!(
        a.reaction_y.to_bits(),
        b.reaction_y.to_bits(),
        "两次地面反作用不同"
    );
}
