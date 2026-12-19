//! **W4.3 冰雹冲击金样**（模型 `vxl_phys::world_step::hail`；判据 `crates/vxl-phys/tests/hail_impact.rs`）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys --example w43_hail -- 1`
//!
//! 场景：满铺体素块（50×30×50 格、格边 5 mm）+ 边长 4 cm 的**盒形**冰雹（密度 900 kg/m³
//! ≡ 直径约 5 cm 的冰雹）恰好贴住顶面、初速沿 −y；跑 1 tick 后调 `apply_hail_impacts`
//! （能量预算 → 二分弹坑半长 → 既有 Voronoi 预断裂落碎块）。五档速度各打一发。
//!
//! **为什么用盒形**：球形走 `contacts_sphere_voxel`（`depth = r − sdf(center)`），而 `sdf` 只看
//! `±1` 格邻域 ⇒ 半径超过约 2 格时退化成粗远界、给出假穿透；盒形走 `contacts_box_voxel`
//! （按盒 AABB 自适应取格）⇒ 不受限制。
//!
//! 冻结 35 项：五档各自的 `approach` / `energy` / `half_extent` / **量出来的坑深**（4 个 `f32`
//! 位模式）与 `budget` / `voxels` / `shards`（3 个整数）。
//!
//! **坑深怎么量**：从 `VoxelVolume` 的**末态**逐列扫顶面，取"顶面下降量的最大值" —— 不读
//! `HailCrater::half_extent`（那是公式链上的中间量），量的是引擎状态里的几何。
//!
//! **结构断言**（基线之外同样判红）：① 坑深按 `d ∝ v^{2/3}` 走 ±10%（不带 `powf` ⇒ 立方后比
//! `d³/v²`，锚点取实测几何中心）；② 挖掉的格数 = 域内占据格数、≤ 能量预算、且 > 预算的一半；
//! ③ 速度越大坑越深、碎块越多；④ **默认档零影响**（不调用这条 opt-in API ⇒ 体素一格不动）。
//!
//! 判据链上只有 `+ − × ÷ sqrt floor`（`powf` 只出现在 `owner_map` 的候选网格里，而那张网格
//! **只裁候选、不改判据**）⇒ 跨平台逐位可复现。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`/`.clone()`。

use vxl_phys::core::Quat;
use vxl_phys::world_step::hail::{HailConfig, HailCrater};
use vxl_phys::{BodyBuildExt, HailExt, PhysConfig, ProviderExt, Shape, Vec3, World};
use vxl_phys_destruction::FragmentBudget;
use vxl_phys_terrain::voxel::VoxelVolume;

/// 门禁配方（打冰雹之前引擎跑几个 tick）。
const GATE_TICKS: usize = 1;
const STEP: f32 = 0.005;
const NX: u32 = 50;
const NY: u32 = 30;
const NZ: u32 = 50;
/// 冰雹：边长 4 cm 的立方体、密度 900 kg/m³（≡ 直径约 5 cm 的冰雹）。
const HAIL_HALF: f32 = 0.02;
const HAIL_DENSITY: f32 = 900.0;
/// 碎块密度（kg/m³）。
const DEBRIS_DENSITY: f32 = 1000.0;
/// 五档速度（m/s）：最大/最小 = 2.5 ⇒ 指数 2/3 下的坑深比 1.84。
const SPEEDS: [f32; 5] = [16.0, 22.0, 28.0, 34.0, 40.0];
/// 深度带：±10%（判在 `d` 上；换到 `d³/v²` 就是 `[0.729, 1.331]`）。
const BAND: f32 = 1.1;

/// 一发的读数。
struct Shot {
    crater: HailCrater,
    depth: f32,
    removed: usize,
}

/// 冻结基线（五档 × 7 项）。
struct Frozen {
    approach: [u32; 5],
    energy: [u32; 5],
    half_extent: [u32; 5],
    depth: [u32; 5],
    budget: [usize; 5],
    voxels: [usize; 5],
    shards: [usize; 5],
}

/// 只认门禁配方；其余返回 `None` ⇒ 打印"跳过"（本二进制仍可自由做实验）。
fn frozen(ticks: usize) -> Option<Frozen> {
    (ticks == GATE_TICKS).then_some(Frozen {
        approach: [
            0x4180_a76d,
            0x41b0_a76d,
            0x41e0_a76d,
            0x4208_53b6,
            0x4220_53b6,
        ],
        energy: [
            0x40ee_58bf,
            0x4160_b012,
            0x41b5_b09e,
            0x4205_cff6,
            0x4239_12fc,
        ],
        half_extent: [
            0x3d61_47ae,
            0x3d8f_5c29,
            0x3dae_147a,
            0x3dc2_8f5c,
            0x3dd7_0a3d,
        ],
        depth: [
            0x3d75_c28e,
            0x3d99_9999,
            0x3dae_147a,
            0x3dcc_cccc,
            0x3de1_47ad,
        ],
        budget: [6849, 12913, 20883, 30761, 42545],
        voxels: [6348, 12615, 20825, 30420, 38808],
        shards: [184, 484, 830, 1089, 1445],
    })
}

/// 扫描用的参数 = 默认档 + `B10K` 碎块预算。
///
/// 默认档 `B1K`（1024 块）在高速档会**截断**（超预算的盒按 `voronoi_fracture` 的口径回填成
/// 体素）⇒ 坑深与碎块数同时被封顶，标度与单调判据就都成了摆设。`B10K` 下五档都不触顶；
/// `toughness` / `voxels_per_shard` / `min_speed` 仍是默认档。
fn sweep_cfg() -> HailConfig {
    HailConfig {
        budget: FragmentBudget::B10K,
        ..HailConfig::default()
    }
}

/// 满铺的体素块（顶面 y = `NY·STEP`）。
fn block() -> VoxelVolume {
    let mut vol = VoxelVolume::new(Vec3::ZERO, STEP, NX, NY, NZ);
    vol.fill_box(
        Vec3::ZERO,
        Vec3::new(NX as f32 * STEP, NY as f32 * STEP, NZ as f32 * STEP),
    );
    vol
}

/// 一发冰雹：盒形冰雹**恰好贴住**顶面（离面间隙 0 ⇒ 第一子步就产生冲击记录，接触点 = 底面
/// 中心 = 表面点），初速沿 −y。
fn scene(speed: f32) -> World {
    let mut w = World::new(PhysConfig::default());
    w.add_voxel(block());
    let top = NY as f32 * STEP;
    let center = Vec3::new(
        NX as f32 * STEP * 0.5,
        top + HAIL_HALF,
        NZ as f32 * STEP * 0.5,
    );
    let stone = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(HAIL_HALF),
        },
        center,
        Quat::IDENTITY,
        HAIL_DENSITY,
    );
    w.bodies.linvel[stone as usize] = Vec3::new(0.0, -speed, 0.0);
    w
}

/// 每列最高占据格的**顶面** y（空列 ⇒ `f32::NEG_INFINITY`）。
fn column_top(vol: &VoxelVolume, ix: u32, iz: u32) -> f32 {
    let (_, ny, _) = vol.dims();
    for iy in (0..ny).rev() {
        if vol.get(ix, iy, iz) {
            return vol.grid_center(ix, iy, iz).y + 0.5 * vol.step();
        }
    }
    f32::NEG_INFINITY
}

/// 整块体积的顶面高度图（`iz` 外层、`ix` 内层）。
fn tops(vol: &VoxelVolume) -> Vec<f32> {
    let (nx, _, nz) = vol.dims();
    let mut out = Vec::with_capacity((nx * nz) as usize);
    for iz in 0..nz {
        for ix in 0..nx {
            out.push(column_top(vol, ix, iz));
        }
    }
    out
}

/// 坑深 = 各列顶面下降量的最大值（m）；整列被挖空时按体积底面算。
fn pit_depth(before: &[f32], after: &[f32], floor_y: f32) -> f32 {
    let mut d = 0.0f32;
    for (b, a) in before.iter().zip(after) {
        let drop = b - a.max(floor_y);
        if drop > d {
            d = drop;
        }
    }
    d
}

/// 跑 `ticks` tick；`cfg = None` ⇒ **不调用**冰雹通道（默认档零影响那条腿）。
/// 返回 `(挖掉的格数, 坑深, 弹坑读数)`。
fn run(speed: f32, cfg: Option<&HailConfig>, ticks: usize) -> (usize, f32, Vec<HailCrater>) {
    let mut w = scene(speed);
    let floor_y = STEP * 0.5;
    let Some(before) = w
        .providers()
        .voxel(0)
        .map(|vol| (tops(vol), vol.filled_count()))
    else {
        return (0, 0.0, Vec::new());
    };
    for _ in 0..ticks {
        w.step();
    }
    let craters = match cfg {
        Some(c) => w.apply_hail_impacts(0, c, DEBRIS_DENSITY),
        None => Vec::new(),
    };
    let Some(after) = w
        .providers()
        .voxel(0)
        .map(|vol| (tops(vol), vol.filled_count()))
    else {
        return (0, 0.0, craters);
    };
    (
        before.1 - after.1,
        pit_depth(&before.0, &after.0, floor_y),
        craters,
    )
}

/// 打一发并量坑深；没落成弹坑 ⇒ `None`。
fn shoot(speed: f32, cfg: &HailConfig, ticks: usize) -> Option<Shot> {
    let (removed, depth, craters) = run(speed, Some(cfg), ticks);
    Some(Shot {
        crater: *craters.first()?,
        depth,
        removed,
    })
}

/// 五档全打一遍（`sweep_cfg()`）；任一档没落成弹坑 ⇒ 丢掉整批。
fn sweep(ticks: usize) -> Vec<Shot> {
    let cfg = sweep_cfg();
    SPEEDS
        .iter()
        .map(|&v| shoot(v, &cfg, ticks))
        .collect::<Option<Vec<Shot>>>()
        .unwrap_or_default()
}

/// 判词（把内联 `if/else` 从 `main` 里挪出来 ⇒ 圈复杂度留在软阈内）。
fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

/// 打印读数与位模式。
fn report(shots: &[Shot], ticks: usize) {
    println!("w43_hail：盒形冰雹 {HAIL_HALF} m 半边 / {HAIL_DENSITY} kg/m³，引擎腿 {ticks} tick");
    for (v, s) in SPEEDS.iter().zip(shots) {
        let c = &s.crater;
        println!(
            "  v={v:>5} → 接近 {:.5} m/s · E {:.5} J · 预算 {} 格 · 域内 {} 格 · 碎块 {} · 半长 {:.5} m · 坑深 {:.5} m（{:.1} 格）",
            c.approach,
            c.energy,
            c.budget,
            c.voxels,
            c.shards,
            c.half_extent,
            s.depth,
            s.depth / STEP
        );
        println!(
            "    位模式 接近={:#010x} E={:#010x} 半长={:#010x} 坑深={:#010x}",
            c.approach.to_bits(),
            c.energy.to_bits(),
            c.half_extent.to_bits(),
            s.depth.to_bits()
        );
    }
}

/// 判据 ①：坑深按 `d ∝ v^{2/3}` 走 ±10%（立方后比 `d³/v²`，锚点取实测几何中心）。
fn scaling_ok(shots: &[Shot]) -> bool {
    let ratios: Vec<f32> = shots
        .iter()
        .map(|s| s.depth * s.depth * s.depth / (s.crater.approach * s.crater.approach))
        .collect();
    let lo = ratios.iter().fold(f32::INFINITY, |a, &r| a.min(r));
    let hi = ratios.iter().fold(f32::NEG_INFINITY, |a, &r| a.max(r));
    let mid = (lo * hi).sqrt();
    let band = BAND * BAND * BAND;
    ratios.iter().all(|r| (1.0 - r / mid).abs() <= band - 1.0)
}

/// 判据 ②：预算真的花在弹坑上（挖掉的 = 域内占据格数、≤ 预算、且 > 预算的一半）。
fn budget_ok(shots: &[Shot]) -> bool {
    shots.iter().all(|s| {
        s.removed == s.crater.voxels
            && s.removed <= s.crater.budget
            && s.removed * 2 > s.crater.budget
    })
}

/// 判据 ③：速度越大 ⇒ 坑越深、碎块越多。
fn monotone_ok(shots: &[Shot]) -> bool {
    shots
        .windows(2)
        .all(|w| w[1].depth > w[0].depth && w[1].crater.shards > w[0].crater.shards)
}

/// 判据 ④：默认档零影响 —— 不调用这条 opt-in API 时体素一格不动。
fn untouched_ok(ticks: usize) -> bool {
    let (removed, depth, _) = run(SPEEDS[4], None, ticks);
    removed == 0 && depth == 0.0
}

/// 四条结构断言。
fn structural(shots: &[Shot], ticks: usize) -> [bool; 4] {
    [
        scaling_ok(shots),
        budget_ok(shots),
        monotone_ok(shots),
        untouched_ok(ticks),
    ]
}

/// 逐项比对冻结基线；返回不符项。
fn compare(shots: &[Shot], fz: &Frozen) -> Vec<String> {
    let mut bad: Vec<String> = Vec::new();
    for (i, s) in shots.iter().enumerate() {
        let c = &s.crater;
        let got = [
            c.approach.to_bits(),
            c.energy.to_bits(),
            c.half_extent.to_bits(),
            s.depth.to_bits(),
        ];
        let want = [fz.approach[i], fz.energy[i], fz.half_extent[i], fz.depth[i]];
        let names = ["接近", "E", "半长", "坑深"];
        for k in 0..got.len() {
            if got[k] != want[k] {
                bad.push(format!(
                    "v={} {} {:#010x} ≠ 基线 {:#010x}",
                    SPEEDS[i], names[k], got[k], want[k]
                ));
            }
        }
        let got_i = [c.budget, c.voxels, c.shards];
        let want_i = [fz.budget[i], fz.voxels[i], fz.shards[i]];
        let names_i = ["预算", "域内", "碎块"];
        for k in 0..got_i.len() {
            if got_i[k] != want_i[k] {
                bad.push(format!(
                    "v={} {} {} ≠ 基线 {}",
                    SPEEDS[i], names_i[k], got_i[k], want_i[k]
                ));
            }
        }
    }
    bad
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(GATE_TICKS);
    if ticks == 0 {
        println!("（ticks = 0 ⇒ 没有冲击记录，跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    }

    let shots = sweep(ticks);
    if shots.len() != SPEEDS.len() {
        println!("（有档位没落成弹坑 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    }
    report(&shots, ticks);

    let Some(fz) = frozen(ticks) else {
        println!("（本配方无冻结基线 ⇒ 跳过基线判定；门禁配方 = {GATE_TICKS} tick）");
        return;
    };
    let ok = structural(&shots, ticks);
    if ok.iter().any(|b| !b) {
        eprintln!(
            "❌ 金样基线 FAIL（w43_hail / {ticks} tick）：深度标度 {} · 预算 {} · 单调 {} · 默认档零影响 {}",
            verdict(ok[0], "成立", "不成立"),
            verdict(ok[1], "成立", "不成立"),
            verdict(ok[2], "成立", "不成立"),
            verdict(ok[3], "成立", "不成立")
        );
        std::process::exit(1);
    }
    let bad = compare(&shots, &fz);
    if !bad.is_empty() {
        eprintln!(
            "❌ 金样基线 FAIL（w43_hail / {ticks} tick）：{}",
            bad.join("；")
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w43_hail / {ticks} tick）：35 项读数全对");
}
