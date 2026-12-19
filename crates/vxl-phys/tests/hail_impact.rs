//! **W4.3 冰雹冲击的判据**（`HailExt::apply_hail_impacts`；模型见
//! `crates/vxl-phys/src/world_step/hail.rs`）。
//!
//! 钉五件事：
//! ① **深度标度**（路线图 W4.3 的判据）：量出来的坑深随速度按 `d ∝ v^{2/3}` 走，±10%；
//! ② **预算真的花在弹坑上**：挖掉的格数 = 域内占据格数、且 ≤ 能量预算；
//! ③ **单调**：速度越大坑越深、碎块越多；
//! ④ **触发口径**：低于 `min_speed` 不产生弹坑；
//! ⑤ **默认档零影响**：不调用这条 opt-in API 时体素体积一格不动。
//!
//! **坑深怎么量**：从 `VoxelVolume` 的**末态**逐列扫顶面，取"顶面下降量的最大值"。
//! 不读 `HailCrater::half_extent`（那是公式链上的中间量），量的是引擎状态里的几何。
//!
//! **为什么用盒形冰雹**：球形走 `contacts_sphere_voxel`（`depth = r − sdf(center)`），
//! 而 `sdf` 只看 `±1` 格邻域 ⇒ 半径超过约 2 格时退化成粗远界 `2h`、给出假穿透；
//! 盒形走 `contacts_box_voxel`（按盒 AABB 自适应取格）⇒ 不受限制。立方体边长 4 cm
//! ≡ 同体积球直径 ≈ 5 cm 的冰雹。
//!
//! 放**集成测试**而非 `src/tests.rs` 内联模块：后者受 `god.gate.json` 行数棘轮管（只准减），
//! 新文件只判阈值 —— 仓内加测试的既定通道（`tests/destruction_tiered.rs` 同款）。
//!
//! **缺值口径**：本文件是 `unwrap` 棘轮下的新文件（计数须为 0）⇒ 缺值一律走
//! `.ok_or(...)?` + 测试返回 `Result`（同 `vxl-phys-aero/tests/shear_wind.rs` 的写法），
//! 不用 `expect` —— 失败时由 `#[test]` 打印 `Error: "…"` 同样是硬失败。

use vxl_phys::core::Quat;
use vxl_phys::world_step::hail::{HailConfig, HailCrater};
use vxl_phys::{BodyBuildExt, HailExt, PhysConfig, ProviderExt, Shape, Vec3, World};
use vxl_phys_destruction::FragmentBudget;
use vxl_phys_terrain::voxel::VoxelVolume;

/// 体素格边长（m）：冰雹坑深要落在十几到二十几格，量化才小于 ±10%。
const STEP: f32 = 0.005;
const NX: u32 = 50;
const NY: u32 = 30;
const NZ: u32 = 50;
/// 冰雹：边长 4 cm 的立方体、密度 900 kg/m³（≡ 直径约 5 cm 的冰雹）。
const HAIL_HALF: f32 = 0.02;
const HAIL_DENSITY: f32 = 900.0;
/// 碎块密度（kg/m³）。
const DEBRIS_DENSITY: f32 = 1000.0;
/// 判据用的五档速度（m/s）：最大/最小 = 2.5 ⇒ 指数 2/3 下的坑深比 1.84。
const SPEEDS: [f32; 5] = [16.0, 22.0, 28.0, 34.0, 40.0];
/// 深度带：±10%（判在 `d` 上；换到 `d³/v²` 就是 `[0.729, 1.331]`）。
const BAND: f32 = 1.1;

/// **扫描用的参数** = 默认档 + `B10K` 碎块预算。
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

/// 一发冰雹：盒形冰雹**恰好贴住**顶面（离面间隙 0 ⇒ 第一子步就产生冲击记录，
/// 接触点 = 底面中心 = 表面点），初速沿 −y。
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

/// 一发的全部读数（`crater = None` ⇒ 这一发没落成弹坑）。
struct Shot {
    crater: Option<HailCrater>,
    depth: f32,
    removed: usize,
}

/// 打一发并量坑深（`apply` = 是否真的调用冰雹通道）。
fn shoot(speed: f32, cfg: &HailConfig, apply: bool) -> Result<Shot, &'static str> {
    let mut w = scene(speed);
    let floor_y = STEP * 0.5;
    let (before_tops, before_filled) = {
        let vol = w.providers().voxel(0).ok_or("体素域 0 缺失")?;
        (tops(vol), vol.filled_count())
    };
    w.step();
    let craters = if apply {
        w.apply_hail_impacts(0, cfg, DEBRIS_DENSITY)
    } else {
        Vec::new()
    };
    let (after_tops, after_filled) = {
        let vol = w.providers().voxel(0).ok_or("体素域 0 缺失")?;
        (tops(vol), vol.filled_count())
    };
    assert!(
        craters.len() <= 1,
        "一发冰雹最多一处弹坑，实得 {}",
        craters.len()
    );
    Ok(Shot {
        crater: craters.first().copied(),
        depth: pit_depth(&before_tops, &after_tops, floor_y),
        removed: before_filled - after_filled,
    })
}

/// 五档全打一遍（`sweep_cfg()`）。
fn sweep() -> Result<Vec<Shot>, &'static str> {
    SPEEDS
        .iter()
        .map(|&v| shoot(v, &sweep_cfg(), true))
        .collect()
}

/// **判据 ①（路线图 W4.3）**：坑深按 `d ∝ v^{2/3}` 走，±10%。
///
/// 不带 `powf`（`exp`/`log` 进冻结链会破坏跨平台逐位可复现）⇒ 立方后比：
/// `d³/v²` 应为常数；`d` 的 ±10% 带 ⇔ `d³` 的 `[0.9³, 1.1³] = [0.729, 1.331]`。
/// 锚点取**实测**几何中心 `√(r_min·r_max)`（ε 是材料自由参数，判据钉的是指数不是常数）。
#[test]
fn depth_follows_energy_scaling() -> Result<(), &'static str> {
    let shots = sweep()?;
    let mut readings: Vec<(HailCrater, f32)> = Vec::with_capacity(shots.len());
    for s in &shots {
        readings.push((s.crater.ok_or("每一发都该落成弹坑")?, s.depth));
    }
    for (c, d) in &readings {
        println!(
            "v={:.4} E={:.4} J 预算={} 格  域内={} 格  碎块={}  半长={:.5} m  坑深={:.5} m（{:.1} 格）",
            c.approach,
            c.energy,
            c.budget,
            c.voxels,
            c.shards,
            c.half_extent,
            d,
            d / STEP
        );
    }
    let ratios: Vec<f32> = readings
        .iter()
        .map(|(c, d)| d * d * d / (c.approach * c.approach))
        .collect();
    let lo = ratios.iter().fold(f32::INFINITY, |a, &r| a.min(r));
    let hi = ratios.iter().fold(f32::NEG_INFINITY, |a, &r| a.max(r));
    let mid = (lo * hi).sqrt();
    let band = BAND * BAND * BAND;
    for ((c, d), r) in readings.iter().zip(&ratios) {
        let rel = r / mid;
        assert!(
            (1.0 - rel).abs() <= band - 1.0,
            "v={} 坑深 {:.4} m 的 d³/v² = {:.6e} 偏离中心 {:.3}（应 ≤ ±{:.0}%@d）",
            c.approach,
            d,
            r,
            rel - 1.0,
            (BAND - 1.0) * 100.0
        );
    }
    Ok(())
}

/// **判据 ②**：预算真的花在弹坑上 —— 挖掉的格数 = 域内占据格数，且不超能量预算。
#[test]
fn budget_is_spent_on_the_crater() -> Result<(), &'static str> {
    for s in sweep()? {
        let c = s.crater.ok_or("每一发都该落成弹坑")?;
        assert_eq!(
            s.removed, c.voxels,
            "挖掉的格数应等于域内占据格数（Voronoi 预断裂是划分，不丢格）"
        );
        assert!(
            s.removed <= c.budget,
            "超预算：挖了 {} 格 > 预算 {} 格",
            s.removed,
            c.budget
        );
        assert!(
            s.removed * 2 > c.budget,
            "预算没花掉：只挖了 {} 格，预算 {} 格（弹坑不该比预算小一半）",
            s.removed,
            c.budget
        );
    }
    Ok(())
}

/// **判据 ③**：速度越大 ⇒ 坑越深、碎块越多。
#[test]
fn faster_means_deeper_and_more_shards() -> Result<(), &'static str> {
    let shots = sweep()?;
    for w in shots.windows(2) {
        let a = w[0].crater.ok_or("每一发都该落成弹坑")?;
        let b = w[1].crater.ok_or("每一发都该落成弹坑")?;
        assert!(
            w[1].depth > w[0].depth,
            "坑深应随速度单调：v={} → {:.4}，v={} → {:.4}",
            a.approach,
            w[0].depth,
            b.approach,
            w[1].depth
        );
        assert!(
            b.shards > a.shards,
            "碎块数应随能量单调：v={} → {}，v={} → {}",
            a.approach,
            a.shards,
            b.approach,
            b.shards
        );
    }
    Ok(())
}

/// **判据 ④**：碎块数不超 `FragmentBudget` 封顶（`B1K`）。
#[test]
fn shards_respect_budget_cap() -> Result<(), &'static str> {
    let cfg = HailConfig {
        voxels_per_shard: 1,
        ..HailConfig::default()
    };
    let s = shoot(SPEEDS[4], &cfg, true)?;
    let c = s.crater.ok_or("40 m/s 应落成弹坑")?;
    let cap = vxl_phys_destruction::impact_tiers::budget_cap(FragmentBudget::B1K) as usize;
    assert!(c.shards <= cap, "碎块数 {} 超 B1K 封顶 {}", c.shards, cap);
    assert!(c.shards > 0, "应当真的落成了碎块");
    Ok(())
}

/// **判据 ⑤**：低于 `min_speed` 不产生弹坑；高于它才有。
#[test]
fn below_min_speed_no_crater() -> Result<(), &'static str> {
    let cfg = HailConfig {
        min_speed: 30.0,
        ..sweep_cfg()
    };
    let slow = shoot(16.0, &cfg, true)?;
    assert!(slow.crater.is_none(), "16 m/s < min_speed 30 不该有弹坑");
    assert_eq!(slow.removed, 0, "16 m/s < min_speed 30 不该动体素");
    let fast = shoot(40.0, &cfg, true)?;
    assert!(fast.crater.is_some(), "40 m/s > min_speed 30 应有弹坑");
    assert!(fast.removed > 0, "40 m/s > min_speed 30 应挖掉体素");
    Ok(())
}

/// **判据 ⑥**：默认档零影响 —— 不调用这条 opt-in API 时体素体积一格不动。
#[test]
fn opt_in_default_untouched() -> Result<(), &'static str> {
    let s = shoot(40.0, &HailConfig::default(), false)?;
    assert!(s.crater.is_none(), "没调用冰雹通道就没有弹坑读数");
    assert_eq!(s.removed, 0, "没调用冰雹通道就不该动体素");
    assert_eq!(s.depth, 0.0, "没调用冰雹通道就不该有坑");
    Ok(())
}

/// **判据 ⑦**：可复现 —— 同参数两发逐位一致。
#[test]
fn reproducible() -> Result<(), &'static str> {
    let cfg = sweep_cfg();
    for &v in &SPEEDS {
        let a = shoot(v, &cfg, true)?;
        let b = shoot(v, &cfg, true)?;
        let ca = a.crater.ok_or("每一发都该落成弹坑")?;
        let cb = b.crater.ok_or("每一发都该落成弹坑")?;
        assert_eq!(a.depth.to_bits(), b.depth.to_bits(), "v={v} 坑深位模式");
        assert_eq!(a.removed, b.removed, "v={v} 挖掉的格数");
        assert_eq!(ca.shards, cb.shards, "v={v} 碎块数");
        assert_eq!(
            ca.half_extent.to_bits(),
            cb.half_extent.to_bits(),
            "v={v} 弹坑半长位模式"
        );
    }
    Ok(())
}
