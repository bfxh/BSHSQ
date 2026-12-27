//! `world_step::hail`：**W4.3 冰雹冲击** —— 用**能量预算**定弹坑大小，再交给既有破坏域
//! （Voronoi 预断裂）落成碎块。
//!
//! **为什么是扩展 trait**（同 `world_step::destruction` 的先例）：`god.gate.json` 把 `World`
//! 的方法数登记为**只准减**的债务、处置条目写明「域侧 API 拆成扩展 trait」⇒ 新能力走
//! `impl HailExt for World`。门面不调用它 ⇒ **默认档逐位不变**（四个冻结哈希都不走这条路径）。
//!
//! **模型**（能量标度，不是连续介质力学；判据钉的是标度律，不是绝对强度）：
//! 1. 冲击能量 `E = ½·m·v²`，`v` = 冲击记录里**沿接触法向的接近速度**（解算前快照）、
//!    `m` = 冲击体质量 —— 两个数都来自引擎自己的碰撞管线，不是调用方给的参数；
//! 2. 材料破碎比能 `ε`（J/m³）⇒ 这份能量能打碎的体素格数 `N = ⌊E / (ε·h³)⌋`（`h` = 格边长）；
//! 3. 弹坑域 = 以接触点为中心的立方体 `[c−R, c+R]³`，取**最大的 `R` 使域内占据格数 ≤ N**
//!    （二分；格数对 `R` 单调 ⇒ 唯一）。接触点在表面上 ⇒ 域的上半在空气里 ⇒ 实际挖掉的是
//!    **半立方体**：坑深 = `R`、坑体积 = `4R³`；
//! 4. 于是 `4R³ = E/ε` ⇒ `R = (m·v²/(8ε))^{1/3} ∝ v^{2/3}` —— **判据钉的就是这条标度**。
//!
//! **为什么"按格数预算"而不是"按公式给半径"**：代码里**从不计算深度**，只计算"能打碎几格"
//! 与"包住这么多格的最大立方体"。坑形因此依赖**真实的体素几何**（薄板会被打穿、孔洞会少算），
//! 判据量的是引擎状态里的坑深，不是把公式读回来。
//!
//! **如实登记形状**：弹坑是**方坑**（半立方体），不是半球 —— 既有破坏域的 Voronoi 预断裂
//! （`voronoi_fracture::extract`）按立方体域分块。形状常数只进 `V–R` 关系、**不进指数**。
//!
//! **如实登记触发口径**：冲击记录只覆盖 provider 对（`record_impacts` 只看 `Shape::Provider`
//! 那一侧），所以冰雹必须真的打在体素域上才计。**球形冰雹慎用**：`contacts_sphere_voxel` 的
//! `depth = r − sdf(center)` 依赖 `VoxelVolume::sdf` 的 `±1` 格邻域，半径超过约 2 格时
//! `sdf` 退化成粗远界 `2h` ⇒ 假穿透。立方体/盒形冰雹走 `contacts_box_voxel`（按盒 AABB
//! 自适应取格）⇒ 不受这个限制，本片的判据就用盒形冰雹。

use crate::{Aabb, Vec3, World};
use vxl_phys_destruction::FragmentBudget;
use vxl_phys_terrain::voxel::VoxelVolume;

/// Voronoi 种子的抖动幅度（相对弹坑盒）：与 `world_step::destruction` 同款常量。
const SEED_JITTER: f32 = 0.25;
/// 二分弹坑半长的迭代次数（相对分辨率 `2^-28` ⇒ 远细于体素量化）。
const BISECT_ROUNDS: usize = 28;
/// 预算格数封顶（防止 `E/ε` 溢出成天文数字时把 `usize` 撑爆）。
const BUDGET_CAP: f32 = 4.0e9;

/// **冰雹冲击参数**（调用方驱动；门面不调用 ⇒ 默认档零影响）。
#[derive(Debug, Clone, Copy)]
pub struct HailConfig {
    /// 材料破碎比能 ε（J/m³）：破坏 1 m³ 要花的能量。
    pub toughness: f32,
    /// 每个碎块平均含多少体素格（碎块尺度由材料定 ⇒ 能量只决定坑大小与块数）。
    pub voxels_per_shard: u32,
    /// 触发下限：接近速度低于它不当冰雹冲击（m/s）。
    pub min_speed: f32,
    /// 碎块数上限。
    pub budget: FragmentBudget,
}

impl Default for HailConfig {
    fn default() -> Self {
        Self {
            toughness: 8.7e3,
            voxels_per_shard: 256,
            min_speed: 5.0,
            budget: FragmentBudget::B1K,
        }
    }
}

/// **一次冰雹弹坑的读数**（返回给调用方；判据用它核对"引擎到底按什么速度打的"）。
#[derive(Debug, Clone, Copy)]
pub struct HailCrater {
    /// 接触点（世界系；弹坑域中心）。
    pub point: Vec3,
    /// 冲击体的接近速度（m/s，沿接触法向；解算前快照）。
    pub approach: f32,
    /// 冲击体质量（kg）。
    pub mass: f32,
    /// 冲击动能 E（J）。
    pub energy: f32,
    /// 弹坑域半长 R（m）。
    pub half_extent: f32,
    /// 能量预算 N（能打碎的格数）。
    pub budget: usize,
    /// 域内实际占据的格数（= 真正挖掉的格数）。
    pub voxels: usize,
    /// 本次落成的碎块数。
    pub shards: usize,
}

/// 冲击动能 `E = ½·m·v²`（`v` = 沿接触法向的接近速度）。
pub fn impact_energy(mass: f32, approach: f32) -> f32 {
    0.5 * mass * approach * approach
}

/// 能量预算能打碎多少体素格：`N = ⌊E / (ε·h³)⌋`；非有限 / 非正 ⇒ 0。
pub fn voxel_budget(energy: f32, toughness: f32, step: f32) -> usize {
    let per = toughness * step * step * step;
    if !(energy.is_finite() && per.is_finite() && per > 0.0) {
        return 0;
    }
    let n = (energy / per).floor();
    if n >= BUDGET_CAP {
        BUDGET_CAP as usize
    } else if n < 1.0 {
        0
    } else {
        n as usize
    }
}

/// 碎块数 = 挖掉的格数 / 每块格数（至少 1 块）。
pub fn shards_for(voxels: usize, voxels_per_shard: u32) -> usize {
    (voxels / voxels_per_shard.max(1) as usize).max(1)
}

/// `[min, max]` 内的占据格数 —— 与 `VoxelVolume::extract_where` **同一取格口径**
/// （`grid_of` 两端取整后夹回体积），所以它数的就是随后会被挖掉的那批格。
fn count_in_box(vol: &VoxelVolume, min: Vec3, max: Vec3) -> usize {
    let lo = vol.grid_of(min);
    let hi = vol.grid_of(max);
    let (nx, ny, nz) = vol.dims();
    let x1 = hi.0.min(nx as i32 - 1);
    let y1 = hi.1.min(ny as i32 - 1);
    let z1 = hi.2.min(nz as i32 - 1);
    let mut n = 0usize;
    for iz in lo.2.max(0)..=z1 {
        for iy in lo.1.max(0)..=y1 {
            for ix in lo.0.max(0)..=x1 {
                if vol.get(ix as u32, iy as u32, iz as u32) {
                    n += 1;
                }
            }
        }
    }
    n
}

/// 体积里离 `center` 最远的角到它的距离（二分上界：取到它时域已覆盖整个体积）。
fn far_corner(vol: &VoxelVolume, center: Vec3) -> f32 {
    let (nx, ny, nz) = vol.dims();
    let hi = vol.origin() + Vec3::new(nx as f32, ny as f32, nz as f32) * vol.step();
    (hi - center).length().max((center - vol.origin()).length())
}

/// **最大的 `R` 使 `[center−R, center+R]³` 内的占据格数 ≤ `budget`**；返回 `(R, 格数)`。
/// 格数对 `R` 单调（立方体嵌套）⇒ 二分唯一；`R = 0` 时格数为 0。
fn crater_half_extent(vol: &VoxelVolume, center: Vec3, budget: usize) -> (f32, usize) {
    let (mut lo, mut hi) = (0.0f32, far_corner(vol, center));
    let mut n = 0usize;
    for _ in 0..BISECT_ROUNDS {
        let mid = 0.5 * (lo + hi);
        let c = count_in_box(vol, center - Vec3::splat(mid), center + Vec3::splat(mid));
        if c <= budget {
            lo = mid;
            n = c;
        } else {
            hi = mid;
        }
    }
    (lo, n)
}

/// **W4.3 冰雹冲击**（opt-in；与默认的定半径弹坑路径并存）。
pub trait HailExt {
    /// 把本 tick 的冲击按**能量预算**转成 Voronoi 预断裂弹坑；返回每个弹坑的读数。
    ///
    /// 判据与默认破坏路径**同源**（`record_impacts` 的「沿接触法向接近速度」+ 只对动态体），
    /// 差别只有两处：① 触发量是**能量** `½·m·v²` 而不是冲量或固定半径；② 弹坑大小由
    /// 「预算能打碎几格」二分出来，而不是 `0.2 + 0.06·v` 那条线性式。
    ///
    /// 确定性：记录序 → 纯函数预算 → 二分（固定 28 轮）→ `seeds_jittered`（格点序）→
    /// `fracture_voronoi`（固定扫描序）⇒ 同输入同输出。
    fn apply_hail_impacts(&mut self, id: u32, cfg: &HailConfig, density: f32) -> Vec<HailCrater>;
}

impl HailExt for World {
    fn apply_hail_impacts(&mut self, id: u32, cfg: &HailConfig, density: f32) -> Vec<HailCrater> {
        // 先在**只读**扫描里收集冲击（按记录序 ⇒ 确定性）。
        let mut hits: Vec<(Vec3, f32, f32, f32)> = Vec::new();
        for rec in self.impacts.current() {
            if rec.provider != id || !self.bodies.is_dynamic(rec.body as usize) {
                continue;
            }
            if !(rec.approach.is_finite() && rec.approach >= cfg.min_speed) {
                continue;
            }
            let iu = rec.body as usize;
            let mass = 1.0 / self.bodies.inv_mass[iu].max(1e-9);
            hits.push((
                rec.point,
                rec.approach,
                mass,
                impact_energy(mass, rec.approach),
            ));
        }
        let mut out: Vec<HailCrater> = Vec::new();
        for (point, approach, mass, energy) in hits {
            // 只读腿：预算 + 二分（借用在此结束，后面要 `&mut self`）。
            let plan = {
                let Some(vol) = self.providers.voxel(id) else {
                    continue;
                };
                let budget = voxel_budget(energy, cfg.toughness, vol.step());
                if budget == 0 {
                    continue;
                }
                let (half, voxels) = crater_half_extent(vol, point, budget);
                if voxels == 0 {
                    continue;
                }
                (half, voxels, budget)
            };
            let (half, voxels, budget) = plan;
            let sites = shards_for(voxels, cfg.voxels_per_shard);
            let (min, max) = (point - Vec3::splat(half), point + Vec3::splat(half));
            let seeds = VoxelVolume::seeds_jittered(min, max, sites, SEED_JITTER);
            let shards = crate::world_body::voronoi_fracture::extract(
                self,
                id,
                Aabb { min, max },
                &seeds,
                density,
                cfg.budget,
            );
            out.push(HailCrater {
                point,
                approach,
                mass,
                energy,
                half_extent: half,
                budget,
                voxels,
                shards,
            });
        }
        out
    }
}
