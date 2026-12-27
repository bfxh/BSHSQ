//! **W3.1 积雪层**：高度场上的可堆积层——质量守恒 + 休止角松弛（`docs/WEATHER-ROADMAP.md` §3）。
//!
//! 判据在 `tests/snow.rs`、金样在 `examples/w31_snow_pile.rs`、代价台架在 `examples/w31_snow_cost.rs`。
//!
//! 口径：
//! · 状态是**每列的雪厚** `depth`（守恒量），地面 `base` 只读；`surface()` 物化出 `base + depth` 的
//!   `HeightField` ⇒ 可直接当 `CollisionProvider` 用（接上引擎碰撞路径，而不是只当数组）。
//! · **每列代表一个 `spacing²` 的柱体** ⇒ 层面积按列求和 `nx·nz·spacing²`（不是外接矩形；两者差一个
//!   边界半格。沉积与判据都按这一条，解析对账才自洽）。
//! · 松弛是 **Jacobi**（扫完再统一施加 ⇒ 与扫描顺序无关、可复现），**8 邻域**（轴向 `spacing`、
//!   对角 `√2·spacing`）——只管轴向的话对角坡会跑到 ~`√2·tanθ`，休止角就名不副实了。
//! · 每列**只给到"最陡那条边刚好贴住阈值"**（`give = min(最大超量, depth)`），再按各边超量比例分摊
//!   ⇒ 不超发、不振荡；又因为每份 `≤ 该边超量 < 该边落差`，`Σ h²` 严格下降 ⇒ **必然收敛**。
//! · 守恒：`scratch[i] -= give` 与 `scratch[j] += e·scale` 成对出现，总质量只受 f32 舍入影响。
//! · 边界：雪厚不为负（`give ≤ depth`）；**基底本身比休止角陡的地方修不了**（`depth = 0` 的列无雪可给），
//!   `settle` 会停在那里，`violations()` 仍如实计数。
//! · 不做：压实/融化/相变（W3.2）、风吹雪、积雪应力、冰面摩擦（W3.3）。
use crate::HeightField;

/// 8 邻域偏移（先轴向后对角）。
const NEIGHBORS: [(i32, i32); 8] = [
    (-1, 0),
    (1, 0),
    (0, -1),
    (0, 1),
    (-1, -1),
    (-1, 1),
    (1, -1),
    (1, 1),
];

/// 水的密度（kg/m³）：水当量速率换算用。
const RHO_W: f32 = 1000.0;

/// 一列对 8 个邻居的统计（一次走完，松弛与测量共用）。
#[derive(Default)]
struct EdgeStats {
    /// 超阈值的边数（每条无向边只会被高的一端数到一次）。
    violations: usize,
    /// 最陡下坡 `max((h_i − h_j)/d)`（只取正的）。
    max_slope: f32,
    /// 最大超量 `max(h_i − h_j − tanθ·d)`。
    worst: f32,
    /// 超量之和 `Σ(h_i − h_j − tanθ·d)`。
    total: f32,
}

/// 积雪层：调用方驱动的独立类型（门面不调用 ⇒ 默认档零影响）。
#[derive(Debug)]
pub struct SnowLayer {
    origin_x: f32,
    origin_z: f32,
    nx: usize,
    nz: usize,
    spacing: f32,
    base: Vec<f32>,
    depth: Vec<f32>,
    density: f32,
    repose_tan: f32,
    scratch: Vec<f32>,
    surface: HeightField,
}

impl SnowLayer {
    /// 从既有高度场建层（雪厚全 0）。`repose_deg` 是休止角（度）。
    pub fn new(base: &HeightField, density: f32, repose_deg: f32) -> Self {
        Self::with_repose_tan(base, density, repose_deg.to_radians().tan())
    }

    /// 同 `new`，但直接给 `tanθ` —— 冻结链上不出现 `tan`（金样与判据用这条，保证位级可复现）。
    pub fn with_repose_tan(base: &HeightField, density: f32, repose_tan: f32) -> Self {
        let nx = base.nx as usize;
        let nz = base.nz as usize;
        let heights: Vec<f32> = base.heights.to_vec();
        Self {
            origin_x: base.origin_x,
            origin_z: base.origin_z,
            nx,
            nz,
            spacing: base.spacing,
            base: heights,
            depth: vec![0.0; nx * nz],
            density,
            repose_tan,
            scratch: vec![0.0; nx * nz],
            surface: HeightField {
                origin_x: base.origin_x,
                origin_z: base.origin_z,
                nx: base.nx,
                nz: base.nz,
                spacing: base.spacing,
                heights: base.heights.to_vec(),
            },
        }
    }

    /// 层面积（列求和口径，m²）。
    pub fn area(&self) -> f32 {
        (self.nx * self.nz) as f32 * self.spacing * self.spacing
    }

    /// 某列的雪厚（m）。
    pub fn depth_ix(&self, ix: usize, iz: usize) -> f32 {
        self.depth[iz * self.nx + ix]
    }

    /// 最大雪厚（m）。
    pub fn max_depth(&self) -> f32 {
        self.depth.iter().copied().fold(0.0, f32::max)
    }

    /// 最小雪厚（m）——钉"不为负"。
    pub fn min_depth(&self) -> f32 {
        self.depth.iter().copied().fold(f32::INFINITY, f32::min)
    }

    /// 雪的总质量（kg）：`Σ depth · spacing² · ρ`。
    pub fn total_mass(&self) -> f32 {
        let per_depth = self.spacing * self.spacing * self.density;
        self.depth.iter().sum::<f32>() * per_depth
    }

    /// 全层均匀沉积 `mass_kg`（kg）。
    pub fn deposit_uniform(&mut self, mass_kg: f32) {
        if mass_kg.is_nan() || mass_kg <= 0.0 {
            return;
        }
        let per_column = mass_kg / (self.nx * self.nz) as f32;
        let dh = per_column / (self.spacing * self.spacing * self.density);
        for d in self.depth.iter_mut() {
            *d += dh;
        }
    }

    /// 按水当量速率（mm/h）沉积 `dt` 秒：质量 `ρ_w·R·A·dt`。
    pub fn deposit_rate(&mut self, mm_per_h: f32, dt: f32) {
        if mm_per_h.is_nan() || mm_per_h <= 0.0 || dt.is_nan() || dt <= 0.0 {
            return;
        }
        let mass = mm_per_h * 1e-3 / 3600.0 * dt * RHO_W * self.area();
        self.deposit_uniform(mass);
    }

    /// 把 `mass_kg` 压到 `(x, z)` 所在的那一列；层外返回 `false`。
    pub fn deposit_at(&mut self, x: f32, z: f32, mass_kg: f32) -> bool {
        if mass_kg.is_nan() || mass_kg <= 0.0 {
            return false;
        }
        let fx = (x - self.origin_x) / self.spacing;
        let fz = (z - self.origin_z) / self.spacing;
        if fx.is_nan() || fx < 0.0 || fz.is_nan() || fz < 0.0 {
            return false;
        }
        let ix = fx.floor() as usize;
        let iz = fz.floor() as usize;
        if ix >= self.nx || iz >= self.nz {
            return false;
        }
        let dh = mass_kg / (self.spacing * self.spacing * self.density);
        self.depth[iz * self.nx + ix] += dh;
        true
    }

    /// 松弛到不再有可搬运的雪（或跑满 `max_passes` 遍）；返回实际遍数。
    pub fn settle(&mut self, max_passes: usize) -> usize {
        let mut passes = 0;
        while passes < max_passes && self.relax_once() {
            passes += 1;
        }
        passes
    }

    /// 仍超阈值的边数（`depth = 0` 的高列修不了，会如实留在这里）。
    pub fn violations(&self) -> usize {
        let mut n = 0;
        for iz in 0..self.nz {
            for ix in 0..self.nx {
                n += self.column_edges(ix, iz, self.height_ix(ix, iz)).violations;
            }
        }
        n
    }

    /// 实测最陡下坡的 `tan`（休止角 = `atan` 它）。
    pub fn max_slope_tan(&self) -> f32 {
        let mut worst = 0.0f32;
        for iz in 0..self.nz {
            for ix in 0..self.nx {
                let st = self.column_edges(ix, iz, self.height_ix(ix, iz));
                worst = worst.max(st.max_slope);
            }
        }
        worst
    }

    /// 物化 `base + depth` 并返回高度场视图（可当 `CollisionProvider` 用）。
    pub fn surface(&mut self) -> &HeightField {
        for ((h, b), d) in self
            .surface
            .heights
            .iter_mut()
            .zip(self.base.iter())
            .zip(self.depth.iter())
        {
            *h = *b + *d;
        }
        &self.surface
    }

    fn height_ix(&self, ix: usize, iz: usize) -> f32 {
        let i = iz * self.nx + ix;
        self.base[i] + self.depth[i]
    }

    fn dist(&self, dx: i32, dz: i32) -> f32 {
        if dx == 0 || dz == 0 {
            self.spacing
        } else {
            self.spacing * std::f32::consts::SQRT_2
        }
    }

    fn neighbor(&self, ix: usize, iz: usize, dx: i32, dz: i32) -> Option<usize> {
        let jx = ix as i32 + dx;
        let jz = iz as i32 + dz;
        if jx < 0 || jz < 0 {
            return None;
        }
        let (jx, jz) = (jx as usize, jz as usize);
        if jx >= self.nx || jz >= self.nz {
            return None;
        }
        Some(jz * self.nx + jx)
    }

    fn column_edges(&self, ix: usize, iz: usize, hi: f32) -> EdgeStats {
        let mut st = EdgeStats::default();
        for (dx, dz) in NEIGHBORS {
            let Some(j) = self.neighbor(ix, iz, dx, dz) else {
                continue;
            };
            let d = self.dist(dx, dz);
            let drop = hi - (self.base[j] + self.depth[j]);
            st.max_slope = st.max_slope.max(drop / d);
            let e = drop - self.repose_tan * d;
            if e > 0.0 {
                st.violations += 1;
                st.worst = st.worst.max(e);
                st.total += e;
            }
        }
        st
    }

    /// 一遍 Jacobi 松弛；返回这一遍是否搬过雪。
    fn relax_once(&mut self) -> bool {
        for s in self.scratch.iter_mut() {
            *s = 0.0;
        }
        let mut moved = false;
        for iz in 0..self.nz {
            for ix in 0..self.nx {
                moved |= self.relax_column(ix, iz);
            }
        }
        for (d, s) in self.depth.iter_mut().zip(self.scratch.iter()) {
            *d += *s;
        }
        moved
    }

    fn relax_column(&mut self, ix: usize, iz: usize) -> bool {
        let i = iz * self.nx + ix;
        let have = self.depth[i];
        if have.is_nan() || have <= 0.0 {
            return false;
        }
        let hi = self.base[i] + have;
        let st = self.column_edges(ix, iz, hi);
        if st.worst.is_nan() || st.worst <= 0.0 {
            return false;
        }
        let give = st.worst.min(have);
        self.push_shares(ix, iz, hi, give / st.total);
        self.scratch[i] -= give;
        true
    }

    /// 按各边超量比例把 `scale` 系数下的雪分给超阈值的邻居（读的是**本遍未施加**的 `depth`）。
    fn push_shares(&mut self, ix: usize, iz: usize, hi: f32, scale: f32) {
        for (dx, dz) in NEIGHBORS {
            let Some(j) = self.neighbor(ix, iz, dx, dz) else {
                continue;
            };
            let e = hi - (self.base[j] + self.depth[j]) - self.repose_tan * self.dist(dx, dz);
            if e > 0.0 {
                self.scratch[j] += e * scale;
            }
        }
    }
}
