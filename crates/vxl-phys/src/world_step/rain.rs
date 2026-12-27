//! `world_step::rain`：**W2.1 雨滴粒子**（非流体）+ 与布 / 刚体的冲量耦合。
//!
//! **为什么是独立系统、而不是 `World` 的一个域**：`World` 的成员数与方法数在 god 门基线上
//! **只准减**（`world_struct.rs` 23 字段 / 22 方法，且 `max_fn_lines` 基线为 0 ⇒ 连一次
//! "合法交换"的预算都没有）⇒ 新能力只能做成**调用方驱动**的独立类型（同 W1.2 `ShearWind`
//! 的先例）。门面**不调用**它 ⇒ 默认档**结构上**零影响（判据另钉"零滴时逐位不动"）。
//!
//! **物理**：
//! - **生成**：雨强 `R`（m/s）× 面积 × `ρ_w` 折成**滴数债务** `debt`，小数部分留到下一 tick
//!   ⇒ 质量逐滴守恒、**不用 RNG**；落点走 **R2 低差异序列**（Roberts 2018）⇒ 确定且均匀。
//! - **运动**：`a = g − κ·|v_rel|·v_rel`，`v_rel = v − wind`、`κ = |g|/v_t²`（终端速度恰为 `v_t`，
//!   风的斜率由此自然出现）。离散用**半隐式** `v_rel ← (v_rel + g·h)/(1 + κ·|v_rel|·h)`：
//!   把 `u' = (u + g·h)/(1 + κ·u·h)` 展开到 `h²` 与精确解的 Taylor 展开**逐项相同**（二阶精度），
//!   且对刚性拖曳无条件稳定。
//! - **命中**：线段（上一 tick 位置 → 本 tick 位置）扫过三角面 / 体形状 ⇒ **非弹性冲量**
//!   `J = m·(v_drop − v_surface)`（雨滴相对表面静止即被吸收）。
//!
//! **两条耦合腿的口径**（都对齐仓内既有契约）：
//! - **布**：写 `cloth.vel`（`Δv_i = J·w_i·inv_mass_i`，`w` = 重心权 ⇒ 动量与角动量都守恒：
//!   `Σ w_i·r_i × J = r_c × J`）。**必须在 `ClothSheet::step` 之前调用** —— XPBD 是位置式
//!   （`predict` 里 `prev = pos; pos += vel·h`，`write_back` 用 `(pos − prev)/h` 重算 `vel`），
//!   晚于 `predict` 的速度级注入会被吞（同 `cloth_medium::inject` 的段位）。全部命中按**调用时**
//!   的速度算完、再一次性施加（Jacobi 纪律）。
//! - **刚体**：写 `bodies.force/torque`，**冲量 ÷ `h_sub`**（`h_sub = dt/substeps`）—— 力累加器
//!   每子步被积分器消费并清零（`Integrator::integrate_velocities`），tick 前注入只被**一个**
//!   子步消费（同 `coupling::add_tick_torque` 与 `tests/angular_impulse_contract.rs`）。
//!
//! **边界（如实登记）**：体形状只支持 `Sphere` / `Box`（其余跳过）；同一 tick 内布与体都在
//! 路径上时**先布后体**（不做全场景最近命中）；落点网格是每次 `strike_cloth` 重建的均匀 XZ
//! 网格（代价 `O(滴 × 每格三角数)`）；`max_drops` 封顶时未生成的滴留在 `debt` 里（质量不丢）。
use vxl_phys_core::{BodySet, Quat, Shape, Vec3};
use vxl_phys_soft::ClothSheet;

/// 水的密度（kg/m³）。
const RHO_WATER: f32 = 1000.0;
/// R2 低差异序列的两个步长（Roberts 2018：`g = 1.32471795724474602596` 的解）。
const R2_U: f32 = 0.754_877_7;
const R2_W: f32 = 0.569_840_3;
/// 落点网格每边的格数。
const GRID_N: usize = 16;
/// 单 tick 最多生成多少滴（防一次 `debt` 爆量；超出部分留在 `debt` 里）。
const SPAWN_CAP: usize = 1 << 16;

/// 把"毫米/小时"换成 SI 雨强（m/s）：`1 mm/h = 1e-3 m / 3600 s`。
pub fn mm_per_hour(v: f32) -> f32 {
    v / 3.6e6
}

/// 直径 `d`（m）的球形雨滴质量 `ρ_w·π/6·d³`（kg）。
pub fn drop_mass_of(d: f32) -> f32 {
    RHO_WATER * (std::f32::consts::PI / 6.0) * d * d * d
}

/// 直径 `d`（m）的雨滴终端速度（m/s）：Atlas–Ulbrich / Gunn–Kinzer 拟合
/// `v_t = 9.65 − 10.3·exp(−0.6·d_mm)`（`d = 2 mm` ⇒ 6.55 m/s，Gunn–Kinzer 实测 6.49）。
/// ⚠️ 含 `exp` ⇒ 跨平台末位可能不同；要位级可复现就把 `terminal_speed` 显式给常数。
pub fn terminal_speed_of(d: f32) -> f32 {
    9.65 - 10.3 * (-0.6 * d * 1000.0).exp()
}

/// 一次线段-布面命中：三角序 + 线段参数 `t ∈ [0,1]` + 重心 `(u, v)`（第三个权 = `1 − u − v`）。
#[derive(Clone, Copy)]
struct Hit {
    tri: usize,
    t: f32,
    u: f32,
    v: f32,
}

/// 布面 XZ 均匀网格（每格装覆盖它的三角序；`strike_cloth` 每次重建）。
#[derive(Default)]
struct TriGrid {
    min_x: f32,
    max_x: f32,
    min_z: f32,
    max_z: f32,
    inv_cx: f32,
    inv_cz: f32,
    nx: usize,
    nz: usize,
    cells: Vec<Vec<u32>>,
}

impl TriGrid {
    /// 按当前顶点重建；布面退化（无有限顶点）返回 `false`。
    fn build(&mut self, cloth: &ClothSheet) -> bool {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for p in &cloth.pos {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        if !lo.is_finite() || !hi.is_finite() {
            return false;
        }
        let (ex, ez) = ((hi.x - lo.x).max(1e-6), (hi.z - lo.z).max(1e-6));
        (self.min_x, self.max_x) = (lo.x, lo.x + ex);
        (self.min_z, self.max_z) = (lo.z, lo.z + ez);
        (self.nx, self.nz) = (GRID_N, GRID_N);
        self.inv_cx = self.nx as f32 / ex;
        self.inv_cz = self.nz as f32 / ez;
        if self.cells.len() != self.nx * self.nz {
            self.cells.resize(self.nx * self.nz, Vec::new());
        }
        for c in self.cells.iter_mut() {
            c.clear();
        }
        for (k, t) in cloth.tris.iter().enumerate() {
            let (p0, p1, p2) = (
                cloth.pos[t[0] as usize],
                cloth.pos[t[1] as usize],
                cloth.pos[t[2] as usize],
            );
            let (x0, x1) = (p0.x.min(p1.x).min(p2.x), p0.x.max(p1.x).max(p2.x));
            let (z0, z1) = (p0.z.min(p1.z).min(p2.z), p0.z.max(p1.z).max(p2.z));
            for cz in self.iz(z0)..=self.iz(z1) {
                for cx in self.ix(x0)..=self.ix(x1) {
                    self.cells[cx + cz * self.nx].push(k as u32);
                }
            }
        }
        true
    }

    fn ix(&self, x: f32) -> usize {
        let scaled = (x - self.min_x) * self.inv_cx;
        (scaled as usize).min(self.nx.saturating_sub(1))
    }

    fn iz(&self, z: f32) -> usize {
        let scaled = (z - self.min_z) * self.inv_cz;
        (scaled as usize).min(self.nz.saturating_sub(1))
    }
}

/// 每次调用的暂存（网格 / 逐顶点 `Δv` / 命中掩码；复用免每 tick 分配）。
#[derive(Default)]
struct Scratch {
    grid: TriGrid,
    dv: Vec<Vec3>,
    mask: Vec<bool>,
}

/// **雨滴粒子系统**（调用方驱动；`rate ≤ 0` ⇒ 零滴 ⇒ 两条腿都短路）。
pub struct RainSystem {
    /// 雨强（m/s；`mm_per_hour` 换算）。`≤ 0` = 关。
    pub rate: f32,
    /// 单滴质量（kg）。
    pub drop_mass: f32,
    /// 终端速度 `v_t`（m/s；`≤ 0` = 无拖曳自由落体）。
    pub terminal_speed: f32,
    /// 均匀风（m/s）；拖曳作用在**相对风**上 ⇒ 雨线斜率由此来。
    pub wind: Vec3,
    /// 撒落区最小角（`y` = 生成高度）。
    pub origin: Vec3,
    /// 撒落区尺寸（只取 `x`/`z`）。
    pub extent: Vec3,
    /// 地面高度：线段**两端**都低于它 ⇒ 记进地面账并移除（单端低于者留到下一 tick，
    /// 以免同一 tick 内先穿过布/体的那一段被提前吃掉）。
    pub floor_y: f32,
    /// 在飞滴数上限（封顶时未生成的滴留在 `debt` 里）。
    pub max_drops: usize,
    /// 每次 `step` 内部的积分子步数（`prev → pos` 的扫掠段覆盖**整次** `step`，与子步数无关）。
    pub substeps: u32,
    /// 在飞滴：位置 / 速度 / 上一 tick 位置（同序 SoA）。
    pub pos: Vec<Vec3>,
    pub vel: Vec<Vec3>,
    pub prev: Vec<Vec3>,
    /// 账本：已生成质量 / 已落地质量（布 + 体 + 地）。
    pub spawned_mass: f32,
    pub landed_mass: f32,
    /// 账本：交给布 / 体 / 地面的冲量（N·s，累计）。
    pub cloth_impulse: Vec3,
    pub body_impulse: Vec3,
    pub ground_impulse: Vec3,
    /// 账本：命中计数。
    pub cloth_hits: u64,
    pub body_hits: u64,
    pub ground_hits: u64,
    rng: [f32; 2],
    debt: f32,
    scratch: Scratch,
}

impl RainSystem {
    /// 三个物理量显式给（不隐含 `exp` ⇒ 逐位可复现）；风 / 撒落区 / 地面随后按需设置。
    pub fn new(rate: f32, drop_mass: f32, terminal_speed: f32) -> Self {
        Self {
            rate,
            drop_mass,
            terminal_speed,
            wind: Vec3::ZERO,
            origin: Vec3::ZERO,
            extent: Vec3::new(1.0, 0.0, 1.0),
            floor_y: f32::NEG_INFINITY,
            max_drops: SPAWN_CAP,
            substeps: 1,
            pos: Vec::new(),
            vel: Vec::new(),
            prev: Vec::new(),
            spawned_mass: 0.0,
            landed_mass: 0.0,
            cloth_impulse: Vec3::ZERO,
            body_impulse: Vec3::ZERO,
            ground_impulse: Vec3::ZERO,
            cloth_hits: 0,
            body_hits: 0,
            ground_hits: 0,
            rng: [0.0, 0.0],
            debt: 0.0,
            scratch: Scratch::default(),
        }
    }

    /// 推进一个 `dt`：**先按债务生成**、再半隐式积分、最后把落到地面以下的滴记账移除。
    /// `prev → pos` 是**整次** `step` 的扫掠段（内部 `substeps` 只影响精度，不影响扫掠范围）。
    pub fn step(&mut self, dt: f32, gravity: Vec3) {
        if dt <= 0.0 {
            return;
        }
        self.spawn(dt);
        let vt = self.terminal_speed;
        let k = if vt > 0.0 {
            gravity.length() / (vt * vt)
        } else {
            0.0
        };
        let n = self.substeps.max(1);
        let h = dt / n as f32;
        for i in 0..self.pos.len() {
            self.prev[i] = self.pos[i];
            for _ in 0..n {
                let rel = self.vel[i] - self.wind;
                let rel = (rel + gravity * h) * (1.0 / (1.0 + k * rel.length() * h));
                self.vel[i] = rel + self.wind;
                self.pos[i] += self.vel[i] * h;
            }
        }
        self.cull_ground();
    }

    /// 命中布面：把冲量按重心权写进 `cloth.vel`（**必须在 `ClothSheet::step` 之前调用**）。
    /// 返回本 tick 的命中滴数；零滴时**什么都不写**（逐位不动）。
    pub fn strike_cloth(&mut self, cloth: &mut ClothSheet) -> usize {
        if self.pos.is_empty() || cloth.tris.is_empty() || cloth.pos.len() < 3 {
            return 0;
        }
        if !self.scratch.grid.build(cloth) {
            return 0;
        }
        self.scratch.dv.clear();
        self.scratch.dv.resize(cloth.pos.len(), Vec3::ZERO);
        self.mask_reset();
        let mut hits = 0usize;
        for i in 0..self.pos.len() {
            if let Some(h) = self.first_hit(cloth, self.prev[i], self.pos[i]) {
                self.apply_cloth_hit(cloth, i, h);
                self.scratch.mask[i] = true;
                hits += 1;
            }
        }
        if hits > 0 {
            for (v, d) in cloth.vel.iter_mut().zip(self.scratch.dv.iter()) {
                *v += *d;
            }
        }
        self.compact();
        hits
    }

    /// 命中刚体：把冲量写进 `bodies.force/torque`（**冲量 ÷ `h_sub`**，`h_sub = dt/substeps`）。
    /// 只对**清醒的动态体**生效（与门面 `coupling` 同口径）；返回本 tick 的命中滴数。
    pub fn strike_bodies(&mut self, bodies: &mut BodySet, h_sub: f32) -> usize {
        if self.pos.is_empty() || h_sub <= 0.0 || bodies.is_empty() {
            return 0;
        }
        let inv_h = 1.0 / h_sub;
        self.mask_reset();
        let mut hits = 0usize;
        for i in 0..self.pos.len() {
            let (a, b) = (self.prev[i], self.pos[i]);
            let reach = (b - a).length();
            let mut best: Option<(usize, f32)> = None;
            for k in 0..bodies.len() {
                if !bodies.is_dynamic(k) || !bodies.awake[k] {
                    continue;
                }
                let c = bodies.position[k];
                if (a - c).length() > bodies.shape[k].bounding_sphere_radius() + reach {
                    continue;
                }
                if let Some(t) = seg_shape(a, b - a, bodies.shape[k], c, bodies.rot(k)) {
                    if best.is_none_or(|(_, bt)| t < bt) {
                        best = Some((k, t));
                    }
                }
            }
            if let Some((k, t)) = best {
                self.apply_body_hit(bodies, i, k, t, inv_h);
                self.scratch.mask[i] = true;
                hits += 1;
            }
        }
        self.compact();
        hits
    }

    /// 生成：把 `rate·ρ_w·面积·dt` 折成滴数债务，取整生成、余数留账。
    fn spawn(&mut self, dt: f32) {
        let area = self.extent.x * self.extent.z;
        if self.rate <= 0.0 || self.drop_mass <= 0.0 || area <= 0.0 {
            return;
        }
        self.debt += self.rate * RHO_WATER * area * dt / self.drop_mass;
        let room = self.max_drops.saturating_sub(self.pos.len()).min(SPAWN_CAP);
        let take = (self.debt.floor() as usize).min(room);
        if take == 0 {
            return;
        }
        self.debt -= take as f32;
        for _ in 0..take {
            self.rng[0] = (self.rng[0] + R2_U).fract();
            self.rng[1] = (self.rng[1] + R2_W).fract();
            let p = Vec3::new(
                self.origin.x + self.rng[0] * self.extent.x,
                self.origin.y,
                self.origin.z + self.rng[1] * self.extent.z,
            );
            self.pos.push(p);
            self.prev.push(p);
            self.vel.push(self.wind);
        }
        self.spawned_mass += take as f32 * self.drop_mass;
    }

    /// 地面账：线段两端都在 `floor_y` 以下 ⇒ 冲量交给地面、滴移除。
    fn cull_ground(&mut self) {
        self.mask_reset();
        for i in 0..self.pos.len() {
            if self.pos[i].y < self.floor_y && self.prev[i].y < self.floor_y {
                self.ground_impulse += self.vel[i] * self.drop_mass;
                self.landed_mass += self.drop_mass;
                self.ground_hits += 1;
                self.scratch.mask[i] = true;
            }
        }
        self.compact();
    }

    fn mask_reset(&mut self) {
        self.scratch.mask.clear();
        self.scratch.mask.resize(self.pos.len(), false);
    }

    /// 按掩码**保序**压实三份 SoA（确定性：求和序不随移除次序变）。
    fn compact(&mut self) {
        let mut w = 0usize;
        for i in 0..self.pos.len() {
            if self.scratch.mask[i] {
                continue;
            }
            if w != i {
                self.pos[w] = self.pos[i];
                self.vel[w] = self.vel[i];
                self.prev[w] = self.prev[i];
            }
            w += 1;
        }
        self.pos.truncate(w);
        self.vel.truncate(w);
        self.prev.truncate(w);
        self.scratch.mask.clear();
    }

    /// 线段 `a → b` 扫过布面的**最早**命中（`None` = 无交）。
    fn first_hit(&self, cloth: &ClothSheet, a: Vec3, b: Vec3) -> Option<Hit> {
        let g = &self.scratch.grid;
        let (x0, x1) = (a.x.min(b.x), a.x.max(b.x));
        let (z0, z1) = (a.z.min(b.z), a.z.max(b.z));
        if x1 < g.min_x || x0 > g.max_x || z1 < g.min_z || z0 > g.max_z {
            return None;
        }
        let d = b - a;
        let mut best: Option<Hit> = None;
        for cz in g.iz(z0)..=g.iz(z1) {
            for cx in g.ix(x0)..=g.ix(x1) {
                self.scan_cell(cloth, a, d, cx + cz * g.nx, &mut best);
            }
        }
        best
    }

    fn scan_cell(&self, cloth: &ClothSheet, a: Vec3, d: Vec3, slot: usize, best: &mut Option<Hit>) {
        for &k in &self.scratch.grid.cells[slot] {
            let t = cloth.tris[k as usize];
            let (p0, p1, p2) = (
                cloth.pos[t[0] as usize],
                cloth.pos[t[1] as usize],
                cloth.pos[t[2] as usize],
            );
            if let Some((tt, u, v)) = seg_tri(a, d, p0, p1, p2) {
                if best.is_none_or(|h| tt < h.t) {
                    *best = Some(Hit {
                        tri: k as usize,
                        t: tt,
                        u,
                        v,
                    });
                }
            }
        }
    }

    fn apply_cloth_hit(&mut self, cloth: &ClothSheet, i: usize, h: Hit) {
        let t = cloth.tris[h.tri];
        let (i0, i1, i2) = (t[0] as usize, t[1] as usize, t[2] as usize);
        let (w0, w1, w2) = (1.0 - h.u - h.v, h.u, h.v);
        let v_surf = cloth.vel[i0] * w0 + cloth.vel[i1] * w1 + cloth.vel[i2] * w2;
        let j = (self.vel[i] - v_surf) * self.drop_mass;
        self.scratch.dv[i0] += j * (w0 * cloth.inv_mass[i0]);
        self.scratch.dv[i1] += j * (w1 * cloth.inv_mass[i1]);
        self.scratch.dv[i2] += j * (w2 * cloth.inv_mass[i2]);
        self.cloth_impulse += j;
        self.landed_mass += self.drop_mass;
        self.cloth_hits += 1;
    }

    fn apply_body_hit(&mut self, bodies: &mut BodySet, i: usize, k: usize, t: f32, inv_h: f32) {
        let a = self.prev[i];
        let r = a + (self.pos[i] - a) * t - bodies.position[k];
        let v_surf = bodies.linvel[k] + bodies.angvel(k).cross(r);
        let j = (self.vel[i] - v_surf) * self.drop_mass;
        bodies.force[k] += j * inv_h;
        bodies.torque[k] += r.cross(j) * inv_h;
        self.body_impulse += j;
        self.landed_mass += self.drop_mass;
        self.body_hits += 1;
    }
}

/// 线段 `a + t·d`（`t ∈ [0,1]`）与三角面的最早交点：`(t, 重心 u, 重心 v)`；双面、不做背面剔除。
fn seg_tri(a: Vec3, d: Vec3, p0: Vec3, p1: Vec3, p2: Vec3) -> Option<(f32, f32, f32)> {
    let (e1, e2) = (p1 - p0, p2 - p0);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let tv = a - p0;
    let u = tv.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = tv.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    Some((t, u, v))
}

/// 线段与体形状的最早交点参数 `t`；只支持 `Sphere` / `Box`，其余形状与"起点已在体内"都返回 `None`。
fn seg_shape(a: Vec3, d: Vec3, shape: Shape, pos: Vec3, rot: Quat) -> Option<f32> {
    match shape {
        Shape::Sphere { radius } => seg_sphere(a - pos, d, radius),
        Shape::Box { half } => {
            let back = rot.conjugate();
            seg_box(back.rotate_vec3(a - pos), back.rotate_vec3(d), half)
        }
        _ => None,
    }
}

fn seg_sphere(m: Vec3, d: Vec3, r: f32) -> Option<f32> {
    let dd = d.dot(d);
    let c = m.dot(m) - r * r;
    if dd <= 0.0 || c <= 0.0 {
        return None;
    }
    let b = m.dot(d);
    let disc = b * b - dd * c;
    if disc < 0.0 {
        return None;
    }
    let t = (-b - disc.sqrt()) / dd;
    if !(0.0..=1.0).contains(&t) {
        None
    } else {
        Some(t)
    }
}

fn seg_box(la: Vec3, ld: Vec3, half: Vec3) -> Option<f32> {
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    if !slab(la.x, ld.x, half.x, &mut t0, &mut t1) {
        return None;
    }
    if !slab(la.y, ld.y, half.y, &mut t0, &mut t1) {
        return None;
    }
    if !slab(la.z, ld.z, half.z, &mut t0, &mut t1) {
        return None;
    }
    if t0 <= 0.0 {
        None
    } else {
        Some(t0)
    }
}

/// 一根轴的 slab 裁剪：把 `[t0, t1]` 收窄到 `|o + t·d| ≤ h` 的区间；区间空了返回 `false`。
fn slab(o: f32, d: f32, h: f32, t0: &mut f32, t1: &mut f32) -> bool {
    if d.abs() < 1e-9 {
        return o.abs() <= h;
    }
    let (mut a, mut b) = ((-h - o) / d, (h - o) / d);
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    *t0 = (*t0).max(a);
    *t1 = (*t1).min(b);
    *t0 <= *t1
}
