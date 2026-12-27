//! `world_step::tornado`：**W4.1 龙卷风** —— Rankine 涡 + 自洽上升气流 + 由连续性推得的径向流，
//! 作用于刚体 / 布片的气动力（二次阻力 + 旋衡压强梯度）。
//!
//! **为什么是独立类型**（同 W2.1 `rain` / W1.2 `ShearWind` 的先例）：`World` 的成员数与方法数在
//! god 门基线上只准减 ⇒ 新能力只能做成**调用方驱动**的独立类型；门面不调用它 ⇒ 默认档结构上零影响。
//!
//! **场**（轴对称，绕 +y；`r` = 到轴的水平距离，`y` = 相对涡底的高度，`u = y/h`）：
//! - 切向 `v_θ(r) = V·r/R`（`r ≤ R`）、`V·R/r`（`r > R`）—— Rankine 涡；
//! - 上升 `w(r,y) = W·(1 − r²/R²)·s(u)`，`s(u) = u·(2−u)`（`u = 1` 处峰值、`u = 0` 与 `u = 2` 处归零）；
//! - 径向 `u_r(r,y) = −(W·(1−u)/h)·r·(1 − r²/(2R²))`（`r ≤ R`）、`−(W·(1−u)/h)·R²/(2r)`（`r > R`），
//!   只在 `0 < u < 2` 内成立；`u ≤ 0` 与 `u ≥ 2` 处为零。
//!
//! 径向流不是手挑的：把三式代进轴对称不可压连续性 `(1/r)·∂(r·u_r)/∂r + ∂w/∂y = 0` **逐项成立**
//! （核外 `w = 0` ⇒ `r·u_r` 为常数 ⇒ 取核壁值）。于是 `u < 1` 低层入流、`u = 1` 峰值层无径向流、
//! `u > 1` 高层出流 —— 真实龙卷风的流型。整个场只用 `+ − × ÷` 与 `sqrt`（无 `sin`/`cos`/`exp`）
//! ⇒ 冻结链上逐位可复现。
//!
//! **如实登记一处非光滑**：`s(u)` 在 `u = 2` 只有 `C⁰`，故 `∂w/∂y` 在那里从 `-2W(1−r²/R²)/h` 跳到
//! `0`，`u_r` 随之在 `u = 2` 跳到零（`u ≥ 2` 的连续性解是 `u_r ≡ 0`）。整层净径向质量通量仍为零
//! （`∫₀^{2h} u_r dy = 0`），所以这是**剪切间断**而非质量源。
//!
//! **碎片受力**：二次阻力 `F_d = ½·ρ_a·C_d·A·|u_rel|·u_rel`（`u_rel = u_air − v`，`A` = 迎风投影面积）
//! + 旋衡压强梯度 `F_p = −V_b·ρ_a·v_θ²/r·r̂`（旋衡平衡下 `∂p/∂r = ρ_a·v_θ²/r`）。重力由引擎给。
//!
//! **结构结论（判据钉住，不是缺陷）**：径向平衡要入流 ⇒ 要 `∂w/∂y > 0`；竖直要稳定（托住后回到原
//! 高度）⇒ 要 `∂w/∂y < 0`。两者互斥 ⇒ **连续性自洽的模型里不存在稳定的三维稳态轨道**。把竖直自由度
//! 钉住只看水平时，平衡半径是稳定的（判据量它）。
//!
//! **边界（如实登记）**：体腿按**均匀场**取质心一点 ⇒ 不产气动力矩；布腿只有阻力（无体积 ⇒ 不给压强
//! 梯度项）；形状只支持 `Sphere` / `Box` / `Cylinder` / `Capsule`，其余跳过；`y ≤ 0`（涡底以下）场为零。
use vxl_phys_core::{BodySet, Quat, Shape, Vec3};
use vxl_phys_soft::ClothSheet;

/// 空气密度（kg/m³）。
pub const AIR_DENSITY: f32 = 1.2;
/// 轴心判定阈值（m）：`r` 小于它时径向 / 切向单位向量无定义。
const AXIS_EPS: f32 = 1e-6;

/// **龙卷风场**（轴对称，绕 +y）。
#[derive(Debug)]
pub struct Tornado {
    center: Vec3,
    core_radius: f32,
    max_speed: f32,
    updraft: f32,
    scale_height: f32,
    /// 布腿的逐顶点面积表（复用，免每 tick 分配）。
    cloth_area: Vec<f32>,
}

impl Tornado {
    /// 构造；`core_radius` / `scale_height` 必须为正，`max_speed` / `updraft` 必须非负，全部分量有限。
    pub fn new(
        center: Vec3,
        core_radius: f32,
        max_speed: f32,
        updraft: f32,
        scale_height: f32,
    ) -> Option<Self> {
        let ok = center.is_finite()
            && core_radius.is_finite()
            && core_radius > 0.0
            && max_speed.is_finite()
            && max_speed >= 0.0
            && updraft.is_finite()
            && updraft >= 0.0
            && scale_height.is_finite()
            && scale_height > 0.0;
        if !ok {
            return None;
        }
        Some(Self {
            center,
            core_radius,
            max_speed,
            updraft,
            scale_height,
            cloth_area: Vec::new(),
        })
    }

    pub fn center(&self) -> Vec3 {
        self.center
    }

    pub fn core_radius(&self) -> f32 {
        self.core_radius
    }

    pub fn max_speed(&self) -> f32 {
        self.max_speed
    }

    pub fn updraft(&self) -> f32 {
        self.updraft
    }

    pub fn scale_height(&self) -> f32 {
        self.scale_height
    }

    /// 切向速度 `v_θ(r)`（Rankine：核内刚体旋转，核外反比衰减）。
    pub fn tangential_speed(&self, r: f32) -> f32 {
        let (rc, v) = (self.core_radius, self.max_speed);
        if r <= rc {
            v * r / rc
        } else {
            v * rc / r
        }
    }

    /// 上升气流 `w(r, y)`（`y` = 相对涡底的高度）。
    pub fn updraft_at(&self, r: f32, y: f32) -> f32 {
        if r >= self.core_radius {
            return 0.0;
        }
        let q = r / self.core_radius;
        self.updraft * (1.0 - q * q) * self.profile(y)
    }

    /// 径向流 `u_r(r, y)`（负 = 入流，正 = 出流）。
    ///
    /// `0 < u < 2` 内由连续性唯一确定。`u ≥ 2` 处 `w ≡ 0` ⇒ `∂w/∂y = 0` ⇒ 连续性要求
    /// `(1/r)·∂(r·u_r)/∂r = 0`，配合轴心正则 ⇒ `u_r ≡ 0`（把 `u` 封顶在 2 只会让核内留下
    /// `2W(1 − r²/R²)/h` 的虚假散度）。因此 **`u = 2` 处 `u_r` 有跳跃**：`u = 2⁻` 的出流到
    /// `u = 2⁺` 归零 —— 剖面 `s(u)` 在 `u = 2` 只有 `C⁰`（斜率 `-2` → `0`），`∂w/∂y` 的跳跃由
    /// `u_r` 的跳跃承接。整层净径向质量通量仍为零（`∫₀^{2h} u_r dy = 0`，判据量它）。
    pub fn radial_at(&self, r: f32, y: f32) -> f32 {
        let u = y / self.scale_height;
        if r <= AXIS_EPS || u <= 0.0 || u >= 2.0 {
            return 0.0;
        }
        let k = -self.updraft * (1.0 - u) / self.scale_height;
        if r <= self.core_radius {
            let q = r / self.core_radius;
            k * r * (1.0 - 0.5 * q * q)
        } else {
            k * self.core_radius * self.core_radius / (2.0 * r)
        }
    }

    /// 场在 `p` 处的风速（世界系）。
    pub fn velocity_at(&self, p: Vec3) -> Vec3 {
        let d = p - self.center;
        let r = (d.x * d.x + d.z * d.z).sqrt();
        let w = self.updraft_at(r, d.y);
        if r < AXIS_EPS {
            return Vec3::new(0.0, w, 0.0);
        }
        let (rx, rz) = (d.x / r, d.z / r);
        let (a, t) = (self.radial_at(r, d.y), self.tangential_speed(r));
        Vec3::new(a * rx - t * rz, w, a * rz + t * rx)
    }

    /// 半径 `r` 处与场共转一圈的周期 `2πr/v_θ(r)`（核内 = `2πR/V`，与 `r` 无关）。
    pub fn period_s(&self, r: f32) -> Option<f32> {
        let v = self.tangential_speed(r);
        if r <= AXIS_EPS || v <= 0.0 {
            return None;
        }
        Some(std::f32::consts::TAU * r / v)
    }

    /// 二次阻力 `½·ρ_a·C_d·A·|u_rel|·u_rel`（`u_rel = u_air − v`）。
    pub fn drag_force(&self, area: f32, cd: f32, p: Vec3, v: Vec3) -> Vec3 {
        let rel = self.velocity_at(p) - v;
        let s = rel.length();
        rel * (0.5 * AIR_DENSITY * cd * area * s)
    }

    /// 旋衡压强梯度力 `−V_b·ρ_a·v_θ²/r·r̂`（指向轴心；轴心处为零）。
    pub fn pressure_force(&self, volume: f32, p: Vec3) -> Vec3 {
        let d = p - self.center;
        let r = (d.x * d.x + d.z * d.z).sqrt();
        if r < AXIS_EPS {
            return Vec3::ZERO;
        }
        let v = self.tangential_speed(r);
        let f = -volume * AIR_DENSITY * v * v / r;
        Vec3::new(f * d.x / r, 0.0, f * d.z / r)
    }

    /// 给刚体注入气动力（**整 tick 的冲量 ÷ `h_sub`**：力累加器每子步被消费并清零，tick 前注入只被
    /// 一个子步消费 —— 同 W2.1 `strike_bodies` 的口径）。返回被触及的体数；非动态 / 休眠 / 不支持的
    /// 形状跳过。均匀场近似 ⇒ 只写 `force`、不写 `torque`。
    pub fn apply_bodies(&self, bodies: &mut BodySet, dt: f32, h_sub: f32, cd: f32) -> usize {
        if bodies.is_empty() || dt <= 0.0 || h_sub <= 0.0 {
            return 0;
        }
        let scale = dt / h_sub;
        let mut touched = 0usize;
        for k in 0..bodies.len() {
            if !bodies.is_dynamic(k) || !bodies.awake[k] {
                continue;
            }
            let Some(volume) = volume_of(bodies.shape[k]) else {
                continue;
            };
            let (p, v) = (bodies.position[k], bodies.linvel[k]);
            let rel = self.velocity_at(p) - v;
            let s = rel.length();
            let drag = if s > 0.0 {
                let Some(area) = projected_area(bodies.shape[k], bodies.rot(k), rel * (1.0 / s))
                else {
                    continue;
                };
                self.drag_force(area, cd, p, v)
            } else {
                Vec3::ZERO
            };
            bodies.force[k] += (drag + self.pressure_force(volume, p)) * scale;
            touched += 1;
        }
        touched
    }

    /// 给布片注入气动力（写 `cloth.vel`，`Δv = F·inv_mass·dt`）。**必须在 `ClothSheet::step` 之前
    /// 调用**（XPBD 是位置式，晚于 `predict` 的速度级注入会被吞 —— 同 W2.1 的段位）。面积按三角
    /// 面积的三分之一摊给三个顶点；钉住顶点（`inv_mass = 0`）不动。返回被触及的顶点数。
    pub fn apply_cloth(&mut self, cloth: &mut ClothSheet, dt: f32, cd: f32) -> usize {
        let n = cloth.pos.len();
        if n == 0 || cloth.tris.is_empty() || dt <= 0.0 {
            return 0;
        }
        self.cloth_area.clear();
        self.cloth_area.resize(n, 0.0);
        for t in &cloth.tris {
            let (i0, i1, i2) = (t[0] as usize, t[1] as usize, t[2] as usize);
            let (a, b, c) = (cloth.pos[i0], cloth.pos[i1], cloth.pos[i2]);
            let share = (b - a).cross(c - a).length() / 6.0;
            self.cloth_area[i0] += share;
            self.cloth_area[i1] += share;
            self.cloth_area[i2] += share;
        }
        let mut touched = 0usize;
        for i in 0..n {
            let (w, area) = (cloth.inv_mass[i], self.cloth_area[i]);
            if w <= 0.0 || area <= 0.0 {
                continue;
            }
            let f = self.drag_force(area, cd, cloth.pos[i], cloth.vel[i]);
            cloth.vel[i] += f * (w * dt);
            touched += 1;
        }
        touched
    }

    /// 竖直剖面 `s(u) = u·(2−u)`（`u ≤ 0` 或 `u ≥ 2` 为零）。
    fn profile(&self, y: f32) -> f32 {
        let u = y / self.scale_height;
        if u <= 0.0 || u >= 2.0 {
            return 0.0;
        }
        u * (2.0 - u)
    }
}

/// 形状体积（m³）；只支持 `Sphere` / `Box` / `Cylinder` / `Capsule`，其余返回 `None`。
pub fn volume_of(shape: Shape) -> Option<f32> {
    let pi = std::f32::consts::PI;
    match shape {
        Shape::Sphere { radius } => Some(4.0 / 3.0 * pi * radius * radius * radius),
        Shape::Box { half } => Some(8.0 * half.x * half.y * half.z),
        Shape::Cylinder {
            half_height,
            radius,
        } => Some(pi * radius * radius * 2.0 * half_height),
        Shape::Capsule {
            half_height,
            radius,
        } => Some(
            pi * radius * radius * 2.0 * half_height + 4.0 / 3.0 * pi * radius * radius * radius,
        ),
        _ => None,
    }
}

/// 迎风投影面积（m²）：`dir` 必须是**单位向量**（世界系）。只支持 `Sphere` / `Box` / `Cylinder` /
/// `Capsule`，其余返回 `None`。
pub fn projected_area(shape: Shape, rot: Quat, dir: Vec3) -> Option<f32> {
    let n = rot.conjugate().rotate_vec3(dir);
    let (nx, ny, nz) = (n.x.abs(), n.y.abs(), n.z.abs());
    let side = (1.0 - ny * ny).max(0.0).sqrt();
    let pi = std::f32::consts::PI;
    match shape {
        Shape::Sphere { radius } => Some(pi * radius * radius),
        Shape::Box { half } => {
            Some(4.0 * (nx * half.y * half.z + ny * half.x * half.z + nz * half.x * half.y))
        }
        Shape::Cylinder {
            half_height,
            radius,
        } => Some(pi * radius * radius * ny + 4.0 * radius * half_height * side),
        Shape::Capsule {
            half_height,
            radius,
        } => Some(pi * radius * radius + 4.0 * radius * half_height * side),
        _ => None,
    }
}
