//! helpers：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;

/// 建约束时复用的一套逆惯量/质量数据：旋转矩阵按体预算一次（与
/// [`BodySet::apply_world_inv_inertia`] 同序运算 ⇒ 逐位不变），避免每点每方向
/// 重做 `Mat3::from_quat`。
#[derive(Clone, Copy)]
pub(crate) struct InvInertiaFrame {
    pub inv_mass: f32,
    pub rot: Mat3,
    pub diag: Vec3,
}

impl InvInertiaFrame {
    /// 与 `BodySet::apply_world_inv_inertia` 完全相同的浮点运算序（仅复用 rot）。
    #[inline]
    fn apply(&self, l: Vec3) -> Vec3 {
        let lt = self.rot.transpose_mul_vec3(l);
        self.rot.mul_vec3(lt.mul_per_elem(self.diag))
    }
}

#[allow(clippy::too_many_arguments)] // 接触质量项的规范参数集（M1 TGS-Soft 重构时收敛为结构体）
pub(crate) fn contact_mass(
    ra: Vec3,
    rb: Vec3,
    dir: Vec3,
    a: &InvInertiaFrame,
    b: &InvInertiaFrame,
) -> f32 {
    let mut k = a.inv_mass + b.inv_mass;
    if a.inv_mass > 0.0 {
        let rn = ra.cross(dir);
        let w = a.apply(rn);
        k += w.cross(ra).dot(dir);
    }
    if b.inv_mass > 0.0 {
        let rn = rb.cross(dir);
        let w = b.apply(rn);
        k += w.cross(rb).dot(dir);
    }
    if k > 1e-12 {
        1.0 / k
    } else {
        0.0
    }
}

/// 切向 2×2 有效质量矩阵的**交叉项** k12（Rapier `ContactConstraintTangentPart.r[2]`
/// 同源）：k12 = J1ᵀ·M⁻¹·J2 = (im_a+im_b)·(d1·d2) + Σ (r×d1)ᵀ·I⁻¹·(r×d2)。
/// 各向异性 K 下逐轴（对角）解会留正交残差并旋转能量——摩擦模式在大堆里
/// 被泵成弹射（金样源码注释原文）；必须联立解。
#[allow(clippy::too_many_arguments)] // 与 contact_mass 同参数集（热路径内联）
pub(crate) fn contact_mass_cross(
    ra: Vec3,
    rb: Vec3,
    d1: Vec3,
    d2: Vec3,
    a: &InvInertiaFrame,
    b: &InvInertiaFrame,
) -> f32 {
    let mut k = (a.inv_mass + b.inv_mass) * d1.dot(d2);
    if a.inv_mass > 0.0 {
        let w = a.apply(ra.cross(d2));
        k += ra.cross(d1).dot(w);
    }
    if b.inv_mass > 0.0 {
        let w = b.apply(rb.cross(d2));
        k += rb.cross(d1).dot(w);
    }
    k
}

pub(crate) fn tangents(n: Vec3) -> (Vec3, Vec3) {
    let refr = if n.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
    let t1 = n.cross(refr).normalize();
    let t2 = n.cross(t1);
    (t1, t2)
}

/// **切向锥投影**（顺序冲量的最后一步）：返回投影后的 `(a1, a2)`。
///
/// - `friction2 == friction` ⇒ 各向同性：**圆/盒锥**（原式，逐位不变）；
/// - 不等 ⇒ **各向异性**（K5）：对齐基里**两轴独立上钳**（沿 `t1` 的 `μ1·pn`、沿 `t2` 的 `μ2·pn`）。
///   ⚠️ 不是共享预算的椭圆：四个接触角点带着**净和相消的扭转分量**（为满足"不注入力矩"），
///   共享预算会把它们也记在账上、挤掉主轴额度（实测沿 μ1 的极限从 0.95 掉到 0.49）。
///   两轴独立上钳是各向异性摩擦的通行口径：沿两主轴**精确**、对角保守。
#[inline]
pub(crate) fn clamp_tangent(p: &PointConstraint, a1: f32, a2: f32) -> (f32, f32) {
    if p.friction2 == p.friction {
        let max_f = p.friction * p.pn;
        let f2 = a1 * a1 + a2 * a2;
        if f2 > max_f * max_f && f2 > 1e-20 {
            let s = max_f / f2.sqrt();
            return (a1 * s, a2 * s);
        }
        return (a1, a2);
    }
    let (m1, m2) = (p.friction * p.pn, p.friction2 * p.pn);
    (
        if m1 > 0.0 { a1.clamp(-m1, m1) } else { 0.0 },
        if m2 > 0.0 { a2.clamp(-m2, m2) } else { 0.0 },
    )
}

/// 并查集 find（路径减半）。固定规则：小索引为根（确定性）。
pub(crate) fn find_small_root(parent: &mut [u32], x: u32) -> u32 {
    let mut x = x;
    while parent[x as usize] != x {
        let g = parent[x as usize];
        parent[x as usize] = parent[g as usize];
        x = parent[x as usize];
    }
    x
}

pub(crate) fn union_small_root(parent: &mut [u32], x: u32, y: u32) {
    let rx = find_small_root(parent, x);
    let ry = find_small_root(parent, y);
    if rx != ry && rx < ry {
        parent[ry as usize] = rx;
    } else if rx != ry {
        parent[rx as usize] = ry;
    }
}

/// 组内速度读取：局部索引 u32::MAX = 静态侧。静止体速度恒为精确 0
/// （inv_mass=0 的旧路径空写不改变 0 值），读 Vec3::ZERO 与其 bit 级等价。
#[inline]
pub(crate) fn group_vel(lv: &[Vec3], av: &[Vec3], local_of: &[u32], i: usize, r: Vec3) -> Vec3 {
    let k = local_of[i];
    if k == u32::MAX {
        Vec3::ZERO
    } else {
        let q = k as usize;
        lv[q] + av[q].cross(r)
    }
}

/// 组内冲量施加：动态侧写 scratch；静态/越组侧跳过（旧路径为 inv_mass=0
/// 的空写，数值结果相同）。
#[inline]
#[allow(clippy::too_many_arguments)] // 组内热路径内联目标：避免引入打包结构体的额外构造成本
pub(crate) fn group_apply(
    lv: &mut [Vec3],
    av: &mut [Vec3],
    local_of: &[u32],
    iw: &[Mat3],
    im: &[f32],
    i: usize,
    ra: Vec3,
    imp: Vec3,
    minus: bool,
) {
    let k = local_of[i];
    if k == u32::MAX {
        return;
    }
    let q = k as usize;
    let m = im[q];
    // 世界逆惯量矩阵每帧预积（`R·diag(inv_local)·Rᵀ`）⇒ 这里只剩**一次**矩阵乘；
    // 旧路径每点每轮要 `Rᵀ·x → diag → R·(...)` 两次矩阵乘。数学等价、舍入不同
    // （启用即换代；见 EXPERIMENTS 2026-09-15「每点求解成本」）。
    // A3：`iw`/`im` 都按**组内局部索引**读（原为全局散点：36B×全体数 + 4B×全体数）。
    let dw = iw[q].mul_vec3(ra.cross(imp));
    if minus {
        lv[q] -= imp * m;
        av[q] -= dw;
    } else {
        lv[q] += imp * m;
        av[q] += dw;
    }
}
