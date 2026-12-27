//! constraint：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;
use crate::warm_match::match_warm_point;
use vxl_phys_narrow::ContactPoint;
mod friction;
#[cfg(test)]
mod point_bench;
use friction::{friction_frame, material_of, tangent_setup};
/// 切向目标：漂移回拉 + 传送带带速（K5）；带面在滑不回拉，各向同性 `belt==0` 逐位同旧式。
fn tangential_target(
    warm_pt: Option<WarmPoint>,
    belt: f32,
    mu: f32,
    drift: Vec3,
    sp: &SolverParams,
    t: (Vec3, Vec3),
) -> (f32, f32) {
    if belt == 0.0 {
        tangential_drift(warm_pt, mu, drift, sp, t.0, t.1)
    } else {
        (belt, 0.0)
    }
}

/// 材质对有效摩擦/恢复（§4.4/§4.5）：静+动档按首点预解切向速度在 [μk, μs] 线化。
fn material_pair(bodies: &BodySet, m: &Manifold, a: usize, b: usize) -> (f32, f32) {
    let mat_a = material_of(bodies, a);
    let mat_b = material_of(bodies, b);
    let stribeck = matches!(
        mat_a.friction,
        vxl_phys_core::FrictionModel::StaticKinetic { .. }
    ) || matches!(
        mat_b.friction,
        vxl_phys_core::FrictionModel::StaticKinetic { .. }
    );
    if stribeck {
        let cp = &m.points[0];
        let ra0 = cp.point - bodies.position[a];
        let rb0 = cp.point - bodies.position[b];
        let vrel = bodies.velocity_at(b, rb0) - bodies.velocity_at(a, ra0);
        let vt = (vrel - m.normal * vrel.dot(m.normal)).length();
        (
            vxl_phys_core::Material::combine_friction_stribeck(
                &mat_a.friction,
                &mat_b.friction,
                vt,
            ),
            mat_a.restitution.max(mat_b.restitution),
        )
    } else {
        vxl_phys_core::Material::combine(&mat_a, &mat_b)
    }
}

/// 复用判定后的有效几何：世界点、有效深度、烘焙深度、双局部锚点、分离向量。
struct AnchorGeom {
    pt_world: Vec3,
    depth: f32,
    depth0: f32,
    la: Vec3,
    lb: Vec3,
    drift: Vec3,
}

/// 复用判定 + 有效几何：锚点世界分离 ≤ 回收半径沿用锚点，否则按本帧点烘焙（la/lb 同源）。
#[allow(clippy::too_many_arguments)]
fn resolve_anchor(
    cp: &ContactPoint,
    warm_pt: Option<WarmPoint>,
    pos_a: Vec3,
    pos_b: Vec3,
    rot_a: &vxl_phys_core::Mat3,
    rot_b: &vxl_phys_core::Mat3,
    normal: Vec3,
) -> AnchorGeom {
    let bake = || {
        (
            rot_a.transpose_mul_vec3(cp.point - pos_a),
            rot_b.transpose_mul_vec3(cp.point - pos_b),
        )
    };
    match warm_pt {
        Some(w) => {
            let pa = pos_a + rot_a.mul_vec3(w.la);
            let pb = pos_b + rot_b.mul_vec3(w.lb);
            let sep_v = pa - pb;
            if sep_v.length_squared() <= RECYCLE_DIST * RECYCLE_DIST {
                // 有效深度 = 烘焙深度 + 当前分离沿法向投影（非增量，见 `WarmPoint::depth0`）。
                AnchorGeom {
                    pt_world: (pa + pb) * 0.5,
                    depth: w.depth0 + sep_v.dot(normal),
                    depth0: w.depth0,
                    la: w.la,
                    lb: w.lb,
                    drift: sep_v,
                }
            } else {
                let (la, lb) = bake();
                AnchorGeom {
                    pt_world: cp.point,
                    depth: cp.depth,
                    depth0: cp.depth,
                    la,
                    lb,
                    drift: Vec3::ZERO,
                }
            }
        }
        None => {
            let (la, lb) = bake();
            AnchorGeom {
                pt_world: cp.point,
                depth: cp.depth,
                depth0: cp.depth,
                la,
                lb,
                drift: Vec3::ZERO,
            }
        }
    }
}

fn mass_terms(ra: Vec3, f: &InvInertiaFrame, n: Vec3, d: (Vec3, Vec3)) -> ([f32; 3], f32) {
    if f.inv_mass <= 0.0 {
        return ([0.0; 3], 0.0);
    }
    let (t1, t2) = d;
    let (r1, r2) = (ra.cross(t1), ra.cross(t2));
    let (wn, w1, w2) = (f.apply(ra.cross(n)), f.apply(r1), f.apply(r2));
    let terms = [
        wn.cross(ra).dot(n),
        w1.cross(ra).dot(t1),
        w2.cross(ra).dot(t2),
    ];
    (terms, r1.dot(w2))
}

pub(crate) fn contact_masses(
    frames: &[InvInertiaFrame; 2],
    ra: Vec3,
    rb: Vec3,
    normal: Vec3,
    t1: Vec3,
    t2: Vec3,
) -> (f32, f32, f32, [f32; 4]) {
    let (fa, fb) = (&frames[0], &frames[1]);
    let (ta, cr_a) = mass_terms(ra, fa, normal, (t1, t2));
    let (tb, cr_b) = mass_terms(rb, fb, normal, (t1, t2));
    let base = fa.inv_mass + fb.inv_mass;
    let [kn, k1, k2] = [
        base + ta[0] + tb[0],
        base + ta[1] + tb[1],
        base + ta[2] + tb[2],
    ];
    let nmass = if kn > 1e-12 { 1.0 / kn } else { 0.0 };
    let tmass1 = if k1 > 1e-12 { 1.0 / k1 } else { 0.0 };
    let tmass2 = if k2 > 1e-12 { 1.0 / k2 } else { 0.0 };
    let k11 = if tmass1 > 0.0 { 1.0 / tmass1 } else { 0.0 };
    let k22 = if tmass2 > 0.0 { 1.0 / tmass2 } else { 0.0 };
    let mut tc = base * t1.dot(t2);
    tc = if fa.inv_mass > 0.0 { tc + cr_a } else { tc };
    tc = if fb.inv_mass > 0.0 { tc + cr_b } else { tc };
    let det = k11 * k22 - tc * tc;
    let inv = if det > 1e-12 { 1.0 / det } else { -1.0 };
    (nmass, tmass1, tmass2, [k11, k22, tc, inv])
}

/// M1 软接触目标：返回 `(rhs, cfm)`（弹性 + speculative + 去穿透 bias；正则化 cfm）。
fn soft_contact(
    depth: f32,
    vn: f32,
    e: f32,
    e_threshold: f32,
    sp: &SolverParams,
    is_static_pair: bool,
    acc: &mut crate::stats::SolveAcc,
) -> (f32, f32) {
    let bounce = if vn < -e_threshold { -e * vn } else { 0.0 };
    let sep = -depth;
    let spec = sep.max(0.0) * sp.inv_dt;
    let erp_inv_dt = if is_static_pair {
        sp.erp_inv_dt_static
    } else {
        sp.erp_inv_dt_dyn
    };
    let pen = (depth - sp.slop).max(0.0);
    let bias = (erp_inv_dt * pen).min(sp.max_corr);
    // 诊断记账（只计数，不改行为）：先累本地，每组结束后并入全局（热路径零原子/TLS）。
    acc.da[0] += 1;
    if depth < 0.0 {
        acc.da[1] += 1;
    }
    acc.da[2] += (spec.max(0.0) * 1000.0) as u64;
    acc.da[3] += (bias * 1000.0) as u64;
    let rhs = bias + if bounce > 0.0 { bounce } else { bounce - spec };
    // 正则化：穿透接触 cfm=1（硬投影）；speculative 接触 cfm<1（等效柔度，金样定标）。
    let cfm = if depth >= 0.0 {
        1.0
    } else if is_static_pair {
        sp.cfm_static
    } else {
        sp.cfm_dyn
    };
    (rhs, cfm)
}

/// 切向锚点漂移回拉：只在非滑动接触上做（判定用上一子步暖启动冲量，见 `DRIFT_STICK_RATIO`）。
fn tangential_drift(
    warm_pt: Option<WarmPoint>,
    mu: f32,
    drift: Vec3,
    sp: &SolverParams,
    t1: Vec3,
    t2: Vec3,
) -> (f32, f32) {
    let sliding = warm_pt.is_none_or(|w| {
        (w.pt1 * w.pt1 + w.pt2 * w.pt2).sqrt() >= DRIFT_STICK_RATIO * mu * w.pn.max(0.0)
    });
    if !sliding && drift.length_squared() > DRIFT_DEADZONE * DRIFT_DEADZONE {
        let eff = drift * (DRIFT_BIAS_SCALE * sp.inv_dt);
        (eff.dot(t1), eff.dot(t2))
    } else {
        (0.0, 0.0)
    }
}

/// 锚点当前世界位置（≤4 点定长数组，零分配；匹配/复用判定共用）。
fn warm_anchors(
    wm: Option<&WarmManifold>,
    pos_a: Vec3,
    rot_a: &vxl_phys_core::Mat3,
    pos_b: Vec3,
    rot_b: &vxl_phys_core::Mat3,
) -> ([Vec3; 4], usize) {
    let mut warm_world = [Vec3::ZERO; 4];
    let mut warm_n = 0usize;
    if let Some(wm) = wm {
        for w in wm.pts() {
            warm_world[warm_n] =
                (pos_a + rot_a.mul_vec3(w.la) + pos_b + rot_b.mul_vec3(w.lb)) * 0.5;
            warm_n += 1;
        }
    }
    (warm_world, warm_n)
}

/// 构建约束时的只读参数 + 本组解算记账累加器（打包传参，避免热函数参数膨胀）。
pub(crate) struct BuildCtx<'a> {
    pub(crate) warm: WarmView<'a>,
    pub(crate) match_dist: f32,
    pub(crate) e_threshold: f32,
    pub(crate) sp: &'a SolverParams,
    pub(crate) acc: &'a mut crate::stats::SolveAcc,
}

/// 构建单个流形的接触约束（预计算质量项/bias/warm）；切向基提升到流形级。
pub(crate) fn build_constraint(
    out: &mut Vec<ContactConstraint>,
    m: &Manifold,
    bodies: &BodySet,
    ctx: &mut BuildCtx<'_>,
) {
    let warm = ctx.warm;
    let match_dist = ctx.match_dist;
    let e_threshold = ctx.e_threshold;
    let sp = ctx.sp;
    let (a, b) = (m.a as usize, m.b as usize);
    if !bodies.is_dynamic(a) && !bodies.is_dynamic(b) {
        return;
    }
    let seg = crate::build_seg::sampled(m.a);
    let (mu, e) = crate::seg_time!(seg, 1, material_pair(bodies, m, a, b));

    // 槽位表：键的第三维是特征空间（复合体多流形共用 (a,b) 会覆盖）；非复合体恒 0。
    let warm_space = m.points.space() as u32;
    let (warm_slot, warmm) = warm.lookup((m.a, m.b, warm_space));
    // K5：各向异性 ⇒ 切向基取主轴投影 + 带速（`None` ⇒ 原路径，逐位不变）。
    let frame = crate::seg_time!(seg, 2, friction_frame(bodies, a, b, m.normal, m));
    let (t1, t2, mu_stick, belt) = tangent_setup(frame, m.normal, mu);
    let pos_a = bodies.position[a];
    let pos_b = bodies.position[b];
    // 接触回收：锚点存双方体局部坐标，帧间还原到世界系（力臂/暖启动/漂移稳定）。
    let rot_a = vxl_phys_core::Mat3::from_quat(bodies.rot(a));
    let rot_b = vxl_phys_core::Mat3::from_quat(bodies.rot(b));
    let frames = [
        InvInertiaFrame {
            inv_mass: bodies.inv_mass[a],
            rot: rot_a,
            diag: bodies.local_inv_inertia[a],
        },
        InvInertiaFrame {
            inv_mass: bodies.inv_mass[b],
            rot: rot_b,
            diag: bodies.local_inv_inertia[b],
        },
    ];
    let (warm_world, warm_n) =
        crate::seg_time!(seg, 3, warm_anchors(warmm, pos_a, &rot_a, pos_b, &rot_b));
    let mut pts = [PointConstraint::default(); 4];
    let mut npts = 0u8;
    let _loop_t = crate::build_seg::LoopGuard::new(m.a);
    for cp in &m.points {
        let warm_pt = match_warm_point(cp, m, warmm, &warm_world, warm_n, match_dist, ctx.acc);
        let g = resolve_anchor(cp, warm_pt, pos_a, pos_b, &rot_a, &rot_b, m.normal);
        let ra = g.pt_world - pos_a;
        let rb = g.pt_world - pos_b;
        let (nmass, tmass1, tmass2, tk) = contact_masses(&frames, ra, rb, m.normal, t1, t2);
        let va = bodies.velocity_at(a, ra);
        let vb = bodies.velocity_at(b, rb);
        let vn = (vb - va).dot(m.normal);
        let is_static_pair = bodies.inv_mass[a] == 0.0 || bodies.inv_mass[b] == 0.0;
        let (rhs, cfm) = soft_contact(g.depth, vn, e, e_threshold, sp, is_static_pair, ctx.acc);
        let (trhs1, trhs2) = tangential_target(warm_pt, belt, mu_stick, g.drift, sp, (t1, t2));

        pts[npts as usize] = PointConstraint {
            ra,
            rb,
            t1,
            t2,
            nmass,
            tmass1,
            tmass2,
            tk,
            trhs1,
            trhs2,
            la: g.la,
            lb: g.lb,
            depth0: g.depth0,
            rhs,
            cfm,
            friction: frame.map_or(mu, |f| f.mu1),
            friction2: frame.map_or(mu, |f| f.mu2),
            pn: warm_pt.map(|w| w.pn).unwrap_or(0.0),
            pt1: warm_pt.map(|w| w.pt1).unwrap_or(0.0),
            pt2: warm_pt.map(|w| w.pt2).unwrap_or(0.0),
            feature: cp.feature,
        };
        npts += 1;
    }
    if npts == 0 {
        return;
    }
    out.push(ContactConstraint {
        a: m.a,
        b: m.b,
        normal: m.normal,
        warm_slot,
        warm_space,
        points: pts,
        npts,
        roll_res: sp.roll_res,
        roll_imp: 0.0,
    });
}
