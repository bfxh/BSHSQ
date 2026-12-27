//! 空间查询工具：真实几何射线检测与包围盒重叠（只读，不改变世界状态）。
//!
//! 射线检测在体局部空间解析求交：box / sphere / cylinder / capsule / cone 都是精确交；
//! 引擎扩展形状（高度场/凸包/复合/三角网/外部提供者）不在本工具支持集，会计入
//! `skipped_unsupported` 并令 `complete=false`，绝不静默近似。

use crate::game::{checked_body_id, parse_vec3_value, vec3_json};
use crate::json::Json;
use crate::schemas::{arr3, number_prop, obj, tool_obj};
use vxl_phys::{Quat, Shape, Vec3, World};

const EPS: f32 = 1e-9;
const DEFAULT_MAX_DISTANCE: f32 = 1_000_000.0;

pub fn tools_query() -> Vec<Json> {
    vec![
        tool_obj(
            "world_query_aabb",
            "用世界 AABB 查询与给定包围盒重叠的真实刚体（精确形状 AABB：box/sphere/cylinder/capsule/cone）；返回命中体 id 与各自世界 AABB，只读不改物理状态。",
            obj(
                vec![
                    ("min", arr3("查询盒最小角 [x,y,z]")),
                    ("max", arr3("查询盒最大角 [x,y,z]")),
                    ("body_ids", ids_prop()),
                ],
                &["min", "max"],
            ),
        ),
        tool_obj(
            "world_raycast",
            "从世界点沿方向发射射线，返回最近一次精确几何命中（box/sphere/cylinder/capsule/cone）；可设最大距离与体过滤，只读不改物理状态。",
            obj(
                vec![
                    ("origin", arr3("射线起点 [x,y,z]")),
                    ("direction", arr3("射线方向 [x,y,z]（非零，内部归一化）")),
                    ("max_distance", number_prop("最大命中距离（米，有限 > 0，默认 1000000）")),
                    ("body_ids", ids_prop()),
                ],
                &["origin", "direction"],
            ),
        ),
    ]
}

fn ids_prop() -> Json {
    Json::object(vec![
        ("type", Json::text("array")),
        ("items", Json::object(vec![("type", Json::text("integer"))])),
        (
            "description",
            Json::text("可选：只查询这些体 id（越界拒绝）"),
        ),
    ])
}

/// 查询工具分发入口（由 `tools.rs` 调用）。
pub fn dispatch(world: &World, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "world_query_aabb" => tool_query_aabb(world, args),
        "world_raycast" => tool_raycast(world, args),
        _ => Err(format!("unknown query tool {name}")),
    }
}

fn tool_query_aabb(world: &World, args: &Json) -> Result<Json, String> {
    let min = required_vec3(args, "min")?;
    let max = required_vec3(args, "max")?;
    if min.x > max.x || min.y > max.y || min.z > max.z {
        return Err("min must be <= max on every axis".into());
    }
    let indices = query_indices(world, args)?;
    let mut bodies = Vec::new();
    let mut tested = 0u64;
    let mut skipped = 0u64;
    for i in indices {
        let shape = world.bodies.shape[i];
        let pos = world.bodies.position[i];
        let rot = world.bodies.rot(i);
        match shape_aabb(shape, pos, rot) {
            Some((bmin, bmax)) => {
                tested += 1;
                if overlaps(bmin, bmax, min, max) {
                    bodies.push(body_bounds_json(i as u64, bmin, bmax));
                }
            }
            None => skipped += 1,
        }
    }
    Ok(Json::object(vec![
        (
            "query",
            Json::object(vec![("min", vec3_json(min)), ("max", vec3_json(max))]),
        ),
        ("tested", Json::uint(tested)),
        ("matched_count", Json::uint(bodies.len() as u64)),
        ("skipped_unsupported", Json::uint(skipped)),
        ("complete", Json::boolean(skipped == 0)),
        ("bodies", Json::array(bodies)),
    ]))
}

fn tool_raycast(world: &World, args: &Json) -> Result<Json, String> {
    let origin = required_vec3(args, "origin")?;
    let raw_dir = required_vec3(args, "direction")?;
    let len = raw_dir.length();
    if !len.is_finite() || len <= 1e-12 {
        return Err("direction must be a non-zero finite vector".into());
    }
    let dir = raw_dir * (1.0 / len);
    let max_distance = parse_max_distance(args)?;
    let indices = query_indices(world, args)?;
    let mut best: Option<BestHit> = None;
    let mut tested = 0u64;
    let mut skipped = 0u64;
    for i in indices {
        let shape = world.bodies.shape[i];
        let pos = world.bodies.position[i];
        let rot = world.bodies.rot(i);
        let inv = rot.conjugate();
        let local_origin = inv.rotate_vec3(origin - pos);
        let local_dir = inv.rotate_vec3(dir);
        match cast_local(shape, local_origin, local_dir) {
            ShapeCast::Unsupported => skipped += 1,
            ShapeCast::Miss => tested += 1,
            ShapeCast::Hit(local) => {
                tested += 1;
                if local.t > max_distance {
                    continue;
                }
                let candidate = world_hit(i as u64, origin, dir, rot, local);
                if best.as_ref().is_none_or(|b| candidate.t < b.t) {
                    best = Some(candidate);
                }
            }
        }
    }
    let hit = match best {
        Some(b) => hit_json(&b),
        None => Json::Null,
    };
    Ok(Json::object(vec![
        ("hit", hit),
        ("tested", Json::uint(tested)),
        ("skipped_unsupported", Json::uint(skipped)),
        ("complete", Json::boolean(skipped == 0)),
        ("max_distance", Json::num(max_distance)),
    ]))
}

fn required_vec3(args: &Json, key: &str) -> Result<Vec3, String> {
    let v = args.get(key).ok_or_else(|| format!("{key} is required"))?;
    parse_vec3_value(v, key)
}

fn parse_max_distance(args: &Json) -> Result<f32, String> {
    match args.get("max_distance") {
        None | Some(Json::Null) => Ok(DEFAULT_MAX_DISTANCE),
        Some(v) => {
            let d = v
                .as_f32()
                .ok_or_else(|| "max_distance must be a finite number".to_string())?;
            if !d.is_finite() || d <= 0.0 {
                return Err("max_distance must be finite and > 0".into());
            }
            Ok(d)
        }
    }
}

fn query_indices(world: &World, args: &Json) -> Result<Vec<usize>, String> {
    match args.get("body_ids") {
        None | Some(Json::Null) => Ok((0..world.bodies.len()).collect()),
        Some(v) => {
            let items = v
                .as_array()
                .ok_or_else(|| "body_ids must be an array of integers".to_string())?;
            let mut ids = Vec::with_capacity(items.len());
            for item in items {
                let id = item
                    .as_u64()
                    .ok_or_else(|| "body_ids entries must be integers".to_string())?;
                let i = checked_body_id(world, id)?;
                ids.push(i);
            }
            ids.sort_unstable();
            ids.dedup();
            Ok(ids)
        }
    }
}

fn overlaps(bmin: Vec3, bmax: Vec3, qmin: Vec3, qmax: Vec3) -> bool {
    bmin.x <= qmax.x
        && bmax.x >= qmin.x
        && bmin.y <= qmax.y
        && bmax.y >= qmin.y
        && bmin.z <= qmax.z
        && bmax.z >= qmin.z
}

fn body_bounds_json(id: u64, min: Vec3, max: Vec3) -> Json {
    Json::object(vec![
        ("id", Json::uint(id)),
        ("min", vec3_json(min)),
        ("max", vec3_json(max)),
    ])
}

struct RayHit {
    t: f32,
    normal: Vec3,
    inside: bool,
}

enum ShapeCast {
    Unsupported,
    Miss,
    Hit(RayHit),
}

struct BestHit {
    body_id: u64,
    t: f32,
    point: Vec3,
    normal: Vec3,
    inside: bool,
}

fn world_hit(body_id: u64, origin: Vec3, dir: Vec3, rot: Quat, local: RayHit) -> BestHit {
    let world_normal = rot.rotate_vec3(local.normal);
    let normal = if world_normal.length_squared() > 1e-12 {
        world_normal.normalize()
    } else {
        dir * -1.0
    };
    BestHit {
        body_id,
        t: local.t,
        point: origin + dir * local.t,
        normal,
        inside: local.inside,
    }
}

fn hit_json(hit: &BestHit) -> Json {
    Json::object(vec![
        ("body_id", Json::uint(hit.body_id)),
        ("distance", Json::num(hit.t)),
        ("point", vec3_json(hit.point)),
        ("normal", vec3_json(hit.normal)),
        ("inside", Json::boolean(hit.inside)),
    ])
}

fn shape_aabb(shape: Shape, pos: Vec3, rot: Quat) -> Option<(Vec3, Vec3)> {
    let ext = match shape {
        Shape::Box { half } => {
            let hx = rot.rotate_vec3(Vec3::new(half.x, 0.0, 0.0)).abs();
            let hy = rot.rotate_vec3(Vec3::new(0.0, half.y, 0.0)).abs();
            let hz = rot.rotate_vec3(Vec3::new(0.0, 0.0, half.z)).abs();
            hx + hy + hz
        }
        Shape::Sphere { radius } => Vec3::splat(radius),
        Shape::Capsule {
            half_height,
            radius,
        } => {
            let axis = rot.rotate_vec3(Vec3::new(0.0, 1.0, 0.0)).abs();
            axis * half_height + Vec3::splat(radius)
        }
        Shape::Cylinder {
            half_height,
            radius,
        }
        | Shape::Cone {
            half_height,
            radius,
        } => {
            let axis = rot.rotate_vec3(Vec3::new(0.0, 1.0, 0.0));
            let perp = |c: f32| (1.0 - c * c).max(0.0).sqrt();
            Vec3::new(
                half_height * axis.x.abs() + radius * perp(axis.x),
                half_height * axis.y.abs() + radius * perp(axis.y),
                half_height * axis.z.abs() + radius * perp(axis.z),
            )
        }
        _ => return None,
    };
    Some((pos - ext, pos + ext))
}

fn cast_local(shape: Shape, p: Vec3, d: Vec3) -> ShapeCast {
    let hit = match shape {
        Shape::Sphere { radius } => ray_sphere(p, d, Vec3::ZERO, radius),
        Shape::Box { half } => ray_box(p, d, half),
        Shape::Cylinder {
            half_height,
            radius,
        } => ray_cylinder(p, d, half_height, radius),
        Shape::Capsule {
            half_height,
            radius,
        } => ray_capsule(p, d, half_height, radius),
        Shape::Cone {
            half_height,
            radius,
        } => ray_cone(p, d, half_height, radius),
        _ => return ShapeCast::Unsupported,
    };
    match hit {
        Some(h) => ShapeCast::Hit(h),
        None => ShapeCast::Miss,
    }
}

fn min_hit(a: Option<RayHit>, b: Option<RayHit>) -> Option<RayHit> {
    match (a, b) {
        (Some(x), Some(y)) => Some(if y.t < x.t { y } else { x }),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn quadratic_roots(a: f32, b: f32, c: f32) -> Option<(f32, f32)> {
    if a.abs() <= 1e-12 {
        if b.abs() <= 1e-12 {
            return None;
        }
        let t = -c / b;
        return Some((t, t));
    }
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return None;
    }
    let sq = disc.sqrt();
    let t1 = (-b - sq) / (2.0 * a);
    let t2 = (-b + sq) / (2.0 * a);
    Some(if t1 <= t2 { (t1, t2) } else { (t2, t1) })
}

fn inside_hit(d: Vec3) -> RayHit {
    RayHit {
        t: 0.0,
        normal: d * -1.0,
        inside: true,
    }
}

fn ray_sphere(p: Vec3, d: Vec3, center: Vec3, r: f32) -> Option<RayHit> {
    let oc = p - center;
    let c = oc.length_squared() - r * r;
    if c <= 0.0 {
        return Some(inside_hit(d));
    }
    let b = oc.dot(d);
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let t = -b - disc.sqrt();
    if t < 0.0 {
        return None;
    }
    let point = p + d * t;
    let normal = (point - center) * (1.0 / r);
    Some(RayHit {
        t,
        normal,
        inside: false,
    })
}

fn axis_component(v: Vec3, axis: usize) -> f32 {
    match axis {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

fn axis_unit(axis: usize) -> Vec3 {
    match axis {
        0 => Vec3::new(1.0, 0.0, 0.0),
        1 => Vec3::new(0.0, 1.0, 0.0),
        _ => Vec3::new(0.0, 0.0, 1.0),
    }
}

fn ray_box(p: Vec3, d: Vec3, half: Vec3) -> Option<RayHit> {
    if p.x.abs() <= half.x && p.y.abs() <= half.y && p.z.abs() <= half.z {
        return Some(inside_hit(d));
    }
    let mut tmin = f32::NEG_INFINITY;
    let mut tmax = f32::INFINITY;
    let mut normal = Vec3::ZERO;
    for axis in 0..3 {
        let o = axis_component(p, axis);
        let dd = axis_component(d, axis);
        let h = axis_component(half, axis);
        if dd.abs() <= EPS {
            if o < -h || o > h {
                return None;
            }
            continue;
        }
        let inv = 1.0 / dd;
        let t1 = (-h - o) * inv;
        let t2 = (h - o) * inv;
        let unit = axis_unit(axis);
        let (near_t, near_n, far_t) = if dd > 0.0 {
            (t1, unit * -1.0, t2)
        } else {
            (t2, unit, t1)
        };
        if near_t > tmin {
            tmin = near_t;
            normal = near_n;
        }
        if far_t < tmax {
            tmax = far_t;
        }
        if tmin > tmax {
            return None;
        }
    }
    if tmax < 0.0 {
        return None;
    }
    if tmin < 0.0 {
        return Some(inside_hit(d));
    }
    Some(RayHit {
        t: tmin,
        normal,
        inside: false,
    })
}

fn cylinder_side_hit(p: Vec3, d: Vec3, hh: f32, r: f32) -> Option<RayHit> {
    let a = d.x * d.x + d.z * d.z;
    if a <= 1e-12 {
        return None;
    }
    let b = 2.0 * (p.x * d.x + p.z * d.z);
    let c = p.x * p.x + p.z * p.z - r * r;
    let (t1, t2) = quadratic_roots(a, b, c)?;
    let mut best = None;
    for t in [t1, t2] {
        if t < 0.0 {
            continue;
        }
        let y = p.y + d.y * t;
        if y < -hh || y > hh {
            continue;
        }
        let point = p + d * t;
        let normal = Vec3::new(point.x, 0.0, point.z) * (1.0 / r);
        best = min_hit(
            best,
            Some(RayHit {
                t,
                normal,
                inside: false,
            }),
        );
    }
    best
}

fn cap_hit(p: Vec3, d: Vec3, hh: f32, r: f32, top: bool) -> Option<RayHit> {
    if d.y.abs() <= 1e-12 {
        return None;
    }
    let cap_y = if top { hh } else { -hh };
    let normal_y = if top { 1.0 } else { -1.0 };
    let t = (cap_y - p.y) / d.y;
    if t < 0.0 {
        return None;
    }
    let x = p.x + d.x * t;
    let z = p.z + d.z * t;
    if x * x + z * z > r * r {
        return None;
    }
    Some(RayHit {
        t,
        normal: Vec3::new(0.0, normal_y, 0.0),
        inside: false,
    })
}

fn ray_cylinder(p: Vec3, d: Vec3, hh: f32, r: f32) -> Option<RayHit> {
    let radial2 = p.x * p.x + p.z * p.z;
    if p.y.abs() <= hh && radial2 <= r * r {
        return Some(inside_hit(d));
    }
    let side = cylinder_side_hit(p, d, hh, r);
    let top = cap_hit(p, d, hh, r, true);
    let bottom = cap_hit(p, d, hh, r, false);
    min_hit(min_hit(side, top), bottom)
}

fn capsule_cap_hit(p: Vec3, d: Vec3, hh: f32, r: f32, top: bool) -> Option<RayHit> {
    let center_y = if top { hh } else { -hh };
    let hit = ray_sphere(p, d, Vec3::new(0.0, center_y, 0.0), r)?;
    if hit.inside {
        return None;
    }
    let y = p.y + d.y * hit.t;
    if top && y < hh - 1e-5 {
        return None;
    }
    if !top && y > -hh + 1e-5 {
        return None;
    }
    Some(hit)
}

fn ray_capsule(p: Vec3, d: Vec3, hh: f32, r: f32) -> Option<RayHit> {
    let qy = p.y.clamp(-hh, hh);
    let nearest = Vec3::new(0.0, qy, 0.0);
    if (p - nearest).length_squared() <= r * r {
        return Some(inside_hit(d));
    }
    let side = cylinder_side_hit(p, d, hh, r);
    let top = capsule_cap_hit(p, d, hh, r, true);
    let bottom = capsule_cap_hit(p, d, hh, r, false);
    min_hit(min_hit(side, top), bottom)
}

fn cone_base_hit(p: Vec3, d: Vec3, hh: f32, r: f32) -> Option<RayHit> {
    cap_hit(p, d, hh, r, false)
}

fn cone_side_candidate(p: Vec3, d: Vec3, hh: f32, k2: f32, t: f32) -> Option<RayHit> {
    if t < 0.0 {
        return None;
    }
    let y = p.y + d.y * t;
    if y < -hh - 1e-5 || y > hh + 1e-5 {
        return None;
    }
    let point = p + d * t;
    let q = (hh - y).max(0.0);
    let normal = Vec3::new(point.x, k2 * q, point.z);
    let len = normal.length();
    let normal = if len <= EPS {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        normal * (1.0 / len)
    };
    Some(RayHit {
        t,
        normal,
        inside: false,
    })
}

fn cone_side_hit(p: Vec3, d: Vec3, hh: f32, k2: f32) -> Option<RayHit> {
    let q0 = hh - p.y;
    let a = d.x * d.x + d.z * d.z - k2 * d.y * d.y;
    let b = 2.0 * (p.x * d.x + p.z * d.z + k2 * q0 * d.y);
    let c = p.x * p.x + p.z * p.z - k2 * q0 * q0;
    let (t1, t2) = quadratic_roots(a, b, c)?;
    let first = cone_side_candidate(p, d, hh, k2, t1);
    let second = cone_side_candidate(p, d, hh, k2, t2);
    min_hit(first, second)
}

fn ray_cone(p: Vec3, d: Vec3, hh: f32, r: f32) -> Option<RayHit> {
    let k2 = (r / (2.0 * hh)) * (r / (2.0 * hh));
    let q = hh - p.y;
    if p.y >= -hh && p.y <= hh && p.x * p.x + p.z * p.z <= k2 * q * q {
        return Some(inside_hit(d));
    }
    let base = cone_base_hit(p, d, hh, r);
    let side = cone_side_hit(p, d, hh, k2);
    min_hit(base, side)
}
