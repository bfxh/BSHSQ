//! 场景编辑面：材质、关节、姿态传送与当前接触流形查询。
//!
//! 全部直接读写真实 `vxl_phys::World` 的公开数据（`BodySet` / `JointSet`），不改物理算法。
//! 关节参数（锚点/轴/限位/马达/断裂力）全部是引擎原生字段，不做近似或简化。

use crate::game::{body_json, checked_body_id, parse_rotation, parse_vec3_value, vec3_json};
use crate::json::Json;
use vxl_phys::{
    joint_break_force, set_joint_broken, DiagExt, FrictionModel, Joint, JointKind, Material, Vec3,
    World,
};

pub fn tool_material_add(world: &mut World, args: &Json) -> Result<Json, String> {
    let ty = optional_str(args, "type", "coulomb")?;
    let restitution = optional_number(args, "restitution")?.unwrap_or(0.0);
    require_range(restitution, 0.0, 1.0, "restitution")?;
    let friction = parse_friction(args, ty)?;
    let material = Material::new(friction, restitution);
    let id = world.bodies.add_material(material);
    Ok(material_json(id, &world.bodies.materials[id as usize]))
}

pub(crate) fn parse_friction(args: &Json, ty: &str) -> Result<FrictionModel, String> {
    match ty {
        "coulomb" => parse_coulomb(args),
        "static_kinetic" => parse_static_kinetic(args),
        "anisotropic" => parse_anisotropic(args),
        other => Err(format!(
            "unknown material type `{other}` (coulomb|static_kinetic|anisotropic)"
        )),
    }
}

fn parse_coulomb(args: &Json) -> Result<FrictionModel, String> {
    let mu = optional_number(args, "mu")?.unwrap_or(0.5);
    require_non_negative(mu, "mu")?;
    Ok(FrictionModel::Coulomb { mu })
}

fn parse_static_kinetic(args: &Json) -> Result<FrictionModel, String> {
    let mu_s = required_number(args, "mu_s")?;
    let mu_k = required_number(args, "mu_k")?;
    let v_crit = required_number(args, "v_crit")?;
    require_non_negative(mu_s, "mu_s")?;
    require_non_negative(mu_k, "mu_k")?;
    require_non_negative(v_crit, "v_crit")?;
    Ok(FrictionModel::StaticKinetic { mu_s, mu_k, v_crit })
}

fn parse_anisotropic(args: &Json) -> Result<FrictionModel, String> {
    let mu1 = required_number(args, "mu1")?;
    let mu2 = required_number(args, "mu2")?;
    let angle = optional_number(args, "angle")?.unwrap_or(0.0);
    let belt = optional_number(args, "belt")?.unwrap_or(0.0);
    require_non_negative(mu1, "mu1")?;
    require_non_negative(mu2, "mu2")?;
    Ok(FrictionModel::Anisotropic {
        mu1,
        mu2,
        angle,
        belt,
    })
}

pub(crate) fn material_json(id: u32, material: &Material) -> Json {
    let mut items = vec![
        ("id", Json::uint(id as u64)),
        ("restitution", Json::num(material.restitution)),
    ];
    match material.friction {
        FrictionModel::Coulomb { mu } => {
            items.push(("type", Json::text("coulomb")));
            items.push(("mu", Json::num(mu)));
        }
        FrictionModel::StaticKinetic { mu_s, mu_k, v_crit } => {
            items.push(("type", Json::text("static_kinetic")));
            items.push(("mu_s", Json::num(mu_s)));
            items.push(("mu_k", Json::num(mu_k)));
            items.push(("v_crit", Json::num(v_crit)));
        }
        FrictionModel::Anisotropic {
            mu1,
            mu2,
            angle,
            belt,
        } => {
            items.push(("type", Json::text("anisotropic")));
            items.push(("mu1", Json::num(mu1)));
            items.push(("mu2", Json::num(mu2)));
            items.push(("angle", Json::num(angle)));
            items.push(("belt", Json::num(belt)));
        }
    }
    Json::object(items)
}

pub fn tool_material_update(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    if id >= world.bodies.materials.len() as u64 {
        return Err(format!(
            "unknown material id {id} (material_count={})",
            world.bodies.materials.len()
        ));
    }
    if !has_material_field(args) {
        return Err("material_update requires at least one material field".into());
    }
    let idx = id as usize;
    let old = world.bodies.materials[idx];
    let friction = updated_friction(old.friction, args)?;
    let restitution = match optional_number(args, "restitution")? {
        Some(value) => {
            require_range(value, 0.0, 1.0, "restitution")?;
            value
        }
        None => old.restitution,
    };
    world.bodies.materials[idx] = Material::new(friction, restitution);
    let affected = wake_material_bodies(world, id as u32);
    let mut out = material_json(id as u32, &world.bodies.materials[idx]);
    if let Json::Obj(items) = &mut out {
        items.push(("affected_bodies".into(), Json::uint(affected)));
    }
    Ok(out)
}

fn has_material_field(args: &Json) -> bool {
    [
        "type",
        "restitution",
        "mu",
        "mu_s",
        "mu_k",
        "v_crit",
        "mu1",
        "mu2",
        "angle",
        "belt",
    ]
    .iter()
    .any(|key| matches!(args.get(key), Some(value) if !value.is_null()))
}

fn wake_material_bodies(world: &mut World, material_id: u32) -> u64 {
    let mut count = 0u64;
    for i in 0..world.bodies.len() {
        if world.bodies.material[i] == material_id && world.bodies.is_dynamic_or_kinematic(i) {
            world.bodies.wake(i);
            count += 1;
        }
    }
    count
}

fn reject_fields(args: &Json, fields: &[&str], model: &str) -> Result<(), String> {
    for key in fields {
        if !matches!(args.get(key), Some(Json::Null) | None) {
            return Err(format!("{key} is not used by the {model} friction model"));
        }
    }
    Ok(())
}

fn updated_friction(existing: FrictionModel, args: &Json) -> Result<FrictionModel, String> {
    match args.get("type") {
        Some(Json::Null) | None => update_same_friction(existing, args),
        Some(value) => {
            let ty = value
                .as_str()
                .ok_or_else(|| "type must be a string".to_string())?;
            parse_friction(args, ty)
        }
    }
}

fn update_same_friction(existing: FrictionModel, args: &Json) -> Result<FrictionModel, String> {
    match existing {
        FrictionModel::Coulomb { mu } => update_coulomb(mu, args),
        FrictionModel::StaticKinetic { mu_s, mu_k, v_crit } => {
            update_static_kinetic(mu_s, mu_k, v_crit, args)
        }
        FrictionModel::Anisotropic {
            mu1,
            mu2,
            angle,
            belt,
        } => update_anisotropic(mu1, mu2, angle, belt, args),
    }
}

fn update_coulomb(mu: f32, args: &Json) -> Result<FrictionModel, String> {
    reject_fields(
        args,
        &["mu_s", "mu_k", "v_crit", "mu1", "mu2", "angle", "belt"],
        "coulomb",
    )?;
    let mu = optional_number(args, "mu")?.unwrap_or(mu);
    require_non_negative(mu, "mu")?;
    Ok(FrictionModel::Coulomb { mu })
}

fn update_static_kinetic(
    mu_s: f32,
    mu_k: f32,
    v_crit: f32,
    args: &Json,
) -> Result<FrictionModel, String> {
    reject_fields(
        args,
        &["mu", "mu1", "mu2", "angle", "belt"],
        "static_kinetic",
    )?;
    let mu_s = optional_number(args, "mu_s")?.unwrap_or(mu_s);
    let mu_k = optional_number(args, "mu_k")?.unwrap_or(mu_k);
    let v_crit = optional_number(args, "v_crit")?.unwrap_or(v_crit);
    require_non_negative(mu_s, "mu_s")?;
    require_non_negative(mu_k, "mu_k")?;
    require_non_negative(v_crit, "v_crit")?;
    Ok(FrictionModel::StaticKinetic { mu_s, mu_k, v_crit })
}

fn update_anisotropic(
    mu1: f32,
    mu2: f32,
    angle: f32,
    belt: f32,
    args: &Json,
) -> Result<FrictionModel, String> {
    reject_fields(args, &["mu", "mu_s", "mu_k", "v_crit"], "anisotropic")?;
    let mu1 = optional_number(args, "mu1")?.unwrap_or(mu1);
    let mu2 = optional_number(args, "mu2")?.unwrap_or(mu2);
    let angle = optional_number(args, "angle")?.unwrap_or(angle);
    let belt = optional_number(args, "belt")?.unwrap_or(belt);
    require_non_negative(mu1, "mu1")?;
    require_non_negative(mu2, "mu2")?;
    Ok(FrictionModel::Anisotropic {
        mu1,
        mu2,
        angle,
        belt,
    })
}

/// 列出当前世界全部物理材质（含槽 0 默认材质）。
pub fn tool_material_list(world: &World) -> Json {
    let items: Vec<Json> = world
        .bodies
        .materials
        .iter()
        .enumerate()
        .map(|(i, material)| material_json(i as u32, material))
        .collect();
    Json::object(vec![
        ("material_count", Json::uint(items.len() as u64)),
        ("materials", Json::array(items)),
    ])
}

pub fn tool_body_set_material(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let mid = required_u64(args, "material")?;
    let i = checked_body_id(world, id)?;
    if mid >= world.bodies.materials.len() as u64 {
        return Err(format!(
            "unknown material id {mid} (material_count={})",
            world.bodies.materials.len()
        ));
    }
    world.bodies.set_material(i, mid as u32);
    Ok(body_json(world, i))
}

pub fn tool_body_set_pose(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let pos = parse_optional_pose_vec(args, "position")?;
    let rot = parse_optional_pose_rot(args)?;
    if pos.is_none() && rot.is_none() {
        return Err("body_set_pose requires `position` and/or `rotation`".into());
    }
    let i = checked_body_id(world, id)?;
    if world.bodies.is_dynamic_or_kinematic(i) {
        if let Some(p) = pos {
            world.bodies.position[i] = p;
        }
        if let Some(q) = rot {
            world.bodies.set_rot(i, q);
        }
        world.bodies.wake(i);
        return Ok(body_json(world, i));
    }
    Err(format!(
        "body {id} is static; static bodies cannot be teleported (recreate the world instead)"
    ))
}

fn parse_optional_pose_vec(args: &Json, key: &str) -> Result<Option<Vec3>, String> {
    match args.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(v) => Ok(Some(parse_vec3_value(v, key)?)),
    }
}

fn parse_optional_pose_rot(args: &Json) -> Result<Option<vxl_phys::Quat>, String> {
    match args.get("rotation") {
        None | Some(Json::Null) => Ok(None),
        Some(v) => Ok(Some(parse_rotation(v)?)),
    }
}

pub fn tool_joint_add(world: &mut World, args: &Json) -> Result<Json, String> {
    let kind = parse_joint_kind(args)?;
    let a = checked_u32_id(world, args, "a")?;
    let b = checked_u32_id(world, args, "b")?;
    if a == b {
        return Err("joint endpoints a and b must be different bodies".into());
    }
    let anchor_a = optional_vec3(args, "anchor_a", Vec3::ZERO)?;
    let anchor_b = optional_vec3(args, "anchor_b", Vec3::ZERO)?;
    let mut joint = Joint::new(kind, a, b, anchor_a, anchor_b);
    let axis = normalized_axis(args)?;
    joint.axis_a = axis;
    joint.axis_b = axis;
    apply_joint_options(&mut joint, kind, args)?;
    let break_force = optional_break_force(args)?;
    let id = match break_force {
        Some(force) => world.joints.add_breakable(joint, force),
        None => world.joints.add(joint),
    };
    Ok(joint_json(world, id as usize))
}

pub(crate) fn parse_joint_kind(args: &Json) -> Result<JointKind, String> {
    match args.get("kind").and_then(Json::as_str) {
        Some("spherical") => Ok(JointKind::Spherical),
        Some("revolute") => Ok(JointKind::Revolute),
        Some("fixed") => Ok(JointKind::Fixed),
        Some("prismatic") => Ok(JointKind::Prismatic),
        Some("distance") => Ok(JointKind::Distance),
        Some(other) => Err(format!(
            "unknown joint kind `{other}` (spherical|revolute|fixed|prismatic|distance)"
        )),
        None => Err("joint.kind is required".into()),
    }
}

fn checked_u32_id(world: &World, args: &Json, key: &str) -> Result<u32, String> {
    let id = args
        .get(key)
        .and_then(Json::as_u64)
        .ok_or_else(|| format!("{key} must be a non-negative body id"))?;
    let i = checked_body_id(world, id)?;
    Ok(i as u32)
}

fn normalized_axis(args: &Json) -> Result<Vec3, String> {
    let raw = optional_vec3(args, "axis", Vec3::X)?;
    let norm_sq = raw.length_squared();
    if !norm_sq.is_finite() || norm_sq <= 1e-12 {
        return Err("axis must be a non-zero finite vector".into());
    }
    let inv = 1.0 / norm_sq.sqrt();
    Ok(raw * inv)
}

fn apply_joint_options(joint: &mut Joint, kind: JointKind, args: &Json) -> Result<(), String> {
    if let Some(rest) = optional_number(args, "rest")? {
        require_non_negative(rest, "rest")?;
        joint.rest = rest;
    }
    if kind == JointKind::Distance && joint.rest <= 0.0 {
        return Err("distance joint requires `rest` > 0".into());
    }
    if let Some(limits) = parse_limits(args)? {
        if !matches!(kind, JointKind::Revolute | JointKind::Prismatic) {
            return Err("limits are only supported for revolute/prismatic joints".into());
        }
        joint.limit_lower = limits.0;
        joint.limit_upper = limits.1;
    }
    if let Some(motor) = parse_motor(args)? {
        if !matches!(kind, JointKind::Revolute | JointKind::Prismatic) {
            return Err("motor is only supported for revolute/prismatic joints".into());
        }
        joint.motor_target = motor.0;
        joint.motor_max_force = motor.1;
    }
    Ok(())
}

fn parse_limits(args: &Json) -> Result<Option<(f32, f32)>, String> {
    let value = match args.get("limits") {
        None | Some(Json::Null) => return Ok(None),
        Some(v) => v,
    };
    let items = value
        .as_array()
        .ok_or_else(|| "limits must be [lower, upper]".to_string())?;
    if items.len() != 2 {
        return Err("limits must have 2 numbers".into());
    }
    let lower = finite_number(&items[0], "limits[0]")?;
    let upper = finite_number(&items[1], "limits[1]")?;
    if lower >= upper {
        return Err("limits lower must be < upper".into());
    }
    Ok(Some((lower, upper)))
}

fn parse_motor(args: &Json) -> Result<Option<(f32, f32)>, String> {
    let value = match args.get("motor") {
        None | Some(Json::Null) => return Ok(None),
        Some(v) => v,
    };
    if value.as_object().is_none() {
        return Err("motor must be an object {target_velocity, max_force}".into());
    }
    let target = optional_number(value, "target_velocity")?.unwrap_or(0.0);
    let max_force = required_number(value, "max_force")?;
    require_non_negative(max_force, "motor.max_force")?;
    Ok(Some((target, max_force)))
}

fn optional_break_force(args: &Json) -> Result<Option<f32>, String> {
    match optional_number(args, "break_force")? {
        None => Ok(None),
        Some(force) if force.is_finite() && force > 0.0 => Ok(Some(force)),
        Some(_) => Err("break_force must be finite and > 0".into()),
    }
}

pub(crate) fn joint_json(world: &World, idx: usize) -> Json {
    let j = &world.joints.joints[idx];
    Json::object(vec![
        ("id", Json::uint(idx as u64)),
        ("kind", Json::text(joint_kind_name(j.kind))),
        ("a", Json::uint(j.a as u64)),
        ("b", Json::uint(j.b as u64)),
        ("anchor_a", vec3_json(j.anchor_a)),
        ("anchor_b", vec3_json(j.anchor_b)),
        ("axis_a", vec3_json(j.axis_a)),
        ("axis_b", vec3_json(j.axis_b)),
        ("rest", Json::num(j.rest)),
        ("motor_target", Json::num(j.motor_target)),
        ("motor_max_force", Json::num(j.motor_max_force)),
        ("limit_lower", Json::num(j.limit_lower)),
        ("limit_upper", Json::num(j.limit_upper)),
        (
            "break_force",
            Json::num(joint_break_force(&world.joints, idx as u32)),
        ),
        ("broken", Json::boolean(world.joints.is_broken(idx as u32))),
    ])
}

pub(crate) fn joint_kind_name(kind: JointKind) -> &'static str {
    match kind {
        JointKind::Spherical => "spherical",
        JointKind::Revolute => "revolute",
        JointKind::Fixed => "fixed",
        JointKind::Prismatic => "prismatic",
        JointKind::Distance => "distance",
    }
}

pub fn tool_joint_list(world: &World) -> Json {
    let joints: Vec<Json> = (0..world.joints.joints.len())
        .map(|i| joint_json(world, i))
        .collect();
    Json::object(vec![
        ("joint_count", Json::uint(joints.len() as u64)),
        ("joints", Json::array(joints)),
    ])
}

pub fn tool_joint_set_motor(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let target = required_number(args, "target_velocity")?;
    let max_force = required_number(args, "max_force")?;
    require_non_negative(max_force, "max_force")?;
    let i = checked_joint_id(world, id)?;
    let a = world.joints.joints[i].a as usize;
    let b = world.joints.joints[i].b as usize;
    world.joints.joints[i].motor_target = target;
    world.joints.joints[i].motor_max_force = max_force;
    world.bodies.wake(a);
    world.bodies.wake(b);
    Ok(joint_json(world, i))
}

/// 修改转动/棱柱关节的行程/角度限位，并唤醒两端动态体。
pub fn tool_joint_set_limits(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let i = checked_joint_id(world, id)?;
    let kind = world.joints.joints[i].kind;
    if !matches!(kind, JointKind::Revolute | JointKind::Prismatic) {
        return Err("limits are only supported for revolute/prismatic joints".into());
    }
    let (lower, upper) = parse_limits(args)?
        .ok_or_else(|| "joint_set_limits requires limits [lower, upper]".to_string())?;
    world.joints.joints[i].limit_lower = lower;
    world.joints.joints[i].limit_upper = upper;
    wake_joint_bodies(world, i);
    Ok(joint_json(world, i))
}

/// 修改关节断裂力阈值（N；0 表示不再断裂），并唤醒两端动态体。
pub fn tool_joint_set_break_force(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let break_force = required_number(args, "break_force")?;
    require_non_negative(break_force, "break_force")?;
    let i = checked_joint_id(world, id)?;
    world.joints.set_break(i as u32, break_force);
    wake_joint_bodies(world, i);
    Ok(joint_json(world, i))
}

fn wake_joint_bodies(world: &mut World, idx: usize) {
    let a = world.joints.joints[idx].a as usize;
    let b = world.joints.joints[idx].b as usize;
    world.bodies.wake(a);
    world.bodies.wake(b);
}

/// 手动移除关节：永久标记为断裂并唤醒两端（索引保留，后续求解跳过该关节）。
pub fn tool_joint_remove(world: &mut World, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "id")?;
    let i = checked_joint_id(world, id)?;
    let a = world.joints.joints[i].a as usize;
    let b = world.joints.joints[i].b as usize;
    set_joint_broken(&mut world.joints, i as u32, true);
    world.bodies.wake(a);
    world.bodies.wake(b);
    Ok(joint_json(world, i))
}

fn checked_joint_id(world: &World, id: u64) -> Result<usize, String> {
    if id > usize::MAX as u64 || id as usize >= world.joints.joints.len() {
        return Err(format!(
            "unknown joint id {id} (joint_count={})",
            world.joints.joints.len()
        ));
    }
    Ok(id as usize)
}

pub fn tool_contacts(world: &World, args: &Json) -> Result<Json, String> {
    let filter = parse_body_filter(world, args)?;
    let mut manifolds = Vec::new();
    let mut contact_count = 0u64;
    for m in world.manifolds() {
        if !manifold_matches(m.a, m.b, filter.as_deref()) {
            continue;
        }
        let points: Vec<Json> = m
            .points
            .iter()
            .map(|p| {
                Json::object(vec![
                    ("point", vec3_json(p.point)),
                    ("depth", Json::num(p.depth)),
                    ("feature", Json::uint(p.feature as u64)),
                ])
            })
            .collect();
        contact_count += points.len() as u64;
        manifolds.push(Json::object(vec![
            ("a", Json::uint(m.a as u64)),
            ("b", Json::uint(m.b as u64)),
            ("normal", vec3_json(m.normal)),
            ("points", Json::array(points)),
        ]));
    }
    Ok(Json::object(vec![
        ("manifold_count", Json::uint(manifolds.len() as u64)),
        ("contact_count", Json::uint(contact_count)),
        ("manifolds", Json::array(manifolds)),
    ]))
}

fn parse_body_filter(world: &World, args: &Json) -> Result<Option<Vec<u64>>, String> {
    let value = match args.get("body_ids") {
        None | Some(Json::Null) => return Ok(None),
        Some(v) => v,
    };
    let items = value
        .as_array()
        .ok_or_else(|| "body_ids must be an array of body ids".to_string())?;
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        let id = item
            .as_u64()
            .ok_or_else(|| "body_ids entries must be non-negative integers".to_string())?;
        checked_body_id(world, id)?;
        out.push(id);
    }
    Ok(Some(out))
}

fn manifold_matches(a: u32, b: u32, filter: Option<&[u64]>) -> bool {
    match filter {
        None => true,
        Some(ids) => ids.contains(&(a as u64)) || ids.contains(&(b as u64)),
    }
}

fn optional_str<'a>(args: &'a Json, key: &str, default: &'a str) -> Result<&'a str, String> {
    match args.get(key) {
        None | Some(Json::Null) => Ok(default),
        Some(v) => v.as_str().ok_or_else(|| format!("{key} must be a string")),
    }
}

fn optional_vec3(args: &Json, key: &str, default: Vec3) -> Result<Vec3, String> {
    match args.get(key) {
        None | Some(Json::Null) => Ok(default),
        Some(v) => parse_vec3_value(v, key),
    }
}

fn finite_number(v: &Json, name: &str) -> Result<f32, String> {
    let f = v
        .as_f32()
        .ok_or_else(|| format!("{name} must be a finite number"))?;
    if !f.is_finite() {
        return Err(format!("{name} must be finite"));
    }
    Ok(f)
}

fn required_number(args: &Json, key: &str) -> Result<f32, String> {
    let v = args.get(key).ok_or_else(|| format!("{key} is required"))?;
    finite_number(v, key)
}

fn optional_number(args: &Json, key: &str) -> Result<Option<f32>, String> {
    match args.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(v) => Ok(Some(finite_number(v, key)?)),
    }
}

fn required_u64(args: &Json, key: &str) -> Result<u64, String> {
    args.get(key)
        .and_then(Json::as_u64)
        .ok_or_else(|| format!("{key} must be a non-negative integer"))
}

fn require_non_negative(value: f32, name: &str) -> Result<(), String> {
    if value.is_finite() && value >= 0.0 {
        return Ok(());
    }
    Err(format!("{name} must be finite and >= 0"))
}

fn require_range(value: f32, min: f32, max: f32, name: &str) -> Result<(), String> {
    if value.is_finite() && value >= min && value <= max {
        return Ok(());
    }
    Err(format!("{name} must be finite and in {min}..={max}"))
}
