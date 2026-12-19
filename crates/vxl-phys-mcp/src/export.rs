//! 世界导出 / 导入与快照差分：可持久化 JSON 完整描述真实 `World`，导入先校验重建再原子替换。

use crate::game::{parse_shape, parse_vec3_value, quat_json, vec3_json, GameSession};
use crate::json::Json;
use crate::schemas::{int_prop, obj, tool_obj};
use crate::snapshot::{BodySnap, JointSnap, WorldSnapshot};
use vxl_phys::{BodyType, Joint, Material, Shape, Vec3};

const FORMAT: &str = "bshsq-world-export";
const VERSION: u64 = 1;

pub fn tools_export() -> Vec<Json> {
    vec![
        tool_obj(
            "world_export",
            "把当前真实世界完整导出为可持久化 JSON：format/version、重力、tick、材质表、全部体的精确状态（类型/形状/位姿/速度/逆质量/逆惯量/攒力/睡眠/材质）以及全部关节与断裂状态。可直接交给 world_import 原样重建。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "world_import",
            "从 world_export 的 JSON 对象（或其字符串）原子重建真实世界：先完整校验并构建临时 World，任一步失败都保留当前世界；成功后才替换并返回摘要。",
            obj(
                vec![(
                    "data",
                    Json::object(vec![
                        (
                            "type",
                            Json::array(vec![Json::text("object"), Json::text("string")]),
                        ),
                        (
                            "description",
                            Json::text("world_export 返回的完整对象，或该对象的 JSON 字符串"),
                        ),
                    ]),
                )],
                &["data"],
            ),
        ),
        tool_obj(
            "world_diff",
            "对比当前真实世界与指定快照：返回状态哈希是否一致、体/关节/材质增删及逐字段变化（位置/旋转/速度/唤醒/睡眠计时/外力/材质/关节断裂等）、重力变化；只读不改世界。",
            obj(
                vec![("snapshot_id", int_prop("world_snapshot 返回的快照 id"))],
                &["snapshot_id"],
            ),
        ),
    ]
}

pub fn dispatch(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "world_export" => tool_world_export(session),
        "world_import" => tool_world_import(session, args),
        "world_diff" => crate::diff::tool_world_diff(session, args),
        _ => Err(format!("unknown export tool {name}")),
    }
}

fn tool_world_export(session: &mut GameSession) -> Result<Json, String> {
    let snap = WorldSnapshot::capture(&mut session.world);
    snapshot_to_export_json(&snap)
}

fn tool_world_import(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let parsed_owned;
    let data = match args.get("data") {
        Some(value) if value.as_object().is_some() => value,
        Some(Json::Str(text)) => {
            parsed_owned = Json::parse(text).map_err(|err| format!("invalid data JSON: {err}"))?;
            &parsed_owned
        }
        _ => return Err("data must be a world_export object or its JSON string".into()),
    };
    let snap = parse_export(data)?;
    let world = snap.rebuild()?;
    session.world = world;
    let mut summary = session.summary()?;
    if let Json::Obj(items) = &mut summary {
        items.push(("imported".into(), Json::boolean(true)));
        items.push(("format".into(), Json::text(FORMAT)));
        items.push(("version".into(), Json::uint(VERSION)));
    }
    Ok(summary)
}

/// 快照资源读取：与导出格式兼容，额外带 snapshot_id。
pub(crate) fn snapshot_resource_json(session: &GameSession, id: u64) -> Result<Json, String> {
    if id > usize::MAX as u64 || id as usize >= session.snapshots.len() {
        return Err(format!(
            "unknown snapshot_id {id} (snapshot_count={})",
            session.snapshots.len()
        ));
    }
    let mut value = snapshot_to_export_json(&session.snapshots[id as usize])?;
    if let Json::Obj(items) = &mut value {
        items.insert(0, ("snapshot_id".into(), Json::uint(id)));
    }
    Ok(value)
}

fn snapshot_to_export_json(snap: &WorldSnapshot) -> Result<Json, String> {
    let mut materials = Vec::with_capacity(snap.materials.len());
    for (i, material) in snap.materials.iter().enumerate() {
        materials.push(crate::authoring::material_json(i as u32, material));
    }
    let mut bodies = Vec::with_capacity(snap.bodies.len());
    for (i, body) in snap.bodies.iter().enumerate() {
        bodies.push(body_snap_json(i, body)?);
    }
    let mut joints = Vec::with_capacity(snap.joints.len());
    for (i, joint) in snap.joints.iter().enumerate() {
        joints.push(joint_snap_json(i, joint));
    }
    Ok(Json::object(vec![
        ("format", Json::text(FORMAT)),
        ("version", Json::uint(VERSION)),
        ("gravity", vec3_json(snap.gravity)),
        ("tick", Json::uint(snap.tick)),
        (
            "state_hash",
            Json::text(format!("0x{:032x}", snap.state_hash)),
        ),
        ("materials", Json::array(materials)),
        ("bodies", Json::array(bodies)),
        ("joints", Json::array(joints)),
    ]))
}

pub(crate) fn kind_name(kind: BodyType) -> &'static str {
    match kind {
        BodyType::Static => "static",
        BodyType::Dynamic => "dynamic",
        BodyType::Kinematic => "kinematic",
    }
}

pub(crate) fn shape_json(shape: Shape) -> Result<Json, String> {
    match shape {
        Shape::Box { half } => Ok(Json::object(vec![
            ("type", Json::text("box")),
            ("half", vec3_json(half)),
        ])),
        Shape::Sphere { radius } => Ok(Json::object(vec![
            ("type", Json::text("sphere")),
            ("radius", Json::num(radius)),
        ])),
        Shape::Cylinder {
            half_height,
            radius,
        } => Ok(round_shape_json("cylinder", half_height, radius)),
        Shape::Capsule {
            half_height,
            radius,
        } => Ok(round_shape_json("capsule", half_height, radius)),
        Shape::Cone {
            half_height,
            radius,
        } => Ok(round_shape_json("cone", half_height, radius)),
        other => Err(format!(
            "world export does not support shape type `{}`",
            other.kind_name()
        )),
    }
}

fn round_shape_json(ty: &str, half_height: f32, radius: f32) -> Json {
    Json::object(vec![
        ("type", Json::text(ty)),
        ("half_height", Json::num(half_height)),
        ("radius", Json::num(radius)),
    ])
}

pub(crate) fn body_snap_json(id: usize, body: &BodySnap) -> Result<Json, String> {
    Ok(Json::object(vec![
        ("id", Json::uint(id as u64)),
        ("kind", Json::text(kind_name(body.kind))),
        ("shape", shape_json(body.shape)?),
        ("position", vec3_json(body.position)),
        ("rotation", quat_json(body.rotation)),
        ("linvel", vec3_json(body.linvel)),
        ("angvel", vec3_json(body.angvel)),
        ("inv_mass", Json::num(body.inv_mass)),
        ("local_inv_inertia", vec3_json(body.local_inv_inertia)),
        ("force", vec3_json(body.force)),
        ("torque", vec3_json(body.torque)),
        ("awake", Json::boolean(body.awake)),
        ("sleep_timer", Json::num(body.sleep_timer)),
        ("material", Json::uint(body.material as u64)),
    ]))
}

pub(crate) fn joint_snap_json(id: usize, snap: &JointSnap) -> Json {
    let j = &snap.joint;
    Json::object(vec![
        ("id", Json::uint(id as u64)),
        (
            "kind",
            Json::text(crate::authoring::joint_kind_name(j.kind)),
        ),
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
        ("break_force", Json::num(snap.break_force)),
        ("broken", Json::boolean(snap.broken)),
    ])
}

fn parse_export(data: &Json) -> Result<WorldSnapshot, String> {
    if data.as_object().is_none() {
        return Err("world_import data must be an object".into());
    }
    let format = required_str(data, "format")?;
    if format != FORMAT {
        return Err(format!("unsupported export format `{format}`"));
    }
    let version = required_u64(data, "version")?;
    if version != VERSION {
        return Err(format!(
            "unsupported export version {version} (expected {VERSION})"
        ));
    }
    let gravity = required_vec3(data, "gravity")?;
    let tick = required_u64(data, "tick")?;
    let materials = parse_materials(data)?;
    let bodies = parse_bodies(data, materials.len())?;
    let joints = parse_joints(data, bodies.len())?;
    Ok(WorldSnapshot {
        bodies,
        materials,
        joints,
        gravity,
        tick,
        state_hash: 0,
    })
}

fn parse_materials(data: &Json) -> Result<Vec<Material>, String> {
    let items = required_array(data, "materials")?;
    if items.is_empty() {
        return Err("materials must contain at least the default material".into());
    }
    let mut materials = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        let id = required_u64(item, "id")?;
        if id != i as u64 {
            return Err(format!("material id {id} must equal its index {i}"));
        }
        let ty = required_str(item, "type")?;
        let friction = crate::authoring::parse_friction(item, ty)?;
        let restitution = required_f32(item, "restitution")?;
        if restitution < 0.0 || restitution > 1.0 {
            return Err(format!("material {i} restitution must be in 0..=1"));
        }
        materials.push(Material::new(friction, restitution));
    }
    Ok(materials)
}

fn parse_bodies(data: &Json, material_count: usize) -> Result<Vec<BodySnap>, String> {
    let items = required_array(data, "bodies")?;
    let mut bodies = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        bodies.push(parse_body(item, i, material_count)?);
    }
    Ok(bodies)
}

fn parse_body(item: &Json, i: usize, material_count: usize) -> Result<BodySnap, String> {
    let id = required_u64(item, "id")?;
    if id != i as u64 {
        return Err(format!("body id {id} must equal its index {i}"));
    }
    let kind = parse_kind_name(required_str(item, "kind")?)?;
    let shape = parse_shape(
        item.get("shape")
            .ok_or_else(|| format!("body {i} shape is required"))?,
    )?;
    let material = parse_body_material(item, i, material_count)?;
    let (position, rotation, linvel, angvel) = parse_body_motion(item, i)?;
    let (inv_mass, local_inv_inertia, force, torque) = parse_body_dynamics(item)?;
    let (awake, sleep_timer) = parse_body_state(item)?;
    Ok(BodySnap {
        kind,
        shape,
        position,
        rotation,
        linvel,
        angvel,
        inv_mass,
        local_inv_inertia,
        force,
        torque,
        awake,
        sleep_timer,
        material,
    })
}

fn parse_body_material(item: &Json, i: usize, material_count: usize) -> Result<u32, String> {
    let material = required_u64(item, "material")?;
    if material >= material_count as u64 {
        return Err(format!(
            "body {i} references unknown material {material} (material_count={material_count})"
        ));
    }
    Ok(material as u32)
}

fn parse_body_motion(item: &Json, i: usize) -> Result<(Vec3, vxl_phys::Quat, Vec3, Vec3), String> {
    let position = required_vec3(item, "position")?;
    let rotation = parse_quat_exact(
        item.get("rotation")
            .ok_or_else(|| format!("body {i} rotation is required"))?,
        "rotation",
    )?;
    let linvel = required_vec3(item, "linvel")?;
    let angvel = required_vec3(item, "angvel")?;
    Ok((position, rotation, linvel, angvel))
}

fn parse_body_dynamics(item: &Json) -> Result<(f32, Vec3, Vec3, Vec3), String> {
    let inv_mass = required_non_negative(item, "inv_mass")?;
    let inertia = required_non_negative_vec3(item, "local_inv_inertia")?;
    let force = required_vec3(item, "force")?;
    let torque = required_vec3(item, "torque")?;
    Ok((inv_mass, inertia, force, torque))
}

fn parse_body_state(item: &Json) -> Result<(bool, f32), String> {
    let awake = required_bool(item, "awake")?;
    let sleep_timer = required_non_negative(item, "sleep_timer")?;
    Ok((awake, sleep_timer))
}

fn parse_joints(data: &Json, body_count: usize) -> Result<Vec<JointSnap>, String> {
    let items = required_array(data, "joints")?;
    let mut joints = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        joints.push(parse_joint(item, i, body_count)?);
    }
    Ok(joints)
}

fn parse_joint(item: &Json, i: usize, body_count: usize) -> Result<JointSnap, String> {
    let id = required_u64(item, "id")?;
    if id != i as u64 {
        return Err(format!("joint id {id} must equal its index {i}"));
    }
    let (kind, a, b) = parse_joint_endpoints(item, i, body_count)?;
    let (anchor_a, anchor_b, axis_a, axis_b, rest) = parse_joint_geometry(item, i)?;
    let (motor_target, motor_max_force, limit_lower, limit_upper) = parse_joint_drive(item)?;
    let (break_force, broken) = parse_joint_break(item)?;
    Ok(JointSnap {
        joint: Joint {
            kind,
            a,
            b,
            anchor_a,
            anchor_b,
            axis_a,
            axis_b,
            rest,
            motor_target,
            motor_max_force,
            limit_lower,
            limit_upper,
        },
        break_force,
        broken,
    })
}

fn parse_joint_endpoints(
    item: &Json,
    i: usize,
    body_count: usize,
) -> Result<(vxl_phys::JointKind, u32, u32), String> {
    let kind = crate::authoring::parse_joint_kind(item)?;
    let a = required_u64(item, "a")?;
    let b = required_u64(item, "b")?;
    if a >= body_count as u64 || b >= body_count as u64 || a == b {
        return Err(format!("joint {i} has invalid endpoints a={a}, b={b}"));
    }
    Ok((kind, a as u32, b as u32))
}

fn parse_joint_geometry(item: &Json, i: usize) -> Result<(Vec3, Vec3, Vec3, Vec3, f32), String> {
    let anchor_a = required_vec3(item, "anchor_a")?;
    let anchor_b = required_vec3(item, "anchor_b")?;
    let axis_a = required_vec3(item, "axis_a")?;
    let axis_b = required_vec3(item, "axis_b")?;
    let rest = required_f32(item, "rest")?;
    if rest < 0.0 {
        return Err(format!("joint {i} rest must be >= 0"));
    }
    Ok((anchor_a, anchor_b, axis_a, axis_b, rest))
}

fn parse_joint_drive(item: &Json) -> Result<(f32, f32, f32, f32), String> {
    let motor_target = required_f32(item, "motor_target")?;
    let motor_max_force = required_non_negative(item, "motor_max_force")?;
    let limit_lower = required_f32(item, "limit_lower")?;
    let limit_upper = required_f32(item, "limit_upper")?;
    Ok((motor_target, motor_max_force, limit_lower, limit_upper))
}

fn parse_joint_break(item: &Json) -> Result<(f32, bool), String> {
    let break_force = required_non_negative(item, "break_force")?;
    let broken = required_bool(item, "broken")?;
    Ok((break_force, broken))
}

fn parse_quat_exact(value: &Json, name: &str) -> Result<vxl_phys::Quat, String> {
    let items = value
        .as_array()
        .ok_or_else(|| format!("{name} must be [x, y, z, w]"))?;
    if items.len() != 4 {
        return Err(format!("{name} must have 4 components"));
    }
    let mut q = [0.0f32; 4];
    for (i, item) in items.iter().enumerate() {
        q[i] = item
            .as_f32()
            .ok_or_else(|| format!("{name}[{i}] must be a finite number"))?;
    }
    let norm_sq: f32 = q.iter().map(|c| c * c).sum();
    if !norm_sq.is_finite() || norm_sq <= 1e-12 {
        return Err(format!("{name} quaternion must be non-zero finite"));
    }
    Ok(vxl_phys::Quat::new(q[0], q[1], q[2], q[3]))
}

fn parse_kind_name(name: &str) -> Result<BodyType, String> {
    match name {
        "static" => Ok(BodyType::Static),
        "dynamic" => Ok(BodyType::Dynamic),
        "kinematic" => Ok(BodyType::Kinematic),
        other => Err(format!(
            "unknown body kind `{other}` (static|dynamic|kinematic)"
        )),
    }
}

fn required_value<'a>(value: &'a Json, key: &str) -> Result<&'a Json, String> {
    value.get(key).ok_or_else(|| format!("{key} is required"))
}

fn required_str<'a>(value: &'a Json, key: &str) -> Result<&'a str, String> {
    required_value(value, key)?
        .as_str()
        .ok_or_else(|| format!("{key} must be a string"))
}

pub(crate) fn required_u64(value: &Json, key: &str) -> Result<u64, String> {
    required_value(value, key)?
        .as_u64()
        .ok_or_else(|| format!("{key} must be a non-negative integer"))
}

fn required_bool(value: &Json, key: &str) -> Result<bool, String> {
    required_value(value, key)?
        .as_bool()
        .ok_or_else(|| format!("{key} must be a boolean"))
}

fn required_f32(value: &Json, key: &str) -> Result<f32, String> {
    required_value(value, key)?
        .as_f32()
        .ok_or_else(|| format!("{key} must be a finite number"))
}

fn required_non_negative(value: &Json, key: &str) -> Result<f32, String> {
    let n = required_f32(value, key)?;
    if n < 0.0 {
        return Err(format!("{key} must be >= 0"));
    }
    Ok(n)
}

fn required_array<'a>(value: &'a Json, key: &str) -> Result<&'a [Json], String> {
    required_value(value, key)?
        .as_array()
        .ok_or_else(|| format!("{key} must be an array"))
}

fn required_vec3(value: &Json, key: &str) -> Result<Vec3, String> {
    parse_vec3_value(required_value(value, key)?, key)
}

fn required_non_negative_vec3(value: &Json, key: &str) -> Result<Vec3, String> {
    let v = required_vec3(value, key)?;
    if v.x < 0.0 || v.y < 0.0 || v.z < 0.0 {
        return Err(format!("{key} components must be >= 0"));
    }
    Ok(v)
}
