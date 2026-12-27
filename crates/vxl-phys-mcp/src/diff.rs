//! 快照差分：只读对比当前世界与历史快照，列出体/关节/材质变化。

use crate::export::{body_snap_json, joint_snap_json, kind_name, required_u64, shape_json};
use crate::game::{quat_json, vec3_json, GameSession};
use crate::json::Json;
use crate::snapshot::{BodySnap, JointSnap, WorldSnapshot};
use vxl_phys::Material;

pub(crate) fn tool_world_diff(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let id = required_u64(args, "snapshot_id")?;
    if id > usize::MAX as u64 || id as usize >= session.snapshots.len() {
        return Err(format!(
            "unknown snapshot_id {id} (snapshot_count={})",
            session.snapshots.len()
        ));
    }
    let current = WorldSnapshot::capture(&mut session.world);
    let old = &session.snapshots[id as usize];
    let body_diff = diff_bodies(&old.bodies, &current.bodies)?;
    let joint_diff = diff_joints(&old.joints, &current.joints);
    let material_diff = diff_materials(&old.materials, &current.materials);
    let gravity_changed = change_json(vec3_json(old.gravity), vec3_json(current.gravity));
    let hash_equal = old.state_hash == current.state_hash;
    let identical = hash_equal
        && old.tick == current.tick
        && gravity_changed.is_none()
        && body_diff.empty
        && joint_diff.empty
        && material_diff.empty;
    Ok(Json::object(vec![
        ("snapshot_id", Json::uint(id)),
        ("snapshot_tick", Json::uint(old.tick)),
        ("current_tick", Json::uint(current.tick)),
        (
            "snapshot_state_hash",
            Json::text(format!("0x{:032x}", old.state_hash)),
        ),
        (
            "current_state_hash",
            Json::text(format!("0x{:032x}", current.state_hash)),
        ),
        ("state_hash_equal", Json::boolean(hash_equal)),
        ("identical", Json::boolean(identical)),
        ("gravity_changed", gravity_changed.unwrap_or(Json::Null)),
        ("bodies", body_diff.value),
        ("joints", joint_diff.value),
        ("materials", material_diff.value),
    ]))
}

struct DiffPart {
    value: Json,
    empty: bool,
}

fn change_json(before: Json, after: Json) -> Option<Json> {
    if before == after {
        return None;
    }
    Some(Json::object(vec![("before", before), ("after", after)]))
}

fn push_change(items: &mut Vec<(String, Json)>, key: &str, before: Json, after: Json) {
    if let Some(change) = change_json(before, after) {
        items.push((key.to_string(), change));
    }
}

fn diff_bodies(old: &[BodySnap], current: &[BodySnap]) -> Result<DiffPart, String> {
    let mut added = Vec::new();
    for (i, body) in current.iter().enumerate().skip(old.len()) {
        added.push(body_snap_json(i, body)?);
    }
    let mut removed = Vec::new();
    for (i, body) in old.iter().enumerate().skip(current.len()) {
        removed.push(body_snap_json(i, body)?);
    }
    let mut changed = Vec::new();
    for i in 0..old.len().min(current.len()) {
        let changes = body_changes(&old[i], &current[i])?;
        if !changes.is_empty() {
            changed.push(Json::object(vec![
                ("id", Json::uint(i as u64)),
                ("changes", Json::Obj(changes)),
            ]));
        }
    }
    let empty = added.is_empty() && removed.is_empty() && changed.is_empty();
    let value = Json::object(vec![
        ("added", Json::array(added)),
        ("removed", Json::array(removed)),
        ("changed", Json::array(changed)),
    ]);
    Ok(DiffPart { value, empty })
}

fn body_changes(old: &BodySnap, current: &BodySnap) -> Result<Vec<(String, Json)>, String> {
    let mut changes = Vec::new();
    push_change(
        &mut changes,
        "kind",
        Json::text(kind_name(old.kind)),
        Json::text(kind_name(current.kind)),
    );
    if old.shape != current.shape {
        push_change(
            &mut changes,
            "shape",
            shape_json(old.shape)?,
            shape_json(current.shape)?,
        );
    }
    push_change(
        &mut changes,
        "position",
        vec3_json(old.position),
        vec3_json(current.position),
    );
    push_change(
        &mut changes,
        "rotation",
        quat_json(old.rotation),
        quat_json(current.rotation),
    );
    push_change(
        &mut changes,
        "linvel",
        vec3_json(old.linvel),
        vec3_json(current.linvel),
    );
    push_change(
        &mut changes,
        "angvel",
        vec3_json(old.angvel),
        vec3_json(current.angvel),
    );
    push_change(
        &mut changes,
        "inv_mass",
        Json::num(old.inv_mass),
        Json::num(current.inv_mass),
    );
    push_change(
        &mut changes,
        "local_inv_inertia",
        vec3_json(old.local_inv_inertia),
        vec3_json(current.local_inv_inertia),
    );
    push_change(
        &mut changes,
        "force",
        vec3_json(old.force),
        vec3_json(current.force),
    );
    push_change(
        &mut changes,
        "torque",
        vec3_json(old.torque),
        vec3_json(current.torque),
    );
    push_change(
        &mut changes,
        "awake",
        Json::boolean(old.awake),
        Json::boolean(current.awake),
    );
    push_change(
        &mut changes,
        "sleep_timer",
        Json::num(old.sleep_timer),
        Json::num(current.sleep_timer),
    );
    push_change(
        &mut changes,
        "material",
        Json::uint(old.material as u64),
        Json::uint(current.material as u64),
    );
    Ok(changes)
}

fn diff_joints(old: &[JointSnap], current: &[JointSnap]) -> DiffPart {
    let mut added = Vec::new();
    for (i, joint) in current.iter().enumerate().skip(old.len()) {
        added.push(joint_snap_json(i, joint));
    }
    let mut removed = Vec::new();
    for (i, joint) in old.iter().enumerate().skip(current.len()) {
        removed.push(joint_snap_json(i, joint));
    }
    let mut changed = Vec::new();
    for i in 0..old.len().min(current.len()) {
        let changes = joint_changes(&old[i], &current[i]);
        if !changes.is_empty() {
            changed.push(Json::object(vec![
                ("id", Json::uint(i as u64)),
                ("changes", Json::Obj(changes)),
            ]));
        }
    }
    let empty = added.is_empty() && removed.is_empty() && changed.is_empty();
    DiffPart {
        value: Json::object(vec![
            ("added", Json::array(added)),
            ("removed", Json::array(removed)),
            ("changed", Json::array(changed)),
        ]),
        empty,
    }
}

fn joint_changes(old: &JointSnap, current: &JointSnap) -> Vec<(String, Json)> {
    let a = &old.joint;
    let b = &current.joint;
    let mut changes = Vec::new();
    push_change(
        &mut changes,
        "kind",
        Json::text(crate::authoring::joint_kind_name(a.kind)),
        Json::text(crate::authoring::joint_kind_name(b.kind)),
    );
    push_change(
        &mut changes,
        "a",
        Json::uint(a.a as u64),
        Json::uint(b.a as u64),
    );
    push_change(
        &mut changes,
        "b",
        Json::uint(a.b as u64),
        Json::uint(b.b as u64),
    );
    push_change(
        &mut changes,
        "anchor_a",
        vec3_json(a.anchor_a),
        vec3_json(b.anchor_a),
    );
    push_change(
        &mut changes,
        "anchor_b",
        vec3_json(a.anchor_b),
        vec3_json(b.anchor_b),
    );
    push_change(
        &mut changes,
        "axis_a",
        vec3_json(a.axis_a),
        vec3_json(b.axis_a),
    );
    push_change(
        &mut changes,
        "axis_b",
        vec3_json(a.axis_b),
        vec3_json(b.axis_b),
    );
    push_change(&mut changes, "rest", Json::num(a.rest), Json::num(b.rest));
    push_change(
        &mut changes,
        "motor_target",
        Json::num(a.motor_target),
        Json::num(b.motor_target),
    );
    push_change(
        &mut changes,
        "motor_max_force",
        Json::num(a.motor_max_force),
        Json::num(b.motor_max_force),
    );
    push_change(
        &mut changes,
        "limit_lower",
        Json::num(a.limit_lower),
        Json::num(b.limit_lower),
    );
    push_change(
        &mut changes,
        "limit_upper",
        Json::num(a.limit_upper),
        Json::num(b.limit_upper),
    );
    push_change(
        &mut changes,
        "break_force",
        Json::num(old.break_force),
        Json::num(current.break_force),
    );
    push_change(
        &mut changes,
        "broken",
        Json::boolean(old.broken),
        Json::boolean(current.broken),
    );
    changes
}

fn diff_materials(old: &[Material], current: &[Material]) -> DiffPart {
    let mut added = Vec::new();
    for (i, material) in current.iter().enumerate().skip(old.len()) {
        added.push(crate::authoring::material_json(i as u32, material));
    }
    let mut removed = Vec::new();
    for (i, material) in old.iter().enumerate().skip(current.len()) {
        removed.push(crate::authoring::material_json(i as u32, material));
    }
    let mut changed = Vec::new();
    for i in 0..old.len().min(current.len()) {
        let before = crate::authoring::material_json(i as u32, &old[i]);
        let after = crate::authoring::material_json(i as u32, &current[i]);
        if before != after {
            changed.push(Json::object(vec![
                ("id", Json::uint(i as u64)),
                (
                    "changes",
                    Json::object(vec![("before", before), ("after", after)]),
                ),
            ]));
        }
    }
    let empty = added.is_empty() && removed.is_empty() && changed.is_empty();
    DiffPart {
        value: Json::object(vec![
            ("added", Json::array(added)),
            ("removed", Json::array(removed)),
            ("changed", Json::array(changed)),
        ]),
        empty,
    }
}
