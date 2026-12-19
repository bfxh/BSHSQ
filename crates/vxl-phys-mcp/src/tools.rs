//! MCP `tools/call` 分发：把 JSON 参数落到真实 `GameSession`。

use crate::game::GameSession;
use crate::json::Json;
use crate::protocol::RpcError;
use crate::schemas::list_tools;
use vxl_phys::Vec3;

/// `tools/list` 结果。
pub fn list_result() -> Json {
    Json::object(vec![("tools", Json::array(list_tools()))])
}

/// `tools/call`：参数结构错误/未知工具走 JSON-RPC error；工具执行错误走 `isError: true`。
pub fn call(session: &mut GameSession, params: &Json) -> Result<Json, RpcError> {
    if params.as_object().is_none() {
        return Err(RpcError::invalid_params(
            "tools/call params must be an object",
        ));
    }
    let name = params
        .get("name")
        .and_then(Json::as_str)
        .ok_or_else(|| RpcError::invalid_params("tools/call requires string `name`"))?;
    let empty = Json::obj_empty();
    let args = match params.get("arguments") {
        None | Some(Json::Null) => &empty,
        Some(v) if v.as_object().is_some() => v,
        Some(_) => {
            return Err(RpcError::invalid_params(
                "tools/call `arguments` must be an object",
            ))
        }
    };
    if !is_known_tool(name) {
        return Err(RpcError::invalid_params(format!("Unknown tool: {name}")));
    }
    match dispatch(session, name, args) {
        Ok(value) => Ok(success_result(value)),
        Err(message) => Ok(error_result(message)),
    }
}

fn is_known_tool(name: &str) -> bool {
    matches!(
        name,
        "engine_info"
            | "world_create"
            | "body_spawn"
            | "world_step"
            | "world_state"
            | "world_hash"
            | "body_get"
            | "body_set_velocity"
            | "body_set_kinematic_velocity"
            | "body_set_kinematic_target"
            | "body_apply_impulse"
            | "body_apply_force"
            | "world_settle_initial"
            | "material_add"
            | "body_set_material"
            | "body_set_pose"
            | "joint_add"
            | "joint_list"
            | "joint_set_motor"
            | "world_contacts"
            | "world_snapshot"
            | "world_restore"
            | "world_snapshot_list"
            | "body_remove"
            | "material_list"
            | "joint_remove"
            | "world_query_aabb"
            | "world_raycast"
            | "scene_batch"
            | "world_export"
            | "world_import"
            | "world_diff"
            | "material_update"
            | "joint_set_limits"
            | "joint_set_break_force"
    )
}
pub(crate) fn dispatch(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "engine_info" => Ok(engine_info()),
        "world_create" => tool_world_create(session, args),
        "body_spawn" => tool_body_spawn(session, args),
        "world_step" => tool_world_step(session, args),
        "world_state" => tool_world_state(session, args),
        "world_hash" => tool_world_hash(session),
        "world_settle_initial" => {
            let slept = session.settle_initial();
            Ok(Json::object(vec![("slept", Json::uint(slept as u64))]))
        }
        "material_add"
        | "material_update"
        | "body_set_material"
        | "body_set_pose"
        | "joint_add"
        | "joint_list"
        | "joint_set_motor"
        | "joint_set_limits"
        | "joint_set_break_force"
        | "world_contacts" => dispatch_authoring(session, name, args),
        "world_snapshot"
        | "world_restore"
        | "world_snapshot_list"
        | "body_remove"
        | "material_list"
        | "joint_remove" => dispatch_editing(session, name, args),
        "world_query_aabb" | "world_raycast" => crate::query::dispatch(session.world(), name, args),
        "scene_batch" => crate::batch::tool_scene_batch(session, args),
        "world_export" | "world_import" | "world_diff" => {
            crate::export::dispatch(session, name, args)
        }
        _ => dispatch_body(session, name, args),
    }
}

fn dispatch_editing(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "world_snapshot" => session.take_snapshot(),
        "world_restore" => {
            let id = required_u64(args, "snapshot_id")?;
            session.restore_snapshot(id)
        }
        "world_snapshot_list" => Ok(session.list_snapshots()),
        "body_remove" => {
            let id = required_id(args)?;
            session.remove_body(id)
        }
        "material_list" => Ok(crate::authoring::tool_material_list(session.world())),
        _ => crate::authoring::tool_joint_remove(session.world_mut(), args),
    }
}

fn dispatch_authoring(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "material_add" => crate::authoring::tool_material_add(session.world_mut(), args),
        "material_update" => crate::authoring::tool_material_update(session.world_mut(), args),
        "body_set_material" => crate::authoring::tool_body_set_material(session.world_mut(), args),
        "body_set_pose" => crate::authoring::tool_body_set_pose(session.world_mut(), args),
        "joint_add" => crate::authoring::tool_joint_add(session.world_mut(), args),
        "joint_list" => Ok(crate::authoring::tool_joint_list(session.world())),
        "joint_set_motor" => crate::authoring::tool_joint_set_motor(session.world_mut(), args),
        "joint_set_limits" => crate::authoring::tool_joint_set_limits(session.world_mut(), args),
        "joint_set_break_force" => {
            crate::authoring::tool_joint_set_break_force(session.world_mut(), args)
        }
        _ => crate::authoring::tool_contacts(session.world(), args),
    }
}

fn dispatch_body(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    match name {
        "body_get" => {
            let id = required_id(args)?;
            session.body(id)
        }
        "body_set_velocity" | "body_set_kinematic_velocity" | "body_set_kinematic_target" => {
            dispatch_kinematic(session, name, args)
        }
        "body_apply_impulse" | "body_apply_force" => dispatch_dynamics(session, name, args),
        _ => Err(format!("unknown tool {name}")),
    }
}

fn dispatch_kinematic(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    if name == "body_set_velocity" {
        return tool_set_velocity(session, args);
    }
    let id = required_id(args)?;
    if name == "body_set_kinematic_velocity" {
        return tool_kinematic_velocity(session, args);
    }
    let target = required_vec3(args, "target")?;
    session.set_kinematic_target(id, target)
}

fn dispatch_dynamics(session: &mut GameSession, name: &str, args: &Json) -> Result<Json, String> {
    let id = required_id(args)?;
    if name == "body_apply_impulse" {
        let impulse = required_vec3(args, "impulse")?;
        let point = optional_vec3(args, "point")?;
        return session.apply_impulse(id, impulse, point);
    }
    let force = required_vec3(args, "force")?;
    let torque = optional_vec3(args, "torque")?.unwrap_or(Vec3::ZERO);
    session.apply_force(id, force, torque)
}

fn tool_world_create(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let gravity = optional_vec3(args, "gravity")?.unwrap_or(Vec3::new(0.0, -9.81, 0.0));
    let empty: Vec<Json> = Vec::new();
    let specs = match args.get("bodies") {
        None | Some(Json::Null) => &empty,
        Some(v) => v
            .as_array()
            .ok_or_else(|| "bodies must be an array of body specs".to_string())?,
    };
    session.create(gravity, specs)?;
    let mut summary = session.summary()?;
    if let Json::Obj(items) = &mut summary {
        items.push(("created".into(), Json::boolean(true)));
        items.push(("created_count".into(), Json::uint(specs.len() as u64)));
    }
    Ok(summary)
}

fn tool_body_spawn(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let id = session.spawn(args)?;
    let body = session.body(id)?;
    Ok(Json::object(vec![
        ("spawned", Json::boolean(true)),
        ("id", Json::uint(id)),
        ("body", body),
    ]))
}

fn tool_world_step(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let ticks = match args.get("ticks") {
        None | Some(Json::Null) => 1,
        Some(v) => v
            .as_u64()
            .ok_or_else(|| "ticks must be a positive integer".to_string())?,
    };
    session.step(ticks)?;
    let mut summary = session.summary()?;
    if let Json::Obj(items) = &mut summary {
        items.push(("stepped_ticks".into(), Json::uint(ticks)));
    }
    Ok(summary)
}

fn tool_world_state(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let ids = match args.get("body_ids") {
        None | Some(Json::Null) => None,
        Some(v) => {
            let arr = v
                .as_array()
                .ok_or_else(|| "body_ids must be an array of integers".to_string())?;
            let mut out = Vec::with_capacity(arr.len());
            for item in arr {
                out.push(
                    item.as_u64()
                        .ok_or_else(|| "body_ids entries must be integers".to_string())?,
                );
            }
            Some(out)
        }
    };
    session.state(ids.as_deref())
}

fn tool_world_hash(session: &mut GameSession) -> Result<Json, String> {
    let hash = session.state_hash();
    Ok(Json::object(vec![("state_hash", Json::text(hash))]))
}

fn tool_set_velocity(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let id = required_id(args)?;
    let lin = optional_vec3(args, "linvel")?;
    let ang = optional_vec3(args, "angvel")?;
    session.set_velocity(id, lin, ang)
}

fn tool_kinematic_velocity(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let id = required_id(args)?;
    let lin = required_vec3(args, "linvel")?;
    let ang = optional_vec3(args, "angvel")?.unwrap_or(Vec3::ZERO);
    session.set_kinematic_velocity(id, lin, ang)
}

fn required_id(args: &Json) -> Result<u64, String> {
    required_u64(args, "id")
}

fn required_u64(args: &Json, key: &str) -> Result<u64, String> {
    args.get(key)
        .and_then(Json::as_u64)
        .ok_or_else(|| format!("{key} must be a non-negative integer"))
}

fn required_vec3(args: &Json, key: &str) -> Result<Vec3, String> {
    let v = args.get(key).ok_or_else(|| format!("{key} is required"))?;
    crate::game::parse_vec3_value(v, key)
}

fn optional_vec3(args: &Json, key: &str) -> Result<Option<Vec3>, String> {
    match args.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(v) => Ok(Some(crate::game::parse_vec3_value(v, key)?)),
    }
}

pub(crate) fn engine_info() -> Json {
    Json::object(vec![
        ("server", Json::text("vxl-phys-mcp")),
        ("version", Json::text(env!("CARGO_PKG_VERSION"))),
        ("engine", Json::text("BSHSQ vxl_phys")),
        (
            "physics",
            Json::object(vec![
                ("fidelity", Json::text("NO-SIMPLIFICATION: 所有工具直接驱动真实 BSHSQ World，不提供简化物理或绕过接触/积分/休眠。")),
                ("config", Json::text("引擎默认档：dt=1/60s，2 substeps × 3 velocity iterations；仅重力可配置。")),
                ("determinism", Json::text("固定步长 + 有序归约；状态哈希由 world_state/world_hash 返回。")),
            ]),
        ),
        (
            "protocols",
            Json::object(vec![
                ("jsonrpc", Json::text("2.0")),
                ("mcp_versions", Json::array(vec![
                    Json::text("2024-11-05"),
                    Json::text("2025-03-26"),
                    Json::text("2025-06-18"),
                ])),
                ("transports", Json::array(vec![
                    Json::text("stdio"),
                    Json::text("http"),
                    Json::text("ws"),
                    Json::text("tcp"),
                ])),
            ]),
        ),
        (
            "tools",
            Json::array(
                list_tools()
                    .iter()
                    .filter_map(|t| t.get("name").and_then(Json::as_str).map(Json::text))
                    .collect(),
            ),
        ),
        (
            "resources",
            Json::array(vec![
                Json::text("vxl://guide"),
                Json::text("vxl://world/state"),
                Json::text("vxl://engine/info"),
            ]),
        ),
        (
            "resource_templates",
            Json::array(
                crate::protocol::resource_templates()
                    .iter()
                    .filter_map(|t| t.get("uriTemplate").and_then(Json::as_str).map(Json::text))
                    .collect(),
            ),
        ),
    ])
}

fn success_result(value: Json) -> Json {
    let text = value.stringify();
    Json::object(vec![
        (
            "content",
            Json::array(vec![Json::object(vec![
                ("type", Json::text("text")),
                ("text", Json::text(text)),
            ])]),
        ),
        ("structuredContent", value),
        ("isError", Json::boolean(false)),
    ])
}

fn error_result(message: String) -> Json {
    Json::object(vec![
        (
            "content",
            Json::array(vec![Json::object(vec![
                ("type", Json::text("text")),
                ("text", Json::text(message)),
            ])]),
        ),
        ("isError", Json::boolean(true)),
    ])
}
