//! 批量事务编辑：一次调用按顺序执行多个真实编辑操作，任一步失败整体回滚。

use crate::game::GameSession;
use crate::json::Json;
use crate::schemas::{obj, tool_obj};
use crate::snapshot::WorldSnapshot;

const MAX_STEPS: usize = 4096;
const EDIT_OPS: [&str; 16] = [
    "body_spawn",
    "body_remove",
    "body_set_pose",
    "body_set_velocity",
    "body_set_kinematic_velocity",
    "body_set_kinematic_target",
    "body_apply_impulse",
    "body_apply_force",
    "material_add",
    "material_update",
    "body_set_material",
    "joint_add",
    "joint_remove",
    "joint_set_motor",
    "joint_set_limits",
    "joint_set_break_force",
];

pub fn tools_batch() -> Vec<Json> {
    let ops: Vec<Json> = EDIT_OPS.iter().map(|name| Json::text(*name)).collect();
    vec![tool_obj(
        "scene_batch",
        "原子批量编辑：按顺序执行 steps 中的多个真实场景编辑操作（spawn/删体/传送/速度/冲量/外力/材质/关节等）；任一步校验或执行失败都会恢复到批处理前的完整快照（整体回滚），成功返回每步结果与最终摘要。",
        obj(
            vec![(
                "steps",
                Json::object(vec![
                    ("type", Json::text("array")),
                    ("description", Json::text("按顺序执行的步骤；每步 tool + 可选 args 对象")),
                    ("minItems", Json::uint(1)),
                    ("maxItems", Json::uint(MAX_STEPS as u64)),
                    (
                        "items",
                        Json::object(vec![
                            ("type", Json::text("object")),
                            (
                                "properties",
                                Json::object(vec![
                                    (
                                        "tool",
                                        Json::object(vec![
                                            ("type", Json::text("string")),
                                            ("enum", Json::array(ops)),
                                            ("description", Json::text("要执行的编辑工具名")),
                                        ]),
                                    ),
                                    (
                                        "args",
                                        Json::object(vec![
                                            ("type", Json::text("object")),
                                            (
                                                "description",
                                                Json::text("该工具的 arguments 对象；省略按空对象"),
                                            ),
                                        ]),
                                    ),
                                ]),
                            ),
                            ("required", Json::array(vec![Json::text("tool")])),
                            ("additionalProperties", Json::boolean(false)),
                        ]),
                    ),
                ]),
            )],
            &["steps"],
        ),
    )]
}

pub fn tool_scene_batch(session: &mut GameSession, args: &Json) -> Result<Json, String> {
    let steps = parse_steps(args)?;
    let backup = WorldSnapshot::capture(&mut session.world);
    let mut results = Vec::with_capacity(steps.len());
    for (index, step) in steps.iter().enumerate() {
        results.push(run_step(session, &backup, index, step)?);
    }
    let summary = session.summary()?;
    Ok(Json::object(vec![
        ("applied", Json::boolean(true)),
        ("step_count", Json::uint(results.len() as u64)),
        ("steps", Json::array(results)),
        ("summary", summary),
    ]))
}

fn parse_steps(args: &Json) -> Result<&[Json], String> {
    let steps = args
        .get("steps")
        .and_then(Json::as_array)
        .ok_or_else(|| "steps must be a non-empty array".to_string())?;
    if steps.is_empty() {
        return Err("steps must contain at least one operation".into());
    }
    if steps.len() > MAX_STEPS {
        return Err(format!("steps exceeds maximum of {MAX_STEPS} operations"));
    }
    Ok(steps)
}

fn run_step(
    session: &mut GameSession,
    backup: &WorldSnapshot,
    index: usize,
    step: &Json,
) -> Result<Json, String> {
    let tool = match step.get("tool").and_then(Json::as_str) {
        Some(name) => name,
        None => {
            return Err(fail_and_rollback(
                session,
                backup,
                index,
                "?",
                "step.tool must be a string".into(),
            ))
        }
    };
    if !EDIT_OPS.contains(&tool) {
        return Err(fail_and_rollback(
            session,
            backup,
            index,
            tool,
            format!("tool `{tool}` is not allowed inside scene_batch"),
        ));
    }
    let empty = Json::obj_empty();
    let step_args = match step.get("args") {
        None | Some(Json::Null) => &empty,
        Some(value) if value.as_object().is_some() => value,
        Some(_) => {
            return Err(fail_and_rollback(
                session,
                backup,
                index,
                tool,
                "step.args must be an object".into(),
            ))
        }
    };
    match crate::tools::dispatch(session, tool, step_args) {
        Ok(result) => Ok(Json::object(vec![
            ("index", Json::uint(index as u64)),
            ("tool", Json::text(tool)),
            ("result", result),
        ])),
        Err(message) => Err(fail_and_rollback(session, backup, index, tool, message)),
    }
}

fn fail_and_rollback(
    session: &mut GameSession,
    backup: &WorldSnapshot,
    index: usize,
    tool: &str,
    message: String,
) -> String {
    match backup.rebuild() {
        Ok(world) => {
            session.world = world;
            format!("scene_batch step {index} ({tool}) failed: {message}; rolled back")
        }
        Err(err) => {
            format!("scene_batch step {index} ({tool}) failed: {message}; rollback failed: {err}")
        }
    }
}
