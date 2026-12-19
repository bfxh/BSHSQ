//! 批量事务、世界导出/导入与快照差分契约测试。

trait Must {
    type Out;
    fn must(self, what: &str) -> Self::Out;
}

impl<T> Must for Option<T> {
    type Out = T;
    fn must(self, what: &str) -> T {
        match self {
            Some(v) => v,
            None => std::panic::panic_any(format!("expected {what}")),
        }
    }
}

impl<T, E: std::fmt::Debug> Must for Result<T, E> {
    type Out = T;
    fn must(self, what: &str) -> T {
        match self {
            Ok(v) => v,
            Err(err) => std::panic::panic_any(format!("{what}: {err:?}")),
        }
    }
}

use vxl_phys_mcp::game::GameSession;
use vxl_phys_mcp::json::Json;
use vxl_phys_mcp::protocol::McpServer;

fn rpc(server: &mut McpServer, method: &str, params: &str) -> Json {
    let request =
        format!("{{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"{method}\",\"params\":{params}}}");
    let response = server
        .handle_message(&request)
        .must("request expects response");
    Json::parse(&response).must("valid JSON response")
}

fn call_tool(server: &mut McpServer, name: &str, args: &str) -> Json {
    let params = format!("{{\"name\":\"{name}\",\"arguments\":{args}}}");
    let response = rpc(server, "tools/call", &params);
    response.get("result").cloned().must("tools/call result")
}

fn structured(result: &Json) -> &Json {
    result.get("structuredContent").must("structuredContent")
}

fn is_error(result: &Json) -> bool {
    result
        .get("isError")
        .and_then(Json::as_bool)
        .unwrap_or(false)
}

fn err_text(result: &Json) -> String {
    result
        .get("content")
        .and_then(Json::as_array)
        .and_then(|items| items.first())
        .and_then(|c| c.get("text"))
        .and_then(Json::as_str)
        .must("error text")
        .to_string()
}

fn hash_of(server: &mut McpServer) -> String {
    let result = call_tool(server, "world_hash", "{}");
    structured(&result)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("state_hash")
        .to_string()
}

fn arr<'a>(obj: &'a Json, key: &str) -> &'a [Json] {
    obj.get(key).and_then(Json::as_array).must("array")
}

fn create_basic(server: &mut McpServer) {
    let create = call_tool(
        server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.25,0.25,0.25]},"position":[0,1,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[2,1,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
}

const BATCH_STEPS: &str = r#"[
    {"tool":"material_add","args":{"type":"coulomb","mu":0.8,"restitution":0.2}},
    {"tool":"body_set_material","args":{"id":1,"material":1}},
    {"tool":"body_set_pose","args":{"id":1,"position":[0.2,2,0]}},
    {"tool":"body_set_velocity","args":{"id":1,"linvel":[0.5,0,0],"angvel":[0,1,0]}},
    {"tool":"body_apply_force","args":{"id":1,"force":[1,0,0],"torque":[0,0,0.5]}},
    {"tool":"joint_add","args":{"kind":"revolute","a":1,"b":2,"anchor_a":[1,0,0],
        "anchor_b":[0,0,0],"axis":[0,1,0],"limits":[-1,1],
        "motor":{"target_velocity":1.0,"max_force":20.0},"break_force":500}},
    {"tool":"joint_set_limits","args":{"id":0,"limits":[-0.5,0.5]}},
    {"tool":"joint_set_break_force","args":{"id":0,"break_force":250}},
    {"tool":"material_update","args":{"id":1,"mu":0.6,"restitution":0.3}},
    {"tool":"body_spawn","args":{"kind":"dynamic","shape":{"type":"sphere","radius":0.2},
        "position":[0,3,0],"material":1}}
]"#;

#[test]
fn scene_batch_matches_equivalent_direct_calls() {
    let mut batched = McpServer::new(GameSession::new());
    create_basic(&mut batched);
    let args = format!("{{\"steps\":{BATCH_STEPS}}}");
    let result = call_tool(&mut batched, "scene_batch", &args);
    assert!(!is_error(&result), "{}", result.stringify());
    let value = structured(&result);
    assert_eq!(value.get("applied").and_then(Json::as_bool), Some(true));
    assert_eq!(value.get("step_count").and_then(Json::as_u64), Some(10));
    let steps = arr(value, "steps");
    assert_eq!(steps.len(), 10);
    assert_eq!(
        steps[0]
            .get("result")
            .and_then(|r| r.get("id"))
            .and_then(Json::as_u64),
        Some(1)
    );
    assert_eq!(
        value
            .get("summary")
            .and_then(|s| s.get("body_count"))
            .and_then(Json::as_u64),
        Some(4)
    );
    let batch_hash = value
        .get("summary")
        .and_then(|s| s.get("state_hash"))
        .and_then(Json::as_str)
        .must("summary hash")
        .to_string();

    let mut direct = McpServer::new(GameSession::new());
    create_basic(&mut direct);
    let ops: &[(&str, &str)] = &[
        (
            "material_add",
            r#"{"type":"coulomb","mu":0.8,"restitution":0.2}"#,
        ),
        ("body_set_material", r#"{"id":1,"material":1}"#),
        ("body_set_pose", r#"{"id":1,"position":[0.2,2,0]}"#),
        (
            "body_set_velocity",
            r#"{"id":1,"linvel":[0.5,0,0],"angvel":[0,1,0]}"#,
        ),
        (
            "body_apply_force",
            r#"{"id":1,"force":[1,0,0],"torque":[0,0,0.5]}"#,
        ),
        (
            "joint_add",
            r#"{"kind":"revolute","a":1,"b":2,"anchor_a":[1,0,0],"anchor_b":[0,0,0],
                "axis":[0,1,0],"limits":[-1,1],
                "motor":{"target_velocity":1.0,"max_force":20.0},"break_force":500}"#,
        ),
        ("joint_set_limits", r#"{"id":0,"limits":[-0.5,0.5]}"#),
        ("joint_set_break_force", r#"{"id":0,"break_force":250}"#),
        ("material_update", r#"{"id":1,"mu":0.6,"restitution":0.3}"#),
        (
            "body_spawn",
            r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.2},
                "position":[0,3,0],"material":1}"#,
        ),
    ];
    for (name, args) in ops {
        let result = call_tool(&mut direct, name, args);
        assert!(!is_error(&result), "{name}: {}", result.stringify());
    }
    assert_eq!(hash_of(&mut direct), batch_hash);
}

#[test]
fn scene_batch_rolls_back_all_steps_on_any_failure() {
    let mut server = McpServer::new(GameSession::new());
    create_basic(&mut server);
    let initial = hash_of(&mut server);
    let bad = r#"{"steps":[
        {"tool":"body_spawn","args":{"kind":"dynamic","shape":{"type":"sphere","radius":0.1}}},
        {"tool":"body_remove","args":{"id":0}},
        {"tool":"material_add","args":{"type":"coulomb","mu":0.9}},
        {"tool":"body_set_velocity","args":{"id":0,"linvel":[1,0,0]}},
        {"tool":"joint_add","args":{"kind":"distance","a":0,"b":99,"rest":1.0}}
    ]}"#;
    let failed = call_tool(&mut server, "scene_batch", bad);
    assert!(is_error(&failed));
    let text = err_text(&failed);
    assert!(text.contains("step 4"), "{text}");
    assert!(text.contains("rolled back"), "{text}");
    assert_eq!(hash_of(&mut server), initial);
    let state = call_tool(&mut server, "world_state", "{}");
    assert_eq!(
        structured(&state).get("body_count").and_then(Json::as_u64),
        Some(3)
    );
    let mats = call_tool(&mut server, "material_list", "{}");
    assert_eq!(
        structured(&mats)
            .get("material_count")
            .and_then(Json::as_u64),
        Some(1)
    );
    let snaps = call_tool(&mut server, "world_snapshot_list", "{}");
    assert_eq!(
        structured(&snaps)
            .get("snapshot_count")
            .and_then(Json::as_u64),
        Some(0)
    );

    let forbidden = r#"{"steps":[{"tool":"world_step","args":{"ticks":1}}]}"#;
    let rejected = call_tool(&mut server, "scene_batch", forbidden);
    assert!(is_error(&rejected));
    assert!(err_text(&rejected).contains("not allowed"));
    assert_eq!(hash_of(&mut server), initial);
    assert!(is_error(&call_tool(
        &mut server,
        "scene_batch",
        r#"{"steps":[]}"#
    )));
}

#[test]
fn world_export_import_roundtrip_and_continuation_are_exact() {
    let mut source = McpServer::new(GameSession::new());
    create_basic(&mut source);
    assert!(!is_error(&call_tool(
        &mut source,
        "material_add",
        r#"{"type":"anisotropic","mu1":0.7,"mu2":0.2,"angle":0.3,"belt":1.2,"restitution":0.4}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "body_set_material",
        r#"{"id":1,"material":1}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "joint_add",
        r#"{"kind":"distance","a":1,"b":2,"rest":1.5,"break_force":80}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "joint_add",
        r#"{"kind":"revolute","a":1,"b":2,"anchor_a":[0.5,0,0],"anchor_b":[0,0,0],
            "axis":[0,1,0],"limits":[-1,1],"break_force":90}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "joint_remove",
        r#"{"id":0}"#
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "body_set_velocity",
        r#"{"id":1,"linvel":[0.3,-0.2,0.1],"angvel":[0.1,0.2,0.3]}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "body_apply_force",
        r#"{"id":1,"force":[1,2,3],"torque":[0.1,0.2,0.3]}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut source,
        "world_step",
        r#"{"ticks":20}"#,
    )));
    let exported = call_tool(&mut source, "world_export", "{}");
    assert!(!is_error(&exported), "{}", exported.stringify());
    let data = structured(&exported);
    assert_eq!(
        data.get("format").and_then(Json::as_str),
        Some("bshsq-world-export")
    );
    assert_eq!(data.get("version").and_then(Json::as_u64), Some(1));
    assert_eq!(data.get("tick").and_then(Json::as_u64), Some(20));
    assert_eq!(arr(data, "bodies").len(), 3);
    assert_eq!(arr(data, "materials").len(), 2);
    assert_eq!(arr(data, "joints").len(), 2);
    let export_hash = data
        .get("state_hash")
        .and_then(Json::as_str)
        .must("export hash")
        .to_string();
    assert_eq!(hash_of(&mut source), export_hash);

    let mut imported = McpServer::new(GameSession::new());
    let payload = format!("{{\"data\":{}}}", data.stringify());
    let result = call_tool(&mut imported, "world_import", &payload);
    assert!(!is_error(&result), "{}", result.stringify());
    let value = structured(&result);
    assert_eq!(value.get("imported").and_then(Json::as_bool), Some(true));
    assert_eq!(
        value.get("state_hash").and_then(Json::as_str),
        Some(export_hash.as_str())
    );
    assert_eq!(value.get("tick").and_then(Json::as_u64), Some(20));
    let joints = call_tool(&mut imported, "joint_list", "{}");
    let list = arr(structured(&joints), "joints");
    assert_eq!(list.len(), 2);
    assert_eq!(list[0].get("broken").and_then(Json::as_bool), Some(true));
    assert_eq!(
        list[1].get("break_force").and_then(Json::as_f32),
        Some(90.0)
    );

    let mut from_string = McpServer::new(GameSession::new());
    let quoted = Json::text(data.stringify()).stringify();
    let string_payload = format!("{{\"data\":{quoted}}}");
    let result = call_tool(&mut from_string, "world_import", &string_payload);
    assert!(!is_error(&result), "{}", result.stringify());
    assert_eq!(hash_of(&mut from_string), export_hash);

    assert!(!is_error(&call_tool(
        &mut source,
        "world_step",
        r#"{"ticks":30}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut imported,
        "world_step",
        r#"{"ticks":30}"#,
    )));
    assert_eq!(hash_of(&mut imported), hash_of(&mut source));

    let before = hash_of(&mut imported);
    let invalid = r#"{"data":{"format":"bshsq-world-export","version":1,"gravity":[0,0,0],"tick":0,
        "materials":[{"id":0,"type":"coulomb","mu":0.5,"restitution":0}],
        "bodies":[{"id":0,"kind":"dynamic","shape":{"type":"sphere","radius":1},
        "position":[0,0,0],"rotation":[0,0,0,1],"linvel":[0,0,0],"angvel":[0,0,0],
        "inv_mass":-1,"local_inv_inertia":[1,1,1],"force":[0,0,0],"torque":[0,0,0],
        "awake":true,"sleep_timer":0,"material":0}],"joints":[]}}"#;
    assert!(is_error(&call_tool(&mut imported, "world_import", invalid)));
    assert_eq!(hash_of(&mut imported), before);
    assert!(is_error(&call_tool(
        &mut imported,
        "world_import",
        r#"{"data":{"format":"wrong","version":1}}"#,
    )));
    assert_eq!(hash_of(&mut imported), before);
}

fn assert_identical_report(report: &Json) {
    assert_eq!(report.get("identical").and_then(Json::as_bool), Some(true));
    assert_eq!(
        report.get("state_hash_equal").and_then(Json::as_bool),
        Some(true)
    );
    assert_eq!(
        report.get("gravity_changed").must("gravity field"),
        &Json::Null
    );
    let bodies = report.get("bodies").must("bodies");
    assert!(arr(bodies, "added").is_empty());
    assert!(arr(bodies, "removed").is_empty());
    assert!(arr(bodies, "changed").is_empty());
    let joints = report.get("joints").must("joints");
    assert!(arr(joints, "changed").is_empty());
    let materials = report.get("materials").must("materials");
    assert!(arr(materials, "changed").is_empty());
}

fn apply_diff_mutations(server: &mut McpServer) {
    for (name, args) in [
        ("body_set_pose", r#"{"id":1,"position":[0,1,0.5]}"#),
        ("body_set_velocity", r#"{"id":1,"linvel":[1,0,0]}"#),
        (
            "body_apply_force",
            r#"{"id":1,"force":[0,2,0],"torque":[0,0,1]}"#,
        ),
        ("material_update", r#"{"id":0,"mu":0.9}"#),
        (
            "material_add",
            r#"{"type":"coulomb","mu":0.3,"restitution":0.5}"#,
        ),
        ("joint_set_limits", r#"{"id":0,"limits":[-1,1]}"#),
        ("joint_set_break_force", r#"{"id":0,"break_force":250}"#),
        ("joint_remove", r#"{"id":0}"#),
        (
            "body_spawn",
            r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.2},"position":[0,3,0]}"#,
        ),
    ] {
        let result = call_tool(server, name, args);
        assert!(!is_error(&result), "{name}: {}", result.stringify());
    }
}

fn assert_changed_report(report: &Json) {
    assert_eq!(report.get("identical").and_then(Json::as_bool), Some(false));
    assert_eq!(
        report.get("state_hash_equal").and_then(Json::as_bool),
        Some(false)
    );
    let bodies = report.get("bodies").must("bodies");
    assert_eq!(arr(bodies, "added").len(), 1);
    assert!(arr(bodies, "removed").is_empty());
    let changed_bodies = arr(bodies, "changed");
    let body1 = changed_bodies
        .iter()
        .find(|item| item.get("id").and_then(Json::as_u64) == Some(1))
        .must("body 1 changed");
    let changes = body1.get("changes").must("body changes");
    let pos_after = changes
        .get("position")
        .and_then(|c| c.get("after"))
        .and_then(Json::as_array)
        .must("position after");
    assert_eq!(pos_after[2].as_f32(), Some(0.5));
    assert!(changes.get("linvel").is_some());
    assert!(changes.get("force").is_some());
    assert!(changes.get("torque").is_some());

    let joints = report.get("joints").must("joints");
    let changed_joints = arr(joints, "changed");
    assert_eq!(changed_joints.len(), 1);
    let joint_changes = changed_joints[0].get("changes").must("joint changes");
    assert_eq!(
        joint_changes
            .get("broken")
            .and_then(|c| c.get("after"))
            .and_then(Json::as_bool),
        Some(true)
    );
    assert_eq!(
        joint_changes
            .get("break_force")
            .and_then(|c| c.get("after"))
            .and_then(Json::as_f32),
        Some(250.0)
    );
    assert!(joint_changes.get("limit_lower").is_some());
    assert!(joint_changes.get("limit_upper").is_some());

    let materials = report.get("materials").must("materials");
    assert_eq!(arr(materials, "added").len(), 1);
    let changed_mats = arr(materials, "changed");
    assert_eq!(changed_mats.len(), 1);
    assert_eq!(changed_mats[0].get("id").and_then(Json::as_u64), Some(0));
}

fn setup_snapshotted_joint_scene(server: &mut McpServer) -> u64 {
    create_basic(server);
    let joint = call_tool(
        server,
        "joint_add",
        r#"{"kind":"revolute","a":1,"b":2,"anchor_a":[1,0,0],"anchor_b":[0,0,0],
            "axis":[0,1,0],"limits":[-2,2],"break_force":1000}"#,
    );
    assert!(!is_error(&joint), "{}", joint.stringify());
    let snap = call_tool(server, "world_snapshot", "{}");
    structured(&snap)
        .get("snapshot_id")
        .and_then(Json::as_u64)
        .must("snapshot id")
}

#[test]
fn world_diff_reports_field_and_added_changes() {
    let mut server = McpServer::new(GameSession::new());
    let snap_id = setup_snapshotted_joint_scene(&mut server);
    let same = call_tool(
        &mut server,
        "world_diff",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert!(!is_error(&same), "{}", same.stringify());
    assert_identical_report(structured(&same));

    apply_diff_mutations(&mut server);
    let before = hash_of(&mut server);
    let diff = call_tool(
        &mut server,
        "world_diff",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert!(!is_error(&diff), "{}", diff.stringify());
    assert_eq!(hash_of(&mut server), before);
    assert_changed_report(structured(&diff));
}

#[test]
fn world_diff_reports_removals_and_rejects_unknown_snapshot() {
    let mut server = McpServer::new(GameSession::new());
    let snap_id = setup_snapshotted_joint_scene(&mut server);
    assert!(!is_error(&call_tool(
        &mut server,
        "body_spawn",
        r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.2},"position":[0,3,0]}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "body_remove",
        r#"{"id":3}"#
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "body_remove",
        r#"{"id":2}"#
    )));
    let diff = call_tool(
        &mut server,
        "world_diff",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert!(!is_error(&diff), "{}", diff.stringify());
    let report = structured(&diff);
    let bodies = report.get("bodies").must("bodies");
    assert!(arr(bodies, "added").is_empty());
    assert_eq!(arr(bodies, "removed").len(), 1);
    let joints = report.get("joints").must("joints");
    assert_eq!(arr(joints, "removed").len(), 1);
    assert!(is_error(&call_tool(
        &mut server,
        "world_diff",
        r#"{"snapshot_id":99}"#,
    )));
}
