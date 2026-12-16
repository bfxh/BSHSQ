//! 运行时可调参数（材质/关节）与 MCP 资源模板契约测试。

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
        format!("{{\"jsonrpc\":\"2.0\",\"id\":11,\"method\":\"{method}\",\"params\":{params}}}");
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

fn arr<'a>(obj: &'a Json, key: &str) -> &'a [Json] {
    obj.get(key).and_then(Json::as_array).must("array")
}

fn resource_text(server: &mut McpServer, uri: &str) -> Json {
    let params = Json::object(vec![("uri", Json::text(uri))]).stringify();
    let response = rpc(server, "resources/read", &params);
    let contents = response
        .get("result")
        .and_then(|r| r.get("contents"))
        .and_then(Json::as_array)
        .must("contents");
    let text = contents[0]
        .get("text")
        .and_then(Json::as_str)
        .must("resource text");
    Json::parse(text).must("parse resource JSON")
}

fn assert_rpc_error(resp: &Json, code: i64) {
    assert_eq!(
        resp.get("error")
            .and_then(|e| e.get("code"))
            .and_then(Json::as_f32),
        Some(code as f32),
        "{}",
        resp.stringify()
    );
}

#[test]
fn material_update_validates_and_preserves_unspecified_fields() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[1,1,1]},"position":[0,0,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.2,0.2,0.2]},"position":[2,0,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.2},"position":[4,0,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    let add = call_tool(
        &mut server,
        "material_add",
        r#"{"type":"coulomb","mu":0.5,"restitution":0.1}"#,
    );
    assert!(!is_error(&add), "{}", add.stringify());
    assert!(!is_error(&call_tool(
        &mut server,
        "body_set_material",
        r#"{"id":1,"material":1}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "body_set_material",
        r#"{"id":2,"material":1}"#,
    )));

    let update = call_tool(
        &mut server,
        "material_update",
        r#"{"id":1,"mu":0.9,"restitution":0.4}"#,
    );
    assert!(!is_error(&update), "{}", update.stringify());
    let value = structured(&update);
    assert_eq!(value.get("type").and_then(Json::as_str), Some("coulomb"));
    assert_eq!(value.get("mu").and_then(Json::as_f32), Some(0.9));
    assert_eq!(value.get("restitution").and_then(Json::as_f32), Some(0.4));
    assert_eq!(value.get("affected_bodies").and_then(Json::as_u64), Some(2));

    let switch = call_tool(
        &mut server,
        "material_update",
        r#"{"id":1,"type":"anisotropic","mu1":0.6,"mu2":0.2,"angle":0.5,"belt":1.0}"#,
    );
    assert!(!is_error(&switch), "{}", switch.stringify());
    let value = structured(&switch);
    assert_eq!(
        value.get("type").and_then(Json::as_str),
        Some("anisotropic")
    );
    assert_eq!(value.get("mu1").and_then(Json::as_f32), Some(0.6));
    assert_eq!(value.get("restitution").and_then(Json::as_f32), Some(0.4));
    assert_eq!(value.get("belt").and_then(Json::as_f32), Some(1.0));

    let partial = call_tool(&mut server, "material_update", r#"{"id":1,"mu1":0.7}"#);
    assert!(!is_error(&partial), "{}", partial.stringify());
    let value = structured(&partial);
    assert_eq!(value.get("mu1").and_then(Json::as_f32), Some(0.7));
    assert_eq!(value.get("mu2").and_then(Json::as_f32), Some(0.2));
    assert_eq!(value.get("angle").and_then(Json::as_f32), Some(0.5));
    assert_eq!(value.get("belt").and_then(Json::as_f32), Some(1.0));

    for bad in [
        r#"{"id":1}"#,
        r#"{"id":99,"mu":0.2}"#,
        r#"{"id":1,"mu":0.2}"#,
        r#"{"id":1,"mu1":-0.1}"#,
        r#"{"id":1,"restitution":1.5}"#,
    ] {
        let result = call_tool(&mut server, "material_update", bad);
        assert!(is_error(&result), "expected error for {bad}");
    }
    let list = call_tool(&mut server, "material_list", "{}");
    let materials = arr(structured(&list), "materials");
    assert_eq!(materials[1].get("mu1").and_then(Json::as_f32), Some(0.7));
}

#[test]
fn joint_tuning_updates_limits_and_break_force() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[0.2,0.2,0.2]},"position":[0,0,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.2,0.2,0.2]},"position":[1,0,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    assert!(!is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"revolute","a":0,"b":1,"anchor_a":[1,0,0],"anchor_b":[0,0,0],
            "axis":[0,1,0]}"#,
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"spherical","a":0,"b":1,"anchor_a":[1,0,0],"anchor_b":[0,0,0]}"#,
    )));

    let limits = call_tool(
        &mut server,
        "joint_set_limits",
        r#"{"id":0,"limits":[-0.4,0.8]}"#,
    );
    assert!(!is_error(&limits), "{}", limits.stringify());
    assert_eq!(
        structured(&limits)
            .get("limit_lower")
            .and_then(Json::as_f32),
        Some(-0.4)
    );
    assert_eq!(
        structured(&limits)
            .get("limit_upper")
            .and_then(Json::as_f32),
        Some(0.8)
    );
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_limits",
        r#"{"id":1,"limits":[-1,1]}"#,
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_limits",
        r#"{"id":0,"limits":[1,-1]}"#,
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_limits",
        r#"{"id":99,"limits":[-1,1]}"#,
    )));

    let force = call_tool(
        &mut server,
        "joint_set_break_force",
        r#"{"id":0,"break_force":350}"#,
    );
    assert!(!is_error(&force), "{}", force.stringify());
    assert_eq!(
        structured(&force).get("break_force").and_then(Json::as_f32),
        Some(350.0)
    );
    let clear = call_tool(
        &mut server,
        "joint_set_break_force",
        r#"{"id":0,"break_force":0}"#,
    );
    assert!(!is_error(&clear), "{}", clear.stringify());
    assert_eq!(
        structured(&clear).get("break_force").and_then(Json::as_f32),
        Some(0.0)
    );
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_break_force",
        r#"{"id":0,"break_force":-1}"#,
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_break_force",
        r#"{"id":99,"break_force":10}"#,
    )));

    assert!(!is_error(&call_tool(
        &mut server,
        "joint_remove",
        r#"{"id":0}"#
    )));
    let reconsider = call_tool(
        &mut server,
        "joint_set_break_force",
        r#"{"id":0,"break_force":100}"#,
    );
    assert!(!is_error(&reconsider), "{}", reconsider.stringify());
    assert_eq!(
        structured(&reconsider)
            .get("broken")
            .and_then(Json::as_bool),
        Some(true)
    );
    let list = call_tool(&mut server, "joint_list", "{}");
    let joints = arr(structured(&list), "joints");
    assert_eq!(
        joints[0].get("break_force").and_then(Json::as_f32),
        Some(100.0)
    );
    assert_eq!(joints[0].get("broken").and_then(Json::as_bool), Some(true));
}

#[test]
fn resource_templates_and_reads_expose_live_data() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[0,0.2,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    assert!(!is_error(&call_tool(
        &mut server,
        "world_step",
        r#"{"ticks":1}"#
    )));
    let snap = call_tool(&mut server, "world_snapshot", "{}");
    assert!(!is_error(&snap), "{}", snap.stringify());

    let templates = rpc(&mut server, "resources/templates/list", "{}");
    let list = templates
        .get("result")
        .and_then(|r| r.get("resourceTemplates"))
        .and_then(Json::as_array)
        .must("resourceTemplates");
    assert_eq!(list.len(), 3);
    let names: Vec<&str> = list
        .iter()
        .filter_map(|t| t.get("uriTemplate").and_then(Json::as_str))
        .collect();
    assert!(names.contains(&"vxl://world/body/{id}"));
    assert!(names.contains(&"vxl://world/snapshot/{id}"));
    assert!(names.contains(&"vxl://world/contacts"));

    let body = resource_text(&mut server, "vxl://world/body/0");
    assert_eq!(body.get("id").and_then(Json::as_u64), Some(0));
    assert_eq!(body.get("kind").and_then(Json::as_str), Some("static"));
    let body1 = resource_text(&mut server, "vxl://world/body/1");
    assert_eq!(body1.get("id").and_then(Json::as_u64), Some(1));
    assert_eq!(body1.get("kind").and_then(Json::as_str), Some("dynamic"));

    let snapshot = resource_text(&mut server, "vxl://world/snapshot/0");
    assert_eq!(snapshot.get("snapshot_id").and_then(Json::as_u64), Some(0));
    assert_eq!(
        snapshot.get("format").and_then(Json::as_str),
        Some("bshsq-world-export")
    );
    assert_eq!(arr(&snapshot, "bodies").len(), 2);
    let snap_hash = snapshot
        .get("state_hash")
        .and_then(Json::as_str)
        .must("snapshot hash")
        .to_string();

    let contacts = resource_text(&mut server, "vxl://world/contacts");
    assert!(
        contacts
            .get("manifold_count")
            .and_then(Json::as_u64)
            .must("manifold_count")
            >= 1
    );
    let contacts_tool = call_tool(&mut server, "world_contacts", "{}");
    assert_eq!(contacts.stringify(), structured(&contacts_tool).stringify());

    let mut restored = McpServer::new(GameSession::new());
    let payload = format!("{{\"data\":{}}}", snapshot.stringify());
    let imported = call_tool(&mut restored, "world_import", &payload);
    assert!(!is_error(&imported), "{}", imported.stringify());
    assert_eq!(
        structured(&imported)
            .get("state_hash")
            .and_then(Json::as_str),
        Some(snap_hash.as_str())
    );

    for uri in [
        "vxl://world/body/abc",
        "vxl://world/body/99",
        "vxl://world/snapshot/7",
        "vxl://world/nope",
    ] {
        let params = Json::object(vec![("uri", Json::text(uri))]).stringify();
        let response = rpc(&mut server, "resources/read", &params);
        assert_rpc_error(&response, -32602);
    }
    let info = call_tool(&mut server, "engine_info", "{}");
    let templates = arr(structured(&info), "resource_templates");
    assert_eq!(templates.len(), 3);
}
