//! 场景编辑闭环契约：材质列表、关节移除、快照/恢复与安全删体。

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

fn hash_of(result: &Json) -> String {
    structured(result)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("state_hash")
        .to_string()
}

fn arr<'a>(obj: &'a Json, key: &str) -> &'a [Json] {
    obj.get(key).and_then(Json::as_array).must("array")
}

#[test]
fn material_list_reports_default_and_registered() {
    let mut server = McpServer::new(GameSession::new());
    let initial = call_tool(&mut server, "material_list", r#"{}"#);
    assert!(!is_error(&initial), "{}", initial.stringify());
    assert_eq!(
        structured(&initial)
            .get("material_count")
            .and_then(Json::as_u64),
        Some(1)
    );
    let mats = arr(structured(&initial), "materials");
    assert_eq!(mats[0].get("id").and_then(Json::as_u64), Some(0));
    assert_eq!(mats[0].get("type").and_then(Json::as_str), Some("coulomb"));

    let add = call_tool(
        &mut server,
        "material_add",
        r#"{"type":"anisotropic","mu1":0.8,"mu2":0.3,"belt":1.5,"restitution":0.4}"#,
    );
    assert!(!is_error(&add), "{}", add.stringify());
    let listed = call_tool(&mut server, "material_list", r#"{}"#);
    let list = structured(&listed);
    assert_eq!(list.get("material_count").and_then(Json::as_u64), Some(2));
    let mats = arr(list, "materials");
    assert_eq!(mats[1].get("id").and_then(Json::as_u64), Some(1));
    assert_eq!(
        mats[1].get("type").and_then(Json::as_str),
        Some("anisotropic")
    );
    assert_eq!(mats[1].get("belt").and_then(Json::as_f32), Some(1.5));
}

#[test]
fn joint_remove_is_permanent_and_snapshot_restore_preserves_it() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[0.1,0.1,0.1]},"position":[0,0,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.2,0.2,0.2]},"position":[1,0,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    let joint = call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"revolute","a":0,"b":1,"anchor_a":[1,0,0],"anchor_b":[0,0,0],
            "axis":[0,1,0],"motor":{"target_velocity":2.0,"max_force":50}}"#,
    );
    assert!(!is_error(&joint), "{}", joint.stringify());
    let removed = call_tool(&mut server, "joint_remove", r#"{"id":0}"#);
    assert!(!is_error(&removed), "{}", removed.stringify());
    assert_eq!(
        structured(&removed).get("broken").and_then(Json::as_bool),
        Some(true)
    );
    assert!(!is_error(&call_tool(
        &mut server,
        "world_step",
        r#"{"ticks":30}"#
    )));

    let snap = call_tool(&mut server, "world_snapshot", r#"{}"#);
    assert!(!is_error(&snap), "{}", snap.stringify());
    let snap_id = structured(&snap)
        .get("snapshot_id")
        .and_then(Json::as_u64)
        .must("snapshot id");
    let snap_hash = structured(&snap)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("snapshot hash")
        .to_string();

    let step2 = call_tool(&mut server, "world_step", r#"{"ticks":20}"#);
    assert!(!is_error(&step2), "{}", step2.stringify());
    let restore = call_tool(
        &mut server,
        "world_restore",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert!(!is_error(&restore), "{}", restore.stringify());
    assert_eq!(hash_of(&restore), snap_hash);
    let joints = call_tool(&mut server, "joint_list", r#"{}"#);
    let list = arr(structured(&joints), "joints");
    assert_eq!(list[0].get("broken").and_then(Json::as_bool), Some(true));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_remove",
        r#"{"id":9}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "world_restore",
        r#"{"snapshot_id":99}"#
    )));
}

#[test]
fn snapshot_restore_roundtrip_survives_reset_and_mutation() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,-9.81,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[0,2,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.3,0.3,0.3]},"position":[1,4,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    assert!(!is_error(&call_tool(
        &mut server,
        "material_add",
        r#"{"mu":0.9}"#
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "body_set_material",
        r#"{"id":1,"material":1}"#
    )));
    let joint = call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"distance","a":1,"b":2,"rest":2.0,"break_force":1000000000.0}"#,
    );
    assert!(!is_error(&joint), "{}", joint.stringify());
    let stepped = call_tool(&mut server, "world_step", r#"{"ticks":30}"#);
    assert!(!is_error(&stepped), "{}", stepped.stringify());

    let snap = call_tool(&mut server, "world_snapshot", r#"{}"#);
    assert!(!is_error(&snap), "{}", snap.stringify());
    let meta = structured(&snap);
    let snap_id = meta.get("snapshot_id").and_then(Json::as_u64).must("id");
    let snap_hash = meta
        .get("state_hash")
        .and_then(Json::as_str)
        .must("hash")
        .to_string();
    assert_eq!(meta.get("tick").and_then(Json::as_u64), Some(30));
    assert_eq!(meta.get("body_count").and_then(Json::as_u64), Some(3));
    assert_eq!(meta.get("material_count").and_then(Json::as_u64), Some(2));
    assert_eq!(meta.get("joint_count").and_then(Json::as_u64), Some(1));

    let list = call_tool(&mut server, "world_snapshot_list", r#"{}"#);
    assert_eq!(
        structured(&list)
            .get("snapshot_count")
            .and_then(Json::as_u64),
        Some(1)
    );

    let mutate = call_tool(&mut server, "world_step", r#"{"ticks":40}"#);
    assert!(!is_error(&mutate), "{}", mutate.stringify());
    assert!(!is_error(&call_tool(
        &mut server,
        "joint_remove",
        r#"{"id":0}"#
    )));
    assert!(!is_error(&call_tool(
        &mut server,
        "body_spawn",
        r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.2},"position":[3,2,0]}"#
    )));

    let reset = call_tool(&mut server, "world_create", r#"{"bodies":[]}"#);
    assert!(!is_error(&reset), "{}", reset.stringify());
    assert_eq!(
        structured(&reset).get("body_count").and_then(Json::as_u64),
        Some(0)
    );

    let restore = call_tool(
        &mut server,
        "world_restore",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert!(!is_error(&restore), "{}", restore.stringify());
    assert_eq!(hash_of(&restore), snap_hash);
    let state = structured(&restore);
    assert_eq!(state.get("tick").and_then(Json::as_u64), Some(30));
    assert_eq!(state.get("body_count").and_then(Json::as_u64), Some(3));
    let mats = call_tool(&mut server, "material_list", r#"{}"#);
    assert_eq!(
        structured(&mats)
            .get("material_count")
            .and_then(Json::as_u64),
        Some(2)
    );
    let joints = call_tool(&mut server, "joint_list", r#"{}"#);
    let list = arr(structured(&joints), "joints");
    assert_eq!(list[0].get("broken").and_then(Json::as_bool), Some(false));
    assert_eq!(
        list[0].get("break_force").and_then(Json::as_f32),
        Some(1000000000.0)
    );

    let body = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let mat_id = structured(&body).get("material").and_then(Json::as_u64);
    assert_eq!(mat_id, Some(1));

    // 恢复后的轨迹从同一公开状态重新演算，应可重复且逐位一致。
    let cont = call_tool(&mut server, "world_step", r#"{"ticks":25}"#);
    let cont_hash = hash_of(&cont);
    let restore2 = call_tool(
        &mut server,
        "world_restore",
        &format!("{{\"snapshot_id\":{snap_id}}}"),
    );
    assert_eq!(hash_of(&restore2), snap_hash);
    let cont2 = call_tool(&mut server, "world_step", r#"{"ticks":25}"#);
    assert_eq!(hash_of(&cont2), cont_hash);
}

#[test]
fn body_remove_rebuilds_atomically_with_id_maps() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.5,0.5,0.5]},"position":[0,1,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[2,3,4]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    for args in [
        r#"{"kind":"distance","a":0,"b":1,"rest":1.5}"#,
        r#"{"kind":"spherical","a":1,"b":2,"anchor_a":[0,0,0],"anchor_b":[-2,-3,-4]}"#,
    ] {
        let j = call_tool(&mut server, "joint_add", args);
        assert!(!is_error(&j), "{}", j.stringify());
    }
    let before = call_tool(&mut server, "body_get", r#"{"id":2}"#);
    let pos_before = structured(&before)
        .get("position")
        .and_then(Json::as_array)
        .must("position")
        .iter()
        .map(|v| v.as_f32().must("coord"))
        .collect::<Vec<f32>>();

    let removed = call_tool(&mut server, "body_remove", r#"{"id":1}"#);
    assert!(!is_error(&removed), "{}", removed.stringify());
    let r = structured(&removed);
    assert_eq!(r.get("removed_body").and_then(Json::as_u64), Some(1));
    assert_eq!(r.get("body_count").and_then(Json::as_u64), Some(2));
    assert_eq!(r.get("joint_count").and_then(Json::as_u64), Some(0));
    let dropped = arr(r, "dropped_joints");
    assert_eq!(dropped.len(), 2);
    let bmap = arr(r, "body_id_map");
    assert_eq!(bmap.len(), 2);
    assert_eq!(bmap[0].get("old").and_then(Json::as_u64), Some(0));
    assert_eq!(bmap[0].get("new").and_then(Json::as_u64), Some(0));
    assert_eq!(bmap[1].get("old").and_then(Json::as_u64), Some(2));
    assert_eq!(bmap[1].get("new").and_then(Json::as_u64), Some(1));
    assert_eq!(arr(r, "joint_id_map").len(), 0);

    let after = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    assert!(!is_error(&after), "{}", after.stringify());
    let pos_after = structured(&after)
        .get("position")
        .and_then(Json::as_array)
        .must("position")
        .iter()
        .map(|v| v.as_f32().must("coord"))
        .collect::<Vec<f32>>();
    assert_eq!(pos_before, pos_after);
    let joint_list = call_tool(&mut server, "joint_list", r#"{}"#);
    assert_eq!(
        structured(&joint_list)
            .get("joint_count")
            .and_then(Json::as_u64),
        Some(0)
    );

    let hash_before = hash_of(&call_tool(&mut server, "world_hash", r#"{}"#));
    assert!(is_error(&call_tool(
        &mut server,
        "body_remove",
        r#"{"id":99}"#
    )));
    let hash_after = hash_of(&call_tool(&mut server, "world_hash", r#"{}"#));
    assert_eq!(
        hash_before, hash_after,
        "failed remove must not mutate world"
    );

    // 删除后仍可继续追加体并推进真实仿真。
    let spawned = call_tool(
        &mut server,
        "body_spawn",
        r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.3},"position":[0,2,0]}"#,
    );
    assert!(!is_error(&spawned), "{}", spawned.stringify());
    assert_eq!(
        structured(&spawned).get("id").and_then(Json::as_u64),
        Some(2)
    );
    let step = call_tool(&mut server, "world_step", r#"{"ticks":10}"#);
    assert!(!is_error(&step), "{}", step.stringify());
}
