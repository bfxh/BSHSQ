//! 场景编辑工具契约：材质、姿态传送、关节（含马达/断裂）与接触流形。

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

fn vec3_at(obj: &Json, key: &str) -> [f32; 3] {
    let items = obj.get(key).and_then(Json::as_array).must("vec3 array");
    [
        items[0].as_f32().must("x"),
        items[1].as_f32().must("y"),
        items[2].as_f32().must("z"),
    ]
}

fn num_at(obj: &Json, key: &str) -> f32 {
    obj.get(key).and_then(Json::as_f32).must("number field")
}

#[test]
fn materials_register_validate_and_bind() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,-9.81,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.5,0.5,0.5]},"position":[0,0.5,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());

    let added = call_tool(
        &mut server,
        "material_add",
        r#"{"type":"coulomb","mu":0.9,"restitution":0.25}"#,
    );
    assert!(!is_error(&added), "{}", added.stringify());
    let mat = structured(&added);
    assert_eq!(mat.get("id").and_then(Json::as_u64), Some(1));
    assert_eq!(mat.get("type").and_then(Json::as_str), Some("coulomb"));
    assert!((num_at(mat, "mu") - 0.9).abs() < 1e-6);
    assert!((num_at(mat, "restitution") - 0.25).abs() < 1e-6);

    let anisotropic = call_tool(
        &mut server,
        "material_add",
        r#"{"type":"anisotropic","mu1":0.8,"mu2":0.3,"angle":0.5,"belt":1.2}"#,
    );
    assert!(!is_error(&anisotropic), "{}", anisotropic.stringify());
    assert_eq!(
        structured(&anisotropic).get("id").and_then(Json::as_u64),
        Some(2)
    );
    assert!((num_at(structured(&anisotropic), "belt") - 1.2).abs() < 1e-6);

    let static_kinetic = call_tool(
        &mut server,
        "material_add",
        r#"{"type":"static_kinetic","mu_s":0.7,"mu_k":0.4,"v_crit":0.2}"#,
    );
    assert!(!is_error(&static_kinetic), "{}", static_kinetic.stringify());
    assert_eq!(
        structured(&static_kinetic)
            .get("type")
            .and_then(Json::as_str),
        Some("static_kinetic")
    );

    assert!(is_error(&call_tool(
        &mut server,
        "material_add",
        r#"{"type":"coulomb","mu":-1}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "material_add",
        r#"{"restitution":1.5}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "material_add",
        r#"{"type":"static_kinetic","mu_s":0.7}"#
    )));

    let bound = call_tool(&mut server, "body_set_material", r#"{"id":1,"material":1}"#);
    assert!(!is_error(&bound), "{}", bound.stringify());
    assert_eq!(
        structured(&bound).get("material").and_then(Json::as_u64),
        Some(1)
    );
    assert!(is_error(&call_tool(
        &mut server,
        "body_set_material",
        r#"{"id":1,"material":99}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "body_set_material",
        r#"{"id":99,"material":1}"#
    )));

    let spawned = call_tool(
        &mut server,
        "body_spawn",
        r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.3},"material":1}"#,
    );
    assert!(!is_error(&spawned), "{}", spawned.stringify());
    assert_eq!(
        structured(&spawned)
            .get("body")
            .and_then(|b| b.get("material"))
            .and_then(Json::as_u64),
        Some(1)
    );
    assert!(is_error(&call_tool(
        &mut server,
        "body_spawn",
        r#"{"kind":"dynamic","shape":{"type":"sphere","radius":0.3},"material":99}"#
    )));
    let state = call_tool(&mut server, "world_state", r#"{}"#);
    assert_eq!(
        structured(&state).get("body_count").and_then(Json::as_u64),
        Some(3)
    );
}

#[test]
fn pose_teleport_contacts_and_validation() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"box","half":[0.5,0.5,0.5]},"position":[0,0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[10,5,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());

    let stepped = call_tool(&mut server, "world_step", r#"{"ticks":3}"#);
    assert!(!is_error(&stepped), "{}", stepped.stringify());

    let contacts = call_tool(&mut server, "world_contacts", r#"{}"#);
    assert!(!is_error(&contacts), "{}", contacts.stringify());
    let c = structured(&contacts);
    assert!(
        c.get("manifold_count").and_then(Json::as_u64).must("count") > 0,
        "{}",
        contacts.stringify()
    );
    assert!(c.get("contact_count").and_then(Json::as_u64).must("count") > 0);
    let manifolds = c
        .get("manifolds")
        .and_then(Json::as_array)
        .must("manifolds");
    let floor_box = manifolds.iter().any(|m| {
        m.get("a").and_then(Json::as_u64) == Some(0) && m.get("b").and_then(Json::as_u64) == Some(1)
    });
    assert!(
        floor_box,
        "expected floor-box manifold: {}",
        contacts.stringify()
    );
    let pts = manifolds[0]
        .get("points")
        .and_then(Json::as_array)
        .must("points");
    assert!(!pts.is_empty());
    assert!(pts[0].get("depth").and_then(Json::as_f32).is_some());

    let far = call_tool(&mut server, "world_contacts", r#"{"body_ids":[2]}"#);
    assert!(!is_error(&far), "{}", far.stringify());
    assert_eq!(
        structured(&far)
            .get("manifold_count")
            .and_then(Json::as_u64),
        Some(0)
    );
    assert!(is_error(&call_tool(
        &mut server,
        "world_contacts",
        r#"{"body_ids":[99]}"#
    )));

    let moved = call_tool(
        &mut server,
        "body_set_pose",
        r#"{"id":1,"position":[2,3,4],"rotation":[0,0,0.7071068,0.7071068]}"#,
    );
    assert!(!is_error(&moved), "{}", moved.stringify());
    let body = structured(&moved);
    let pos = vec3_at(body, "position");
    assert!(
        (pos[0] - 2.0).abs() < 1e-5 && (pos[1] - 3.0).abs() < 1e-5 && (pos[2] - 4.0).abs() < 1e-5
    );
    assert_eq!(body.get("awake").and_then(Json::as_bool), Some(true));

    let rotated = call_tool(
        &mut server,
        "body_set_pose",
        r#"{"id":1,"rotation":[0,0,0,2]}"#,
    );
    assert!(!is_error(&rotated), "{}", rotated.stringify());
    let r = structured(&rotated)
        .get("rotation")
        .and_then(Json::as_array)
        .must("rotation");
    assert!((r[3].as_f32().must("w") - 1.0).abs() < 1e-6);
    assert!(is_error(&call_tool(
        &mut server,
        "body_set_pose",
        r#"{"id":1,"rotation":[0,0,0,0]}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "body_set_pose",
        r#"{"id":1}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "body_set_pose",
        r#"{"id":0,"position":[1,1,1]}"#
    )));
    let still = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let p = vec3_at(structured(&still), "position");
    assert!((p[0] - 2.0).abs() < 1e-5 && (p[1] - 3.0).abs() < 1e-5 && (p[2] - 4.0).abs() < 1e-5);
}

#[test]
fn joints_motor_limits_breakage_and_validation() {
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
            "axis":[0,1,0],"limits":[-1.5,1.5],"motor":{"target_velocity":2.0,"max_force":50}}"#,
    );
    assert!(!is_error(&joint), "{}", joint.stringify());
    let j = structured(&joint);
    assert_eq!(j.get("id").and_then(Json::as_u64), Some(0));
    assert_eq!(j.get("kind").and_then(Json::as_str), Some("revolute"));
    assert_eq!(j.get("broken").and_then(Json::as_bool), Some(false));
    assert!((num_at(j, "motor_max_force") - 50.0).abs() < 1e-6);

    let stepped = call_tool(&mut server, "world_step", r#"{"ticks":40}"#);
    assert!(!is_error(&stepped), "{}", stepped.stringify());
    let body = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let ang = vec3_at(structured(&body), "angvel");
    assert!(ang[1].abs() > 0.1, "motor should spin body: {ang:?}");

    let motor = call_tool(
        &mut server,
        "joint_set_motor",
        r#"{"id":0,"target_velocity":-3.0,"max_force":80}"#,
    );
    assert!(!is_error(&motor), "{}", motor.stringify());
    assert!((num_at(structured(&motor), "motor_target") + 3.0).abs() < 1e-6);
    assert!((num_at(structured(&motor), "motor_max_force") - 80.0).abs() < 1e-6);
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_motor",
        r#"{"id":99,"target_velocity":1,"max_force":1}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_set_motor",
        r#"{"id":0,"target_velocity":1,"max_force":-1}"#
    )));

    let list = call_tool(&mut server, "joint_list", r#"{}"#);
    assert!(!is_error(&list), "{}", list.stringify());
    assert_eq!(
        structured(&list).get("joint_count").and_then(Json::as_u64),
        Some(1)
    );

    assert!(is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"distance","a":0,"b":1}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"spherical","a":0,"b":0}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"revolute","a":0,"b":1,"limits":[2,1]}"#
    )));
    assert!(is_error(&call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"spherical","a":0,"b":1,"motor":{"max_force":1}}"#
    )));

    let prism = call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"prismatic","a":0,"b":1,"anchor_a":[1,0,0],"anchor_b":[0,0,0],
            "axis":[2,0,0],"limits":[-1,1]}"#,
    );
    assert!(!is_error(&prism), "{}", prism.stringify());
    let p = structured(&prism);
    let axis = vec3_at(p, "axis_a");
    assert!((axis[0] - 1.0).abs() < 1e-6 && axis[1].abs() < 1e-6 && axis[2].abs() < 1e-6);
    assert!((num_at(p, "limit_lower") + 1.0).abs() < 1e-6);
    assert!((num_at(p, "limit_upper") - 1.0).abs() < 1e-6);
}

#[test]
fn distance_joint_and_breakable_joint() {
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
        r#"{"kind":"distance","a":0,"b":1,"rest":1.5}"#,
    );
    assert!(!is_error(&joint), "{}", joint.stringify());
    let stepped = call_tool(&mut server, "world_step", r#"{"ticks":60}"#);
    assert!(!is_error(&stepped), "{}", stepped.stringify());
    let body = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let p = vec3_at(structured(&body), "position");
    let dist = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
    assert!(
        (dist - 1.5).abs() < 0.05,
        "distance joint rest should hold: {dist}"
    );

    let create2 = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,-9.81,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[0.1,0.1,0.1]},"position":[0,0,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.5},"position":[0,1,0]}
        ]}"#,
    );
    assert!(!is_error(&create2), "{}", create2.stringify());
    let weak = call_tool(
        &mut server,
        "joint_add",
        r#"{"kind":"distance","a":0,"b":1,"rest":1,"break_force":1.0}"#,
    );
    assert!(!is_error(&weak), "{}", weak.stringify());
    let step1 = call_tool(&mut server, "world_step", r#"{"ticks":2}"#);
    assert!(!is_error(&step1), "{}", step1.stringify());
    let list = call_tool(&mut server, "joint_list", r#"{}"#);
    let joints = structured(&list)
        .get("joints")
        .and_then(Json::as_array)
        .must("joints");
    assert_eq!(joints[0].get("broken").and_then(Json::as_bool), Some(true));
    let before = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let y0 = vec3_at(structured(&before), "position")[1];
    let step2 = call_tool(&mut server, "world_step", r#"{"ticks":30}"#);
    assert!(!is_error(&step2), "{}", step2.stringify());
    let after = call_tool(&mut server, "body_get", r#"{"id":1}"#);
    let y1 = vec3_at(structured(&after), "position")[1];
    assert!(y1 < y0, "broken joint should let sphere fall: {y0} -> {y1}");
}
