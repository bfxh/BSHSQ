//! 空间查询契约：真实几何射线检测、AABB 重叠查询、过滤/错误/只读哈希不变性。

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

use vxl_phys::{PhysConfig, Quat, Shape, Vec3, World};
use vxl_phys_mcp::game::GameSession;
use vxl_phys_mcp::json::Json;
use vxl_phys_mcp::protocol::McpServer;

fn call_tool(server: &mut McpServer, name: &str, args: &str) -> Json {
    let request = format!(
        "{{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"tools/call\",\"params\":{{\"name\":\"{name}\",\"arguments\":{args}}}}}"
    );
    let response = server
        .handle_message(&request)
        .must("request expects response");
    let parsed = Json::parse(&response).must("valid JSON response");
    parsed.get("result").cloned().must("tools/call result")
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

fn num(obj: &Json, key: &str) -> f32 {
    obj.get(key).and_then(Json::as_f32).must(key)
}

fn uint(obj: &Json, key: &str) -> u64 {
    obj.get(key).and_then(Json::as_u64).must(key)
}

fn vec3(obj: &Json, key: &str) -> [f32; 3] {
    let arr = obj.get(key).and_then(Json::as_array).must(key);
    [
        arr[0].as_f32().must("x"),
        arr[1].as_f32().must("y"),
        arr[2].as_f32().must("z"),
    ]
}

fn close(a: f32, b: f32) -> bool {
    (a - b).abs() <= 1e-4
}

fn hit_of(result: &Json) -> &Json {
    structured(result).get("hit").must("hit")
}

fn assert_hit(result: &Json, body: u64, distance: f32, point: [f32; 3], normal: [f32; 3]) {
    let hit = hit_of(result);
    assert_eq!(uint(hit, "body_id"), body);
    assert!(
        close(num(hit, "distance"), distance),
        "{}",
        result.stringify()
    );
    let p = vec3(hit, "point");
    let n = vec3(hit, "normal");
    for i in 0..3 {
        assert!(
            close(p[i], point[i]),
            "point[{i}]={} {}",
            p[i],
            result.stringify()
        );
        assert!(
            close(n[i], normal[i]),
            "normal[{i}]={} {}",
            n[i],
            result.stringify()
        );
    }
}

fn hash_of(server: &mut McpServer) -> String {
    let hash = call_tool(server, "world_hash", "{}");
    structured(&hash)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("state_hash")
        .to_string()
}

#[test]
fn raycast_finds_nearest_primitive_inside_and_respects_limits() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[10,0.5,10]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.5},"position":[2,3,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    let before = hash_of(&mut server);

    let ray = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[2,10,0],"direction":[0,-1,0]}"#,
    );
    assert!(!is_error(&ray), "{}", ray.stringify());
    assert_hit(&ray, 1, 6.5, [2.0, 3.5, 0.0], [0.0, 1.0, 0.0]);
    assert_eq!(uint(structured(&ray), "tested"), 2);
    assert_eq!(uint(structured(&ray), "skipped_unsupported"), 0);
    assert_eq!(
        structured(&ray).get("complete").and_then(Json::as_bool),
        Some(true)
    );
    assert_eq!(
        hit_of(&ray).get("inside").and_then(Json::as_bool),
        Some(false)
    );

    let inside = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[2,3,0],"direction":[0,-1,0]}"#,
    );
    assert!(!is_error(&inside), "{}", inside.stringify());
    assert_eq!(num(hit_of(&inside), "distance"), 0.0);
    assert_eq!(
        hit_of(&inside).get("inside").and_then(Json::as_bool),
        Some(true)
    );
    let inormal = vec3(hit_of(&inside), "normal");
    assert!(close(inormal[1], 1.0) && close(inormal[0], 0.0));

    let near = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[2,0.1,0],"direction":[0,-1,0],"max_distance":1.0}"#,
    );
    assert_hit(&near, 0, 0.1, [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]);

    let too_far = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[2,0.1,0],"direction":[0,-1,0],"max_distance":0.05}"#,
    );
    assert!(!is_error(&too_far), "{}", too_far.stringify());
    assert_eq!(hit_of(&too_far), &Json::Null);

    let filtered = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[2,0.1,0],"direction":[0,-1,0],"body_ids":[1]}"#,
    );
    assert!(!is_error(&filtered), "{}", filtered.stringify());
    assert_eq!(hit_of(&filtered), &Json::Null);
    assert_eq!(uint(structured(&filtered), "tested"), 1);

    let zero = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[0,0,0],"direction":[0,0,0]}"#,
    );
    assert!(is_error(&zero), "{}", zero.stringify());
    assert_eq!(hash_of(&mut server), before);
}

#[test]
fn raycast_handles_cylinder_capsule_cone_and_rotation() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"cylinder","radius":1,"half_height":2},"position":[0,0,0]},
            {"kind":"static","shape":{"type":"capsule","radius":0.5,"half_height":1},"position":[10,0,0]},
            {"kind":"static","shape":{"type":"cone","radius":1,"half_height":2},"position":[20,0,0]},
            {"kind":"static","shape":{"type":"box","half":[1,0.25,0.5]},"position":[0,10,0],"rotation":[0,0,0.70710678,0.70710678]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());

    let cyl_side = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[-5,0,0],"direction":[1,0,0]}"#,
    );
    assert_hit(&cyl_side, 0, 4.0, [-1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]);

    let cyl_cap = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[0,5,0],"direction":[0,-1,0]}"#,
    );
    assert_hit(&cyl_cap, 0, 3.0, [0.0, 2.0, 0.0], [0.0, 1.0, 0.0]);

    let cap_top = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[10,5,0],"direction":[0,-1,0]}"#,
    );
    assert_hit(&cap_top, 1, 3.5, [10.0, 1.5, 0.0], [0.0, 1.0, 0.0]);

    let cap_side = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[5,0,0],"direction":[1,0,0]}"#,
    );
    assert_hit(&cap_side, 1, 4.5, [9.5, 0.0, 0.0], [-1.0, 0.0, 0.0]);

    let cone_apex = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[20,5,0],"direction":[0,-1,0]}"#,
    );
    assert_hit(&cone_apex, 2, 3.0, [20.0, 2.0, 0.0], [0.0, 1.0, 0.0]);

    let cone_base = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[20,-5,0],"direction":[0,1,0]}"#,
    );
    assert_hit(&cone_base, 2, 3.0, [20.0, -2.0, 0.0], [0.0, -1.0, 0.0]);

    let cone_side = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[17,0,0],"direction":[1,0,0]}"#,
    );
    let hit = hit_of(&cone_side);
    assert_eq!(uint(hit, "body_id"), 2);
    assert!(
        close(num(hit, "distance"), 2.5),
        "{}",
        cone_side.stringify()
    );
    let n = vec3(hit, "normal");
    assert!(n[0] < -0.95 && n[1] > 0.2, "{}", cone_side.stringify());

    let rotated_top = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[0,15,0],"direction":[0,-1,0]}"#,
    );
    assert_hit(&rotated_top, 3, 4.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]);

    let rotated_side = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[1,10,0],"direction":[-1,0,0]}"#,
    );
    assert_hit(&rotated_side, 3, 0.75, [0.25, 10.0, 0.0], [1.0, 0.0, 0.0]);
}

#[test]
fn query_aabb_reports_exact_bounds_filters_and_rejects_bad_input() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,0,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[1,2,3]},"position":[0,0,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.5},"position":[5,0,0]},
            {"kind":"static","shape":{"type":"box","half":[1,0.25,0.5]},"position":[0,5,0],"rotation":[0,0,0.70710678,0.70710678]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    let before = hash_of(&mut server);

    let q1 = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[-0.5,-0.5,-0.5],"max":[0.5,0.5,0.5]}"#,
    );
    assert!(!is_error(&q1), "{}", q1.stringify());
    let s1 = structured(&q1);
    assert_eq!(uint(s1, "matched_count"), 1);
    assert_eq!(uint(s1, "tested"), 3);
    let bodies = s1.get("bodies").and_then(Json::as_array).must("bodies");
    assert_eq!(uint(&bodies[0], "id"), 0);
    let min = vec3(&bodies[0], "min");
    let max = vec3(&bodies[0], "max");
    for i in 0..3 {
        assert!(close(min[i], [-1.0, -2.0, -3.0][i]));
        assert!(close(max[i], [1.0, 2.0, 3.0][i]));
    }

    let q2 = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[4,-1,-1],"max":[6,1,1]}"#,
    );
    let s2 = structured(&q2);
    assert_eq!(uint(s2, "matched_count"), 1);
    let b2 = s2.get("bodies").and_then(Json::as_array).must("bodies");
    assert_eq!(uint(&b2[0], "id"), 1);
    let min = vec3(&b2[0], "min");
    let max = vec3(&b2[0], "max");
    assert!(close(min[0], 4.5) && close(min[1], -0.5) && close(max[2], 0.5));

    let q3 = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[-1,3,-1],"max":[1,7,1],"body_ids":[2,1,2]}"#,
    );
    let s3 = structured(&q3);
    assert_eq!(uint(s3, "matched_count"), 1);
    assert_eq!(uint(s3, "tested"), 2);
    let b3 = s3.get("bodies").and_then(Json::as_array).must("bodies");
    assert_eq!(uint(&b3[0], "id"), 2);
    let min = vec3(&b3[0], "min");
    let max = vec3(&b3[0], "max");
    assert!(close(min[0], -0.25) && close(min[1], 4.0));
    assert!(close(max[0], 0.25) && close(max[1], 6.0));

    let bad_box = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[1,0,0],"max":[0,0,0]}"#,
    );
    assert!(is_error(&bad_box), "{}", bad_box.stringify());
    let bad_id = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[0,0,0],"max":[1,1,1],"body_ids":[99]}"#,
    );
    assert!(is_error(&bad_id), "{}", bad_id.stringify());
    assert_eq!(hash_of(&mut server), before);
}

#[test]
fn query_tools_report_unsupported_shapes_without_silent_approximation() {
    let mut world = World::new(PhysConfig::default());
    world.bodies.push_static(
        Shape::Sphere { radius: 0.5 },
        Vec3::new(0.0, 0.0, 0.0),
        Quat::IDENTITY,
    );
    world.bodies.push_static(
        Shape::ConvexHull {
            hull: 0,
            half: Vec3::new(0.5, 0.5, 0.5),
        },
        Vec3::new(5.0, 0.0, 0.0),
        Quat::IDENTITY,
    );
    let mut server = McpServer::new(GameSession::from_world(world));

    let ray = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[-5,0,0],"direction":[1,0,0]}"#,
    );
    assert!(!is_error(&ray), "{}", ray.stringify());
    assert_hit(&ray, 0, 4.5, [-0.5, 0.0, 0.0], [-1.0, 0.0, 0.0]);
    assert_eq!(uint(structured(&ray), "skipped_unsupported"), 1);
    assert_eq!(
        structured(&ray).get("complete").and_then(Json::as_bool),
        Some(false)
    );

    let only_unsupported = call_tool(
        &mut server,
        "world_raycast",
        r#"{"origin":[-5,0,0],"direction":[1,0,0],"body_ids":[1]}"#,
    );
    assert_eq!(hit_of(&only_unsupported), &Json::Null);
    assert_eq!(uint(structured(&only_unsupported), "tested"), 0);
    assert_eq!(
        uint(structured(&only_unsupported), "skipped_unsupported"),
        1
    );

    let query = call_tool(
        &mut server,
        "world_query_aabb",
        r#"{"min":[-1,-1,-1],"max":[1,1,1]}"#,
    );
    assert!(!is_error(&query), "{}", query.stringify());
    assert_eq!(uint(structured(&query), "matched_count"), 1);
    assert_eq!(uint(structured(&query), "skipped_unsupported"), 1);
    assert_eq!(
        structured(&query).get("complete").and_then(Json::as_bool),
        Some(false)
    );
}
