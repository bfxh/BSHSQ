//! 端到端契约测试：JSON-RPC 协议核心、物理工具真实行为与四种传输。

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

use std::io::{BufRead, Cursor, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::thread;
use std::time::Duration;
use vxl_phys_mcp::game::GameSession;
use vxl_phys_mcp::json::Json;
use vxl_phys_mcp::protocol::McpServer;
use vxl_phys_mcp::transport::http;
use vxl_phys_mcp::transport::{stdio, tcp, ws};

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

fn tool_names(list: &Json) -> Vec<String> {
    list.get("tools")
        .and_then(Json::as_array)
        .must("tools array")
        .iter()
        .filter_map(|t| t.get("name").and_then(Json::as_str).map(str::to_string))
        .collect()
}

fn assert_jsonrpc_error(resp: &Json, code: i64) {
    assert_eq!(
        resp.get("error")
            .and_then(|e| e.get("code"))
            .and_then(Json::as_f32),
        Some(code as f32),
        "unexpected response: {}",
        resp.stringify()
    );
}

fn assert_tool_catalog(tools: &Json) {
    let names = tool_names(tools.get("result").must("tools/list result"));
    for expected in [
        "engine_info",
        "world_create",
        "body_spawn",
        "world_step",
        "world_state",
        "world_hash",
        "body_get",
        "body_set_velocity",
        "body_set_kinematic_velocity",
        "body_set_kinematic_target",
        "body_apply_impulse",
        "body_apply_force",
        "world_settle_initial",
        "material_add",
        "body_set_material",
        "body_set_pose",
        "joint_add",
        "joint_list",
        "joint_set_motor",
        "world_contacts",
        "world_snapshot",
        "world_restore",
        "world_snapshot_list",
        "body_remove",
        "material_list",
        "joint_remove",
        "world_query_aabb",
        "world_raycast",
        "scene_batch",
        "world_export",
        "world_import",
        "world_diff",
        "material_update",
        "joint_set_limits",
        "joint_set_break_force",
    ] {
        assert!(
            names.iter().any(|n| n == expected),
            "missing tool {expected}"
        );
    }
    assert_eq!(names.len(), 35);
    let tools_array = tools
        .get("result")
        .and_then(|r| r.get("tools"))
        .and_then(Json::as_array)
        .must("tools array");
    for tool in tools_array {
        let output = tool.get("outputSchema").must("outputSchema");
        assert_eq!(output.get("type").and_then(Json::as_str), Some("object"));
    }
}

#[test]
fn protocol_initialize_list_resources_and_errors() {
    let mut server = McpServer::new(GameSession::new());
    let init = rpc(
        &mut server,
        "initialize",
        "{\"protocolVersion\":\"2025-03-26\",\"capabilities\":{},\"clientInfo\":{\"name\":\"t\",\"version\":\"1\"}}",
    );
    let result = init.get("result").must("initialize result");
    assert_eq!(
        result.get("protocolVersion").and_then(Json::as_str),
        Some("2025-03-26")
    );
    assert_eq!(
        result
            .get("serverInfo")
            .and_then(|s| s.get("name"))
            .and_then(Json::as_str),
        Some("vxl-phys-mcp")
    );
    let notif = "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}";
    assert!(server.handle_message(notif).is_none());

    let tools = rpc(&mut server, "tools/list", "{}");
    assert_tool_catalog(&tools);

    let resources = rpc(&mut server, "resources/list", "{}");
    let list = resources
        .get("result")
        .and_then(|r| r.get("resources"))
        .and_then(Json::as_array)
        .must("resources array");
    assert_eq!(list.len(), 3);

    let guide = rpc(&mut server, "resources/read", "{\"uri\":\"vxl://guide\"}");
    let text = guide
        .get("result")
        .and_then(|r| r.get("contents"))
        .and_then(Json::as_array)
        .and_then(|a| a.first())
        .and_then(|c| c.get("text"))
        .and_then(Json::as_str)
        .must("guide text");
    assert!(text.contains("world_create"));
    assert!(text.contains("world_step"));

    let info = call_tool(&mut server, "engine_info", "{}");
    assert!(!is_error(&info));
    let fidelity = structured(&info)
        .get("physics")
        .and_then(|p| p.get("fidelity"))
        .and_then(Json::as_str)
        .must("fidelity");
    assert!(fidelity.contains("NO-SIMPLIFICATION"));

    let ping = rpc(&mut server, "ping", "{}");
    assert!(ping.get("result").is_some());

    let bad_json =
        Json::parse(&server.handle_message("{oops").must("parse error reply")).must("value");
    assert_jsonrpc_error(&bad_json, -32700);
    let missing = rpc(&mut server, "no/such/method", "{}");
    assert_jsonrpc_error(&missing, -32601);
    let unknown_tool = rpc(
        &mut server,
        "tools/call",
        "{\"name\":\"no_such_tool\",\"arguments\":{}}",
    );
    assert_jsonrpc_error(&unknown_tool, -32602);
    let bad_initialize = rpc(
        &mut server,
        "initialize",
        "{\"protocolVersion\":\"1999-01-01\"}",
    );
    assert_eq!(
        bad_initialize
            .get("result")
            .and_then(|r| r.get("protocolVersion"))
            .and_then(Json::as_str),
        Some("2025-06-18")
    );
}

#[test]
fn world_create_step_and_validation() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"gravity":[0,-9.81,0],"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[0,2,0]},
            {"kind":"kinematic","shape":{"type":"box","half":[1,0.2,1]},"position":[2,1,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());
    let world = structured(&create);
    assert_eq!(world.get("created").and_then(Json::as_bool), Some(true));
    assert_eq!(world.get("created_count").and_then(Json::as_u64), Some(3));
    assert_eq!(world.get("body_count").and_then(Json::as_u64), Some(3));
    assert_eq!(
        world
            .get("config")
            .and_then(|c| c.get("substeps"))
            .and_then(Json::as_u64),
        Some(2)
    );
    let hash0 = world
        .get("state_hash")
        .and_then(Json::as_str)
        .must("value")
        .to_string();

    let before = call_tool(&mut server, "body_get", "{\"id\":1}");
    let y0 = structured(&before)
        .get("position")
        .and_then(Json::as_array)
        .and_then(|a| a.get(1))
        .and_then(Json::as_f32)
        .must("value");
    assert!((y0 - 2.0).abs() < 1e-6);

    let stepped = call_tool(&mut server, "world_step", "{\"ticks\":30}");
    assert!(!is_error(&stepped), "{}", stepped.stringify());
    assert_eq!(
        structured(&stepped)
            .get("stepped_ticks")
            .and_then(Json::as_u64),
        Some(30)
    );
    assert_eq!(
        structured(&stepped).get("tick").and_then(Json::as_u64),
        Some(30)
    );
    let hash1 = structured(&stepped)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("value")
        .to_string();
    assert_ne!(hash0, hash1);

    let after = call_tool(&mut server, "body_get", "{\"id\":1}");
    let y1 = structured(&after)
        .get("position")
        .and_then(Json::as_array)
        .and_then(|a| a.get(1))
        .and_then(Json::as_f32)
        .must("value");
    assert!(y1 < y0, "sphere should fall: y0={y0} y1={y1}");

    let static_vel = call_tool(
        &mut server,
        "body_set_velocity",
        "{\"id\":0,\"linvel\":[1,0,0]}",
    );
    assert!(is_error(&static_vel));
    let static_vel_msg = static_vel
        .get("content")
        .and_then(Json::as_array)
        .and_then(|a| a.first())
        .and_then(|c| c.get("text"))
        .and_then(Json::as_str)
        .unwrap_or("");
    assert!(static_vel_msg.contains("static"));

    let invalid_spawn = call_tool(
        &mut server,
        "body_spawn",
        "{\"kind\":\"dynamic\",\"shape\":{\"type\":\"sphere\",\"radius\":-1}}",
    );
    assert!(is_error(&invalid_spawn));
    let state = call_tool(&mut server, "world_state", "{\"body_ids\":[1]}");
    let state_obj = structured(&state);
    assert_eq!(state_obj.get("body_count").and_then(Json::as_u64), Some(3));
    let bodies = state_obj
        .get("bodies")
        .and_then(Json::as_array)
        .must("value");
    assert_eq!(bodies.len(), 1);
    assert_eq!(bodies[0].get("id").and_then(Json::as_u64), Some(1));

    let atomic_fail = call_tool(
        &mut server,
        "world_create",
        r#"{"bodies":[
            {"kind":"static","shape":{"type":"box","half":[1,1,1]}},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0}}
        ]}"#,
    );
    assert!(is_error(&atomic_fail));
    let still = call_tool(&mut server, "world_state", "{}");
    assert_eq!(
        structured(&still).get("body_count").and_then(Json::as_u64),
        Some(3)
    );
    assert_eq!(
        structured(&still).get("tick").and_then(Json::as_u64),
        Some(30)
    );

    let bad_id = call_tool(&mut server, "world_state", "{\"body_ids\":[99]}");
    assert!(is_error(&bad_id));
}

#[test]
fn body_controls_impulse_force_kinematic() {
    let mut server = McpServer::new(GameSession::new());
    let create = call_tool(
        &mut server,
        "world_create",
        r#"{"bodies":[
            {"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},
            {"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[0,2,0]},
            {"kind":"kinematic","shape":{"type":"box","half":[1,0.2,1]},"position":[2,1,0]}
        ]}"#,
    );
    assert!(!is_error(&create), "{}", create.stringify());

    let impulse = call_tool(
        &mut server,
        "body_apply_impulse",
        "{\"id\":1,\"impulse\":[5,0,0]}",
    );
    assert!(!is_error(&impulse), "{}", impulse.stringify());
    let vx = structured(&impulse)
        .get("linvel")
        .and_then(Json::as_array)
        .and_then(|a| a.first())
        .and_then(Json::as_f32)
        .must("value");
    assert!(vx > 0.0);

    let force = call_tool(
        &mut server,
        "body_apply_force",
        "{\"id\":1,\"force\":[0,100,0]}",
    );
    assert!(!is_error(&force), "{}", force.stringify());
    let pending_y = structured(&force)
        .get("pending_force")
        .and_then(Json::as_array)
        .and_then(|a| a.get(1))
        .and_then(Json::as_f32)
        .must("value");
    assert!((pending_y - 100.0).abs() < 1e-6);

    let kin_vel = call_tool(
        &mut server,
        "body_set_kinematic_velocity",
        "{\"id\":2,\"linvel\":[1,0,0]}",
    );
    assert!(!is_error(&kin_vel), "{}", kin_vel.stringify());
    let kin_target = call_tool(
        &mut server,
        "body_set_kinematic_target",
        "{\"id\":2,\"target\":[3,1,0]}",
    );
    assert!(!is_error(&kin_target), "{}", kin_target.stringify());
    let dyn_target = call_tool(
        &mut server,
        "body_set_kinematic_target",
        "{\"id\":1,\"target\":[0,0,0]}",
    );
    assert!(is_error(&dyn_target));

    let hash = call_tool(&mut server, "world_hash", "{}");
    let hash_text = structured(&hash)
        .get("state_hash")
        .and_then(Json::as_str)
        .must("value");
    assert!(hash_text.starts_with("0x"));
    assert_eq!(hash_text.len(), 34);

    let settle = call_tool(&mut server, "world_settle_initial", "{}");
    assert!(!is_error(&settle));
    assert!(structured(&settle)
        .get("slept")
        .and_then(Json::as_u64)
        .is_some());

    let spawn = call_tool(
        &mut server,
        "body_spawn",
        "{\"kind\":\"dynamic\",\"shape\":{\"type\":\"box\",\"half\":[0.2,0.2,0.2]},\"position\":[0,4,0],\"density\":500}",
    );
    assert!(!is_error(&spawn), "{}", spawn.stringify());
    assert_eq!(structured(&spawn).get("id").and_then(Json::as_u64), Some(3));
}

#[test]
fn stdio_reader_writer_emits_only_responses() {
    let input = concat!(
        "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2024-11-05\"}}\n",
        "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n",
        "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"ping\"}\n"
    );
    let mut reader = Cursor::new(input.as_bytes());
    let mut output = Vec::new();
    stdio::serve_reader_writer(&mut reader, &mut output).must("stdio loop");
    let text = String::from_utf8(output).must("utf8 stdout");
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 2);
    let first = Json::parse(lines[0]).must("value");
    assert_eq!(
        first
            .get("result")
            .and_then(|r| r.get("protocolVersion"))
            .and_then(Json::as_str),
        Some("2024-11-05")
    );
    let second = Json::parse(lines[1]).must("value");
    assert_eq!(second.get("id").and_then(Json::as_u64), Some(2));
}

fn parse_http_response(raw: &[u8]) -> (u16, Vec<(String, String)>, String) {
    let text = String::from_utf8_lossy(raw);
    let (head, body) = text.split_once("\r\n\r\n").must("http separator");
    let mut lines = head.lines();
    let status = lines
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse::<u16>().ok())
        .must("status code");
    let headers = lines
        .filter_map(|l| l.split_once(':'))
        .map(|(k, v)| (k.trim().to_string(), v.trim().to_string()))
        .collect();
    (status, headers, body.to_string())
}

fn http_exchange(addr: &str, request: &str) -> (u16, Vec<(String, String)>, String) {
    let mut stream = TcpStream::connect(addr).must("connect http");
    stream.set_read_timeout(Some(Duration::from_secs(10))).ok();
    stream.write_all(request.as_bytes()).must("write request");
    if let Err(err) = stream.shutdown(Shutdown::Write) {
        eprintln!("http shutdown: {err}");
    }
    let mut raw = Vec::new();
    stream.read_to_end(&mut raw).must("read response");
    parse_http_response(&raw)
}

fn http_post_request(path: &str, body: &str) -> String {
    format!(
        "POST {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
}

fn header_value<'a>(headers: &'a [(String, String)], name: &str) -> Option<&'a str> {
    headers
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(name))
        .map(|(_, v)| v.as_str())
}

#[test]
fn http_transport_session_cors_and_reset() {
    let listener = TcpListener::bind("127.0.0.1:0").must("bind http");
    let addr = listener.local_addr().must("value").to_string();
    thread::spawn(move || {
        if let Err(err) = http::serve_http_listener(listener, "/mcp") {
            eprintln!("http test server: {err}");
        }
    });

    let options = http_exchange(
        &addr,
        "OPTIONS /mcp HTTP/1.1\r\nHost: 127.0.0.1\r\nOrigin: http://localhost\r\nConnection: close\r\n\r\n",
    );
    assert_eq!(options.0, 204);
    assert_eq!(
        header_value(&options.1, "access-control-allow-origin"),
        Some("*")
    );
    assert!(header_value(&options.1, "access-control-allow-methods")
        .unwrap_or("")
        .contains("POST"));

    let init_body = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-06-18\"}}";
    let init = http_exchange(&addr, &http_post_request("/mcp", init_body));
    assert_eq!(init.0, 200);
    let session_id = header_value(&init.1, "mcp-session-id")
        .unwrap_or("")
        .to_string();
    assert!(session_id.starts_with("vxl-"), "session id: {session_id}");
    assert!(init.2.contains("\"protocolVersion\":\"2025-06-18\""));

    let notif_body = "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}";
    let notif = http_exchange(&addr, &http_post_request("/mcp", notif_body));
    assert_eq!(notif.0, 202);
    assert!(notif.2.is_empty());

    let create_body = concat!(
        "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/call\",",
        "\"params\":{\"name\":\"world_create\",\"arguments\":{\"bodies\":[",
        "{\"kind\":\"static\",\"shape\":{\"type\":\"box\",\"half\":[1,1,1]}}]}}}"
    );
    let create = http_exchange(&addr, &http_post_request("/mcp", create_body));
    assert_eq!(create.0, 200);
    assert!(create.2.contains("\"body_count\":1"), "{}", create.2);

    let state_body = "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"world_state\",\"arguments\":{}}}";
    let state = http_exchange(&addr, &http_post_request("/mcp", state_body));
    assert_eq!(state.0, 200);
    assert!(state.2.contains("\"body_count\":1"), "{}", state.2);

    let get = http_exchange(
        &addr,
        "GET /mcp HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
    );
    assert_eq!(get.0, 405);
    assert!(header_value(&get.1, "allow").unwrap_or("").contains("POST"));

    let delete = http_exchange(
        &addr,
        "DELETE /mcp HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
    );
    assert_eq!(delete.0, 204);
    let after_delete = http_exchange(&addr, &http_post_request("/mcp", state_body));
    assert!(
        after_delete.2.contains("\"body_count\":0"),
        "{}",
        after_delete.2
    );

    let wrong_path = http_exchange(&addr, &http_post_request("/other", state_body));
    assert_eq!(wrong_path.0, http::STATUS_NOT_FOUND);
    let bad_ctype = http_exchange(
        &addr,
        &format!(
            "POST /mcp HTTP/1.1\r\nHost: x\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            state_body.len(),
            state_body
        ),
    );
    assert_eq!(bad_ctype.0, 415);
}

fn send_client_frame(stream: &mut TcpStream, opcode: u8, payload: &[u8]) {
    let mask = [0x12u8, 0x34, 0x56, 0x78];
    let mut frame = Vec::new();
    frame.push(0x80 | opcode);
    let len = payload.len();
    if len <= 125 {
        frame.push(0x80 | len as u8);
    } else if len <= 0xffff {
        frame.push(0x80 | 126);
        frame.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        frame.push(0x80 | 127);
        frame.extend_from_slice(&(len as u64).to_be_bytes());
    }
    frame.extend_from_slice(&mask);
    frame.extend(payload.iter().enumerate().map(|(i, b)| b ^ mask[i % 4]));
    stream.write_all(&frame).must("write ws frame");
    stream.flush().ok();
}

fn read_server_frame(stream: &mut TcpStream) -> (u8, Vec<u8>) {
    let mut head = [0u8; 2];
    stream.read_exact(&mut head).must("ws head");
    assert_eq!(head[0] & 0x80, 0x80, "server frame should be FIN");
    let opcode = head[0] & 0x0f;
    assert_eq!(head[1] & 0x80, 0, "server frame must not be masked");
    let len = match head[1] & 0x7f {
        126 => {
            let mut b = [0u8; 2];
            stream.read_exact(&mut b).must("ws ext16");
            u16::from_be_bytes(b) as usize
        }
        127 => {
            let mut b = [0u8; 8];
            stream.read_exact(&mut b).must("ws ext64");
            u64::from_be_bytes(b) as usize
        }
        n => n as usize,
    };
    let mut payload = vec![0u8; len];
    stream.read_exact(&mut payload).must("ws payload");
    (opcode, payload)
}

fn read_http_head(stream: &mut TcpStream) -> String {
    let mut data = Vec::new();
    let mut byte = [0u8; 1];
    while !data.ends_with(b"\r\n\r\n") {
        stream.read_exact(&mut byte).must("ws handshake byte");
        data.push(byte[0]);
        assert!(data.len() < 64 * 1024, "handshake too large");
    }
    String::from_utf8(data).must("handshake utf8")
}

#[test]
fn websocket_handshake_frames_ping_and_close() {
    let listener = TcpListener::bind("127.0.0.1:0").must("bind ws");
    let addr = listener.local_addr().must("value").to_string();
    thread::spawn(move || {
        if let Err(err) = ws::serve_ws_listener(listener) {
            eprintln!("ws test server: {err}");
        }
    });
    let mut stream = TcpStream::connect(&addr).must("connect ws");
    stream.set_read_timeout(Some(Duration::from_secs(10))).ok();
    let handshake = concat!(
        "GET / HTTP/1.1\r\nHost: 127.0.0.1\r\nUpgrade: websocket\r\n",
        "Connection: keep-alive, Upgrade\r\n",
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n",
        "Sec-WebSocket-Version: 13\r\n\r\n"
    );
    stream
        .write_all(handshake.as_bytes())
        .must("write handshake");
    let head = read_http_head(&mut stream);
    assert!(head.starts_with("HTTP/1.1 101"), "handshake: {head}");
    assert!(
        head.contains("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo="),
        "handshake: {head}"
    );

    let init = "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-03-26\"}}";
    send_client_frame(&mut stream, 0x1, init.as_bytes());
    let (opcode, payload) = read_server_frame(&mut stream);
    assert_eq!(opcode, 0x1);
    let parsed = Json::parse(std::str::from_utf8(&payload).must("value")).must("value");
    assert_eq!(
        parsed
            .get("result")
            .and_then(|r| r.get("protocolVersion"))
            .and_then(Json::as_str),
        Some("2025-03-26")
    );

    send_client_frame(&mut stream, 0x9, b"hi");
    let (opcode, payload) = read_server_frame(&mut stream);
    assert_eq!(opcode, 0xA);
    assert_eq!(payload, b"hi");

    send_client_frame(&mut stream, 0x8, &1000u16.to_be_bytes());
    let (opcode, payload) = read_server_frame(&mut stream);
    assert_eq!(opcode, 0x8);
    assert_eq!(payload, &1000u16.to_be_bytes());
}

fn tcp_line_request(stream: &mut TcpStream, line: &str) {
    stream.write_all(line.as_bytes()).must("tcp write");
    stream.write_all(b"\n").must("tcp newline");
    stream.flush().ok();
}

fn tcp_read_line(reader: &mut std::io::BufReader<TcpStream>) -> String {
    let mut line = String::new();
    reader.read_line(&mut line).must("tcp read line");
    line
}

#[test]
fn tcp_transport_shares_session_across_connections() {
    let listener = TcpListener::bind("127.0.0.1:0").must("bind tcp");
    let addr = listener.local_addr().must("value").to_string();
    thread::spawn(move || {
        if let Err(err) = tcp::serve_tcp_listener(listener) {
            eprintln!("tcp test server: {err}");
        }
    });
    let mut conn1 = TcpStream::connect(&addr).must("connect tcp1");
    let mut reader1 = std::io::BufReader::new(conn1.try_clone().must("value"));
    let create = concat!(
        "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",",
        "\"params\":{\"name\":\"world_create\",\"arguments\":{\"bodies\":[",
        "{\"kind\":\"static\",\"shape\":{\"type\":\"sphere\",\"radius\":1}}]}}}"
    );
    tcp_line_request(&mut conn1, create);
    let resp1 = Json::parse(&tcp_read_line(&mut reader1)).must("value");
    assert_eq!(resp1.get("id").and_then(Json::as_u64), Some(1));
    tcp_line_request(
        &mut conn1,
        "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}",
    );
    tcp_line_request(
        &mut conn1,
        "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"ping\"}",
    );
    let ping = Json::parse(&tcp_read_line(&mut reader1)).must("value");
    assert_eq!(ping.get("id").and_then(Json::as_u64), Some(2));

    let mut conn2 = TcpStream::connect(&addr).must("connect tcp2");
    let mut reader2 = std::io::BufReader::new(conn2.try_clone().must("value"));
    let state = "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"world_state\",\"arguments\":{}}}";
    tcp_line_request(&mut conn2, state);
    let resp2 = Json::parse(&tcp_read_line(&mut reader2)).must("value");
    let body_count = resp2
        .get("result")
        .and_then(|r| r.get("structuredContent"))
        .and_then(|s| s.get("body_count"))
        .and_then(Json::as_u64);
    assert_eq!(body_count, Some(1));
}

#[test]
fn binary_help_and_unknown_transport() {
    let exe = env!("CARGO_BIN_EXE_vxl-phys-mcp");
    let help = std::process::Command::new(exe)
        .arg("--help")
        .output()
        .must("run help");
    assert!(help.status.success());
    let stdout = String::from_utf8_lossy(&help.stdout);
    assert!(stdout.contains("stdio|http|ws|tcp"));
    let bad = std::process::Command::new(exe)
        .args(["--transport", "grpc"])
        .output()
        .must("run bad transport");
    assert!(!bad.status.success());
    assert!(String::from_utf8_lossy(&bad.stderr).contains("unknown transport"));
}
