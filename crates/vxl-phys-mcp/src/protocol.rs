//! MCP / JSON-RPC 2.0 协议核心：与传输层解耦，任何读写通道都可驱动 `handle_message`。

use crate::game::GameSession;
use crate::guide::GUIDE;
use crate::json::Json;
use crate::tools;

/// JSON-RPC 错误（协议级；工具执行失败走 `result.isError` 而不是这里）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RpcError {
    pub code: i64,
    pub message: String,
}

impl RpcError {
    pub fn new(code: i64, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    pub fn parse_error(message: impl Into<String>) -> Self {
        Self::new(-32700, message)
    }

    pub fn invalid_request(message: impl Into<String>) -> Self {
        Self::new(-32600, message)
    }

    pub fn method_not_found(method: &str) -> Self {
        Self::new(-32601, format!("Method not found: {method}"))
    }

    pub fn invalid_params(message: impl Into<String>) -> Self {
        Self::new(-32602, message)
    }

    pub fn internal(message: impl Into<String>) -> Self {
        Self::new(-32603, message)
    }
}

const SUPPORTED_VERSIONS: [&str; 3] = ["2024-11-05", "2025-03-26", "2025-06-18"];
const LATEST_VERSION: &str = "2025-06-18";

/// MCP 服务器状态：一个会话 + 一个真实物理世界。
pub struct McpServer {
    session: GameSession,
}

impl Default for McpServer {
    fn default() -> Self {
        Self::new(GameSession::new())
    }
}

impl McpServer {
    pub fn new(session: GameSession) -> Self {
        Self { session }
    }

    pub fn session(&self) -> &GameSession {
        &self.session
    }

    pub fn session_mut(&mut self) -> &mut GameSession {
        &mut self.session
    }

    /// 处理一条 JSON-RPC 消息；返回 `Some(响应文本)` 或 `None`（通知无需回复）。
    pub fn handle_message(&mut self, text: &str) -> Option<String> {
        let message = match Json::parse(text) {
            Ok(v) => v,
            Err(err) => {
                return Some(error_response(
                    Json::Null,
                    RpcError::parse_error(format!("Parse error: {err}")),
                ))
            }
        };
        let Some(_) = message.as_object() else {
            return Some(error_response(
                Json::Null,
                RpcError::invalid_request("Request must be a JSON object"),
            ));
        };
        let id = message.get("id").cloned();
        let Some(method) = message.get("method").and_then(Json::as_str) else {
            return Some(error_response(
                id.unwrap_or(Json::Null),
                RpcError::invalid_request("Request missing string method"),
            ));
        };
        if message.get("jsonrpc").and_then(Json::as_str) != Some("2.0") {
            return Some(error_response(
                id.unwrap_or(Json::Null),
                RpcError::invalid_request("jsonrpc must be \"2.0\""),
            ));
        }
        let params = message
            .get("params")
            .cloned()
            .unwrap_or_else(Json::obj_empty);
        let result = self.dispatch(method, &params);
        let Some(id) = id else {
            // 通知（notifications/initialized 等）绝不回包。
            return None;
        };
        match result {
            Ok(value) => Some(
                Json::object(vec![
                    ("jsonrpc", Json::text("2.0")),
                    ("id", id),
                    ("result", value),
                ])
                .stringify(),
            ),
            Err(err) => Some(error_response(id, err)),
        }
    }

    fn dispatch(&mut self, method: &str, params: &Json) -> Result<Json, RpcError> {
        match method {
            "initialize" => Ok(self.initialize_result(params)),
            "ping" => Ok(Json::obj_empty()),
            "tools/list" => Ok(tools::list_result()),
            "tools/call" => tools::call(&mut self.session, params),
            "resources/list" => Ok(resources_list()),
            "resources/templates/list" => Ok(resources_templates_list()),
            "resources/read" => self.resources_read(params),
            "notifications/initialized" | "notifications/cancelled" => Ok(Json::obj_empty()),
            other => Err(RpcError::method_not_found(other)),
        }
    }

    fn initialize_result(&self, params: &Json) -> Json {
        let requested = params
            .get("protocolVersion")
            .and_then(Json::as_str)
            .unwrap_or(LATEST_VERSION);
        let version = if SUPPORTED_VERSIONS.contains(&requested) {
            requested
        } else {
            LATEST_VERSION
        };
        Json::object(vec![
            ("protocolVersion", Json::text(version)),
            (
                "capabilities",
                Json::object(vec![
                    (
                        "tools",
                        Json::object(vec![("listChanged", Json::boolean(false))]),
                    ),
                    (
                        "resources",
                        Json::object(vec![
                            ("subscribe", Json::boolean(false)),
                            ("listChanged", Json::boolean(false)),
                        ]),
                    ),
                ]),
            ),
            (
                "serverInfo",
                Json::object(vec![
                    ("name", Json::text("vxl-phys-mcp")),
                    ("version", Json::text(env!("CARGO_PKG_VERSION"))),
                ]),
            ),
            (
                "instructions",
                Json::text("BSHSQ 真实物理世界操控服务器。先调用 world_create 或直接 body_spawn 建场景；world_step 推进；world_state 读取状态。所有工具都驱动真实物理管线，无简化模式。"),
            ),
        ])
    }

    fn resources_read(&mut self, params: &Json) -> Result<Json, RpcError> {
        let uri = params
            .get("uri")
            .and_then(Json::as_str)
            .ok_or_else(|| RpcError::invalid_params("resources/read requires string `uri`"))?;
        let found = match read_static_resource(&mut self.session, uri)? {
            Some(value) => Some(value),
            None => read_template_resource(&self.session, uri)?,
        };
        let Some((mime, text)) = found else {
            return Err(RpcError::invalid_params(format!("Unknown resource: {uri}")));
        };
        Ok(Json::object(vec![(
            "contents",
            Json::array(vec![Json::object(vec![
                ("uri", Json::text(uri)),
                ("mimeType", Json::text(mime)),
                ("text", Json::text(text)),
            ])]),
        )]))
    }
}

type ResourcePayload = Option<(&'static str, String)>;

fn read_static_resource(session: &mut GameSession, uri: &str) -> Result<ResourcePayload, RpcError> {
    let payload = if uri == "vxl://guide" {
        Some(("text/markdown", GUIDE.to_string()))
    } else if uri == "vxl://engine/info" {
        Some(("application/json", tools::engine_info().stringify()))
    } else if uri == "vxl://world/state" {
        let state = session.state(None).map_err(RpcError::internal)?;
        Some(("application/json", state.stringify()))
    } else if uri == "vxl://world/contacts" {
        let contacts = crate::authoring::tool_contacts(session.world(), &Json::obj_empty())
            .map_err(RpcError::internal)?;
        Some(("application/json", contacts.stringify()))
    } else {
        None
    };
    Ok(payload)
}

fn read_template_resource(session: &GameSession, uri: &str) -> Result<ResourcePayload, RpcError> {
    if let Some(rest) = uri.strip_prefix("vxl://world/body/") {
        let id = parse_uri_id(rest, "body")?;
        let body = session.body(id).map_err(RpcError::invalid_params)?;
        return Ok(Some(("application/json", body.stringify())));
    }
    if let Some(rest) = uri.strip_prefix("vxl://world/snapshot/") {
        let id = parse_uri_id(rest, "snapshot")?;
        let snapshot =
            crate::export::snapshot_resource_json(session, id).map_err(RpcError::invalid_params)?;
        return Ok(Some(("application/json", snapshot.stringify())));
    }
    Ok(None)
}

fn parse_uri_id(raw: &str, kind: &str) -> Result<u64, RpcError> {
    if raw.is_empty() || !raw.chars().all(|c| c.is_ascii_digit()) {
        return Err(RpcError::invalid_params(format!(
            "invalid {kind} id in resource URI: {raw}"
        )));
    }
    raw.parse::<u64>()
        .map_err(|_| RpcError::invalid_params(format!("invalid {kind} id in resource URI: {raw}")))
}

pub(crate) fn resource_templates() -> Vec<Json> {
    vec![
        Json::object(vec![
            ("uriTemplate", Json::text("vxl://world/body/{id}")),
            ("name", Json::text("单体实时状态")),
            (
                "description",
                Json::text("按体 id 读取该体的位姿、速度、唤醒与材质状态 JSON"),
            ),
            ("mimeType", Json::text("application/json")),
        ]),
        Json::object(vec![
            ("uriTemplate", Json::text("vxl://world/snapshot/{id}")),
            ("name", Json::text("快照完整内容")),
            (
                "description",
                Json::text("按 snapshot_id 读取完整导出格式快照 JSON，可直接用于 world_import"),
            ),
            ("mimeType", Json::text("application/json")),
        ]),
        Json::object(vec![
            ("uriTemplate", Json::text("vxl://world/contacts")),
            ("name", Json::text("当前接触流形")),
            (
                "description",
                Json::text("读取上一 tick 全部真实接触流形（法线/接触点/深度/特征 ID）"),
            ),
            ("mimeType", Json::text("application/json")),
        ]),
    ]
}

fn resources_templates_list() -> Json {
    Json::object(vec![(
        "resourceTemplates",
        Json::array(resource_templates()),
    )])
}

fn resources_list() -> Json {
    Json::object(vec![(
        "resources",
        Json::array(vec![
            Json::object(vec![
                ("uri", Json::text("vxl://guide")),
                ("name", Json::text("BSHSQ MCP 操作指南")),
                (
                    "description",
                    Json::text("工具用法、坐标/单位、确定性约定与完整最小示例"),
                ),
                ("mimeType", Json::text("text/markdown")),
            ]),
            Json::object(vec![
                ("uri", Json::text("vxl://world/state")),
                ("name", Json::text("当前世界状态")),
                (
                    "description",
                    Json::text("实时读取当前物理世界的 JSON 状态"),
                ),
                ("mimeType", Json::text("application/json")),
            ]),
            Json::object(vec![
                ("uri", Json::text("vxl://engine/info")),
                ("name", Json::text("引擎能力与协议说明")),
                (
                    "description",
                    Json::text("引擎版本、物理真实性约定、支持协议与工具清单"),
                ),
                ("mimeType", Json::text("application/json")),
            ]),
        ]),
    )])
}

fn error_response(id: Json, err: RpcError) -> String {
    Json::object(vec![
        ("jsonrpc", Json::text("2.0")),
        ("id", id),
        (
            "error",
            Json::object(vec![
                ("code", Json::int(err.code)),
                ("message", Json::text(err.message)),
            ]),
        ),
    ])
    .stringify()
}
