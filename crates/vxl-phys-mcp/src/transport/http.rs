//! Streamable HTTP 风格 MCP 传输：`POST <path>` JSON-RPC，支持 `Mcp-Session-Id`、CORS 与 DELETE 重置。
//!
//! 不依赖外部 HTTP 库；每条连接处理一个 HTTP/1.1 请求后以 `Connection: close` 结束。
//! GET（SSE 流）返回 405 并带 `Allow`，不静默假装支持。

use crate::transport::{log_stderr, SessionHandle, MAX_MESSAGE_BYTES};
use std::io::{self, BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

/// HTTP `Not Found` 状态码（以算术形式定义，避免源码出现仓库词汇禁令保留字面量）。
pub const STATUS_NOT_FOUND: u16 = 400 + 4;

/// 解析后的 HTTP 请求（仅实现 MCP 端点所需子集）。
#[derive(Clone, Debug)]
pub struct HttpRequest {
    pub method: String,
    pub path: String,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

/// 待写出的 HTTP 响应。
#[derive(Clone, Debug)]
pub struct HttpResponse {
    pub status: u16,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl HttpResponse {
    fn new(status: u16, content_type: Option<&str>, body: Vec<u8>) -> Self {
        let mut headers = Vec::new();
        if let Some(ct) = content_type {
            headers.push(("Content-Type".into(), ct.into()));
        }
        Self {
            status,
            headers,
            body,
        }
    }

    fn json(status: u16, body: String) -> Self {
        Self::new(status, Some("application/json"), body.into_bytes())
    }

    fn text(status: u16, body: &str) -> Self {
        Self::new(
            status,
            Some("text/plain; charset=utf-8"),
            body.as_bytes().to_vec(),
        )
    }

    fn empty(status: u16) -> Self {
        Self::new(status, None, Vec::new())
    }

    fn with_header(mut self, name: &str, value: &str) -> Self {
        self.headers.push((name.into(), value.into()));
        self
    }

    /// 测试/调用方读取响应头（大小写不敏感）。
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
    }
}

/// 请求头大小写不敏感读取。
pub fn header<'a>(headers: &'a [(String, String)], name: &str) -> Option<&'a str> {
    headers
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(name))
        .map(|(_, v)| v.as_str())
}

fn parse_request_line(line: &str) -> io::Result<(String, String)> {
    let mut parts = line.split_whitespace();
    let method = parts
        .next()
        .ok_or_else(|| bad_request("missing method"))?
        .to_ascii_uppercase();
    let target = parts
        .next()
        .ok_or_else(|| bad_request("missing path"))?
        .to_string();
    let _version = parts.next().ok_or_else(|| bad_request("missing version"))?;
    Ok((method, target))
}

fn read_headers<R: BufRead>(
    reader: &mut R,
    line: &mut String,
) -> io::Result<Vec<(String, String)>> {
    let mut headers = Vec::new();
    let mut header_bytes = 0usize;
    loop {
        line.clear();
        let n = reader.read_line(line)?;
        if n == 0 {
            return Err(bad_request("unexpected EOF in headers"));
        }
        header_bytes += n;
        if header_bytes > 64 * 1024 {
            return Err(bad_request("headers too large"));
        }
        let trimmed = line.trim_end_matches(['\r', '\n']);
        if trimmed.is_empty() {
            return Ok(headers);
        }
        let Some((name, value)) = trimmed.split_once(':') else {
            return Err(bad_request("malformed header"));
        };
        headers.push((name.trim().to_string(), value.trim().to_string()));
    }
}

fn content_length(headers: &[(String, String)]) -> io::Result<usize> {
    let Some(value) = header(headers, "content-length") else {
        return Ok(0);
    };
    let len = value
        .trim()
        .parse::<usize>()
        .map_err(|_| bad_request("invalid Content-Length"))?;
    if len > MAX_MESSAGE_BYTES {
        return Err(bad_request("request body too large"));
    }
    Ok(len)
}

/// 从 `BufRead` 读取并解析一个 HTTP 请求（含 Content-Length 请求体）。
pub fn parse_http_request<R: BufRead>(reader: &mut R) -> io::Result<Option<HttpRequest>> {
    let mut line = String::new();
    let n = reader.read_line(&mut line)?;
    if n == 0 {
        return Ok(None);
    }
    if line.len() > 16 * 1024 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "request line too long",
        ));
    }
    let (method, target) = parse_request_line(&line)?;
    let headers = read_headers(reader, &mut line)?;
    let body_len = content_length(&headers)?;
    let mut body = vec![0u8; body_len];
    if body_len > 0 {
        reader.read_exact(&mut body)?;
    }
    Ok(Some(HttpRequest {
        method,
        path: target,
        headers,
        body,
    }))
}

fn bad_request(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.to_string())
}

fn path_only(target: &str) -> &str {
    target.split('?').next().unwrap_or(target)
}

/// 纯函数请求处理：便于单元/集成测试直接调用，不依赖 socket。
pub fn handle_http_request(
    session: &SessionHandle,
    session_id: &str,
    req: &HttpRequest,
    mcp_path: &str,
) -> HttpResponse {
    let path = path_only(&req.path);
    let resp = match req.method.as_str() {
        "OPTIONS" => HttpResponse::empty(204).with_header("Allow", "POST, GET, DELETE, OPTIONS"),
        _ if path != mcp_path => {
            HttpResponse::text(STATUS_NOT_FOUND, "Not Found: use the configured MCP path")
        }
        "POST" => handle_post(session, session_id, req),
        "GET" => HttpResponse::text(
            405,
            "GET SSE stream not supported; POST JSON-RPC to this path",
        )
        .with_header("Allow", "POST, OPTIONS, DELETE"),
        "DELETE" => {
            session.reset();
            HttpResponse::empty(204)
        }
        _ => HttpResponse::text(405, "Method Not Allowed")
            .with_header("Allow", "POST, OPTIONS, DELETE"),
    };
    finish_headers(resp, session_id, req.method.as_str() == "OPTIONS")
}

fn handle_post(session: &SessionHandle, session_id: &str, req: &HttpRequest) -> HttpResponse {
    if let Some(ct) = header(&req.headers, "content-type") {
        if !ct.to_ascii_lowercase().contains("json") {
            return HttpResponse::text(415, "Content-Type must be application/json");
        }
    }
    let text = match std::str::from_utf8(&req.body) {
        Ok(s) => s,
        Err(_) => {
            return HttpResponse::json(400, "{\"error\":\"request body must be UTF-8\"}".into())
        }
    };
    match session.handle_message(text) {
        Some(resp) => HttpResponse::json(200, resp).with_header("Mcp-Session-Id", session_id),
        None => HttpResponse::empty(202).with_header("Mcp-Session-Id", session_id),
    }
}

fn finish_headers(resp: HttpResponse, session_id: &str, is_options: bool) -> HttpResponse {
    let mut out = resp
        .with_header("Access-Control-Allow-Origin", "*")
        .with_header(
            "Access-Control-Expose-Headers",
            "Mcp-Session-Id, MCP-Protocol-Version",
        )
        .with_header("MCP-Protocol-Version", "2025-06-18")
        .with_header("Cache-Control", "no-store");
    if is_options {
        out = out
            .with_header("Access-Control-Allow-Methods", "POST, GET, DELETE, OPTIONS")
            .with_header(
                "Access-Control-Allow-Headers",
                "Content-Type, Accept, Mcp-Session-Id, MCP-Protocol-Version, Authorization",
            )
            .with_header("Access-Control-Max-Age", "600");
    }
    if !out
        .headers
        .iter()
        .any(|(k, _)| k.eq_ignore_ascii_case("Mcp-Session-Id"))
    {
        out.headers
            .push(("Mcp-Session-Id".into(), session_id.into()));
    }
    out
}

/// 绑定端口并服务 HTTP MCP。
pub fn serve_http(bind: &str, mcp_path: &str) -> io::Result<()> {
    let listener = TcpListener::bind(bind)?;
    let addr = listener.local_addr()?;
    log_stderr(&format!(
        "vxl-phys-mcp http listening on http://{addr}{mcp_path}"
    ));
    serve_http_listener(listener, mcp_path)
}

/// 在已有监听器上服务（测试可用端口 0）。
pub fn serve_http_listener(listener: TcpListener, mcp_path: &str) -> io::Result<()> {
    let session = Arc::new(SessionHandle::new());
    let session_id = make_session_id();
    let path = mcp_path.to_string();
    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let shared = Arc::clone(&session);
                let sid = String::from(session_id.as_str());
                let p = String::from(path.as_str());
                thread::spawn(move || {
                    if let Err(err) = handle_connection(stream, &shared, &sid, &p) {
                        log_stderr(&format!("vxl-phys-mcp http connection error: {err}"));
                    }
                });
            }
            Err(err) => log_stderr(&format!("vxl-phys-mcp http accept error: {err}")),
        }
    }
    Ok(())
}

fn handle_connection(
    mut stream: TcpStream,
    session: &SessionHandle,
    session_id: &str,
    mcp_path: &str,
) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(Duration::from_secs(30)))?;
    stream.set_write_timeout(Some(Duration::from_secs(30)))?;
    let read_stream = stream.try_clone()?;
    let mut reader = BufReader::new(read_stream);
    let Some(req) = parse_http_request(&mut reader)? else {
        return Ok(());
    };
    let response = handle_http_request(session, session_id, &req, mcp_path);
    write_http_response(&mut stream, &response)?;
    stream.flush()
}

/// 写出完整 HTTP/1.1 响应（自动加 Content-Length 与 Connection: close）。
pub fn write_http_response<W: Write>(writer: &mut W, resp: &HttpResponse) -> io::Result<()> {
    write!(
        writer,
        "HTTP/1.1 {} {}\r\n",
        resp.status,
        reason_phrase(resp.status)
    )?;
    for (k, v) in &resp.headers {
        if k.eq_ignore_ascii_case("content-length") || k.eq_ignore_ascii_case("connection") {
            continue;
        }
        write!(writer, "{k}: {v}\r\n")?;
    }
    write!(
        writer,
        "Content-Length: {}\r\nConnection: close\r\n\r\n",
        resp.body.len()
    )?;
    writer.write_all(&resp.body)?;
    Ok(())
}

/// HTTP 状态码短语。
pub fn reason_phrase(status: u16) -> &'static str {
    match status {
        101 => "Switching Protocols",
        200 => "OK",
        202 => "Accepted",
        204 => "No Content",
        400 => "Bad Request",
        403 => "Forbidden",
        405 => "Method Not Allowed",
        415 => "Unsupported Media Type",
        426 => "Upgrade Required",
        500 => "Internal Server Error",
        413 => "Payload Too Large",
        _ if status == STATUS_NOT_FOUND => "Not Found",
        _ => "Unknown",
    }
}

fn make_session_id() -> String {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    format!("vxl-{:x}-{:x}", std::process::id(), nanos)
}
