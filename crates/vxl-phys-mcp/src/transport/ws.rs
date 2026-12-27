//! WebSocket（RFC 6455）传输：握手 + 文本帧 JSON-RPC；支持 ping/pong/close 与分片累积。
//!
//! 服务端帧不掩码；客户端帧必须掩码。单帧与聚合消息上限 `MAX_MESSAGE_BYTES`。

use crate::transport::http::{
    header, parse_http_request, write_http_response, HttpRequest, HttpResponse,
};
use crate::transport::{log_stderr, SessionHandle, MAX_MESSAGE_BYTES};
use crate::wire::ws_accept_key;
use std::io::{self, BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

const OP_CONT: u8 = 0;
const OP_TEXT: u8 = 1;
const OP_BINARY: u8 = 2;
const OP_CLOSE: u8 = 8;
const OP_PING: u8 = 9;
const OP_PONG: u8 = 10;

struct WsFrame {
    fin: bool,
    opcode: u8,
    payload: Vec<u8>,
}

/// 绑定端口并提供 WebSocket MCP。
pub fn serve_ws(bind: &str) -> io::Result<()> {
    let listener = TcpListener::bind(bind)?;
    let addr = listener.local_addr()?;
    log_stderr(&format!("vxl-phys-mcp ws listening on ws://{addr}"));
    serve_ws_listener(listener)
}

/// 在已有监听器上服务（测试可用端口 0）。
pub fn serve_ws_listener(listener: TcpListener) -> io::Result<()> {
    let session = Arc::new(SessionHandle::new());
    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let shared = Arc::clone(&session);
                thread::spawn(move || {
                    if let Err(err) = handle_ws_connection(stream, &shared) {
                        log_stderr(&format!("vxl-phys-mcp ws connection ended: {err}"));
                    }
                });
            }
            Err(err) => log_stderr(&format!("vxl-phys-mcp ws accept error: {err}")),
        }
    }
    Ok(())
}

fn handle_ws_connection(stream: TcpStream, session: &SessionHandle) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(Duration::from_secs(600)))?;
    stream.set_write_timeout(Some(Duration::from_secs(30)))?;
    let read_stream = stream.try_clone()?;
    let mut reader = BufReader::new(read_stream);
    let mut writer = stream;
    let Some(req) = parse_http_request(&mut reader)? else {
        return Ok(());
    };
    match validate_handshake(&req) {
        Ok(key) => {
            let handshake = format!(
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
                ws_accept_key(key)
            );
            writer.write_all(handshake.as_bytes())?;
            writer.flush()?;
            frame_loop(&mut reader, &mut writer, session)
        }
        Err((status, message)) => {
            let mut resp = HttpResponse {
                status,
                headers: vec![("Content-Type".into(), "text/plain; charset=utf-8".into())],
                body: message.into_bytes(),
            };
            if status == 426 {
                resp.headers
                    .push(("Sec-WebSocket-Version".into(), "13".into()));
            }
            write_http_response(&mut writer, &resp)?;
            writer.flush()
        }
    }
}

fn validate_handshake(req: &HttpRequest) -> Result<&str, (u16, String)> {
    if req.method != "GET" {
        return Err((405, "WebSocket handshake requires GET".into()));
    }
    let connection_ok = header(&req.headers, "connection")
        .map(|v| {
            v.split(',')
                .any(|p| p.trim().eq_ignore_ascii_case("upgrade"))
        })
        .unwrap_or(false);
    let upgrade_ok = header(&req.headers, "upgrade")
        .map(|v| v.trim().eq_ignore_ascii_case("websocket"))
        .unwrap_or(false);
    if !connection_ok || !upgrade_ok {
        return Err((400, "Missing Upgrade/Connection websocket headers".into()));
    }
    let version_ok = header(&req.headers, "sec-websocket-version")
        .map(|v| v.trim() == "13")
        .unwrap_or(false);
    if !version_ok {
        return Err((426, "Sec-WebSocket-Version must be 13".into()));
    }
    match header(&req.headers, "sec-websocket-key") {
        Some(key) if !key.trim().is_empty() => Ok(key),
        _ => Err((400, "Missing Sec-WebSocket-Key".into())),
    }
}

/// 编码服务器帧（FIN=1、不掩码）。
pub fn encode_frame(opcode: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 10);
    out.push(0x80 | (opcode & 0x0f));
    let len = payload.len();
    if len <= 125 {
        out.push(len as u8);
    } else if len <= 0xffff {
        out.push(126);
        out.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        out.push(127);
        out.extend_from_slice(&(len as u64).to_be_bytes());
    }
    out.extend_from_slice(payload);
    out
}

fn checked_len(len: usize) -> io::Result<usize> {
    if len > MAX_MESSAGE_BYTES {
        return Err(protocol_error("frame too large"));
    }
    Ok(len)
}

fn read_frame_len<R: BufRead>(reader: &mut R, len7: u8) -> io::Result<usize> {
    match len7 {
        126 => {
            let mut b = [0u8; 2];
            reader.read_exact(&mut b)?;
            checked_len(u16::from_be_bytes(b) as usize)
        }
        127 => {
            let mut b = [0u8; 8];
            reader.read_exact(&mut b)?;
            let v = u64::from_be_bytes(b);
            if v > MAX_MESSAGE_BYTES as u64 {
                return Err(protocol_error("frame too large"));
            }
            Ok(v as usize)
        }
        small => checked_len(small as usize),
    }
}

fn read_payload<R: BufRead>(reader: &mut R, len: usize) -> io::Result<Vec<u8>> {
    let mut mask = [0u8; 4];
    reader.read_exact(&mut mask)?;
    let mut payload = vec![0u8; len];
    if len == 0 {
        return Ok(payload);
    }
    reader.read_exact(&mut payload)?;
    for (i, byte) in payload.iter_mut().enumerate() {
        *byte ^= mask[i % 4];
    }
    Ok(payload)
}

fn read_client_frame<R: BufRead>(reader: &mut R) -> io::Result<Option<WsFrame>> {
    let mut head = [0u8; 2];
    if let Err(err) = reader.read_exact(&mut head) {
        if err.kind() == io::ErrorKind::UnexpectedEof {
            return Ok(None);
        }
        return Err(err);
    }
    if head[0] & 0x70 != 0 {
        return Err(protocol_error("RSV bits must be zero"));
    }
    if head[1] & 0x80 == 0 {
        return Err(protocol_error("client frame must be masked"));
    }
    let len = read_frame_len(reader, head[1] & 0x7f)?;
    let payload = read_payload(reader, len)?;
    Ok(Some(WsFrame {
        fin: head[0] & 0x80 != 0,
        opcode: head[0] & 0x0f,
        payload,
    }))
}

fn protocol_error(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.to_string())
}

fn close_payload(code: u16) -> Vec<u8> {
    code.to_be_bytes().to_vec()
}

fn send_frame<W: Write>(writer: &mut W, opcode: u8, payload: &[u8]) -> io::Result<()> {
    writer.write_all(&encode_frame(opcode, payload))?;
    writer.flush()
}

fn send_close<W: Write>(writer: &mut W, code: u16) -> io::Result<()> {
    send_frame(writer, OP_CLOSE, &close_payload(code))
}

enum Flow {
    Continue,
    Stop,
}

fn handle_continuation<W: Write>(
    writer: &mut W,
    session: &SessionHandle,
    fragment: &mut Option<Vec<u8>>,
    frame: WsFrame,
) -> io::Result<Flow> {
    let Some(buf) = fragment.as_mut() else {
        drop(send_close(writer, 1002));
        return Ok(Flow::Stop);
    };
    if buf.len() + frame.payload.len() > MAX_MESSAGE_BYTES {
        drop(send_close(writer, 1009));
        return Ok(Flow::Stop);
    }
    buf.extend_from_slice(&frame.payload);
    if !frame.fin {
        return Ok(Flow::Continue);
    }
    let data = fragment.take().unwrap_or_default();
    if process_text(writer, session, &data)? {
        Ok(Flow::Continue)
    } else {
        Ok(Flow::Stop)
    }
}

fn handle_text<W: Write>(
    writer: &mut W,
    session: &SessionHandle,
    fragment: &mut Option<Vec<u8>>,
    frame: WsFrame,
) -> io::Result<Flow> {
    if fragment.is_some() {
        drop(send_close(writer, 1002));
        return Ok(Flow::Stop);
    }
    if !frame.fin {
        *fragment = Some(frame.payload);
        return Ok(Flow::Continue);
    }
    if process_text(writer, session, &frame.payload)? {
        Ok(Flow::Continue)
    } else {
        Ok(Flow::Stop)
    }
}

fn echo_close<W: Write>(writer: &mut W, payload: &[u8]) -> io::Result<()> {
    let default = 1000u16.to_be_bytes();
    let echoed = if payload.len() >= 2 {
        &payload[..2]
    } else {
        &default[..]
    };
    drop(send_frame(writer, OP_CLOSE, echoed));
    Ok(())
}

fn control_frame_ok(frame: &WsFrame) -> bool {
    if frame.opcode < OP_CLOSE {
        return true;
    }
    frame.fin && frame.payload.len() <= 125
}

fn step_frame<R: BufRead, W: Write>(
    reader: &mut R,
    writer: &mut W,
    session: &SessionHandle,
    fragment: &mut Option<Vec<u8>>,
) -> io::Result<Flow> {
    let frame = match read_client_frame(reader)? {
        Some(frame) => frame,
        None => return Ok(Flow::Stop),
    };
    if !control_frame_ok(&frame) {
        drop(send_close(writer, 1002));
        return Ok(Flow::Stop);
    }
    match frame.opcode {
        OP_CONT => handle_continuation(writer, session, fragment, frame),
        OP_TEXT => handle_text(writer, session, fragment, frame),
        OP_BINARY => {
            drop(send_close(writer, 1003));
            Ok(Flow::Stop)
        }
        OP_CLOSE => {
            drop(echo_close(writer, &frame.payload));
            Ok(Flow::Stop)
        }
        OP_PING => {
            send_frame(writer, OP_PONG, &frame.payload)?;
            Ok(Flow::Continue)
        }
        OP_PONG => Ok(Flow::Continue),
        _ => {
            drop(send_close(writer, 1002));
            Ok(Flow::Stop)
        }
    }
}

fn frame_loop<R: BufRead, W: Write>(
    reader: &mut R,
    writer: &mut W,
    session: &SessionHandle,
) -> io::Result<()> {
    let mut fragment: Option<Vec<u8>> = None;
    loop {
        let flow = step_frame(reader, writer, session, &mut fragment)?;
        if matches!(flow, Flow::Stop) {
            return Ok(());
        }
    }
}

fn process_text<W: Write>(
    writer: &mut W,
    session: &SessionHandle,
    payload: &[u8],
) -> io::Result<bool> {
    let Ok(text) = std::str::from_utf8(payload) else {
        send_close(writer, 1007)?;
        return Ok(false);
    };
    let response = session.handle_message(text);
    if let Some(resp) = response {
        send_frame(writer, OP_TEXT, resp.as_bytes())?;
    }
    Ok(true)
}
