//! 本地 TCP 桥：每条连接上的消息以 `\n` 分隔，所有连接共享同一 MCP 会话/世界。

use crate::transport::{log_stderr, read_line_capped, SessionHandle, MAX_MESSAGE_BYTES};
use std::io::{self, BufReader, BufWriter, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;

/// 绑定 `bind` 并阻塞提供 TCP JSON-RPC 服务。
pub fn serve_tcp(bind: &str) -> io::Result<()> {
    let listener = TcpListener::bind(bind)?;
    let addr = listener.local_addr()?;
    log_stderr(&format!(
        "vxl-phys-mcp tcp listening on {addr} (newline-delimited JSON-RPC)"
    ));
    serve_tcp_listener(listener)
}

/// 在已有监听器上运行（测试/嵌入可先用端口 0 绑定）。
pub fn serve_tcp_listener(listener: TcpListener) -> io::Result<()> {
    let session = Arc::new(SessionHandle::new());
    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let shared = Arc::clone(&session);
                thread::spawn(move || {
                    if let Err(err) = handle_client(stream, &shared) {
                        log_stderr(&format!("vxl-phys-mcp tcp client ended: {err}"));
                    }
                });
            }
            Err(err) => log_stderr(&format!("vxl-phys-mcp tcp accept error: {err}")),
        }
    }
    Ok(())
}

fn handle_client(stream: TcpStream, session: &SessionHandle) -> io::Result<()> {
    stream.set_nodelay(true)?;
    let read_stream = stream.try_clone()?;
    let mut reader = BufReader::new(read_stream);
    let mut writer = BufWriter::new(stream);
    let mut buf = Vec::new();
    loop {
        let n = read_line_capped(&mut reader, &mut buf, MAX_MESSAGE_BYTES)?;
        if n == 0 {
            return Ok(());
        }
        let text = String::from_utf8_lossy(&buf);
        let line = text.trim();
        if line.is_empty() {
            continue;
        }
        if let Some(resp) = session.handle_message(line) {
            writer.write_all(resp.as_bytes())?;
            writer.write_all(b"\n")?;
            writer.flush()?;
        }
    }
}
