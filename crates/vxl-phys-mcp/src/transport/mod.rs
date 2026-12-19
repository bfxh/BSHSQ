//! 传输适配层：stdio / TCP 换行帧 / Streamable HTTP / WebSocket（RFC 6455）。
//!
//! 所有传输共用同一个协议核心 `McpServer::handle_message`，只负责 framing 与会话边界。

use crate::game::GameSession;
use crate::protocol::McpServer;
use std::io::{self, BufRead, Write};
use std::sync::mpsc;
use std::sync::Mutex;
use std::thread;

pub mod http;
pub mod stdio;
pub mod tcp;
pub mod ws;

/// 单条消息/帧上限（64 MiB），防止恶意长度拖垮进程。
pub const MAX_MESSAGE_BYTES: usize = 64 * 1024 * 1024;

/// 从 `BufRead` 读取一行（含行尾 `\n`），超过 `max` 字节报错，避免无界内存。
pub(crate) fn read_line_capped<R: BufRead>(
    reader: &mut R,
    buf: &mut Vec<u8>,
    max: usize,
) -> io::Result<usize> {
    buf.clear();
    loop {
        let available = reader.fill_buf()?;
        if available.is_empty() {
            return Ok(buf.len());
        }
        if let Some(pos) = available.iter().position(|&b| b == b'\n') {
            let need = pos + 1;
            if buf.len() + need > max {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "message exceeds size limit",
                ));
            }
            buf.extend_from_slice(&available[..need]);
            reader.consume(need);
            return Ok(buf.len());
        }
        let take = available.len();
        if buf.len() + take > max {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "message exceeds size limit",
            ));
        }
        buf.extend_from_slice(available);
        reader.consume(take);
    }
}

enum SessionCommand {
    Handle {
        text: String,
        reply: mpsc::Sender<Option<String>>,
    },
    Reset {
        reply: mpsc::Sender<()>,
    },
}

/// 跨连接共享的单会话句柄：真实 `World` 固定在专用线程上串行访问。
///
/// `World` 内含非 `Send` 的物理后端 trait object，因此不能直接放进 `Arc<Mutex<_>>` 跨线程；
/// 这里用消息通道把请求投递给持有 `McpServer` 的线程，网络连接线程只传字符串。
pub struct SessionHandle {
    tx: Mutex<mpsc::Sender<SessionCommand>>,
}

impl Default for SessionHandle {
    fn default() -> Self {
        Self::new()
    }
}

impl SessionHandle {
    /// 启动会话线程并返回句柄；所有句柄释放后线程自然退出。
    pub fn new() -> Self {
        let (tx, rx) = mpsc::channel::<SessionCommand>();
        thread::spawn(move || {
            let mut server = McpServer::new(GameSession::new());
            while let Ok(command) = rx.recv() {
                match command {
                    SessionCommand::Handle { text, reply } => {
                        let response = server.handle_message(&text);
                        if reply.send(response).is_err() {
                            // 连接已断开：响应无人接收。
                        }
                    }
                    SessionCommand::Reset { reply } => {
                        server = McpServer::new(GameSession::new());
                        if reply.send(()).is_err() {
                            // 连接已断开：重置回执无人接收。
                        }
                    }
                }
            }
        });
        Self { tx: Mutex::new(tx) }
    }

    fn send(&self, command: SessionCommand) -> bool {
        let guard = self.tx.lock().unwrap_or_else(|e| e.into_inner());
        guard.send(command).is_ok()
    }

    /// 同步处理一条 JSON-RPC 文本；通知返回 `None`。
    pub fn handle_message(&self, text: &str) -> Option<String> {
        let (reply_tx, reply_rx) = mpsc::channel();
        let sent = self.send(SessionCommand::Handle {
            text: text.to_string(),
            reply: reply_tx,
        });
        if !sent {
            return Some(
                "{\"jsonrpc\":\"2.0\",\"id\":null,\"error\":{\"code\":-32603,\"message\":\"session worker stopped\"}}"
                    .to_string(),
            );
        }
        reply_rx.recv().ok().flatten()
    }

    /// 重置为全新空世界（HTTP DELETE 使用）。
    pub fn reset(&self) {
        let (reply_tx, reply_rx) = mpsc::channel();
        if self.send(SessionCommand::Reset { reply: reply_tx }) && reply_rx.recv().is_err() {
            // 会话线程已退出：重置完成（进程将终止）。
        }
    }
}

/// 向 stderr 写一行运行日志（仅传输层/BIN 使用；库核心不直接写终端）。
pub(crate) fn log_stderr(message: &str) {
    if writeln!(io::stderr(), "{message}").is_err() {
        // stderr 不可写时静默继续。
    }
}

/// 换行分隔 JSON-RPC 循环：读一行、处理、有回复则写一行并 flush。
pub fn serve_stream<R: BufRead, W: Write>(
    server: &mut McpServer,
    reader: &mut R,
    writer: &mut W,
) -> io::Result<()> {
    let mut buf = Vec::new();
    loop {
        let n = read_line_capped(reader, &mut buf, MAX_MESSAGE_BYTES)?;
        if n == 0 {
            return Ok(());
        }
        let text = String::from_utf8_lossy(&buf);
        let line = text.trim();
        if line.is_empty() {
            continue;
        }
        if let Some(resp) = server.handle_message(line) {
            writer.write_all(resp.as_bytes())?;
            writer.write_all(b"\n")?;
            writer.flush()?;
        }
    }
}
