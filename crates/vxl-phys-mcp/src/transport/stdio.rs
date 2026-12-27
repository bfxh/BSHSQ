//! MCP 标准 stdio 传输：stdout 只写 JSON-RPC 响应，绝不输出日志。

use crate::game::GameSession;
use crate::protocol::McpServer;
use crate::transport::serve_stream;
use std::io::{self, BufRead, Write};

/// 使用进程 stdin/stdout 提供 MCP stdio 服务。
pub fn serve_stdio() -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = stdin.lock();
    let mut writer = stdout.lock();
    serve_reader_writer(&mut reader, &mut writer)
}

/// 可测试入口：给定任意读写流，启动一个全新会话并跑换行分隔 JSON-RPC。
pub fn serve_reader_writer<R: BufRead, W: Write>(reader: &mut R, writer: &mut W) -> io::Result<()> {
    let mut server = McpServer::new(GameSession::new());
    serve_stream(&mut server, reader, writer)
}
