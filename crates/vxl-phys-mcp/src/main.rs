//! `vxl-phys-mcp` 可执行入口：多传输 MCP 服务器。

#![forbid(unsafe_code)]

use std::io::{self, Write};
use std::process::ExitCode;
use vxl_phys_mcp::transport::{http, stdio, tcp, ws};

const USAGE: &str = "\
vxl-phys-mcp - BSHSQ 真实物理引擎 MCP 服务器（JSON-RPC 2.0）

用法:
  vxl-phys-mcp [--transport stdio|http|ws|tcp] [--bind ADDR] [--path /mcp]

选项:
  --transport <name>  传输协议，默认 stdio（MCP 标准换行分隔 JSON-RPC）
  --bind <addr>       http/ws/tcp 监听地址，默认 127.0.0.1:8765
  --path <path>       http 端点路径，默认 /mcp
  -h, --help          显示本帮助
  -V, --version       显示版本
";

struct Cli {
    transport: String,
    bind: String,
    path: String,
}

impl Default for Cli {
    fn default() -> Self {
        Self {
            transport: "stdio".into(),
            bind: "127.0.0.1:8765".into(),
            path: "/mcp".into(),
        }
    }
}

impl Cli {
    fn set(&mut self, flag: &str, value: &str) {
        match flag {
            "--transport" => self.transport = value.to_string(),
            "--bind" => self.bind = value.to_string(),
            _ => self.path = value.to_string(),
        }
    }

    fn validate(&self) -> Result<(), String> {
        if self.path.starts_with('/') && !self.path.contains(char::is_whitespace) {
            return Ok(());
        }
        Err("--path must start with '/' and contain no whitespace".into())
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            if write_stderr(&format!("vxl-phys-mcp: {message}\n")).is_err() {
                // stderr 不可写时仍以错误码退出。
            }
            ExitCode::from(2)
        }
    }
}

fn write_stdout(text: &str) -> io::Result<()> {
    let mut out = io::stdout().lock();
    out.write_all(text.as_bytes())?;
    out.flush()
}

fn write_stderr(text: &str) -> io::Result<()> {
    let mut err = io::stderr().lock();
    err.write_all(text.as_bytes())?;
    err.flush()
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut cli = Cli::default();
    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        if flag == "-h" || flag == "--help" {
            write_stdout(USAGE).map_err(|e| e.to_string())?;
            return Ok(());
        }
        if flag == "-V" || flag == "--version" {
            let line = format!("vxl-phys-mcp {}\n", env!("CARGO_PKG_VERSION"));
            write_stdout(&line).map_err(|e| e.to_string())?;
            return Ok(());
        }
        i += 1;
        if !matches!(flag, "--transport" | "--bind" | "--path") {
            return Err(format!("unknown argument `{flag}` (try --help)"));
        }
        let value = args
            .get(i)
            .ok_or_else(|| format!("{flag} requires a value"))?;
        cli.set(flag, value);
        i += 1;
    }
    cli.validate()?;
    serve(&cli)
}

fn serve(cli: &Cli) -> Result<(), String> {
    match cli.transport.as_str() {
        "stdio" => stdio::serve_stdio().map_err(|e| e.to_string()),
        "http" => http::serve_http(&cli.bind, &cli.path).map_err(|e| e.to_string()),
        "ws" => ws::serve_ws(&cli.bind).map_err(|e| e.to_string()),
        "tcp" => tcp::serve_tcp(&cli.bind).map_err(|e| e.to_string()),
        other => Err(format!(
            "unknown transport `{other}` (use stdio|http|ws|tcp)"
        )),
    }
}
