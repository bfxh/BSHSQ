//! BSHSQ MCP：面向 AI 操控游戏/物理世界的零外部依赖协议层。
//!
//! - 协议核心：`McpServer::handle_message`（JSON-RPC 2.0，MCP initialize/ping/tools/resources）。
//! - 世界会话：`GameSession`，直接驱动真实 `vxl_phys::World`，不开放简化物理配置。
//! - 传输：`transport::{stdio, tcp, http, ws}`，全部共用同一套协议与工具实现。

#![forbid(unsafe_code)]
pub mod authoring;
pub mod batch;
pub mod diff;
pub mod export;
pub mod game;
pub mod guide;
pub mod json;
pub mod protocol;
pub mod query;
pub mod schemas;
pub mod snapshot;
pub mod tools;
pub mod transport;

mod wire;
