//! # vxl-story
//!
//! **叙事不变量层**：用可判定的三值门禁 + 图闭包，保证“故事不会被跳过、
//! 不会卡死、坏了也能恢复”。它不是物理求解器的一部分，也不依赖任何物理 crate。
//!
//! 三层职责：
//! - [`graph`]：声明式故事图。结构缺陷（无根、孤儿节点、前置成环、终态有出口）
//!   在**构建期**拒绝，不留到运行时。
//! - [`state`]：状态机。只能沿声明边推进，只能推进到 `requires` 全完成的节点，
//!   门禁只有求值为 [`Tri::Open`] 才放行；`Pending` 与 `Blocked` 都不放行。
//! - [`runner`]：运行时门面。拒绝写入日志而不是 panic；检查点可回滚；
//!   [`repair::plan`] 给出“还差哪些节点”的补演清单。
//! - [`mod@load_gate`]：读档门。重建后**强制审计**，歪档拿不到运行时，只能补演（
//!   [`Damaged::salvage`]）或回滚；带病状态在类型上就没法继续推进。
//!
//! 不变量与证明：`lean/` 用 Lean 4 证明同一模型的闭包保持、单调性、
//! “进入即前置已满足”（thus 不跳步）与终态吸收。Rust 侧由
//! `tests/` 与 `examples/` 做行为对照；两边共享 `docs/STORY-GUARD.md` 的口径。
//!
//! 本 crate 零依赖、无 unsafe、入口不 panic，可以在不引入物理后端时单独使用。

#![forbid(unsafe_code)]

pub mod audit;
pub mod beat;
pub mod graph;
pub mod guard;
pub mod load_gate;
pub mod repair;
pub mod runner;
pub mod save;
pub mod state;
pub mod tri;
pub mod violation;

pub use audit::{audit, Break};
pub use beat::{Beat, BeatId, BeatKind};
pub use graph::{Edge, GraphCode, GraphError, StoryGraph};
pub use guard::{all, any, done, flag, flag_blocked, not_done, Facts, Guard, Prim};
pub use load_gate::{load, Damaged, LoadError};
pub use repair::{is_direct, plan, plan_targets};
pub use runner::{build, LogEntry, StoryRunner, MAX_CHECKPOINTS, MAX_LOG};
pub use save::{decode, encode, SaveError, MAGIC, VERSION};
pub use state::{Checkpoint, StoryState, DEFAULT_FLAGS};
pub use tri::Tri;
pub use violation::{Step, Violation};
