//! # vxl-phys-sim
//!
//! **模拟器上层（后端无关）**：只描述“要模拟什么”和“一次 tick 是什么”，不拥有求解器。
//!
//! 分层：
//! - [`scene`]：场景与体规格；只依赖 `vxl-phys-core` 的数学/形状类型。
//! - [`clock`]：固定步时钟；`time = tick * dt`，不另存累加器。
//! - [`snapshot`]：一次 tick 后的只读帧快照，缓冲可复用。
//!
//! 具体物理由 `vxl-phys-sim-runtime` 接到 BSHSQ 的 `World`；本 crate 不依赖门面，
//! 因此场景模型可以被其他后端复用而不把求解器拖进来。

#![forbid(unsafe_code)]

pub mod clock;
pub mod scene;
pub mod snapshot;

pub use clock::{ClockError, FixedClock};
pub use scene::{BodyKind, BodySpec, Scene, SceneError, SimId};
pub use snapshot::{BodyState, Snapshot};
