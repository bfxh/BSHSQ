//! # vxl-phys
//!
//! `vxl_phys` 引擎门面（§1 依赖注入）：组装默认管线
//! core + broad + narrow + solver + integrate + island，游戏引擎（Bevy）只通过
//! 本 crate 的 `World` 消费物理（§0「纯 Rust 物理，引擎只做渲染壳」）。
//!
//! 步进序（每子步）：1. 力场 → 2. 速度积分 → 3. 宽相 → 4. 窄相 → 5. 求解 + 岛级休眠 → 6. 位置积分。
//!
//! 域通道（每 tick、体子步全部完成之后）：`fluid_pass` 推进全部流体系统（`World::add_fluid` 注册）、
//! `rope_pass` 推进全部绳索（`World::add_rope` 注册，软体域/T1）；两者都空集短路。
//!
//! 确定性（§5）：固定步长、严格 f32、有序归约；`state_hash()` 每 60 tick 比对。
//! `PHYSICS-FIDELITY-RULE: NO-SIMPLIFICATION`：不做任何物理简化；优化必须逐位等价，游戏层只能消费本管线结果。

#![forbid(unsafe_code)]
pub use vxl_phys_broad::{Aabb, BroadPhase, BroadPhaseQuery, BvhBroadPhase, GridBroadPhase};
pub use vxl_phys_core::{
    self as core, BodyId, BodySet, BodyType, FrictionModel, JobSystem, Material, PhaseArena,
    PhysConfig, Preset, Quat, ScopedPool, SerialJobSystem, Shape, StateVersions, Vec3,
};
pub use vxl_phys_field::{FieldRegistry, ForceField, GravityField};
pub use vxl_phys_integrate::Integrator;
pub use vxl_phys_narrow::heightfield::HeightField;
pub use vxl_phys_narrow::{CompoundChild, ContactPoint, DefaultNarrowPhase, Manifold, NarrowPhase};
pub use vxl_phys_replay::{Recorder, StateHash, Xxh3Hash};
pub use vxl_phys_solver::joints::{
    joint_break_force, set_joint_broken, Joint, JointKind, JointSet,
};
pub use vxl_phys_solver::{ccd, ccd_sweep_stats_take, warm_match_stats_take, ImpulseSolver};
pub use vxl_phys_terrain::TerrainSet;

mod arenas;
mod impact;
pub mod prelude;
mod props;
mod providers;
mod types;
mod world_aero_wake;
mod world_body;
mod world_build;
mod world_ccd;
mod world_health;
mod world_kinematic;
mod world_soft;
pub mod world_step;
mod world_struct;
mod world_time; // 仿真时钟（W1.1b）：`World::sim_time` 的唯一口径
pub(crate) use self::props::*;
pub use self::world_step::{
    conversion::VoxelConversionExt, destruction::DestructionExt, hail::HailExt,
};
pub use self::{arenas::*, impact::*, providers::*, types::*, world_soft::*, world_struct::*};
pub use self::{world_aero_wake::AeroWakeExt, world_kinematic::KinematicExt}; // ↑ 子模块顶层条目再导出（impl-only 模块不入 glob，避免 unused）
#[cfg(test)]
mod tests;
