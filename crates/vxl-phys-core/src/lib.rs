//! # vxl-phys-core
//!
//! 数学（严格 f32）/ 质量属性 / 配置 / SoA 体数据 / 任务调度抽象 / 冰面摩擦档位（`ice`）；规格：`docs/SPEC.md` §1 / §2.1 / §4 / §5。
//!
//! 硬性原则（§0）：零重依赖、严格 f32 确定性、无 fast-math/平台 intrinsic、有序归约；`#![forbid(unsafe_code)]`。
//! `PHYSICS-FIDELITY-RULE: NO-SIMPLIFICATION`：物理规则不得简化；性能优化只能是逐位等价变换。

#![forbid(unsafe_code)]

pub mod aabb;
pub mod body;
pub mod config;
pub mod grid;
pub mod ice;
pub mod interop;
pub mod mass;
pub mod material;
pub mod math;
pub mod mem;
pub mod narrow_tier;
pub mod probe;
pub mod schedule;
pub mod shape;
pub mod solve_tier;
pub use aabb::{union_aabb, Aabb};
pub use body::{BodyId, BodySet, BodyType};
pub use config::{FrictionModel, PhysConfig, Preset};
pub use mass::{mass_props, MassProps};
pub use material::{Material, MaterialId};
pub use math::{Mat3, Quat, Vec3};
pub use mem::{DirtySet, PhaseArena, Pose32, PoseArray, StateVersions, Vel32, VelArray};
pub use schedule::{run_mut_sections, JobSystem, ScopedPool, SerialJobSystem};
pub use shape::{HeightFieldId, Shape, CYLINDER_SEGMENTS};
