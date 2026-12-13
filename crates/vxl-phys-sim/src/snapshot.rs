//! 帧快照：每 tick 后的只读体状态，按场景插入序排列。
//!
//! `Snapshot` 的 `Vec` 由运行时复用（`clear` 后重填），正常路径不每 tick 分配。

use crate::scene::SimId;
use vxl_phys_core::{Quat, Vec3};

/// 一条体的只读帧状态。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub id: SimId,
    pub position: Vec3,
    pub rotation: Quat,
    pub linvel: Vec3,
    pub angvel: Vec3,
}

/// 一次 tick 后的快照。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Snapshot {
    pub tick: u64,
    pub time_s: f32,
    pub bodies: Vec<BodyState>,
}

impl Snapshot {
    /// 预分配 `body_count` 条容量；后续 `clear` + `push` 不再增长。
    pub fn with_capacity(body_count: usize) -> Self {
        Self {
            tick: 0,
            time_s: 0.0,
            bodies: Vec::with_capacity(body_count),
        }
    }

    pub fn body(&self, id: SimId) -> Option<&BodyState> {
        // `SimId` 由 `Scene::push` 稠密分配，快照又按场景序写入，因此可直接下标。
        self.bodies.get(id.0 as usize).filter(|b| b.id == id)
    }
}
