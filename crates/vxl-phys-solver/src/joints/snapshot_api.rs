//! 关节快照与手动移除所需的断裂状态访问（不改变求解算法）。
use super::types::JointSet;

/// 读取关节登记的断裂力（N；`0` = 未登记/不可断）。
pub fn joint_break_force(set: &JointSet, id: u32) -> f32 {
    set.breakage.forces.get(id as usize).copied().unwrap_or(0.0)
}

/// 直接设置关节的断裂标记（用于快照恢复与手动移除；索引越界忽略）。
pub fn set_joint_broken(set: &mut JointSet, id: u32, broken: bool) {
    if let Some(slot) = set.breakage.broken.get_mut(id as usize) {
        *slot = broken;
    }
}
