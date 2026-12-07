//! world_step/aero：**面元气动**（T4；`World::set_aero` 显式开启，`Option` 槽默认 `None`
//! ⇒ 未开启时 `aero_pass` 首行短路 ⇒ 默认档逐位不变）。
//!
//! **口径**（与 `vxl_phys_aero` 文档头一致）：每三角面 `F = ½ρ·Cd·A·u·|u|`（Bridson 线化，
//! `u = v_wind − v_face`，**全相对速度**）；面元速度 = `linvel + angvel×(面心 − 体原点)`
//! （与接触点速度同款口径，§8.4.30）。力/力矩在 `substep()` 第 1 段施加——**逐子步**
//! （`bodies.force/torque` 是逐子步累加器，§8.4.28 的已钉契约；同 `medium_pass` 段位）。
//! **确定性**：体按索引序、三角按注册序、纯 f32 ⇒ 可复现。
//! **仪器与被测同源**：`AeroState.forces/torques` 留本子步施加的那份快照（判据 ③ 经
//! `World::aero_force/aero_torque` 读它，不是另算一份）。风含**空间尾流**（`wake.rs`）。
use super::*;
// 风的下发（布/液两条受体腿）单开文件：本文件受 god 门 file_lines 棘轮（只准减）。
#[path = "wind.rs"]
mod wind;
// 单体面元求解（最长的 `body_aero`）同因搬出：门账要净减。
#[path = "aero_face.rs"]
mod aero_face;

impl World {
    pub(crate) fn aero_pass(&mut self, dt: f32, t_s: f32) {
        let Some(st) = self.aero.as_mut() else { return }; // 未开启 ⇒ 零成本短路
        st.set_sim_time(t_s); // 全域只有这一处付 `sin`（时钟 = `World::sim_time`，见 `world_time.rs`）
        let cfg = st.cfg; // Copy
        let delta = st.gust_delta(); // 布那条腿调制基准风用；液那条腿走 `MediumField` 自动吃到
        st.forces.clear();
        st.torques.clear();
        for i in 0..self.bodies.len() {
            let (f_sum, t_sum) = match self.bodies.shape[i] {
                Shape::TriMesh { mesh, .. } => {
                    aero_face::body_aero(&self.bodies, &self.narrow, mesh, i, &cfg, st)
                }
                _ => (Vec3::ZERO, Vec3::ZERO),
            };
            st.forces.push(f_sum);
            st.torques.push(t_sum);
            coupling::add_force(&mut self.bodies, i, f_sum, t_sum); // 受体门（§3.2）
        }
        // 受体腿（布 × 风 / 液 × 风）在 `wind.rs`（本文件受 god 门棘轮）。
        wind::config_cloths(&mut self.soft.cloths, cfg, delta);
        wind::drive_liquids(&mut self.fluids, st, cfg.drag_coefficient, dt);
    }
}
