//! **面元气动力的单体求解**（从 `world_step/aero.rs` 搬来，算法一字未改）。
//!
//! 为什么单开文件：`world_step/aero.rs` 在 god 基线上（`file_lines` 78 / 最长函数 33）且
//! 棘轮只准减 ⇒ 门面那边要加"每子步预算一次阵风"这一行，就得把最长的 `body_aero` 搬空，
//! 让门账净减（仓内既有先例即 `world_step/wind.rs` 的头注释）。
//!
//! **阵风在哪里**：不在这里。本文件的 `aero.wind_at(center)` 已经是**本子步**的风
//! （`AeroState::set_sim_time` 每子步刷新一次标量增量 ⇒ 这里只剩乘除，`sin` 不会落进面元
//! 循环；代价口径见 `vxl-phys-aero/examples/w1_gust_cost.rs`）。
// 显式导入（不用 `use super::*`——glob-gate：新文件零通配）。
use vxl_phys_core::{BodySet, Vec3};

/// **单个体的面元气动力/力矩**（`|n_full| = 2A`；退化三角跳过 ⇒ 与注册期过滤叠加兜底）。
pub(crate) fn body_aero(
    bodies: &BodySet,
    narrow: &crate::world_step::narrow_tier::NarrowSlot,
    mesh: u32,
    i: usize,
    cfg: &vxl_phys_aero::AeroConfig,
    aero: &vxl_phys_aero::AeroState, // 空间尾流 + 本子步阵风：逐面心 `wind_at`
) -> (Vec3, Vec3) {
    let pos = bodies.position[i];
    let m = vxl_phys_core::Mat3::from_quat(bodies.rot(i));
    let v_body = bodies.linvel[i];
    let ang = bodies.angvel(i);
    let (mut f_sum, mut t_sum) = (Vec3::ZERO, Vec3::ZERO);
    let (tris, pts): (&[[u32; 3]], &[Vec3]) = (narrow.mesh_tris(mesh), narrow.mesh_points(mesh));
    for tri in tris {
        let (p0, p1, p2) = (
            pos + m.mul_vec3(pts[tri[0] as usize]),
            pos + m.mul_vec3(pts[tri[1] as usize]),
            pos + m.mul_vec3(pts[tri[2] as usize]),
        );
        let two_a = (p1 - p0).cross(p2 - p0).length(); // |n_full| = 2A
        let center = (p0 + p1 + p2) * (1.0 / 3.0);
        if two_a <= 1e-12 {
            continue; // 退化三角（与注册期过滤叠加兜底）
        }
        let v_face = v_body + ang.cross(center - pos);
        let wind = aero.wind_at(center); // 尾流（`wakes` 空）+ 阵风（`gust` 关）⇒ 逐位同旧口径
        let f = vxl_phys_aero::face_force(wind - v_face, two_a * 0.5, cfg);
        f_sum += f;
        t_sum += (center - pos).cross(f);
    }
    (f_sum, t_sum)
}
