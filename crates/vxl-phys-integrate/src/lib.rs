//! # vxl-phys-integrate
//!
//! 半隐式欧拉（§2.2）：v ← v + a·dt；x ← x + v·dt；q ← q ⊕ ω·dt。固定 60 Hz 基础步，
//! 子步由调用方（World）按 `config.substeps` 循环。批量 SoA 遍历按体索引有序（§5 确定性）。

#![forbid(unsafe_code)]

use vxl_phys_core::{BodySet, Vec3};

mod gyro; // 陀螺项（欧拉方程）——见该文件头注：为什么必须有、以及哪两档逐位不变

#[derive(Clone, Copy, Debug, Default)]
pub struct Integrator;

impl Integrator {
    /// 速度积分：v += (g + F/m)·dt，ω += I⁻¹_world·τ·dt；随后清空力累加器。
    /// 限速为 M0 防隧道保守闸（CCD §4.12 落地后放宽）。
    pub fn integrate_velocities(
        bodies: &mut BodySet,
        gravity: Vec3,
        dt: f32,
        max_linear: f32,
        max_angular: f32,
    ) {
        for i in 0..bodies.len() {
            if !bodies.is_dynamic(i) || !bodies.awake[i] {
                bodies.force[i] = Vec3::ZERO;
                bodies.torque[i] = Vec3::ZERO;
                continue;
            }
            let accel = gravity + bodies.force[i] * bodies.inv_mass[i];
            bodies.linvel[i] += accel * dt;

            // ω += I⁻¹(τ − ω×Iω)·dt（含陀螺项；球/ω=0 两档该式为 0 ⇒ 逐位不变）
            gyro::integrate_angular(bodies, i, dt);

            // 限速（确定性钳制：**整体长度等比缩放** `v *= max/|v|`，无逐轴比较；⚠️ 2026-09-27 更正原注）。
            let lv = bodies.linvel[i];
            let sp = lv.length();
            if sp > max_linear {
                bodies.linvel[i] = lv * (max_linear / sp);
            }
            let wv = bodies.angvel(i);
            let ws = wv.length();
            if ws > max_angular {
                bodies.set_angvel_raw(i, wv * (max_angular / ws));
            }

            bodies.force[i] = Vec3::ZERO;
            bodies.torque[i] = Vec3::ZERO;
        }
    }

    /// 与 [`Self::integrate_velocities`] 逐位一致，但只对调用方给出的活跃体索引
    /// （升序、动态/运动学且清醒）做积分；末段用整段 `fill` 清零力/力矩累加器，
    /// 保持睡眠/静态体上挂着的残留外力仍被丢弃的语义。
    pub fn integrate_velocities_active(
        bodies: &mut BodySet,
        active: &[u32],
        gravity: Vec3,
        dt: f32,
        max_linear: f32,
        max_angular: f32,
    ) {
        Self::integrate_velocities_active_substep(
            bodies,
            active,
            gravity,
            dt,
            (max_linear, max_angular),
            true,
        );
    }

    /// 子步版速度积分：`clear_all` 仅在 tick 首子步为真（丢弃睡眠/静态体上残留的
    /// 外部受力）；后续子步只有活跃体可能收到场/介质力，只清活跃体，省掉每子步
    /// 对 10 万级 force/torque 数组的整表 fill（实测占 integrate_vel 大部分）。
    pub fn integrate_velocities_active_substep(
        bodies: &mut BodySet,
        active: &[u32],
        gravity: Vec3,
        dt: f32,
        max_speed: (f32, f32),
        clear_all: bool,
    ) {
        let (max_linear, max_angular) = max_speed;
        for &ii in active {
            let i = ii as usize;
            if i >= bodies.len() {
                continue;
            }
            if !bodies.is_dynamic(i) || !bodies.awake[i] {
                bodies.force[i] = Vec3::ZERO;
                bodies.torque[i] = Vec3::ZERO;
                continue;
            }
            let accel = gravity + bodies.force[i] * bodies.inv_mass[i];
            bodies.linvel[i] += accel * dt;
            gyro::integrate_angular(bodies, i, dt);
            let lv = bodies.linvel[i];
            let sp = lv.length();
            if sp > max_linear {
                bodies.linvel[i] = lv * (max_linear / sp);
            }
            let wv = bodies.angvel(i);
            let ws = wv.length();
            if ws > max_angular {
                bodies.set_angvel_raw(i, wv * (max_angular / ws));
            }
            bodies.force[i] = Vec3::ZERO;
            bodies.torque[i] = Vec3::ZERO;
        }
        if clear_all {
            bodies.force.fill(Vec3::ZERO);
            bodies.torque.fill(Vec3::ZERO);
        }
    }

    /// 位置积分：x += v·dt；q = integrate_angular(q, ω, dt)。
    /// **运动学体同在这条路上**：它的 `v/ω` 是宿主输入（不受力、不被冲量改写），
    /// 位置按同一 `x += v·dt` 推进 —— 这就是"位移驱动"落地的那一半（`PLAN-kinematic` K1）。
    pub fn integrate_positions(bodies: &mut BodySet, dt: f32) {
        for i in 0..bodies.len() {
            if !bodies.is_dynamic_or_kinematic(i) || !bodies.awake[i] {
                continue;
            }
            bodies.position[i] = bodies.position[i] + bodies.linvel[i] * dt;
            let q = bodies.rot(i).integrate_angular(bodies.angvel(i), dt);
            bodies.set_rot(i, q);
        }
    }

    /// 与 [`Self::integrate_positions`] 逐位一致，但只走调用方给的活跃体索引
    /// （升序、动态/运动学且清醒）：大量睡眠体时省去对全表的类型/清醒位扫描。
    pub fn integrate_positions_active(bodies: &mut BodySet, active: &[u32], dt: f32) {
        for &i in active {
            let i = i as usize;
            bodies.position[i] = bodies.position[i] + bodies.linvel[i] * dt;
            let q = bodies.rot(i).integrate_angular(bodies.angvel(i), dt);
            bodies.set_rot(i, q);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vxl_phys_core::{Quat, Shape};

    #[test]
    fn free_fall_matches_analytic() {
        let mut b = BodySet::new();
        b.push_dynamic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(0.0, 10.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let dt = 1.0 / 60.0;
        let g = Vec3::new(0.0, -9.81, 0.0);
        for _ in 0..60 {
            Integrator::integrate_velocities(&mut b, g, dt, 1e6, 1e6);
            Integrator::integrate_positions(&mut b, dt);
        }
        // 半隐式欧拉离散解析解：y_N = y0 + Σ g·dt²·k = y0 + g·dt²·N(N+1)/2。
        // 与连续解的差异 O(dt) 是该积分器的确定性行为，这里做 bit 级公式校验。
        let n = 60.0f32;
        let analytic = 10.0 + -9.81 * dt * dt * n * (n + 1.0) / 2.0;
        let got = b.position[0].y;
        assert!(
            (got - analytic).abs() < 1e-3,
            "got {got}, analytic {analytic}"
        );
    }

    #[test]
    fn active_positions_match_full_table() {
        let mut a = BodySet::new();
        a.push_static(Shape::Sphere { radius: 1.0 }, Vec3::ZERO, Quat::IDENTITY);
        a.push_dynamic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(1.0, 2.0, 3.0),
            Quat::IDENTITY,
            1.0,
        );
        a.push_dynamic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(-1.0, 0.5, 2.0),
            Quat::IDENTITY,
            1.0,
        );
        a.push_kinematic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(2.0, 0.0, 1.0),
            Quat::IDENTITY,
        );
        a.set_linvel(1, Vec3::new(0.5, -1.0, 2.0));
        a.set_angvel(1, Vec3::new(0.1, 0.2, -0.3));
        a.awake[2] = false;
        a.set_linvel(2, Vec3::new(9.0, 9.0, 9.0));
        a.set_linvel(3, Vec3::new(-0.25, 0.0, 0.5));
        a.set_angvel(3, Vec3::new(0.0, 0.4, 0.0));
        let mut b = a.clone();
        let active: Vec<u32> = (0..a.len())
            .filter(|&i| a.is_dynamic_or_kinematic(i) && a.awake[i])
            .map(|i| i as u32)
            .collect();
        Integrator::integrate_positions(&mut a, 1.0 / 60.0);
        Integrator::integrate_positions_active(&mut b, &active, 1.0 / 60.0);
        for i in 0..a.len() {
            assert_eq!(a.position[i], b.position[i]);
            assert_eq!(a.rot(i), b.rot(i));
        }
    }

    #[test]
    fn static_bodies_do_not_move() {
        let mut b = BodySet::new();
        b.push_static(
            Shape::Box {
                half: Vec3::splat(1.0),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        Integrator::integrate_velocities(&mut b, Vec3::new(0.0, -9.81, 0.0), 1.0 / 60.0, 1e6, 1e6);
        Integrator::integrate_positions(&mut b, 1.0 / 60.0);
        assert_eq!(b.position[0], Vec3::ZERO);
    }

    fn velocity_case() -> BodySet {
        let mut b = BodySet::new();
        b.push_static(Shape::Sphere { radius: 1.0 }, Vec3::ZERO, Quat::IDENTITY);
        b.push_dynamic(
            Shape::Box {
                half: Vec3::new(0.5, 1.0, 0.25),
            },
            Vec3::new(0.0, 2.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        b.push_dynamic(
            Shape::Box {
                half: Vec3::new(0.5, 1.0, 0.25),
            },
            Vec3::new(3.0, 2.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        b.push_kinematic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(-3.0, 0.0, 0.0),
            Quat::IDENTITY,
        );
        b.awake[2] = false;
        for i in 0..b.len() {
            b.force[i] = Vec3::new(1.0 + i as f32, -2.0, 0.5);
            b.torque[i] = Vec3::new(0.25, 0.5 * i as f32, -0.75);
        }
        b.set_linvel(1, Vec3::new(0.5, -1.0, 2.0));
        b.set_angvel(1, Vec3::new(0.1, 0.2, -0.3));
        b.set_linvel(2, Vec3::new(9.0, 9.0, 9.0));
        b.set_linvel(3, Vec3::new(-0.25, 0.0, 0.5));
        b
    }

    #[test]
    fn active_velocities_match_full_table() {
        let mut a = velocity_case();
        let mut b = velocity_case();
        let active: Vec<u32> = (0..a.len())
            .filter(|&i| a.is_dynamic_or_kinematic(i) && a.awake[i])
            .map(|i| i as u32)
            .collect();
        let dt = 1.0 / 60.0;
        let g = Vec3::new(0.0, -9.81, 0.0);
        Integrator::integrate_velocities(&mut a, g, dt, 20.0, 30.0);
        Integrator::integrate_velocities_active(&mut b, &active, g, dt, 20.0, 30.0);
        for i in 0..a.len() {
            assert_eq!(a.linvel[i], b.linvel[i], "linvel[{i}]");
            assert_eq!(a.angvel(i), b.angvel(i), "angvel[{i}]");
            assert_eq!(a.force[i], b.force[i], "force[{i}]");
            assert_eq!(a.torque[i], b.torque[i], "torque[{i}]");
        }
    }

    #[test]
    fn active_substep_clears_only_active_accumulators() {
        let mut b = velocity_case();
        let active: Vec<u32> = (0..b.len())
            .filter(|&i| b.is_dynamic_or_kinematic(i) && b.awake[i])
            .map(|i| i as u32)
            .collect();
        let dt = 1.0 / 60.0;
        let g = Vec3::new(0.0, -9.81, 0.0);
        Integrator::integrate_velocities_active_substep(&mut b, &active, g, dt, (20.0, 30.0), true);
        let sentinel = Vec3::new(1.5, -2.5, 3.5);
        for i in 0..b.len() {
            b.force[i] = sentinel;
            b.torque[i] = sentinel;
        }
        Integrator::integrate_velocities_active_substep(
            &mut b,
            &active,
            g,
            dt,
            (20.0, 30.0),
            false,
        );
        for i in 0..b.len() {
            if active.contains(&(i as u32)) {
                assert_eq!(b.force[i], Vec3::ZERO, "active force[{i}]");
                assert_eq!(b.torque[i], Vec3::ZERO, "active torque[{i}]");
            } else {
                assert_eq!(b.force[i], sentinel, "inactive force[{i}]");
                assert_eq!(b.torque[i], sentinel, "inactive torque[{i}]");
            }
        }
    }
}
