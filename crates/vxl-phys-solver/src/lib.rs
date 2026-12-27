//! # vxl-phys-solver
//!
//! 刚体约束求解（§2.5/§2.6）：
//! - M0：顺序冲量（warm starting + Baumgarte 位置修正 + 摩擦锥）——即 M0 里程碑
//!   明确要求的「顺序冲量」；TGS-Soft（time-of-impact 分级 + 软约束）在 M1 升级，
//!   本文件求解循环骨架与岛/休眠/缓存层保持不变。
//! - 岛：并查集分岛；岛内约束按 (a, b, 点序) 固定排序（§4.14 确定性模式）。
//! - 休眠（§4.11）：线性 0.04 / 角速 0.05 rad/s、计时 0.5 s，岛级判定。
//! - CCD（§4.12/§2.7）：`ccd` 模块——选择性判据 + 保守推进扫描（M1）。
//! - 并行（§6）：清醒岛分组并行（组内串行、组间体集合不相交），
//!   gather→solve→scatter 走组内 scratch 速度缓冲，与串行 bit 级一致（§5）。

#![forbid(unsafe_code)]

pub mod ccd;
pub mod joints;

use std::collections::HashMap;

use vxl_phys_core::{BodySet, JobSystem, Mat3, PhysConfig, Vec3};
use vxl_phys_narrow::Manifold;

// ── 按域拆出的子模块（子目录 src/）
pub mod build_seg;
mod cfg;
mod constraint;
mod helpers;
mod island;
mod shock_budget;
mod solver_impl;
pub mod stats;
mod types;
mod warm;
mod warm_data;
pub mod warm_match;
pub(crate) use self::shock_budget::island_shock_budget;
pub use self::{cfg::*, stats::*, types::*};
pub(crate) use self::{constraint::*, helpers::*, island::*, warm::*, warm_data::*};
#[cfg(test)]
mod tests {
    use super::*;
    use vxl_phys_core::{Quat, SerialJobSystem, Shape};
    use vxl_phys_narrow::{ContactPoint, Manifold};
    mod equivalence_tests;
    #[test]
    pub(crate) fn resting_box_velocities_damp_to_zero() {
        // 迷你闭环：每帧按当前位置重建流形（模拟窄相），验证顺序冲量把
        // 下落盒收敛到静置高度（y ≈ 1.0）且速度趋零、最终入睡。
        let mut b = BodySet::new();
        b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(0.0, 2.5, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let g = b.push_static(
            Shape::Box {
                half: Vec3::new(10.0, 0.5, 10.0),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        let cfg = PhysConfig::default();
        let mut solver = ImpulseSolver::new(cfg.contact_skin);
        let dt = cfg.dt;
        // 简化重力（真实管线经力场→积分器；此处直接并入速度积分）。
        let mut y = 2.5f32;
        for _ in 0..300 {
            // 引擎契约：积分器只对清醒体施加重力（沉睡体由岛冻结）。
            if b.awake[0] {
                b.linvel[0] += Vec3::new(0.0, -9.81 * dt, 0.0);
            }
            let depth = 1.0 - y;
            if depth > -cfg.contact_skin {
                let m = Manifold {
                    a: 0,
                    b: g,
                    normal: Vec3::new(0.0, -1.0, 0.0),
                    points: [ContactPoint {
                        point: Vec3::new(0.0, y - 0.5, 0.0),
                        depth,
                        feature: 0,
                    }]
                    .into(),
                };
                solver.solve(&mut b, &[m], &cfg, dt, &SerialJobSystem);
            } else {
                solver.solve(&mut b, &[], &cfg, dt, &SerialJobSystem);
            }
            y += b.linvel[0].y * dt;
            b.position[0].y = y;
        }
        assert!((y - 1.0).abs() < 0.05, "rest y = {y}");
        assert!(b.linvel[0].y.abs() < 0.05, "linvel {:?}", b.linvel[0]);
    }

    #[test]
    pub(crate) fn lazy_clear_matches_fresh_solver_and_keeps_slot_table() {
        let cfg = PhysConfig::default();
        let dt = cfg.dt;
        let make = || {
            let mut b = BodySet::new();
            b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.5),
                },
                Vec3::new(0.0, 0.99, 0.0),
                Quat::IDENTITY,
                1.0,
            );
            let g = b.push_static(
                Shape::Box {
                    half: Vec3::new(10.0, 0.5, 10.0),
                },
                Vec3::ZERO,
                Quat::IDENTITY,
            );
            (b, g)
        };
        let (mut b, g) = make();
        let mut lazy = ImpulseSolver::new(cfg.contact_skin);
        let mk = |b: &BodySet| Manifold {
            a: 0,
            b: g,
            normal: Vec3::new(0.0, -1.0, 0.0),
            points: [ContactPoint {
                point: Vec3::new(0.0, b.position[0].y - 0.5, 0.0),
                depth: 1.0 - b.position[0].y,
                feature: 0,
            }]
            .into(),
        };
        for _ in 0..8 {
            if b.awake[0] {
                b.linvel[0] += Vec3::new(0.0, -9.81 * dt, 0.0);
            }
            let m = mk(&b);
            lazy.solve(&mut b, &[m], &cfg, dt, &SerialJobSystem);
            b.position[0].y += b.linvel[0].y * dt;
        }
        let slots_before = lazy.warm_slots.len();
        let keys_before: Vec<_> = lazy.warm_slots.iter().map(|(k, _)| *k).collect();
        assert!(slots_before > 0);
        lazy.clear_warm_start();
        // 懒惰失效：槽表/索引原样保留（供原位回写），不清空。
        assert_eq!(lazy.warm_slots.len(), slots_before);
        assert_eq!(lazy.warm_index.len(), slots_before);
        assert_eq!(
            lazy.warm_slots.iter().map(|(k, _)| *k).collect::<Vec<_>>(),
            keys_before
        );
        // 与全新（冷）求解器逐位对照。
        let mut b_cold = b.clone();
        let mut cold = ImpulseSolver::new(cfg.contact_skin);
        for _ in 0..24 {
            if b.awake[0] {
                b.linvel[0] += Vec3::new(0.0, -9.81 * dt, 0.0);
            }
            if b_cold.awake[0] {
                b_cold.linvel[0] += Vec3::new(0.0, -9.81 * dt, 0.0);
            }
            let m_lazy = mk(&b);
            let m_cold = mk(&b_cold);
            lazy.solve(&mut b, &[m_lazy], &cfg, dt, &SerialJobSystem);
            cold.solve(&mut b_cold, &[m_cold], &cfg, dt, &SerialJobSystem);
            assert_eq!(b.linvel[0].y.to_bits(), b_cold.linvel[0].y.to_bits());
            assert_eq!(b.position[0].y.to_bits(), b_cold.position[0].y.to_bits());
            b.position[0].y += b.linvel[0].y * dt;
            b_cold.position[0].y += b_cold.linvel[0].y * dt;
            assert_eq!(b.position[0].y.to_bits(), b_cold.position[0].y.to_bits());
        }
        assert_eq!(lazy.warm_slots.len(), slots_before);
    }

    #[test]
    pub(crate) fn warm_prune_follows_awake_adjacency() {
        let cfg = PhysConfig::default();
        let dt = cfg.dt;
        let mut b = BodySet::new();
        let a0 = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(-2.0, 0.99, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let a1 = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(2.0, 0.99, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let g = b.push_static(
            Shape::Box {
                half: Vec3::new(10.0, 0.5, 10.0),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        let mk = |a: u32, x: f32| Manifold {
            a,
            b: g,
            normal: Vec3::new(0.0, -1.0, 0.0),
            points: [ContactPoint {
                point: Vec3::new(x, 0.49, 0.0),
                depth: 0.02,
                feature: 0,
            }]
            .into(),
        };
        let k0 = (a0, g, 0u32);
        let k1 = (a1, g, 0u32);
        let mut solver = ImpulseSolver::new(cfg.contact_skin);
        solver.solve(
            &mut b,
            &[mk(a0, -2.0), mk(a1, 2.0)],
            &cfg,
            dt,
            &SerialJobSystem,
        );
        assert_eq!(solver.warm_index.len(), 2, "两条接触都应建 warm 槽");
        // 第二条接触消失：只剩清醒体 a0 的接触，a1 对应的槽必须被剪掉。
        solver.solve(&mut b, &[mk(a0, -2.0)], &cfg, dt, &SerialJobSystem);
        assert!(solver.warm_index.contains_key(&k0));
        assert!(!solver.warm_index.contains_key(&k1));
        assert_eq!(solver.warm_free.len(), 1);
        // 槽复用/再建后链表仍一致：两条接触回来可原位挂回索引。
        solver.solve(
            &mut b,
            &[mk(a0, -2.0), mk(a1, 2.0)],
            &cfg,
            dt,
            &SerialJobSystem,
        );
        assert_eq!(solver.warm_index.len(), 2);
        assert_eq!(solver.warm_slots.len(), 2);
    }

    #[test]
    pub(crate) fn solve_active_normalizes_unsorted_duplicate_and_stale_ids() {
        let cfg = PhysConfig::default();
        let dt = cfg.dt;
        let make = || {
            let mut b = BodySet::new();
            let d = b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.5),
                },
                Vec3::new(0.0, 0.99, 0.0),
                Quat::IDENTITY,
                1.0,
            );
            let g = b.push_static(
                Shape::Box {
                    half: Vec3::new(10.0, 0.5, 10.0),
                },
                Vec3::ZERO,
                Quat::IDENTITY,
            );
            b.linvel[d as usize] = Vec3::new(0.25, -0.5, 0.0);
            (b, d, g)
        };
        let (mut clean, d, g) = make();
        let (mut messy, _, _) = make();
        let mk = |a: u32, b: u32| Manifold {
            a,
            b,
            normal: Vec3::new(0.0, -1.0, 0.0),
            points: [ContactPoint {
                point: Vec3::new(0.0, 0.49, 0.0),
                depth: 0.02,
                feature: 0,
            }]
            .into(),
        };
        let m_clean = mk(d, g);
        let m_messy = mk(d, g);
        let mut s1 = ImpulseSolver::new(cfg.contact_skin);
        let mut s2 = ImpulseSolver::new(cfg.contact_skin);
        s1.solve_active(&mut clean, &[m_clean], &cfg, dt, &SerialJobSystem, &[d]);
        // 乱序 + 重复 + 静态/越界项：释放档也不能静默错解或 panic。
        s2.solve_active(
            &mut messy,
            &[m_messy],
            &cfg,
            dt,
            &SerialJobSystem,
            &[g, d, d, 999, d],
        );
        let i = d as usize;
        assert_eq!(clean.linvel[i], messy.linvel[i]);
        assert_eq!(clean.angvel(i), messy.angvel(i));
        assert_eq!(clean.awake[i], messy.awake[i]);
    }
}
