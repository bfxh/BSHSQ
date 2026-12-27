//! # vxl-phys-broad
//!
//! 宽相（§2.3）：「增量 AABB 树（bvh2 风格）为主 + 大世界空间哈希网格」。
//! M1 落地 `BvhBroadPhase`（增量动态 BVH，`bvh::DynamicBvh`）为主实现；
//! M0 的 `GridBroadPhase`（均匀空间哈希网格）保留作对照/大世界叠加。
//! `wide::WideBvh`（8 路宽节点）为已验收但**未接入**的实验模块：树更新更快
//! （树峰 7.34→3.10ms）但叶粒度令候选数 8×、查询更慢（均 7.47→14.68ms）
//! ⇒ 净负，见 `BvhBroadPhase` 结论注与 docs/M1-PLAN.md。
//!
//! 确定性（§5）：树插入/移动按体索引升序；查询显式栈、先左后右；
//! 输出对 `(a, b)`（a < b）按字典序排序去重。两者绝不迭代哈希结构本身。

#![forbid(unsafe_code)]

pub mod bvh;
/// BVH8（宽**内部**节点 + 窄叶）——T2 尾数据布局**第二版原型**：先量「6 层窄叶
/// 遍历是否真比 18 层二叉便宜」再决定投不投增量侧（见模块头注）。
pub mod bvh8;
/// 8 路宽节点 BVH（T2 尾数据布局投入；**实验模块，未接入生产路径**——
/// 接入实测净负，见 `BvhBroadPhase` 结论注）。
pub mod wide;

use std::collections::HashMap;

use vxl_phys_core::{BodySet, JobSystem, Quat, Shape, StateVersions, Vec3};

pub use bvh::DynamicBvh;
pub use bvh8::Bvh8;
pub use wide::WideBvh;

/// 轴对齐包围盒（定义已下移至 `vxl-phys-core::Aabb`，此处再导出保持既有路径）。
pub use vxl_phys_core::Aabb;

// 共享 AABB 助手（bvh8/wide 逐字重复的那批，去重成一份）。**不再导出**：那两个文件
// 直接 `use crate::aabb_util::*;`（根再导出会对它们变成 unused import）。
mod aabb_util;
// ── 按域拆出的子模块（子目录 src/）
mod bvh_phase;
mod grid_phase;
mod shape;
mod trait_phase;
pub use self::{bvh_phase::*, grid_phase::*, shape::*, trait_phase::*};
// ↑ 子模块顶层条目再导出（impl-only 模块不入 glob，避免 unused）

#[cfg(test)]
mod tests {
    use super::*;
    use vxl_phys_core::SerialJobSystem;

    pub(crate) fn world() -> BodySet {
        BodySet::new()
    }

    /// BVH 与网格宽相在同场景下输出完全一致（确定性交叉验证）。
    #[test]
    pub(crate) fn bvh_matches_grid_across_frames() {
        let build = || {
            let mut b = world();
            // 地面静态瓦片 5×5。
            for gx in -2i32..=2 {
                for gz in -2i32..=2 {
                    b.push_static(
                        Shape::Box {
                            half: Vec3::new(0.5, 0.25, 0.5),
                        },
                        Vec3::new(gx as f32, -0.25, gz as f32),
                        Quat::IDENTITY,
                    );
                }
            }
            // 动体：确定性伪随机散布。
            for k in 0..40u32 {
                let x = ((k.wrapping_mul(2654435761)) % 1000) as f32 / 1000.0 * 8.0 - 4.0;
                let z = ((k.wrapping_mul(40503)) % 1000) as f32 / 1000.0 * 8.0 - 4.0;
                let y = 0.5 + ((k.wrapping_mul(97)) % 400) as f32 / 100.0;
                let shape = if k % 2 == 0 {
                    Shape::Sphere { radius: 0.3 }
                } else {
                    Shape::Box {
                        half: Vec3::splat(0.25),
                    }
                };
                b.push_dynamic(shape, Vec3::new(x, y, z), Quat::IDENTITY, 1.0);
            }
            b
        };
        let mut grid = GridBroadPhase::new(2.0, 0.01);
        let mut bvh = BvhBroadPhase::new(0.01);
        for frame in 0..5u32 {
            let mut b = build();
            // 每帧给动体一个确定性位移（模拟增量移动）。
            for i in 0..b.len() {
                if b.is_dynamic(i) {
                    b.position[i].x += frame as f32 * 0.17;
                    b.position[i].y -= frame as f32 * 0.09;
                }
            }
            let p_grid = grid.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
            let p_bvh = bvh.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
            assert_eq!(p_grid, p_bvh, "frame {frame}");
            let _ = &mut b;
        }
    }

    /// 既有配对漏洞回归（T2 第十四段修复）：睡眠体不做查询，旧「dyn-dyn 只由
    /// 较大索引侧发射」规则会漏掉「清醒大索引体 vs 睡眠小索引体」——双侧发射
    /// 后必须检出（否则清醒体可穿过沉睡体）。
    #[test]
    pub(crate) fn awake_larger_pairs_with_sleeping_smaller() {
        let mut b = world();
        let small = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0,
        );
        let big = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(0.5, 0.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        // 小索引体入睡（大索引体保持清醒）。
        b.awake[small as usize] = false;
        let mut bp = BvhBroadPhase::new(0.01);
        let pairs = bp.compute_pairs(&b, &[], &[], &SerialJobSystem);
        assert_eq!(pairs, &[(small.min(big), small.max(big))]);
    }

    /// T2 查询缓存**完备性**随机化不变式：多帧移动（含高速逃逸/生长/重插、
    /// 混合睡眠）下，BVH 输出对必须与暴力枚举（同源 stored_aabb 精确重叠）
    /// 逐一相等。缓存复用若漏对（错失新接近体）此测试立即红。
    #[test]
    pub(crate) fn bvh_pairs_match_brute_force_across_frames() {
        let mut b = world();
        for gx in -3i32..=3 {
            for gz in -3i32..=3 {
                b.push_static(
                    Shape::Box {
                        half: Vec3::new(0.5, 0.25, 0.5),
                    },
                    Vec3::new(gx as f32, -0.25, gz as f32),
                    Quat::IDENTITY,
                );
            }
        }
        for k in 0..160u32 {
            let x = ((k.wrapping_mul(2_654_435_761)) % 1000) as f32 / 1000.0 * 6.0 - 3.0;
            let z = ((k.wrapping_mul(40_503)) % 1000) as f32 / 1000.0 * 6.0 - 3.0;
            let y = 0.6 + ((k.wrapping_mul(97)) % 300) as f32 / 100.0;
            b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.3),
                },
                Vec3::new(x, y, z),
                Quat::IDENTITY,
                1.0,
            );
        }
        let mut bp = BvhBroadPhase::new(0.01);
        let mut bp_active = BvhBroadPhase::new(0.01);
        for frame in 0..60u32 {
            // 确定性移动：奇数体快（触发逃逸/生长/重插），偶数体慢（缓存命中）；
            // 每 3 帧让 1/5 体入睡（清醒-睡眠 混合路径）。
            for i in 0..b.len() {
                if !b.is_dynamic(i) {
                    continue;
                }
                let f = frame as f32;
                let s = if i % 2 == 0 { 0.01 } else { 0.12 };
                b.position[i].x += ((i as f32 * 0.37 + f * 0.11).sin()) * s;
                b.position[i].z += ((i as f32 * 0.53 + f * 0.17).cos()) * s;
                b.position[i].y -= if i % 2 == 0 { 0.002 } else { 0.02 };
                b.awake[i] = !(frame % 3 == 0 && i % 5 == 0);
            }
            let active: Vec<u32> = (0..b.len() as u32)
                .filter(|&i| {
                    let i = i as usize;
                    b.is_dynamic_or_kinematic(i) && b.awake[i]
                })
                .collect();
            let got = bp.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
            let got_active = bp_active
                .compute_pairs_active(&b, &[], &[], &active, &SerialJobSystem)
                .to_vec();
            assert_eq!(got_active, got, "active path diverged at frame {frame}");
            // 暴力参照：i<j 精确 AABB 重叠（与宽相同规则——**至少一侧为
            // 「动态且清醒」**：沉睡体不查询、静-静不产对 ⇒ 静×睡与睡×睡
            // 均无对；清醒×睡/清醒×静由清醒侧查询命中）。
            let n = b.len();
            let mut want: Vec<(u32, u32)> = Vec::new();
            let sa: Vec<Aabb> = (0..n).map(|i| bp.stored_aabb(i).unwrap()).collect();
            for i in 0..n as u32 {
                for j in (i + 1)..n as u32 {
                    let (iu, ju) = (i as usize, j as usize);
                    let pi = b.is_dynamic_or_kinematic(iu) && b.awake[iu];
                    let pj = b.is_dynamic_or_kinematic(ju) && b.awake[ju];
                    if !pi && !pj {
                        continue;
                    }
                    if sa[iu].overlaps(&sa[ju]) {
                        want.push((i, j));
                    }
                }
            }
            want.sort_unstable();
            want.dedup();
            assert_eq!(got, want, "frame {frame}");
        }
    }

    /// 活跃体为空（全睡眠）时增量宽相必须直接返回空对，且随后唤醒能正常配对。
    #[test]
    pub(crate) fn empty_active_path_matches_full_and_wakes_correctly() {
        let build = || {
            let mut b = world();
            b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.5),
                },
                Vec3::ZERO,
                Quat::IDENTITY,
                1.0,
            );
            b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.5),
                },
                Vec3::new(0.5, 0.0, 0.0),
                Quat::IDENTITY,
                1.0,
            );
            b.awake[0] = false;
            b.awake[1] = false;
            b
        };
        let mut full = build();
        let mut sparse = build();
        let mut bp_full = BvhBroadPhase::new(0.01);
        let mut bp_sparse = BvhBroadPhase::new(0.01);
        assert!(bp_full
            .compute_pairs(&full, &[], &[], &SerialJobSystem)
            .is_empty());
        assert!(bp_sparse
            .compute_pairs_active(&sparse, &[], &[], &[], &SerialJobSystem)
            .is_empty());
        full.awake[0] = true;
        sparse.awake[0] = true;
        assert_eq!(
            bp_sparse
                .compute_pairs_active(&sparse, &[], &[], &[0], &SerialJobSystem)
                .to_vec(),
            bp_full
                .compute_pairs(&full, &[], &[], &SerialJobSystem)
                .to_vec()
        );
    }

    /// `invalidate` 必须连树一起清空：否则小世界（n<32）下一拍把新叶插进旧树，
    /// 陈旧叶子/重复体号无限累积（回滚/恢复路径反复调用必踩）。
    #[test]
    pub(crate) fn invalidate_clears_tree_for_small_worlds() {
        let mut b = world();
        for k in 0..2 {
            b.push_dynamic(
                Shape::Box {
                    half: Vec3::splat(0.5),
                },
                Vec3::new(k as f32, 0.0, 0.0),
                Quat::IDENTITY,
                1.0,
            );
        }
        let mut bp = BvhBroadPhase::new(0.01);
        for _ in 0..5 {
            let _ = bp.compute_pairs(&b, &[], &[], &SerialJobSystem);
            bp.invalidate();
        }
        let pairs = bp.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
        assert_eq!(
            bp.tree.node_count(),
            3,
            "2 体小树应为 2 叶 + 1 根 = 3 节点，重复失效不得把旧叶插重"
        );
        assert_eq!(pairs, vec![(0, 1)]);
    }

    /// 查询缓存后新增**静态/睡眠体**：活跃体本身没动、active 列表也没变，
    /// 但树新增叶子必须让旧候选缓存失效，否则清醒体看不到新障碍物。
    #[test]
    pub(crate) fn adding_static_body_invalidates_existing_query_cache() {
        let mut b = world();
        let d = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0,
        );
        let active = [d];
        let mut bp = BvhBroadPhase::new(0.01);
        assert!(bp
            .compute_pairs_active(&b, &[], &[], &active, &SerialJobSystem)
            .is_empty());
        let s = b.push_static(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(0.5, 0.0, 0.0),
            Quat::IDENTITY,
        );
        let due = if d < s { (d, s) } else { (s, d) };
        let got = bp
            .compute_pairs_active(&b, &[], &[], &active, &SerialJobSystem)
            .to_vec();
        assert_eq!(
            got,
            vec![due],
            "新增静态体与既有清醒体精确重叠，旧查询缓存失效后必须产出该对"
        );
    }

    #[test]
    pub(crate) fn overlapping_pair_found_once() {
        let mut b = world();
        let g = b.push_static(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        let d = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(0.5, 0.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let far = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(50.0, 0.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        let mut bp = GridBroadPhase::new(2.0, 0.01);
        let pairs = bp.compute_pairs(&b, &[], &[], &SerialJobSystem);
        assert_eq!(pairs, &[(d.min(g), d.max(g))]);
        assert!(pairs.iter().all(|&p| p.1 != far && p.0 != far));
    }

    #[test]
    pub(crate) fn no_static_static_pairs() {
        let mut b = world();
        b.push_static(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        b.push_static(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(0.1, 0.0, 0.0),
            Quat::IDENTITY,
        );
        let mut bp = GridBroadPhase::new(2.0, 0.01);
        assert!(bp.compute_pairs(&b, &[], &[], &SerialJobSystem).is_empty());
    }

    #[test]
    pub(crate) fn deterministic_output() {
        let mut b = world();
        for k in 0..50 {
            let x = (k % 10) as f32 * 1.1;
            let z = (k / 10) as f32 * 1.1;
            b.push_dynamic(
                Shape::Sphere { radius: 0.5 },
                Vec3::new(x, 1.0, z),
                Quat::IDENTITY,
                1.0,
            );
        }
        let mut bp = GridBroadPhase::new(2.0, 0.01);
        let p1 = bp.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
        let p2 = bp.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
        assert_eq!(p1, p2);
    }

    /// 外部直接搬动睡眠体/静态体：它们自己不查询，但清醒体的旧候选缓存必须
    /// 失效且树内代理必须移动，否则新重叠永远不会产出碰撞对。
    #[test]
    pub(crate) fn external_pose_change_moves_sleeping_and_static_proxies() {
        let mut b = world();
        let d = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0,
        );
        let s = b.push_static(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(10.0, 0.0, 0.0),
            Quat::IDENTITY,
        );
        let sl = b.push_dynamic(
            Shape::Box {
                half: Vec3::splat(0.5),
            },
            Vec3::new(20.0, 0.0, 0.0),
            Quat::IDENTITY,
            1.0,
        );
        b.awake[sl as usize] = false;
        let active = [d];
        let mut bp = BvhBroadPhase::new(0.01);
        assert!(bp
            .compute_pairs_active(&b, &[], &[], &active, &SerialJobSystem)
            .is_empty());
        // 静态体与睡眠体都被直接搬进清醒体的范围（绕过 awake/活跃列表）。
        b.position[s as usize] = Vec3::new(0.5, 0.0, 0.0);
        b.position[sl as usize] = Vec3::new(-0.5, 0.0, 0.0);
        let got = bp
            .compute_pairs_query(BroadPhaseQuery {
                bodies: &b,
                hf_bounds: &[],
                provider_bounds: &[],
                active: &active,
                pose_changed: &[s, sl],
                versions: vxl_phys_core::StateVersions::default(),
                jobs: &SerialJobSystem,
            })
            .to_vec();
        let mut want = vec![(d.min(s), d.max(s)), (d.min(sl), d.max(sl))];
        want.sort_unstable();
        assert_eq!(got, want);
        // 无新外部位姿变更也应继续命中这批已移动的代理。
        let again = bp
            .compute_pairs_query(BroadPhaseQuery {
                bodies: &b,
                hf_bounds: &[],
                provider_bounds: &[],
                active: &active,
                pose_changed: &[],
                versions: vxl_phys_core::StateVersions::default(),
                jobs: &SerialJobSystem,
            })
            .to_vec();
        assert_eq!(again, want);
    }

    /// 固定种子随机差分：随机移动活跃体、切换动态体睡眠、直接搬动睡眠/静态体，
    /// 增量路径的配对与存储 AABB 必须逐帧等同「从零全量重建」的宽相。
    #[test]
    pub(crate) fn randomized_incremental_changed_matches_full_rebuild() {
        fn next_u32(state: &mut u32) -> u32 {
            let mut x = *state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            *state = x;
            x
        }
        let mut rng = 0x5eed_cafeu32;
        let mut b = world();
        for k in 0..8 {
            b.push_static(
                Shape::Box {
                    half: Vec3::new(0.5, 0.25, 0.5),
                },
                Vec3::new((k % 4) as f32 * 2.0 - 3.0, -0.25, (k / 4) as f32 * 2.0),
                Quat::IDENTITY,
            );
        }
        for k in 0..48u32 {
            let r1 = next_u32(&mut rng) as f32 / u32::MAX as f32;
            let r2 = next_u32(&mut rng) as f32 / u32::MAX as f32;
            let r3 = next_u32(&mut rng) as f32 / u32::MAX as f32;
            let pos = Vec3::new(r1 * 8.0 - 4.0, 0.3 + r2 * 2.0, r3 * 8.0 - 4.0);
            let shape = Shape::Box {
                half: Vec3::splat(0.3),
            };
            if k % 7 == 0 {
                b.push_kinematic(shape, pos, Quat::IDENTITY);
            } else {
                b.push_dynamic(shape, pos, Quat::IDENTITY, 1.0);
            }
        }
        let mut bp = BvhBroadPhase::new(0.01);
        let mut versions = vxl_phys_core::StateVersions::default();
        for frame in 0..80u32 {
            let n = b.len();
            let mut changed: Vec<u32> = Vec::new();
            // 随机切睡眠（仅动态体）；睡眠集合变化同步推进世界版本号。
            for i in 0..n {
                if b.is_dynamic(i) && next_u32(&mut rng).is_multiple_of(11) {
                    b.awake[i] = !b.awake[i];
                    versions.sleep = versions.sleep.wrapping_add(1);
                }
            }
            // 随机移动若干体（含睡眠/静态/活跃）并记录位置改写体号。
            for i in 0..n {
                if !next_u32(&mut rng).is_multiple_of(5) {
                    continue;
                }
                let dx = (next_u32(&mut rng) % 2001) as f32 / 1000.0 - 1.0;
                let dz = (next_u32(&mut rng) % 2001) as f32 / 1000.0 - 1.0;
                let dy = (next_u32(&mut rng) % 401) as f32 / 1000.0 - 0.2;
                b.position[i].x += dx * 0.3;
                b.position[i].y = (b.position[i].y + dy * 0.2).max(0.05);
                b.position[i].z += dz * 0.3;
                changed.push(i as u32);
            }
            changed.sort_unstable();
            changed.dedup();
            let active: Vec<u32> = (0..n as u32)
                .filter(|&i| {
                    let i = i as usize;
                    b.is_dynamic_or_kinematic(i) && b.awake[i]
                })
                .collect();
            let got = bp
                .compute_pairs_query(BroadPhaseQuery {
                    bodies: &b,
                    hf_bounds: &[],
                    provider_bounds: &[],
                    active: &active,
                    pose_changed: &changed,
                    versions,
                    jobs: &SerialJobSystem,
                })
                .to_vec();
            let mut full = BvhBroadPhase::new(0.01);
            let want = full.compute_pairs(&b, &[], &[], &SerialJobSystem).to_vec();
            assert_eq!(got, want, "pairs diverged at frame {frame}");
            for i in 0..n {
                assert_eq!(
                    bp.stored_aabb(i),
                    full.stored_aabb(i),
                    "AABB stale at frame {frame}, body {i}"
                );
            }
        }
    }
}
