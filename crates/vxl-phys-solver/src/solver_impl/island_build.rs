//! **分岛构建**（并查集 + 岛桶）—— `solver_impl` 的**子模块**。
//!
//! **为什么拆出来**：`solver_impl.rs` 顶在 god 门**文件行数棘轮**（只准减），而「1) 并查集分岛 +
//! 2) 岛桶」是独立关注点（被 `solve_phase` 与 `tier_phase::solve_phase_tier` **两条**编排链共用，
//! 卡上求解档正是第二个调用方）。选子模块而非新文件是因为 `solver/lib.rs` 加 `mod` 就顶棘轮，
//! 且**子模块能直接看见父模块私有项**；两个方法写成 `pub(crate)`（父模块看不见子模块私有项）。
use crate::{find_small_root, union_small_root};
use crate::{ImpulseSolver, Island};
use vxl_phys_core::BodySet;
use vxl_phys_narrow::Manifold;

impl ImpulseSolver {
    /// 1) 并查集分岛（直接对流形；双静态对不入岛）。固定规则：小索引为根（确定性）。
    ///    ⚠️ **运动学体进岛**（A 档，`PLAN-kinematic.md` §2）：判据是"**非静态 × 非静态**"。
    ///    代价已实测并被接受：一部平台会把它托着的所有塔并成**一个**岛
    ///    （探针⑦：静态支撑 7 个岛 → 动态/运动学支撑 1 个岛），而本仓并行是岛级。
    ///    缓冲跨帧复用（`self.parent`），避免每帧 20 万级 alloc/fill。
    pub(crate) fn build_union_find(
        &mut self,
        bodies: &BodySet,
        manifolds: &[Manifold],
    ) -> Vec<u32> {
        let n = bodies.len();
        let mut parent = std::mem::take(&mut self.parent);
        if parent.len() < n {
            parent.resize(n, 0);
        }
        if self.active_hint_on {
            // 稀疏路径：只有活跃体与流形两端会被 find 访问；逐一对位即可，不再每子步
            // 写满 `parent[0..n]`（10 万体 = 400 KB/子步）。
            for &bi in &self.island_awake {
                parent[bi as usize] = bi;
            }
            for m in manifolds {
                parent[m.a as usize] = m.a;
                parent[m.b as usize] = m.b;
            }
        } else {
            parent.clear();
            parent.extend(0..n as u32);
        }
        for m in manifolds {
            let (a, b) = (m.a as usize, m.b as usize);
            if bodies.is_dynamic_or_kinematic(a) && bodies.is_dynamic_or_kinematic(b) {
                union_small_root(&mut parent, m.a, m.b);
            }
        }
        parent
    }

    /// 2) 岛桶。体按索引升序；岛内流形按全局流形序（§4.14 确定性模式）。
    ///    只有「与清醒体连通」的体参与建岛：
    ///    - 第一遍：清醒动体建岛（睡眠体不建岛 → 全睡眠帧岛构建 ≈ O(查是否为空)）；
    ///    - 第二遍：睡眠动体若其连通分量已被激活（root 已在槽位表）则并入——
    ///      保证「被撞唤醒」的接触对里有沉睡侧的体（求解冲量要施加到它并唤醒）。
    ///
    ///    岛池跨帧复用（Vec 容量保留），全清醒场景（10 万岛）不再逐帧分配。
    pub(crate) fn fill_island_buckets(
        &mut self,
        bodies: &BodySet,
        manifolds: &[Manifold],
        parent: &mut [u32],
    ) -> (Vec<Island>, usize) {
        let n = bodies.len();
        let mut awake_list = std::mem::take(&mut self.island_awake);
        if self.active_hint_on {
            // 调用方（World）已按同样条件、升序预填活跃列表 ⇒ 跳过 N 扫描。
            self.active_hint_on = false;
        } else {
            awake_list.clear();
            for i in 0..n {
                if bodies.is_dynamic_or_kinematic(i) && bodies.awake[i] {
                    awake_list.push(i as u32);
                }
            }
        }
        let mut roots = std::mem::take(&mut self.island_roots);
        let mut root_stamp = std::mem::take(&mut self.island_root_stamp);
        let mut gen = self.island_root_gen.wrapping_add(1);
        if gen == 0 {
            root_stamp.fill(0);
            gen = 1;
        }
        self.island_root_gen = gen;
        if roots.len() < n {
            roots.resize(n, 0);
            root_stamp.resize(n, 0);
        }
        let mut pool = std::mem::take(&mut self.island_pool);
        let mut islands_used = 0usize;
        for &bi in &awake_list {
            let r = find_small_root(parent, bi) as usize;
            let slot = if root_stamp[r] == gen {
                roots[r] as usize
            } else {
                if islands_used == pool.len() {
                    pool.push(Island {
                        bodies: Vec::new(),
                        manifs: Vec::new(),
                    });
                }
                let s = islands_used;
                pool[s].bodies.clear();
                pool[s].manifs.clear();
                islands_used += 1;
                root_stamp[r] = gen;
                roots[r] = s as u32;
                s
            };
            pool[slot].bodies.push(bi);
        }
        if islands_used != 0 {
            // 睡眠侧并入：只有出现在流形端点的动态睡眠体才可能与清醒岛连通；
            // 收集后升序去重，保持与旧「扫全表升序」相同的岛内体序。
            let mut sleep = std::mem::take(&mut self.island_sleep);
            sleep.clear();
            for m in manifolds {
                for bi in [m.a, m.b] {
                    let i = bi as usize;
                    if bodies.is_dynamic(i) && !bodies.awake[i] {
                        sleep.push(bi);
                    }
                }
            }
            sleep.sort_unstable();
            sleep.dedup();
            for &bi in &sleep {
                let r = find_small_root(parent, bi) as usize;
                if root_stamp[r] == gen {
                    pool[roots[r] as usize].bodies.push(bi);
                }
            }
            self.island_sleep = sleep;
            for (mi, m) in manifolds.iter().enumerate() {
                let (a, b) = (m.a as usize, m.b as usize);
                if !bodies.is_dynamic(a) && !bodies.is_dynamic(b) {
                    continue;
                }
                let root = if bodies.is_dynamic(a) {
                    find_small_root(parent, m.a)
                } else {
                    find_small_root(parent, m.b)
                } as usize;
                if root_stamp[root] == gen {
                    pool[roots[root] as usize].manifs.push(mi);
                }
            }
        }
        self.island_awake = awake_list;
        self.island_roots = roots;
        self.island_root_stamp = root_stamp;
        (pool, islands_used)
    }
}
