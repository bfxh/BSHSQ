//! bvh_phase：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;

/// 增量 BVH 宽相（§2.3 主路径）。
///
/// - 代理更新按体索引升序（确定性）；树跨帧保持（增量 refit/平衡）；
/// - fat margin = 2×skin（≥ 2cm），静置帧零树操作；
/// - M1 不提供删体 API（`World` 无删体），叶子与体索引一一对应。
///
/// **宽节点（8 路）实测结论（T2 尾，2026-09-13）**：`wide::WideBvh` 已按其
/// 验收接入过一版，树峰 7.34 → **3.10ms**（叶含 8 体 ⇒ 多数移动落在叶盒内、
/// 免 refit），但查询均 7.47 → **14.68ms**、峰 22.64 → **33.50ms**——
/// 叶粒度让候选数 8×（实测 候选均 **208 万/tick**，真实接触对仅 ≈2.25/体），
/// **候选体域构成诊断开关**（编译期；默认 `false` ⇒ **零开销**，与 solver 侧 `SLEEP_DIAG_DEEP` 同款先例）。
///
/// 用途（issue #4「宽相候选过滤的访存局部性」）：过滤要为每条候选读 `aabbs[j]`——按**全局体号**索引的
/// 4.8MB 冷数组。若候选里**绝大多数是静态/睡眠体**（位置根本不变），就该给它们建一份只读紧凑副本
/// （甚至单独一段索引）⇒ 这才是"紧凑 AABB"杠杆的正确形状；若不然，那条杠杆也该否掉。
/// **为什么必须关档**：分类要额外读 `body_type[j]` / `awake[j]` 两个冷数组（与 `aabbs[j]` 同款随机访问）
/// ⇒ 常态开着会真花掉被测量的那份时间（8B 量级 20 万候选 × ~20 ns ≈ 4 ms/tick）。
pub const CAND_KIND_DIAG: bool = false;

/// 查询是**候选受限**而非遍历受限 ⇒ 净负收益，**回退**（详见 docs/M1-PLAN.md）。
pub struct BvhBroadPhase {
    pub(crate) tree: DynamicBvh,
    pub(crate) skin: f32,
    /// 当前子步 dt（`set_step` 注入；速度自适应 fat 边距用）。
    pub(crate) dt: f32,
    pub(crate) leaves: Vec<u32>,
    /// 精确 AABB（含 skin 膨胀），与树内 fat AABB 分离。
    pub(crate) aabbs: Vec<Aabb>,
    pub(crate) pairs: Vec<(u32, u32)>,
    /// 查询缓存（M1 T2 查询提速）：每体候选列表（arena 偏移/长度）+ 上次查询
    /// 所用 fat 盒。完备性：树不变式「精确盒 ⊆ fat 盒」+ 缓存 fat 盒自上次
    /// 查询未变 ⇒ 两体 fat 盒若在末态相交则在上次查询时已相交——候选必然
    /// 已入表（逃出缓存盒或树代理被重插时失效重查；配对双侧发射 + 去重）。
    pub(crate) cache_fat: Vec<Aabb>,
    /// 查询缓存代际：睡眠翻转只递增此代际（O(1)），不再整表 `fill` 失效；
    /// 每体缓存有效性 = `cache_stamp[i] == cache_epoch`。
    pub(crate) cache_epoch: u32,
    pub(crate) cache_stamp: Vec<u32>,
    /// 上一次“非空活跃查询”的序号：只有「上一拍没在活跃表里」的体才视为刚醒，
    /// 单独失效它的候选缓存（替代睡眠版本变化的全局代际失效）。
    pub(crate) active_seq: u32,
    pub(crate) active_mark: Vec<u32>,
    pub(crate) cand_off: Vec<u32>,
    pub(crate) cand_len: Vec<u32>,
    pub(crate) cand_arena: Vec<u32>,
    /// 上一次宽相查询看到的世界睡眠版本（`StateVersions::sleep`）。
    /// 版本变化即等价于旧 `detect_sleep_flip` 的翻转帧：整体递增查询缓存代际。
    pub(crate) sleep_version: Option<u64>,
    /// 诊断：上一帧各子阶段耗时（µs）：(AABB, 树更新/重建, 查询, 排序)。
    pub last_breakdown_us: (u64, u64, u64, u64),
    /// 诊断：上一帧候选总数（查询返回的候选条目数之和）——候选粒度/b 因子审计。
    pub last_cand_total: usize,
    /// 诊断：上一帧**候选来源拆分** `(复用体, 新遍历体, 复用候选, 新遍历候选)`。
    /// 语义与用途见 `trait_phase.rs` 的 `cand_split` 注（纯计数，不进哈希）。
    pub last_cand_split: (usize, usize, usize, usize),
    /// 诊断（仅 `CAND_KIND_DIAG` 开时填）：被过滤的候选按**体域**计数 `(静态, 睡眠, 清醒)`。
    pub last_cand_kind: (usize, usize, usize),
    /// 诊断：**查询相位的两段拆分** `(逃逸重查 µs, 精确过滤 µs)`（上一子步快照，与 `last_breakdown_us` 同口径）。
    ///
    /// 为什么要它（issue #4 的判据入口）：`last_breakdown_us.2`（"查询"）把 `refresh_candidates`
    /// 与 `collect_pairs` **混在一起** ⇒ 算不出"**每次逃逸花多少**"。配上同场景的逃逸次数
    /// （`last_cand_split.1`）就能判断：大头在**逃逸次数**（该动缓存盒判据）还是在**逃逸后的簿记**
    /// （arena append / `cand_off`/`cand_len`/`cache_fat` 写）。**纯计时，不进哈希。**
    pub last_query_split_us: (u64, u64),
    /// 诊断：重查次数按**来源**拆分（跨子步累加，harness 每 tick 调 `reset_query_split()` 清零）：
    /// `(翻转帧全清导致的重查, 非翻转帧的重查)`。
    ///
    /// 为什么要拆（2026-10-04 审计）：`detect_sleep_flip` 在**任一睡眠翻转帧**会把**整个**
    /// `cache_fat` 置 `Aabb::EMPTY`（`:138-142`）⇒ 那一 tick 的"重查"≈**全体清醒体**，是**物理驱动、
    /// 与 K 无关的尖峰**；而 K 真正影响的是非翻转帧那部分（代理盒变化 + 真逃出自缓存盒）。
    /// 混在一起读 K 会得到"非单调"的假象（实测踩到）。
    pub last_escape_split: (usize, usize),
    /// 诊断：**整 tick 累加**的四段耗时（µs）—— 口径见 `trait_phase::breakdown_us_tick`
    /// （`last_breakdown_us` 是"上一子步快照"，多子步时只看得到最后一拍）。
    pub tick_breakdown_us: (u64, u64, u64, u64),
}

impl BvhBroadPhase {
    pub fn new(skin: f32) -> Self {
        Self {
            tree: DynamicBvh::new((skin * 2.0).max(0.02)),
            skin,
            dt: 1.0 / 60.0,
            leaves: Vec::new(),
            aabbs: Vec::new(),
            pairs: Vec::new(),
            cache_fat: Vec::new(),
            cache_epoch: 1,
            cache_stamp: Vec::new(),
            active_seq: 0,
            active_mark: Vec::new(),
            cand_off: Vec::new(),
            cand_len: Vec::new(),
            cand_arena: Vec::new(),
            sleep_version: None,
            last_breakdown_us: (0, 0, 0, 0),
            last_cand_total: 0,
            last_cand_split: (0, 0, 0, 0),
            last_cand_kind: (0, 0, 0),
            last_query_split_us: (0, 0),
            last_escape_split: (0, 0),
            tick_breakdown_us: (0, 0, 0, 0),
        }
    }

    /// **速度自适应 fat 盒**（M1 宽相提速的核心开关之一）：轴 `k` 边距 = `base + |v_k|·dt·K`，
    /// **各轴独立**、上钳 0.5m/轴。旧档上限 0.25 在查询缓存 + 就地生长到位后放宽（T2 第十四段）：
    /// 宽 fat 盒只增**候选数**不再增**遍历数**（缓存命中时零遍历）⇒ 快体多占候选换逃逸率降。
    ///
    /// **2026-10-06 由「各向同性」改「各轴独立」**（issue #4 剩下的方向）：旧式用 `|v|`（L2）
    /// 同时撑大三个轴 ⇒ 纯 x 向快体在 y/z 白拿同样边距——只贡献候选、不贡献覆盖。改各轴取
    /// **该轴自己的位移预算**后每轴都能撑 K 个 tick（与原式沿运动轴**等价**），y/z 不再被白撑
    /// ⇒ 候选数↓、逃逸率不变。确定性：只由（速度, dt）决定 ⇒ 同状态同盒同树形。
    ///
    /// **K 的标定（2026-09-14，8B）**：查询拆段实测成本几乎全在「逃逸重查」（8.08ms）而精确过滤
    /// 只有 1.22ms（3.8ns/条）⇒ 杠杆是**逃逸频率**（修正此前的 32ns/条归因；W2/W7「边距不是杠杆」
    /// 也据此改判为「收窄有害、放大才是方向」）。K 扫描 1.5→6→12 后取 **K=6**（broad 均
    /// 17.03→**14.67**、峰 43.50→43.02、树 均 2.65→**1.77**；K=12 峰反涨）；**逐位中性**（配对仍
    /// 精确过滤 ⇒ 物理不变；`m0_gates` 哈希不变）。完整负结果见 issue #4。
    #[inline]
    #[rustfmt::skip] // rustfmt 会把 `Vec3::new`/结构体字面量撑成 11 行 ⇒ 行数棘轮付不起（本仓已有先例）
    pub(crate) fn fat_box_for(&self, exact: &Aabb, v: Vec3) -> Aabb {
        let b = Vec3::splat((self.skin * 2.0).max(0.02));
        let m = (v.abs() * (self.dt * 6.0) + b).min(Vec3::splat(0.5));
        Aabb { min: exact.min - m, max: exact.max + m }
    }

    /// 树高（诊断/负载审计：健康树 ≈ 1.4·log2(n)）。
    pub fn tree_height(&self) -> u32 {
        self.tree.root_height()
    }

    /// 诊断：宽相存储的精确 AABB（可视化/验证用，§12.3 调试可视化钩子）。
    pub fn stored_aabb(&self, i: usize) -> Option<Aabb> {
        self.aabbs.get(i).copied()
    }
}

impl BvhBroadPhase {
    /// 0.5) 睡眠集合版本检查（取代逐帧比较 `prev_active` 列表）：
    ///      `StateVersions::sleep` 递增表示任一体的「参与查询」位发生了变化。
    ///      原因：睡眠侧不查询，其新邻居只能靠清醒侧查询兜底；而清醒侧可能因
    ///      未逃出自身 fat 盒而复用旧候选表 → 漏对。版本变化 ⇒ 整体代际失效。
    ///      确定性：只读单调版本号，与线程数无关。
    fn sync_sleep_version(&mut self, versions: StateVersions) -> bool {
        match self.sleep_version {
            Some(v) if v == versions.sleep => false,
            old => {
                self.sleep_version = Some(versions.sleep);
                old.is_some()
            }
        }
    }

    /// 整体失效所有活跃体的查询缓存（O(1) 代际递增；回绕到 0 时清一次表）。
    fn bump_cache_epoch(&mut self) {
        self.cache_epoch = self.cache_epoch.wrapping_add(1);
        if self.cache_epoch == 0 {
            self.cache_fat.fill(Aabb::EMPTY);
            self.cache_stamp.fill(0);
            self.cache_epoch = 1;
        }
    }

    /// 0) AABB 计算：纯函数按下标写槽位（§6 并行契约）。分块并行且
    ///    spawn 数受控（for_each_chunk_mut：≤ threads−1，禁止线程爆炸）。
    ///    门槛 32768：单体内 AABB ≈ 30ns，低于此并行开销（≈0.6ms 启动）不划算（⚠️ 与窄相的 2048 不是同一个量：那边每对 µs 级）。
    fn update_aabbs(
        &mut self,
        bodies: &BodySet,
        hf_bounds: &[Aabb],
        provider_bounds: &[Aabb],
        threads: usize,
    ) {
        let aabbs = &mut self.aabbs;
        let skin = self.skin;
        let bodies_ref: &BodySet = bodies;
        let hfs: &[Aabb] = hf_bounds;
        vxl_phys_core::schedule::for_each_chunk_mut(
            aabbs,
            threads,
            131_072,
            |start, _len, slot| {
                for (k, s) in slot.iter_mut().enumerate() {
                    let i = start + k;
                    *s = shape_aabb(
                        &bodies_ref.shape[i],
                        bodies_ref.position[i],
                        bodies_ref.rot(i),
                        skin,
                        hfs,
                        provider_bounds,
                    );
                }
            },
        );
    }

    /// 0b) 增量 AABB：只重算活跃体（静态/睡眠体的 AABB 位置未变，沿用旧值）。
    fn update_aabbs_active(
        &mut self,
        bodies: &BodySet,
        hf_bounds: &[Aabb],
        provider_bounds: &[Aabb],
        active: &[u32],
    ) {
        let aabbs = &mut self.aabbs;
        let skin = self.skin;
        for &ii in active {
            let i = ii as usize;
            if i >= aabbs.len() || !bodies.is_dynamic_or_kinematic(i) || !bodies.awake[i] {
                continue;
            }
            aabbs[i] = shape_aabb(
                &bodies.shape[i],
                bodies.position[i],
                bodies.rot(i),
                skin,
                hf_bounds,
                provider_bounds,
            );
        }
    }

    /// 0c) 外部位姿改写：只重算被写过的体（含睡眠/静态体），避免全表重算。
    fn update_aabbs_changed(
        &mut self,
        bodies: &BodySet,
        hf_bounds: &[Aabb],
        provider_bounds: &[Aabb],
        changed: &[u32],
    ) {
        let aabbs = &mut self.aabbs;
        let skin = self.skin;
        let n = bodies.len();
        for &ii in changed {
            let i = ii as usize;
            if i >= n || i >= aabbs.len() {
                continue;
            }
            aabbs[i] = shape_aabb(
                &bodies.shape[i],
                bodies.position[i],
                bodies.rot(i),
                skin,
                hf_bounds,
                provider_bounds,
            );
        }
    }

    /// 1) 代理更新（需要重建：中位分裂全量重建；否则增量只动清醒体）。
    ///    面积启发式对结构化插入序（网格行优先）会链化，
    ///    阈值 = 3·log2(n) + 16（确定性纯函数，不依赖时序）。
    ///    树变异按体索引升序串行（结构操作不可并行）。
    ///    返回是否因搬动**非查询侧**（睡眠/静态）代理而必须整体失效查询缓存代际。
    fn update_proxies(
        &mut self,
        bodies: &BodySet,
        n: usize,
        rebuild_due: bool,
        active: &[u32],
        changed: &[u32],
    ) -> bool {
        if n >= 32 && (self.leaves.is_empty() || rebuild_due) {
            let items: Vec<(u32, Aabb)> = (0..n).map(|i| (i as u32, self.aabbs[i])).collect();
            self.leaves = self.tree.rebuild(&items);
            // 全量重建：所有缓存失效（代理盒全部重设）。
            self.cache_fat.clear();
            self.cache_fat.resize(n, Aabb::EMPTY);
            return false;
        }
        if self.leaves.len() != n {
            // 树新增叶子会改变查询结果：既有查询缓存必须整体失效（EMPTY ⇒ contains 恒假），
            // 否则活跃体的旧候选表看不到新插入的静态/睡眠体（它们不发查询，不能靠双侧发射补）。
            self.cache_fat.clear();
            self.cache_fat.resize(n, Aabb::EMPTY);
            // 首次插入 / 新体加入：沿用按索引升序的逐体分派（含补插新叶）。
            for i in 0..n {
                if (i as u32) >= self.leaves.len() as u32 {
                    self.leaves.push(self.tree.insert(i as u32, self.aabbs[i]));
                } else if bodies.is_dynamic_or_kinematic(i) && bodies.awake[i] {
                    let fat = self.fat_box_for(&self.aabbs[i], bodies.linvel[i]);
                    let (nl, changed_proxy) =
                        self.tree
                            .move_proxy_scaled(self.leaves[i], self.aabbs[i], fat);
                    if changed_proxy {
                        self.leaves[i] = nl;
                        self.cache_fat[i] = Aabb::EMPTY;
                    }
                }
            }
            for &ii in changed {
                let i = ii as usize;
                if i >= n || i >= self.leaves.len() {
                    continue;
                }
                let fat = self.fat_box_for(&self.aabbs[i], bodies.linvel[i]);
                let (nl, moved) = self
                    .tree
                    .move_proxy_scaled(self.leaves[i], self.aabbs[i], fat);
                if moved {
                    self.leaves[i] = nl;
                    self.cache_fat[i] = Aabb::EMPTY;
                }
            }
            return false;
        }
        // 稳态：只有活跃体的代理需要更新；睡眠/静态代理保持树内原位。
        for &ii in active {
            let i = ii as usize;
            if i >= n || !bodies.is_dynamic_or_kinematic(i) || !bodies.awake[i] {
                continue;
            }
            // M1：速度自适应边距——快速体在其 fat 盒内连续多帧零结构操作。
            let fat = self.fat_box_for(&self.aabbs[i], bodies.linvel[i]);
            let (nl, changed_proxy) =
                self.tree
                    .move_proxy_scaled(self.leaves[i], self.aabbs[i], fat);
            if changed_proxy {
                // 代理盒变化（就地生长或重插）→ 查询缓存失效（T2）。
                self.leaves[i] = nl;
                self.cache_fat[i] = Aabb::EMPTY;
            }
        }
        // 外部直接改写睡眠/静态体位姿：它们不发查询，必须移动树内代理并让所有活跃体的
        // 旧候选缓存失效；否则移动后的障碍物不会与清醒体产生新配对。
        let mut moved_extra = false;
        for &ii in changed {
            let i = ii as usize;
            if i >= n {
                continue;
            }
            let fat = self.fat_box_for(&self.aabbs[i], bodies.linvel[i]);
            let (nl, moved) = self
                .tree
                .move_proxy_scaled(self.leaves[i], self.aabbs[i], fat);
            if moved {
                self.leaves[i] = nl;
                self.cache_fat[i] = Aabb::EMPTY;
                moved_extra = true;
            }
        }
        moved_extra
    }

    /// 查询块数（刷新段与过滤段**共用同一划分**）：块序 = 体区间序 ⇒ 合并确定性。
    fn query_chunks(threads: usize, n_dyns: usize) -> usize {
        if threads > 1 && n_dyns >= 4096 {
            n_dyns.div_ceil(n_dyns.div_ceil(threads))
        } else {
            1
        }
    }

    /// 2a) 候选重查：仅对逃出缓存 fat 盒的体重走树（只读树；每块本地 arena + 条目表），
    ///     随后串行合并。条目 = (体, 本地偏移, 长度, fat 盒)。
    fn refresh_candidates(
        &mut self,
        bodies: &BodySet,
        threads: usize,
        dyns: &[u32],
        flip_frame: bool,
    ) {
        let n_chunks = Self::query_chunks(threads, dyns.len());
        let chunk_len = dyns.len().div_ceil(n_chunks);
        // 条目 = (体, 本地偏移, 长度, fat 盒) + 本块的**候选来源计数** `(复用体, 复用候选)`。
        type RefreshChunk = (Vec<u32>, Vec<(u32, u32, u32, Aabb)>, (usize, usize));
        let mut refresh: Vec<RefreshChunk> = (0..n_chunks)
            .map(|_| (Vec::new(), Vec::new(), (0usize, 0usize)))
            .collect();
        {
            let this = &*self;
            let dyns_ref: &[u32] = dyns;
            let bodies_ref: &BodySet = bodies;
            vxl_phys_core::schedule::for_each_chunk_mut(
                &mut refresh,
                threads,
                2,
                |start_slot, _len, slots| {
                    let mut tmp: Vec<u32> = Vec::new();
                    for (k, (arena, entries, reused)) in slots.iter_mut().enumerate() {
                        let oi = start_slot + k;
                        let start = oi * chunk_len;
                        let end = ((oi + 1) * chunk_len).min(dyns_ref.len());
                        for &i in &dyns_ref[start..end] {
                            let iu = i as usize;
                            let exact = this.aabbs[iu];
                            if this.cache_stamp[iu] == this.cache_epoch
                                && this.cache_fat[iu].contains(&exact)
                            {
                                // 未逃出缓存盒：候选复用（上拍的候选表继续用）——只计数。
                                reused.0 += 1;
                                reused.1 += this.cand_len[iu] as usize;
                                continue;
                            }
                            let fat = this.fat_box_for(&exact, bodies_ref.linvel[iu]);
                            this.tree.query(&fat, &mut tmp);
                            let base = arena.len() as u32;
                            arena.extend_from_slice(&tmp);
                            entries.push((i, base, tmp.len() as u32, fat));
                        }
                    }
                },
            );
        }
        let mut cand_total = 0usize;
        let mut fresh_bodies = 0usize;
        let (mut reused_bodies, mut reused_cands) = (0usize, 0usize);
        for (arena, entries, reused) in refresh {
            let arena_base = self.cand_arena.len() as u32;
            self.cand_arena.extend_from_slice(&arena);
            fresh_bodies += entries.len();
            reused_bodies += reused.0;
            reused_cands += reused.1;
            for (i, off, len, fat) in entries {
                let iu = i as usize;
                self.cand_off[iu] = arena_base + off;
                self.cand_len[iu] = len;
                self.cache_fat[iu] = fat;
                self.cache_stamp[iu] = self.cache_epoch;
                cand_total += len as usize;
            }
        }
        self.last_cand_total = cand_total;
        // 拆分：复用侧的候选数取"上拍表长"（本拍未重查 ⇒ 表的长度未变）。
        self.last_cand_split = (reused_bodies, fresh_bodies, reused_cands, cand_total);
        // 重查按**来源**拆（见 `last_escape_split` 注）：翻转帧那部分是物理尖峰、与 K 无关。
        if flip_frame {
            self.last_escape_split.0 += fresh_bodies;
        } else {
            self.last_escape_split.1 += fresh_bodies;
        }
    }

    /// 2b) 精确过滤 + 并行收集（dyn-dyn 双侧发射由最终排序去重收敛；dyn-static 由动体侧发起）。
    fn collect_pairs(&mut self, bodies: &BodySet, threads: usize, dyns: &[u32]) {
        let n_chunks = Self::query_chunks(threads, dyns.len());
        let chunk_len = dyns.len().div_ceil(n_chunks);
        let mut outs: Vec<Vec<(u32, u32)>> = vec![Vec::new(); n_chunks];
        {
            let this = &*self;
            let dyns_ref: &[u32] = dyns;
            vxl_phys_core::schedule::for_each_chunk_mut(
                &mut outs,
                threads,
                2,
                |start_slot, _len, slots| {
                    // slots[k] = outs[start_slot + k]（块内逐槽对应各自的体区间）。
                    for (k, co) in slots.iter_mut().enumerate() {
                        let oi = start_slot + k;
                        let start = oi * chunk_len;
                        let end = ((oi + 1) * chunk_len).min(dyns_ref.len());
                        for &i in &dyns_ref[start..end] {
                            let iu = i as usize;
                            let off = this.cand_off[iu] as usize;
                            let len = this.cand_len[iu] as usize;
                            for &j in &this.cand_arena[off..off + len] {
                                let ju = j as usize;
                                if ju == iu {
                                    continue;
                                }
                                if this.aabbs[iu].overlaps(&this.aabbs[ju]) {
                                    let (a, b) = if iu < ju { (i, j) } else { (j, i) };
                                    co.push((a, b));
                                }
                            }
                        }
                    }
                },
            );
        }
        for mut co in outs {
            self.pairs.append(&mut co);
        }
        // **候选的体域构成**（仅诊断档，见 `CAND_KIND_DIAG`）：静态 / 睡眠 / 清醒各占多少。
        // 决定"给位置不变的体建只读紧凑 AABB 副本"这条杠杆能否成立。
        self.last_cand_kind = (0, 0, 0);
        if CAND_KIND_DIAG {
            self.last_cand_kind = self.cand_kind_counts(bodies, dyns);
        }
    }

    /// `CAND_KIND_DIAG` 的分类遍历。**抽成独立函数**：内联在 `collect_pairs` 里会把它顶过
    /// `cyc-gate` 的 soft 阈值（2026-10-04 CI 实测抓到的 —— 本地漏跑 `local_gate` 是我的疏漏）。
    fn cand_kind_counts(&self, bodies: &BodySet, dyns: &[u32]) -> (usize, usize, usize) {
        let (mut st, mut sl, mut aw) = (0usize, 0usize, 0usize);
        for &i in dyns {
            let iu = i as usize;
            let off = self.cand_off[iu] as usize;
            let len = self.cand_len[iu] as usize;
            for &j in &self.cand_arena[off..off + len] {
                let ju = j as usize;
                if !bodies.is_dynamic_or_kinematic(ju) {
                    st += 1;
                } else if bodies.awake[ju] {
                    aw += 1;
                } else {
                    sl += 1;
                }
            }
        }
        (st, sl, aw)
    }

    /// arena 压实（少见：仅当垃圾占比高时；重建各体偏移）。
    fn compact_arena(&mut self, dyns: &[u32]) {
        if self.cand_arena.len() > 4_000_000 {
            let mut fresh: Vec<u32> = Vec::with_capacity(self.cand_arena.len());
            for &i in dyns {
                let iu = i as usize;
                let off = self.cand_off[iu] as usize;
                let len = self.cand_len[iu] as usize;
                if len == 0 {
                    continue;
                }
                let noff = fresh.len() as u32;
                fresh.extend_from_slice(&self.cand_arena[off..off + len]);
                self.cand_off[iu] = noff;
            }
            self.cand_arena = fresh;
        }
    }
}

impl BroadPhase for BvhBroadPhase {
    /// 清空叶子表：下一次 `compute_pairs` 会看到 `leaves.len() != n` ⇒ `full = true`
    /// （AABB 全量重算 + 树重建 + `cache_fat` 失效），正是状态回滚后需要的路径。
    fn invalidate(&mut self) {
        // 树本身也必须清空：否则小世界（n<32 走逐体 insert 分支）会把新叶插进旧树，
        // 陈旧叶子与重复体号永久累积；同时清版本记忆，下一拍按翻转帧整体失效。
        self.tree.clear();
        self.leaves.clear();
        self.cache_fat.clear();
        self.sleep_version = None;
    }

    fn compute_pairs(
        &mut self,
        bodies: &BodySet,
        hf_bounds: &[Aabb],
        provider_bounds: &[Aabb],
        jobs: &dyn JobSystem,
    ) -> &[(u32, u32)] {
        // 无世界版本输入的兼容入口：保守清空缓存按完整重算处理，正确性优先。
        self.invalidate();
        let dyns: Vec<u32> = (0..bodies.len() as u32)
            .filter(|&i| {
                let i = i as usize;
                bodies.is_dynamic_or_kinematic(i) && bodies.awake[i]
            })
            .collect();
        self.compute_pairs_with_query(BroadPhaseQuery {
            bodies,
            hf_bounds,
            provider_bounds,
            active: &dyns,
            pose_changed: &[],
            versions: StateVersions::default(),
            jobs,
        })
    }

    fn compute_pairs_active(
        &mut self,
        bodies: &BodySet,
        hf_bounds: &[Aabb],
        provider_bounds: &[Aabb],
        active: &[u32],
        jobs: &dyn JobSystem,
    ) -> &[(u32, u32)] {
        self.invalidate();
        self.compute_pairs_with_query(BroadPhaseQuery {
            bodies,
            hf_bounds,
            provider_bounds,
            active,
            pose_changed: &[],
            versions: StateVersions::default(),
            jobs,
        })
    }

    fn compute_pairs_query(&mut self, query: BroadPhaseQuery<'_>) -> &[(u32, u32)] {
        self.compute_pairs_with_query(query)
    }

    fn query_aabb(&mut self, aabb: &Aabb, out: &mut Vec<u32>) {
        self.tree.query(aabb, out);
    }

    fn set_step(&mut self, dt: f32) {
        if dt > 0.0 && dt.is_finite() {
            self.dt = dt;
        }
    }

    fn breakdown_us(&self) -> (u64, u64, u64, u64) {
        self.last_breakdown_us
    }

    fn breakdown_us_tick(&self) -> (u64, u64, u64, u64) {
        self.tick_breakdown_us
    }

    fn reset_breakdown_tick(&mut self) {
        self.tick_breakdown_us = (0, 0, 0, 0);
    }

    fn tree_height(&self) -> u32 {
        self.tree.root_height()
    }

    fn cand_total(&self) -> usize {
        self.last_cand_total
    }

    fn cand_split(&self) -> (usize, usize, usize, usize) {
        self.last_cand_split
    }

    fn cand_kind(&self) -> (usize, usize, usize) {
        self.last_cand_kind
    }

    fn query_split_us(&self) -> (u64, u64) {
        self.last_query_split_us
    }

    fn reset_query_split(&mut self) {
        self.last_query_split_us = (0, 0);
        self.last_escape_split = (0, 0);
    }

    fn escape_split(&self) -> (usize, usize) {
        self.last_escape_split
    }
}

impl BvhBroadPhase {
    /// 只失效「这一次刚进入活跃表」的体：上一非空活跃调用里已经在场的体保留候选缓存。
    fn invalidate_newly_active(&mut self, n: usize, dyns: &[u32]) {
        let next = self.active_seq.wrapping_add(1);
        if next == 0 {
            self.bump_cache_epoch();
            self.active_seq = 1;
            self.active_mark.fill(0);
        } else {
            self.active_seq = next;
        }
        self.active_mark.resize(n, 0);
        self.cache_fat.resize(n, Aabb::EMPTY);
        let (seq, prev) = (self.active_seq, self.active_seq.wrapping_sub(1));
        for &ii in dyns {
            let iu = ii as usize;
            if iu >= n {
                continue;
            }
            if self.active_mark[iu] != prev {
                self.cache_fat[iu] = Aabb::EMPTY;
            }
            self.active_mark[iu] = seq;
        }
    }

    /// 宽相核心：调用方通过 [`BroadPhaseQuery`] 给出精确活跃体有序索引、外部直接
    /// 改过位姿的体号（可含睡眠/静态体）与世界单调版本；增量阶段只碰这些体。
    fn compute_pairs_with_query(&mut self, query: BroadPhaseQuery<'_>) -> &[(u32, u32)] {
        let bodies = query.bodies;
        let hf_bounds = query.hf_bounds;
        let provider_bounds = query.provider_bounds;
        let dyns = query.active;
        let changed = query.pose_changed;
        let jobs = query.jobs;
        // 计时走跨目标探针（wasm32 无时钟；原生不变）。
        let t_aabb = vxl_phys_core::probe::start();
        self.pairs.clear();
        let n = bodies.len();
        // 注：绝不 clear——AABB 数组跨帧保留（睡眠/静态体沿用上帧值，
        // 增量分支只重算清醒动体；clear 会把它们清成零 AABB）。
        if self.aabbs.len() > n {
            self.aabbs.truncate(n);
        }
        self.aabbs.resize(
            n,
            Aabb {
                min: Vec3::ZERO,
                max: Vec3::ZERO,
            },
        );
        let threads = jobs.threads();
        // 0.5) 睡眠集合版本变化 ⇒ 翻转帧全缓存失效。
        let flip_frame = self.sync_sleep_version(query.versions);
        if !dyns.is_empty() {
            self.invalidate_newly_active(n, dyns);
        }
        // 全量 AABB 分支与「是否重建树」**解耦**（T2）：AABB 本就增量维护——
        // 仅首次（叶子未建）/ 体数变化（新体）需要全量重算（否则静态体 /
        // 睡眠体会带着零 AABB 进树）；纯「树链化超限」的重建 tick 复用现有
        // AABB（旧实现让重建 tick 白付一次 20 万体全量 AABB ≈16ms）。
        // 非全量分支 = 增量：只处理「清醒动体」（睡眠体与静态体位置不变，
        // AABB 与树内代理均无需更新——稳态零树操作，M1 规模档的成败手）。
        let leaves_missing = self.leaves.len() != n;
        let rebuild_due = !leaves_missing && n >= 32 && {
            let limit = 3.0 * (n as f32).log2() + 16.0;
            self.tree.root_height() as f32 > limit
        };
        let full = leaves_missing;
        // 0) AABB 计算：纯函数按下标写槽位（§6 并行契约）。分块并行且
        //    spawn 数受控（for_each_chunk_mut：≤ threads−1，禁止线程爆炸）。
        //    门槛 32768：单体内 AABB ≈ 30ns，低于此并行开销（≈0.6ms 启动）不划算（⚠️ 与窄相的 2048 不是同一个量）。
        if full {
            self.update_aabbs(bodies, hf_bounds, provider_bounds, threads);
        } else {
            self.update_aabbs_active(bodies, hf_bounds, provider_bounds, dyns);
            if !changed.is_empty() {
                self.update_aabbs_changed(bodies, hf_bounds, provider_bounds, changed);
            }
        }
        let d_aabb = vxl_phys_core::probe::us(t_aabb);
        let t_tree = vxl_phys_core::probe::start();
        // 1) 代理更新（需要重建：中位分裂全量重建；否则增量只动清醒体 + 外部改写体）。
        //    面积启发式对结构化插入序（网格行优先）会链化，
        //    阈值 = 3·log2(n) + 16（确定性纯函数，不依赖时序）。
        //    树变异按体索引升序串行（结构操作不可并行）。
        let moved_extra = self.update_proxies(bodies, n, rebuild_due, dyns, changed);
        if moved_extra {
            // 睡眠/静态体被搬动：它们不查询，所有活跃体的旧候选表必须整体失效一次。
            self.bump_cache_epoch();
        }
        let d_tree = vxl_phys_core::probe::us(t_tree);
        let t_query = vxl_phys_core::probe::start();
        // 2) 清醒动体查询（dyn-dyn 双侧发射由最终排序去重收敛；dyn-static 由
        //    动体侧发起）。睡眠体不查询：沉睡体不产生新接触；被唤醒/被撞由对方（清醒体）的
        //    查询反向命中（睡眠叶仍在树内）。**运动学体在这张表里**（它是"会动的那一半"）：
        //    平台移动时由它发起查询，睡在它上面的载荷才会被反向命中（否则"平台穿过睡堆"）。
        //    查询缓存（T2）仅对逃出缓存 fat 盒的体重走树（见 `cache_fat` 注）；随后并行只读消费。
        self.cache_fat.resize(n, Aabb::EMPTY);
        self.cache_stamp.resize(n, 0);
        self.cand_off.resize(n, 0);
        self.cand_len.resize(n, 0);
        // 分块并行重查（只读树；每块本地 arena + 条目表），随后串行合并。
        let t_refresh = vxl_phys_core::probe::start();
        self.refresh_candidates(bodies, threads, dyns, flip_frame);
        let d_refresh = vxl_phys_core::probe::us(t_refresh);
        let t_filter = vxl_phys_core::probe::start();
        self.collect_pairs(bodies, threads, dyns);
        let d_filter = vxl_phys_core::probe::us(t_filter);
        // 两段拆分（见 `last_query_split_us` 注）：**跨子步累加**，由 harness 每 tick 调
        // `reset_query_split()` 清零（与 `PhaseTimings` 同款"每子步 +=、每 tick 清"口径 ⇒ 可整 tick 对账）。
        self.last_query_split_us.0 += d_refresh;
        self.last_query_split_us.1 += d_filter;
        self.compact_arena(dyns);
        let d_query = vxl_phys_core::probe::us(t_query);
        let t_sort = vxl_phys_core::probe::start();
        self.pairs.sort_unstable();
        self.pairs.dedup();
        self.last_breakdown_us = (d_aabb, d_tree, d_query, vxl_phys_core::probe::us(t_sort));
        let d_sort = self.last_breakdown_us.3;
        // 整 tick 累加版（每子步 +=、每 tick 由 harness 调 `reset_breakdown_tick` 清零）。
        self.tick_breakdown_us.0 += d_aabb;
        self.tick_breakdown_us.1 += d_tree;
        self.tick_breakdown_us.2 += d_query;
        self.tick_breakdown_us.3 += d_sort;
        &self.pairs
    }
}
