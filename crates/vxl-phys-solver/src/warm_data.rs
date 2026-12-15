//! warm_data：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;

/// 回退匹配的**深度跳变门**（米）：`|本帧裁剪深度 − 锚点烘焙深度|` 超限 ⇒ 拒配。
/// 这是 OPEN-PROBLEMS P1 候选①的正确形式——**注意别写成「有效深度 vs 裁剪深度」**：
/// 锚点随体刚性移动时 `depth0 + sep·n ≡ cp.depth` 恒成立（实测差 ≤1e-6），
/// 那样写等于不设门（本轮踩过）。直接量 `cp.depth − depth0` 有真信号：插桩实测
/// 「刚触地型」匹配 = 锚点在分离态烘焙（d0 = −3.7mm）后被拿到触地帧用
/// （d = +0.2mm）⇒ 跳变 3.9mm、且携带加载相冲量。**阈值扫描（125 体复现 dE 峰值）**：
/// 1mm → 63.8、0.5mm → 27.8、**0.25mm → 18.2（取此档，验收线 ≤20）**、0.1mm → 17.7
/// （更紧开始逼近「全拒」；全拒 = 16.2 但塔崩）。物理含义：dd ≈ v·dt ⇒ 只对
/// 「深度变化快于 ~1.5 cm/s」的接触拒配，与睡眠阈（4 cm/s）同量级。
pub(crate) const FB_DEPTH_JUMP: f32 = 0.00025;

#[derive(Clone, Copy, Debug)]
pub(crate) struct WarmManifold {
    pub(crate) normal: Vec3,
    /// 点数据**定长内联**（流形点 ≤4，窄相已截断）——此前是 `Vec<WarmPoint>`，
    /// 每 tick 22 万次小 Vec 的分配 + 释放实测 ≈11.4ms（泄漏探针）；内联后零堆。
    pub(crate) points: [WarmPoint; 4],
    pub(crate) n: u8,
    /// 求解印章（本 solve 调用是否刷新过；剪枝用，见 `warm 槽位表` 注）。
    pub(crate) seen: u32,
    /// **代际**：`clear_warm_start` 只递增 `ImpulseSolver::warm_epoch` 不清表；
    /// 查找按 `epoch != 当前代` 视为冷（同空表逐位一致），回写时原位覆盖并盖上
    /// 当前代。这样清表是 O(1)，下一拍不再重建 40 万条 `warm_index`/稠密槽表。
    pub(crate) epoch: u32,
}

impl WarmManifold {
    pub(crate) const EMPTY: WarmManifold = WarmManifold {
        normal: Vec3::ZERO,
        points: [WarmPoint::EMPTY; 4],
        n: 0,
        seen: 0,
        epoch: 0,
    };

    #[inline]
    pub(crate) fn pts(&self) -> &[WarmPoint] {
        &self.points[..self.n as usize]
    }
}

/// **warm 缓存键**：`(体 a, 体 b, 特征空间)`。
///
/// 特征空间来自 `ContactPoints::space()`（**显式通道**，窄相复合体展开时按子形状序号填；
/// 非复合体恒 0）。**为什么必须有它**：同一体对会同时存在多条流形（复合体每个子形状一条），
/// 共用 `(a, b)` 键会相互覆盖 ⇒ 该对的暖缓存**整条失效**（实测 `warm_counter_probe`：
/// 两球复合体计数全 0，单子形状复合体 32）。非复合体场景空间恒为 0 ⇒ 键退化为 `(a, b, 0)`。
///
/// ⚠️ **不要**改用 `feature` 的高位当空间：窄相特征号高位被"侧别/裁剪路/哈希"编码占用，
/// 哈希逐帧漂移 ⇒ 普通场景暖启动会随机失效（实测 `default_tier_stability` 的 top_y 漂 3 mm，
/// 见 `TECH-SURVEY.md` A9 ④）。
pub(crate) type WarmKey = (u32, u32, u32);

/// 死槽键（槽位表空洞哨兵）。
pub(crate) const DEAD_KEY: WarmKey = (u32::MAX, u32::MAX, u32::MAX);

/// warm 回写条目：(槽号（`u32::MAX` = 新键）, 键, 数据)。
pub(crate) type WarmOutEntry = (u32, WarmKey, WarmManifold);

/// 解算期 warm 只读视图：索引 + 稠密槽 + 当前代际。
///
/// 查找仍按 `warm_index` 给槽号（清表后映射保留，供原位回写复用），
/// 但只有 `epoch` 与当前代相同的槽才交出冲量；过期槽等价冷启动。
#[derive(Clone, Copy)]
pub(crate) struct WarmView<'a> {
    pub(crate) index: &'a HashMap<WarmKey, u32>,
    pub(crate) slots: &'a [(WarmKey, WarmManifold)],
    pub(crate) epoch: u32,
}

impl<'a> WarmView<'a> {
    #[inline]
    pub(crate) fn lookup(&self, key: WarmKey) -> (u32, Option<&'a WarmManifold>) {
        let slot = self.index.get(&key).copied().unwrap_or(u32::MAX);
        if slot == u32::MAX {
            return (u32::MAX, None);
        }
        let (_, wm) = &self.slots[slot as usize];
        let hit = if wm.epoch == self.epoch {
            Some(wm)
        } else {
            None
        };
        (slot, hit)
    }
}

/// 每体邻接链（两条单向链：key.0 一侧 / key.1 一侧），用于只沿清醒体剪枝 warm 槽。
/// 槽被剪下或复用前先 O(1) 摘链，因此链上永远只有活槽。
#[derive(Default)]
pub(crate) struct WarmAdj {
    head_a: Vec<u32>,
    head_b: Vec<u32>,
    next_a: Vec<u32>,
    prev_a: Vec<u32>,
    next_b: Vec<u32>,
    prev_b: Vec<u32>,
}

impl WarmAdj {
    pub(crate) fn ensure_bodies(&mut self, n: usize) {
        if self.head_a.len() < n {
            self.head_a.resize(n, u32::MAX);
            self.head_b.resize(n, u32::MAX);
        }
    }

    /// 把 `slot` 按 `key` 挂到两个端点的链头（`slot` 必须尚未挂链）。
    pub(crate) fn attach(&mut self, slot: usize, key: WarmKey) {
        let s = slot as u32;
        if self.next_a.len() <= slot {
            let grow = slot + 1 - self.next_a.len();
            self.next_a.resize(self.next_a.len() + grow, u32::MAX);
            self.prev_a.resize(self.next_a.len(), u32::MAX);
            self.next_b.resize(self.next_a.len(), u32::MAX);
            self.prev_b.resize(self.next_a.len(), u32::MAX);
        }
        let (a, b) = (key.0 as usize, key.1 as usize);
        let ha = self.head_a[a];
        self.prev_a[slot] = u32::MAX;
        self.next_a[slot] = ha;
        if ha != u32::MAX {
            self.prev_a[ha as usize] = s;
        }
        self.head_a[a] = s;
        let hb = self.head_b[b];
        self.prev_b[slot] = u32::MAX;
        self.next_b[slot] = hb;
        if hb != u32::MAX {
            self.prev_b[hb as usize] = s;
        }
        self.head_b[b] = s;
    }

    /// O(1) 摘链（剪枝/清空前调用）。
    pub(crate) fn detach(&mut self, slot: usize, key: WarmKey) {
        let (a, b) = (key.0 as usize, key.1 as usize);
        let (pa, na) = (self.prev_a[slot], self.next_a[slot]);
        if pa == u32::MAX {
            self.head_a[a] = na;
        } else {
            self.next_a[pa as usize] = na;
        }
        if na != u32::MAX {
            self.prev_a[na as usize] = pa;
        }
        let (pb, nb) = (self.prev_b[slot], self.next_b[slot]);
        if pb == u32::MAX {
            self.head_b[b] = nb;
        } else {
            self.next_b[pb as usize] = nb;
        }
        if nb != u32::MAX {
            self.prev_b[nb as usize] = pb;
        }
    }

    pub(crate) fn clear(&mut self) {
        self.head_a.fill(u32::MAX);
        self.head_b.fill(u32::MAX);
        self.next_a.clear();
        self.prev_a.clear();
        self.next_b.clear();
        self.prev_b.clear();
    }
}

/// 稠密剪枝的清醒体版本：等价于「扫全表，删去 `seen != stamp && 双清醒`」，
/// 但只沿清醒体的 `a` 侧链访问候选槽（双清醒对必然出现在它们的 `a` 体链上）。
pub(crate) fn prune_warm_awake(
    bodies: &BodySet,
    warm_slots: &mut [(WarmKey, WarmManifold)],
    warm_index: &mut HashMap<WarmKey, u32>,
    warm_free: &mut Vec<u32>,
    warm_adj: &mut WarmAdj,
    stamp: u32,
) {
    let n = bodies.len().min(warm_adj.head_a.len());
    for x in 0..n {
        if !bodies.is_dynamic_or_kinematic(x) || !bodies.awake[x] {
            continue;
        }
        let mut cur = warm_adj.head_a[x];
        while cur != u32::MAX {
            let next = warm_adj.next_a[cur as usize];
            let slot = cur as usize;
            let key = warm_slots[slot].0;
            if key.0 == x as u32 && warm_slots[slot].1.seen != stamp && bodies.awake[key.1 as usize]
            {
                warm_index.remove(&key);
                warm_adj.detach(slot, key);
                warm_slots[slot].0 = DEAD_KEY;
                warm_free.push(cur);
            }
            cur = next;
        }
        let mut cur = warm_adj.head_b[x];
        while cur != u32::MAX {
            let next = warm_adj.next_b[cur as usize];
            let slot = cur as usize;
            let key = warm_slots[slot].0;
            if key.1 == x as u32 && warm_slots[slot].1.seen != stamp && bodies.awake[key.0 as usize]
            {
                warm_index.remove(&key);
                warm_adj.detach(slot, key);
                warm_slots[slot].0 = DEAD_KEY;
                warm_free.push(cur);
            }
            cur = next;
        }
    }
}
