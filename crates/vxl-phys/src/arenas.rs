//! arenas：从 lib.rs 按域拆出（纯搬移，语义未改）。
//! `FrameArenas` = 帧级相位暂存（相内 bump、相末 reset、全帧零 free；M0 消费者 = 帧末哈希缓冲）；
//! `HealthReport` = §3 稳定性报告 + **耦合审计**（`PLAN-COUPLING` C0）。
use super::*;

/// 一次 `World::step` 的统一只读变更视图：外部消费端（Runtime 快照、插值、音效/触觉）
/// 都从这一份 delta 取数，不再各自拼 active/repaired/私有脏列表。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepDelta<'a> {
    /// 本 tick 末的活跃体索引（动态/运动学且清醒，升序）。
    pub active: &'a [u32],
    /// 本 tick 精确变更体号（外部热写 + 活跃体 + 修复体 + 本步新唤醒体），去重。
    pub changed: &'a [u32],
    /// 本 tick 外部直接改过位姿的体号（升序去重；含睡眠/静态体）。
    pub pose_changed: &'a [u32],
    /// 本 tick 结束时的单调状态版本。
    pub versions: StateVersions,
}

#[derive(Debug)]
pub struct FrameArenas {
    pub hash: PhaseArena,
    /// 活跃体索引 scratch（动态/运动学且清醒，升序）：跨子步复用容量。
    pub(crate) active: Vec<u32>,
    /// 本 tick 被 NaN 隔离就地修复的体号（含睡眠体）：保留给兼容只读查询。
    pub(crate) repaired: Vec<u32>,
    /// 本 tick 精确变更集（外部热写 + 活跃体 + 修复体 + 本步新唤醒体），去重。
    pub(crate) changed: vxl_phys_core::DirtySet,
    /// 等待宽相消费的外部位姿改写体号（全睡帧跨 tick 保留，首子步后清空）。
    pub(crate) pending_pose: Vec<u32>,
    /// 本 tick 外部直接改过位姿的体号（StepDelta 用，升序去重）。
    pub(crate) pose_changed: Vec<u32>,
    /// 单调状态版本号。
    pub versions: StateVersions,
    /// 上次观测的体数，用于拓扑版本号递增。
    pub(crate) body_count_seen: usize,
    /// 上一 tick 末的活跃体索引（首子步检测外部唤醒/入睡变化；与 active 交换复用缓冲）。
    pub(crate) prev_active: Vec<u32>,
    /// 关节路径重建活跃列表的 scratch（复用容量，避免子步内分配）。
    pub(crate) rebuild_active: Vec<u32>,
}

impl FrameArenas {
    pub fn new() -> Self {
        Self {
            hash: PhaseArena::with_capacity(HASH_SCRATCH_BYTES),
            active: Vec::new(),
            repaired: Vec::new(),
            changed: vxl_phys_core::DirtySet::new(),
            pending_pose: Vec::new(),
            pose_changed: Vec::new(),
            versions: StateVersions::default(),
            body_count_seen: 0,
            prev_active: Vec::new(),
            rebuild_active: Vec::new(),
        }
    }

    /// 本 tick 末的活跃体索引（动态/运动学且清醒，升序）。
    pub fn active_ids(&self) -> &[u32] {
        &self.active
    }

    /// 本 tick 被 NaN 隔离修复过的体号（事务级快照刷新用，只读）。
    pub fn repaired_ids(&self) -> &[u32] {
        &self.repaired
    }

    /// 本 tick 精确变更体号（外部热写、活跃体、修复体、新唤醒体）。只读。
    pub fn changed_ids(&self) -> &[u32] {
        self.changed.ids()
    }

    /// 当前单调状态版本快照。
    pub fn versions(&self) -> StateVersions {
        self.versions
    }

    /// 本 tick 的统一变更视图（零分配借用，在下次 `step` 前有效）。
    pub fn delta(&self) -> StepDelta<'_> {
        StepDelta {
            active: &self.active,
            changed: self.changed.ids(),
            pose_changed: &self.pose_changed,
            versions: self.versions,
        }
    }
}

impl Default for FrameArenas {
    fn default() -> Self {
        Self::new()
    }
}

/// 哈希规范化暂存预算（固定 8KB；流式打包与体数无关，永不溢出）。
pub const HASH_SCRATCH_BYTES: usize = 8 << 10;

/// §3 稳定性健康报告（NaN/Inf、静默穿透计数）+ **耦合审计**（C0）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HealthReport {
    pub nan_bodies: u32,
    /// 深度 > skin×4 的接触计数（§3：静默穿透 = 0）。
    pub deep_penetrations: u32,
    pub max_depth: f32,
    pub awake_bodies: u32,
    pub contacts: u32,
    /// **耦合审计**（`PLAN-COUPLING.md` §5 C0）：收不到跨域作用的体数 + 被挡下的合力模长；不进 `is_clean`。
    pub coupling_dropped_bodies: u32,
    pub coupling_dropped_force: f32,
}

impl HealthReport {
    pub fn is_clean(&self) -> bool {
        self.nan_bodies == 0 && self.deep_penetrations == 0
    }
}

/// 分相耗时计数（§11 性能计数器：每帧物理 ms 按阶段拆分）。
/// 累计微秒，跨 `step` 累加，`reset_timings()` 归零。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhaseTimings {
    pub fields_us: u64,
    pub integrate_vel_us: u64,
    pub broadphase_us: u64,
    pub narrowphase_us: u64,
    /// 接触求解 + 关节求解（同一阶段计时；关节通道无关节时零成本）。
    pub solve_us: u64,
    pub integrate_pos_us: u64,
    pub ccd_us: u64,
}

impl PhaseTimings {
    pub fn total_us(&self) -> u64 {
        self.fields_us
            + self.integrate_vel_us
            + self.broadphase_us
            + self.narrowphase_us
            + self.solve_us
            + self.integrate_pos_us
            + self.ccd_us
    }
}
