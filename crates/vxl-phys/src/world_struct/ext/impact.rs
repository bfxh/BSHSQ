//! **ImpactExt**：`World` 的**冲击记录面**——本域**不往 `World` 添方法**。
//!
//! **为什么**：`god.gate.json::god_pairs["crates/vxl-phys::World"]` 把 `World` 登记为
//! **已登记债务（非豁免）**，处置写的是「**域侧 API 拆成扩展 trait**（`impl FluidExt for World`
//! 等），门面只留管线组装」，判据是「新加一域**不必再往 `World` 添方法**」。
//!
//! **先例**（同一判据的既有落法）：`world_step/destruction.rs` 的 `DestructionExt`、
//! `world_step/conversion.rs` 的 `VoxelConversionExt`、`vxl-phys-sense` 的 `SenseExt`、
//! `world_aero_wake.rs` 的 `AeroWakeExt`、`world_kinematic.rs` 的 `KinematicExt`。
//!
//! **门的口径**：`scripts/god_gate.py::brace_metrics` 明确跳过 `impl Trait for Type`
//! （`god_gate.py:216`）⇒ 搬进 trait 后 `World` 的方法数**不计入本类型**。
//!
//! **数值与顺序一字不改**（纯搬移：方法体逐字搬过来，未改一个算式、一个遍历序）。
//!
//! ## 日志面（天气线第 0 步前置 ①）
//!
//! `docs/PLAN-WEATHER-CEILING.md` §1.3 缺口 1：`impacts` 每 tick 首子步清空 ⇒ **漏读一 tick 就永久丢**，
//! 音频 / 回放侧拿不到连续事件流。这里在同一张**冲击记录面**上补一条**按 tick 保留**的日志，
//! 判据 S1（同场景两遍逐字相同 + 补读能拿回）、代价口径 G1（`World` 字段数与方法数都不许涨）。
//!
//! **为什么落在 `ImpactExt` 而不是新 trait**：`god-baseline.json` 把 `crates/vxl-phys::World` 钉在
//! fields=23（只准减），而 `lib.rs`（55 行）与 `world_struct.rs`（44 行）各受 `file_lines` 棘轮、
//! 且两者 `max_fn_lines=0` ⇒ 走不了"拆函数换行数"那条放行通道。
//! 于是：**新类型 `ImpactStream` 换掉 `impacts` 字段的类型**（字段数不变）、**新方法并入已导出的
//! `ImpactExt`**（`impl Trait for World` 不计入方法数，且不必往 `pub use ext::{…}` 列表添名字）。
//! 本文件不在 god 基线里（`world_struct/ext/**` 一条都没登记）⇒ 只受硬阈值管。
//!
//! **默认档零影响**：`cap = 0` ⇒ `flush_to` 首行返回、`journal` 永不分配 ⇒ 四冻结哈希逐位不变。
use crate::{ImpactRecord, World};

/// **冲击日志的一条**：`(产生它的 tick, 该 tick 的峰值记录)`。
///
/// 对外一律写成元组本体（`&[(u64, ImpactRecord)]`），不留只有内部能写的别名——模块头的行数账
/// 使然，别名也不该变成调用方的负担。
type Event = (u64, ImpactRecord);

/// **本 tick 峰值 + 跨 tick 保留日志**的合体（替下旧的 `Vec<ImpactRecord>` 字段，见模块头）。
#[derive(Clone, Debug, Default)]
pub(crate) struct ImpactStream {
    /// 语义 = 旧 `World::impacts`（首子步清空、其余子步取峰值）。
    current: Vec<ImpactRecord>,
    /// 按 tick 升序、**同 tick 内按记录序** ⇒ 无排序、无哈希 ⇒ 确定性。
    journal: Vec<Event>,
    /// `journal` 的**硬上界**（条数）；`0` = 关（默认）。
    cap: usize,
    /// 已并入日志的最大 tick；`None` = 一次都没并过（不能拿 `Some(0)` 当初始值：tick 0 会漏）。
    flushed: Option<u64>,
    /// 因超 `cap`（含收缩）被剪掉的**最老**条数，如实计入、不静默。
    dropped: usize,
}

impl ImpactStream {
    /// 本 tick 的记录（只读，与旧字段逐字等价）。
    pub(crate) fn current(&self) -> &[ImpactRecord] {
        &self.current
    }

    /// 本 tick 的记录（写入侧：`merge_impact` 在这里取峰值）。
    pub(crate) fn current_mut(&mut self) -> &mut Vec<ImpactRecord> {
        &mut self.current
    }

    /// tick 的**首子步**：先把上一个 tick 的峰值并入日志，再清空当前缓冲。
    pub(crate) fn begin_tick(&mut self, tick: u64) {
        self.flush_to(tick.saturating_sub(1));
        self.current.clear();
    }

    /// 立即并入当前缓冲（宿主在 `step()` 之后调 ⇒ 不必等下一个 tick 就拿得到本 tick）。
    pub(crate) fn flush_now(&mut self, tick_after: u64) {
        // `step` 在末尾才 `tick += 1` ⇒ 刚跑完的那个 tick 是 `tick_after - 1`。
        self.flush_to(tick_after.saturating_sub(1));
    }

    /// 保留上界（0 = 关）。收缩到新上界时**立刻**剪到 `cap`，剪掉的计入 `dropped`。
    pub(crate) fn set_cap(&mut self, cap: usize) {
        self.cap = cap;
        self.trim();
    }

    pub(crate) fn cap(&self) -> usize {
        self.cap
    }

    pub(crate) fn journal(&self) -> &[Event] {
        &self.journal
    }

    pub(crate) fn dropped(&self) -> usize {
        self.dropped
    }

    /// 把当前缓冲按 `tick` 记账；同一批**幂等**（先手动 flush、后 `begin_tick` 不会记两遍）。
    fn flush_to(&mut self, tick: u64) {
        if self.cap == 0 || self.current.is_empty() {
            return;
        }
        if self.flushed.is_some_and(|last| last >= tick) {
            return;
        }
        for rec in self.current.iter() {
            self.journal.push((tick, *rec));
        }
        self.flushed = Some(tick);
        self.trim();
    }

    /// 溢出剪最老的：`cap` 是**硬**上界（不是软提示）。溢出那一下是一次 `O(len)` 前移。
    fn trim(&mut self) {
        let over = self.journal.len().saturating_sub(self.cap);
        if over > 0 {
            self.journal.drain(..over);
            self.dropped += over;
        }
    }
}

/// **ImpactExt**：`World` 的冲击记录面。
pub trait ImpactExt {
    /// 本 tick 的冲击快照（只读；诊断/外部管线用）。
    fn impacts(&self) -> &[ImpactRecord];

    /// **开日志**：保留最近 `cap` 条冲击事件（`(tick, 记录)`）。`cap = 0` = 关（默认，零保留）。
    ///
    /// 关掉（或收缩）会**立刻**丢弃超出部分并计入 [`impact_journal_dropped`](Self::impact_journal_dropped)
    /// ⇒ 判据 S1 的反证"关掉持久化 ⇒ 补读为空"就在这条上。
    fn set_impact_journal(&mut self, cap: usize);

    /// 当前保留上界（条数；0 = 关）。
    fn impact_journal_cap(&self) -> usize;

    /// 保留窗口内的全部事件，**按 tick 升序、同 tick 按记录序**（与产出序一致，不重排）。
    fn impact_journal(&self) -> &[(u64, ImpactRecord)];

    /// 只取 `tick >= since` 的那一段（消费方记自己读到哪，下次从这里续 ⇒ **漏读可补回**）。
    fn impact_journal_from(&self, since: u64) -> &[(u64, ImpactRecord)];

    /// 因超上界被剪掉的最老事件条数（累计，不因读取而清零）。
    fn impact_journal_dropped(&self) -> usize;

    /// 立刻把**本 tick** 已积累的峰值并入日志（默认是下一个 tick 的首子步才并）。幂等。
    fn flush_impact_journal(&mut self);
}

impl ImpactExt for World {
    /// 本 tick 的冲击快照（只读；诊断/外部管线用）。
    fn impacts(&self) -> &[ImpactRecord] {
        self.impacts.current()
    }

    fn set_impact_journal(&mut self, cap: usize) {
        self.impacts.set_cap(cap);
    }

    fn impact_journal_cap(&self) -> usize {
        self.impacts.cap()
    }

    fn impact_journal(&self) -> &[(u64, ImpactRecord)] {
        self.impacts.journal()
    }

    fn impact_journal_from(&self, since: u64) -> &[(u64, ImpactRecord)] {
        // 日志天然按 tick 升序 ⇒ 二分找下界；空日志返回空切片（不报错：那是"还没发生"）。
        let j = self.impacts.journal();
        &j[j.partition_point(|e| e.0 < since)..]
    }

    fn impact_journal_dropped(&self) -> usize {
        self.impacts.dropped()
    }

    fn flush_impact_journal(&mut self) {
        let tick = self.tick;
        self.impacts.flush_now(tick);
    }
}
