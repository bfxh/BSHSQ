//! **存档环**：坏档不等于进度全丢。
//!
//! 一份档坏了，玩家不该被迫从头再来。这里给 `VXLR` 字节留几个槽，写入按环形推进
//! （最旧的被覆盖），读档时**从新到旧**试，第一个通过校验、审计与世界条件的胜出。
//!
//! 四条规矩：
//! - **只读不写**：挑槽阶段不碰世界，全坏就原样返回错误，世界停在读档前那一帧
//!   （试读可能已经改过世界，函数开头留一份原始字节用于放回）；
//! - **只跳坏档**：被跳过的槽一定解不开（校验/结构/审计之一），不是“随机挑一个能开的”；
//! - **歪世界也算坏档**：字节与剧情都好、但当前节点的世界不变量不成立 ⇒ `WorldBroken`，
//!   继续往旧试 —— 否则会捡回一份下一帧就拒跑的档，玩家卡死在里面；
//! - **退到最近的好档**：宁可退一格，也不退十格 —— 除非那几格真的都坏了。
//!
//! 选择逻辑的规格在 Lean 里锚成 `VxlStory/Recover.lean`：`firstHealthy` 的“健康”、
//! “最小下标”、“全坏才 none”三条。Rust 侧用 `tests/save_ring.rs` 行为对齐。

use crate::{Runtime, WorldGuardExt};

/// 环里默认留几份档。
pub const RING_SLOTS: usize = 3;

/// 环形存档槽：最旧的被覆盖，读档从新往旧试。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct SaveRing {
    slots: Vec<Option<Vec<u8>>>,
    /// 下一次写入落在这里（最旧的那格）。
    at: usize,
    /// 已写入的份数（不足一圈时小于 `slots.len()`）。
    filled: usize,
}

impl SaveRing {
    /// 建立一个能放 `slots` 份的空环。
    pub fn new(slots: usize) -> Self {
        Self {
            slots: vec![None; slots.max(1)],
            at: 0,
            filled: 0,
        }
    }

    /// 槽位数。
    pub fn capacity(&self) -> usize {
        self.slots.len()
    }

    /// 已写入的份数。
    pub fn len(&self) -> usize {
        self.filled
    }

    /// 一份都没有。
    pub fn is_empty(&self) -> bool {
        self.filled == 0
    }

    /// 写入一份档；环满时覆盖最旧的那份。
    pub fn push(&mut self, bytes: Vec<u8>) {
        if let Some(slot) = self.slots.get_mut(self.at) {
            *slot = Some(bytes);
        }
        self.at = (self.at + 1) % self.slots.len();
        self.filled = (self.filled + 1).min(self.slots.len());
    }

    /// 从新到旧遍历：`(槽位下标, 字节)`。
    pub fn newest_first(&self) -> impl Iterator<Item = (usize, &[u8])> {
        let n = self.slots.len();
        let filled = self.filled;
        (0..filled).filter_map(move |back| {
            let idx = (self.at + n - 1 - back) % n;
            let bytes = self.slots.get(idx)?.as_deref()?;
            Some((idx, bytes))
        })
    }

    /// 某格的字节（诊断、迁移用）。
    pub fn slot(&self, index: usize) -> Option<&[u8]> {
        self.slots.get(index)?.as_deref()
    }

    /// 某格的可变字节 —— 隔离坏档、打补丁时用。**改完必须重新封口**
    /// （[`crate::seal_save`]），否则读档会按篡改拒掉，这是故意的。
    pub fn slot_mut(&mut self, index: usize) -> Option<&mut Vec<u8>> {
        self.slots.get_mut(index)?.as_mut()
    }
}

impl Default for SaveRing {
    fn default() -> Self {
        Self::new(RING_SLOTS)
    }
}

/// 自动存档节流：每 `every` 个世界帧尝试写一次环。
///
/// 三条口径：
/// - **到期才试**：距上次成功写档不足 `every` 帧就什么都不做；
/// - **歪帧不写、也不消耗间隔**：到期但世界不健全 ⇒ 跳过（返回 `Ok(None)`），
///   下一帧继续试 —— 否则玩家会在“刚歪了一下”之后白等 `every` 帧；
/// - **只有成功才记账**：写失败不会把 `last` 推后，避免“失败一次就沉默一段”。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Autosave {
    every: u64,
    last: Option<u64>,
}

impl Autosave {
    /// `every == 0` 按 1 处理（每帧都试）。
    pub const fn new(every: u64) -> Self {
        Self {
            every: if every == 0 { 1 } else { every },
            last: None,
        }
    }

    /// 间隔（世界帧）。
    pub const fn every(&self) -> u64 {
        self.every
    }

    /// 上次真正写下这一帧的世界帧（环写成功即算，盘可能降级）；从未写过为 `None`。
    pub const fn last(&self) -> Option<u64> {
        self.last
    }

    /// 现在是否到期（从未写过则立即到期）。
    pub fn due(&self, tick: u64) -> bool {
        match self.last {
            None => true,
            Some(at) => tick >= at.saturating_add(self.every),
        }
    }

    /// 每帧调一次：到期且世界健全才写；歪世界跳过、不算一次成功。
    ///
    /// 返回写入时的世界帧（`Some`）或“这帧没写”（`None`）。除歪世界外的错误照常上抛。
    pub fn tick(&mut self, rt: &mut Runtime) -> Result<Option<u64>, crate::SaveIoError> {
        let tick = rt.world().tick;
        if !self.due(tick) {
            return Ok(None);
        }
        match rt.push_autosave() {
            Ok(()) => {
                self.last = Some(tick);
                Ok(Some(tick))
            }
            Err(crate::SaveIoError::WorldBroken(_)) => Ok(None),
            Err(err) => Err(err),
        }
    }

    /// 同 [`Self::tick`]，但**同时**写内存环与磁盘目录（崩溃后还在）。
    ///
    /// 一份字节、两处落地：先 `commit`，成功与否都把这一帧推进环。
    /// **盘写失败不丢这一帧**：环照常前进、节拍照常记账，错误以 [`crate::FileError::Store`]
    /// 上抛，调用方可降级继续，下一个节拍再试盘；成功后环与盘是同一份字节。
    /// 歪世界照旧跳过（`Ok(None)`），除歪世界与编码错误外的错误上抛。
    ///
    /// 帧循环只该选一个入口：要崩溃恢复就用这个，只是内存回退用 [`Self::tick`]；
    /// 两个都调会让同一帧写两次。
    pub fn tick_disk(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
    ) -> Result<Option<u64>, crate::FileError> {
        self.tick_disk_with(rt, dir, crate::SAVE_HISTORY)
    }

    /// 同 [`Self::tick_disk`]，但显式指定带几份回滚历史（夹在 `0..=MAX_SAVES`）。
    ///
    /// 十万体一份历史 ≈5.5 MB，`depth = 3` 时单次写盘 ≈22.8 MB / 25 ms：
    /// 帧预算紧就调小，`0` 只写当前帧（读回来退不动，但崩溃恢复的进度还在）。
    pub fn tick_disk_with(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
        depth: usize,
    ) -> Result<Option<u64>, crate::FileError> {
        let tick = rt.world().tick;
        if !self.due(tick) {
            return Ok(None);
        }
        match crate::world_gate::require_world_sound(rt) {
            Ok(()) => {}
            Err(crate::SaveIoError::WorldBroken(_)) => return Ok(None),
            Err(err) => return Err(crate::FileError::Save(err)),
        }
        let bytes = rt.encode_save_with(depth)?;
        // 先落盘；失败也把同一份字节推进环，至少保住内存回退点。
        let committed = dir.commit(&bytes);
        rt.ring_mut().push(bytes);
        rt.world_mut().invalidate_warm_start();
        self.last = Some(tick);
        match committed {
            Ok(_) => Ok(Some(tick)),
            Err(err) => Err(crate::FileError::Store(err)),
        }
    }
}

/// 读档降级的结果：落在哪一格、跳过了几份坏档。
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct LoadReport {
    /// 胜出的槽位下标。
    pub slot: usize,
    /// 在它之前被跳过的坏档份数。
    pub skipped: usize,
}

impl Runtime {
    /// 环的只读视图。
    pub fn ring(&self) -> &SaveRing {
        &self.ring
    }

    /// 环的可变视图（隔离坏档、打补丁用）。
    pub fn ring_mut(&mut self) -> &mut SaveRing {
        &mut self.ring
    }

    /// 把当前状态写进环（`VXLR` 字节）。没接叙事层时拒绝，环不动。
    ///
    /// **歪世界不写档**：当前节点的世界不变量不成立 ⇒ `WorldBroken(n)`，环一个字节不动。
    /// 一份注定被 `restore_newest_healthy` 跳过的档会占掉槽位，把最老的好档顶掉；
    /// 连续歪几帧就能让玩家一个能读的档都不剩。要手工造坏档现场请走
    /// `ring_mut().push(encode_save()?)`（低层，不做这道检查）。
    ///
    /// 与 [`crate::Runtime::save_to`] 同一条口径：**自动存档也是冷接触边界** ——
    /// 写进环之后清空 warm-start，这样“存了继续”与“restore 之后继续”从同一冷态起步。
    pub fn push_autosave(&mut self) -> Result<(), crate::SaveIoError> {
        crate::world_gate::require_world_sound(self)?;
        let bytes = self.encode_save()?;
        self.ring.push(bytes);
        self.world_mut().invalidate_warm_start();
        Ok(())
    }

    /// **从新到旧读，第一个健康的胜出**。全坏时返回最后一次错误，世界一个字节不动。
    ///
    /// 这里的“健康”是**两道**：字节能解、剧情审计为空（`decode_save` 管），
    /// 且读回来当前节点的世界不变量成立（本函数管）。后者不能省 —— 叙事账本
    /// 完全正确、人却站在墙外，下一帧 `step_gated` 就会拒跑，捡回来等于把玩家
    /// 卡死在一份“看起来好”的档里。
    ///
    /// 代价：调用前先 `encode_save` 留一份原始字节，全坏时用它把世界放回原样
    /// （世界是否被改，只有解成功之后才知道；十万体约 25 ms，只在读档时付一次）。
    ///
    /// 返回的 [`LoadReport`] 说明退到了哪一格、跳过了几份坏档 —— 上层可以据此提示
    /// 玩家“最近那份坏了，已回到上一格”，而不是悄悄换一份档继续跑。
    pub fn restore_newest_healthy(&mut self) -> Result<LoadReport, crate::SaveIoError> {
        // 环先拎出来：读档要独占 `&mut self`，环只借不改，最后原样放回。
        // 这样挑槽阶段不需要把档字节复制一遍（十万体的一份档 ≈12 MB）。
        let ring = core::mem::take(&mut self.ring);
        // 试读会改世界；全坏时要能原样放回，所以先留一份调用前的字节。
        let original = self.encode_save().ok();
        let mut skipped = 0usize;
        let mut outcome = None;
        for (slot, bytes) in ring.newest_first() {
            match self.decode_save(bytes) {
                Ok(()) => {
                    let broken = self.audit_world().len();
                    if broken == 0 {
                        outcome = Some(Ok(LoadReport { slot, skipped }));
                        break;
                    }
                    // 字节与剧情都好，但世界是歪的：按坏档继续往旧试。
                    skipped += 1;
                    outcome = Some(Err(crate::SaveIoError::WorldBroken(broken)));
                }
                Err(err) => {
                    skipped += 1;
                    outcome = Some(Err(err));
                }
            }
        }
        self.ring = ring;
        if matches!(outcome, Some(Err(_))) {
            if let Some(bytes) = original {
                // 原始状态就在手上；解回失败也不该盖掉真正的错误。
                let _ = self.decode_save(&bytes);
            }
        }
        match outcome {
            Some(result) => result,
            // 空环：没有任何一份可试，世界不动。
            None => Err(crate::SaveIoError::Short),
        }
    }
}
