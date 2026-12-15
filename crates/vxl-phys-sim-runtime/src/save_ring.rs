//! **存档环**：坏档不等于进度全丢。
//!
//! 一份档坏了，玩家不该被迫从头再来。这里给 `VXLR` 字节留几个槽，写入按环形推进
//! （最旧的被覆盖），读档时**从新到旧**试，第一个通过校验与审计的胜出。
//!
//! 三条规矩：
//! - **只读不写**：挑槽阶段不碰世界，全坏就原样返回错误，世界停在读档前那一帧；
//! - **只跳坏档**：被跳过的槽一定解不开（校验/结构/审计之一），不是“随机挑一个能开的”；
//! - **退到最近的好档**：宁可退一格，也不退十格 —— 除非那几格真的都坏了。
//!
//! 选择逻辑的规格在 Lean 里锚成 `VxlStory/Recover.lean`：`firstHealthy` 的“健康”、
//! “最小下标”、“全坏才 none”三条。Rust 侧用 `tests/save_ring.rs` 行为对齐。

use crate::Runtime;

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
    /// 与 [`crate::Runtime::save_to`] 同一条口径：**自动存档也是冷接触边界** ——
    /// 写进环之后清空 warm-start，这样“存了继续”与“restore 之后继续”从同一冷态起步。
    pub fn push_autosave(&mut self) -> Result<(), crate::SaveIoError> {
        let bytes = self.encode_save()?;
        self.ring.push(bytes);
        self.world_mut().invalidate_warm_start();
        Ok(())
    }

    /// **从新到旧读，第一个健康的胜出**。全坏时返回最后一次错误，世界一个字节不动。
    ///
    /// 返回的 [`LoadReport`] 说明退到了哪一格、跳过了几份坏档 —— 上层可以据此提示
    /// 玩家“最近那份坏了，已回到上一格”，而不是悄悄换一份档继续跑。
    pub fn restore_newest_healthy(&mut self) -> Result<LoadReport, crate::SaveIoError> {
        // 环先拎出来：读档要独占 `&mut self`，环只借不改，最后原样放回。
        // 这样挑槽阶段不需要把档字节复制一遍（十万体的一份档 ≈12 MB）。
        let ring = core::mem::take(&mut self.ring);
        let mut skipped = 0usize;
        let mut outcome = None;
        for (slot, bytes) in ring.newest_first() {
            match self.decode_save(bytes) {
                Ok(()) => {
                    outcome = Some(Ok(LoadReport { slot, skipped }));
                    break;
                }
                Err(err) => {
                    skipped += 1;
                    outcome = Some(Err(err));
                }
            }
        }
        self.ring = ring;
        match outcome {
            Some(result) => result,
            // 空环：没有任何一份可试，世界不动。
            None => Err(crate::SaveIoError::Short),
        }
    }
}
