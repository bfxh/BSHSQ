//! 违规类型：被拒绝的推进不是 panic，而是可诊断的记录。

use std::fmt;

use crate::beat::BeatId;

/// 推进被拒绝的原因。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Violation {
    /// 边下标不存在。
    NoSuchEdge(u32),
    /// 边的出发节点不是当前节点。
    EdgeNotFromCurrent(u32),
    /// 到达节点的必需前置未全部完成；`missing` 是第一个缺失项。
    RequiresOpen {
        /// 目标节点。
        beat: BeatId,
        /// 第一个未完成的前置。
        missing: BeatId,
    },
    /// 门禁求值为 `Pending`：条件不可判定，保持原状态。
    GuardPending(u32),
    /// 门禁求值为 `Blocked`：条件为假。
    GuardBlocked(u32),
    /// 终态节点没有出口。
    TerminalNoExit(BeatId),
    /// 调用方持有的 epoch 与状态不一致（陈旧输入/重放）。
    StaleEpoch {
        /// 状态当前 epoch。
        actual: u64,
        /// 调用方声明的 epoch。
        expected: u64,
    },
    /// 标志位下标越界。
    FlagOutOfRange(u16),
    /// 标志位不允许回退（`Open` 不得改回其他值）。
    FlagRegress(u16),
    /// 检查点与当前状态形状不一致（来自另一张图或另一容量）。
    CheckpointShape,
    /// 检查点栈里没有以该节点为当前节点的点（`rollback_to` 找不到目标）。
    NoSuchCheckpoint(BeatId),
    /// 节点下标越界（重建状态时）。
    BeatOutOfRange(u32),
    /// 状态形状与图不匹配（已完成集合的长度不等于节点数）。
    StateShape {
        /// 图期望的节点数。
        expected: usize,
        /// 实际给出的长度。
        found: usize,
    },
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSuchEdge(e) => write!(f, "edge {e} does not exist"),
            Self::EdgeNotFromCurrent(e) => write!(f, "edge {e} is not from current beat"),
            Self::RequiresOpen { beat, missing } => {
                write!(f, "beat {} needs {} first", beat.0, missing.0)
            }
            Self::GuardPending(e) => write!(f, "edge {e} guard is pending"),
            Self::GuardBlocked(e) => write!(f, "edge {e} guard is blocked"),
            Self::TerminalNoExit(b) => write!(f, "terminal beat {} has no exit", b.0),
            Self::StaleEpoch { actual, expected } => {
                write!(f, "stale epoch: state {actual}, caller {expected}")
            }
            Self::FlagOutOfRange(i) => write!(f, "flag {i} out of range"),
            Self::FlagRegress(i) => write!(f, "flag {i} cannot regress"),
            Self::CheckpointShape => write!(f, "checkpoint shape mismatch"),
            Self::NoSuchCheckpoint(b) => write!(f, "no checkpoint at beat {}", b.0),
            Self::BeatOutOfRange(b) => write!(f, "beat {b} out of range"),
            Self::StateShape { expected, found } => {
                write!(
                    f,
                    "state shape mismatch: graph has {expected}, save has {found}"
                )
            }
        }
    }
}

impl std::error::Error for Violation {}

/// 一次被接受的推进。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Step {
    /// 出发节点。
    pub from: BeatId,
    /// 到达节点。
    pub to: BeatId,
    /// 推进后的 epoch（单调 +1）。
    pub epoch: u64,
}
