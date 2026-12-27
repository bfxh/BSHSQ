//! 门禁表达式：两层扁平结构（合取组 + 析取组），三值求值，只有 `Open` 放行。
//!
//! 刻意不用嵌套 `Box`：一层 `all`（全真才真）+ 一层 `any`（任一子组合全真即真）
//! 足以表达叙事门禁，且与 Lean 模型同构（`lean/VxlStory/Guard.lean`）。

use crate::beat::BeatId;
use crate::tri::Tri;

/// 求值所需的观测面。切片长度不足按 `Blocked` / `false` 处理
/// （缺失数据 = 明确不满足，绝不默认放行）。
#[derive(Clone, Copy, Debug)]
pub struct Facts<'a> {
    /// 标志位当前值；下标即标志 id。
    pub flags: &'a [Tri],
    /// 各节点是否已完成；下标即 [`BeatId`]。
    pub done: &'a [bool],
}

impl Facts<'_> {
    /// 标志位；越界按 `Blocked`。
    pub fn flag(&self, id: u16) -> Tri {
        match self.flags.get(id as usize) {
            Some(value) => *value,
            None => Tri::Blocked,
        }
    }

    /// 节点完成与否；越界按未完成。
    pub fn done(&self, id: BeatId) -> bool {
        matches!(self.done.get(id.index()), Some(true))
    }
}

/// 原子门禁。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Prim {
    /// 标志位为 `Open`。
    Flag(u16),
    /// 标志位为 `Blocked`（对 `Pending` 不成立）。
    FlagBlocked(u16),
    /// 节点已完成。
    Done(BeatId),
    /// 节点未完成。
    NotDone(BeatId),
}

impl Prim {
    /// 三值求值。
    pub fn eval(self, facts: &Facts<'_>) -> Tri {
        match self {
            Self::Flag(id) => facts.flag(id),
            Self::FlagBlocked(id) => facts.flag(id).not(),
            Self::Done(id) => Tri::from_bool(facts.done(id)),
            Self::NotDone(id) => Tri::from_bool(!facts.done(id)),
        }
    }
}

/// 叙事门禁：`all` 全部成立 **且** `any` 有一组全部成立。
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct Guard {
    /// 合取组。空 = 无门禁 = 恒 `Open`。
    pub all: Box<[Prim]>,
    /// 析取组。空 = 不施加分支约束（与 [`Guard::open`] 同义）。
    pub any: Box<[Box<[Prim]>]>,
}

impl Guard {
    /// 无门禁：恒放行。
    pub fn open() -> Self {
        Self::default()
    }

    /// 三值求值。任一 `Blocked` 不进 `Pending` 兜底；`Pending` 只在没有
    /// `Blocked` 且尚未全真时出现。
    pub fn eval(&self, facts: &Facts<'_>) -> Tri {
        if self.any.is_empty() {
            return concat(&self.all, facts);
        }
        let mut acc = Tri::Blocked;
        for group in self.any.iter() {
            acc = acc.or(concat(group, facts));
        }
        acc.and(concat(&self.all, facts))
    }
}

/// 合取组的三值求值：空组为 `Open`。
fn concat(prims: &[Prim], facts: &Facts<'_>) -> Tri {
    let mut acc = Tri::Open;
    for prim in prims {
        acc = acc.and(prim.eval(facts));
    }
    acc
}

/// 便捷构造：标志位。
pub fn flag(id: u16) -> Prim {
    Prim::Flag(id)
}

/// 便捷构造：标志位为假。
pub fn flag_blocked(id: u16) -> Prim {
    Prim::FlagBlocked(id)
}

/// 便捷构造：节点已完成。
pub fn done(id: BeatId) -> Prim {
    Prim::Done(id)
}

/// 便捷构造：节点未完成。
pub fn not_done(id: BeatId) -> Prim {
    Prim::NotDone(id)
}

/// 便捷构造：纯合取门禁。
pub fn all(prims: impl Into<Box<[Prim]>>) -> Guard {
    Guard {
        all: prims.into(),
        any: Box::new([]),
    }
}

/// 便捷构造：纯析取门禁（每组内部仍是合取）。
pub fn any(groups: impl Into<Box<[Box<[Prim]>]>>) -> Guard {
    Guard {
        all: Box::new([]),
        any: groups.into(),
    }
}

#[cfg(test)]
mod tests {
    use super::{all, any, flag, not_done, Facts, Guard, Prim};
    use crate::beat::BeatId;
    use crate::tri::Tri;

    fn f(flags: &'static [Tri]) -> Facts<'static> {
        Facts {
            flags,
            done: &[true, false][..],
        }
    }

    #[test]
    fn unknown_input_never_opens() {
        let g = all([flag(0), flag(1)]);
        assert_eq!(g.eval(&f(&[Tri::Open, Tri::Pending])), Tri::Pending);
        assert!(!g.eval(&f(&[Tri::Open, Tri::Pending])).is_open());
    }

    #[test]
    fn missing_flag_is_blocked() {
        assert_eq!(flag(7).eval(&f(&[Tri::Open])), Tri::Blocked);
    }

    #[test]
    fn any_opens_on_one_true_group() {
        let g = any([Box::from([flag(0)]), Box::from([flag(1)])]);
        assert_eq!(g.eval(&f(&[Tri::Blocked, Tri::Open])), Tri::Open);
        assert_eq!(g.eval(&f(&[Tri::Pending, Tri::Blocked])), Tri::Pending);
    }

    #[test]
    fn empty_guard_opens() {
        assert_eq!(Guard::open().eval(&f(&[])), Tri::Open);
        assert_eq!(any(Vec::<Box<[Prim]>>::new()).eval(&f(&[])), Tri::Open);
    }

    #[test]
    fn not_done_reads_inverse() {
        assert_eq!(Prim::Done(BeatId(0)).eval(&f(&[])), Tri::Open);
        assert_eq!(not_done(BeatId(0)).eval(&f(&[])), Tri::Blocked);
    }
}
