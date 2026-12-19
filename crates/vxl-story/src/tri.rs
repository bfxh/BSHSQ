//! 三值门禁值（Kleene 强三值）：`Open` / `Pending` / `Blocked`。
//!
//! 本层只认 `Open` 放行。`Pending`（条件尚未可判定）与 `Blocked`（条件为假）
//! **都不放行**——这是“故事不能因为条件没算出来就默认跳过”的底层保证。
//! 语义与 `trit` 主库的 K3 真值表同构（见 `docs/STORY-GUARD.md` §4 的对照表）。

/// 门禁三值。顺序按“真值强度”排列，便于比较与序列化。
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub enum Tri {
    /// 条件为假：明确不放行。
    Blocked,
    /// 条件尚不可判定：不放行、也不判失败，保持原状态。
    Pending,
    /// 条件为真：唯一放行值。
    Open,
}

impl Tri {
    /// Kleene 否定。`Pending` 取反仍是 `Pending`。
    pub const fn not(self) -> Self {
        match self {
            Self::Blocked => Self::Open,
            Self::Pending => Self::Pending,
            Self::Open => Self::Blocked,
        }
    }

    /// Kleene 合取：任一 `Blocked` 即 `Blocked`；否则任一 `Pending` 即 `Pending`。
    pub const fn and(self, rhs: Self) -> Self {
        match (self, rhs) {
            (Self::Blocked, _) | (_, Self::Blocked) => Self::Blocked,
            (Self::Pending, _) | (_, Self::Pending) => Self::Pending,
            _ => Self::Open,
        }
    }

    /// Kleene 析取：任一 `Open` 即 `Open`；否则任一 `Pending` 即 `Pending`。
    pub const fn or(self, rhs: Self) -> Self {
        match (self, rhs) {
            (Self::Open, _) | (_, Self::Open) => Self::Open,
            (Self::Pending, _) | (_, Self::Pending) => Self::Pending,
            _ => Self::Blocked,
        }
    }

    /// 是否放行。**只有** `Open` 为真。
    pub const fn is_open(self) -> bool {
        matches!(self, Self::Open)
    }

    /// 由布尔观测升格：真 → `Open`，假 → `Blocked`（不产生 `Pending`）。
    pub const fn from_bool(value: bool) -> Self {
        if value {
            Self::Open
        } else {
            Self::Blocked
        }
    }

    /// 由可选观测升格：`Some(true)` → `Open`，`Some(false)` → `Blocked`，
    /// `None` → `Pending`（观测缺失，而不是“假”）。
    pub const fn from_observed(value: Option<bool>) -> Self {
        match value {
            Some(true) => Self::Open,
            Some(false) => Self::Blocked,
            None => Self::Pending,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Tri;

    #[test]
    fn only_open_passes() {
        assert!(Tri::Open.is_open());
        assert!(!Tri::Pending.is_open());
        assert!(!Tri::Blocked.is_open());
    }

    #[test]
    fn kleene_tables_hold() {
        assert_eq!(Tri::Pending.not(), Tri::Pending);
        assert_eq!(Tri::Blocked.not(), Tri::Open);
        assert_eq!(Tri::Open.and(Tri::Pending), Tri::Pending);
        assert_eq!(Tri::Blocked.and(Tri::Pending), Tri::Blocked);
        assert_eq!(Tri::Open.or(Tri::Pending), Tri::Open);
        assert_eq!(Tri::Blocked.or(Tri::Pending), Tri::Pending);
    }

    #[test]
    fn observed_missing_is_pending() {
        assert_eq!(Tri::from_observed(None), Tri::Pending);
        assert_eq!(Tri::from_observed(Some(false)), Tri::Blocked);
    }
}
