//! 叙事单元：`BeatId`、`Beat` 与节点种类。

/// 叙事节点的稠密编号，由 [`crate::StoryGraph::new`] 按输入顺序分配。
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub struct BeatId(pub u32);

impl BeatId {
    /// 取后端下标。仅用于索引，不参与算术。
    pub const fn index(self) -> usize {
        self.0 as usize
    }
}

/// 节点在故事图里的角色。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BeatKind {
    /// 起点：全图恰好一个，`requires` 必须为空。
    Root,
    /// 普通节点：必须有入边；`requires` 可用。
    Normal,
    /// 终点：必须有入边，**不得有出边**（终态吸收）。
    Terminal,
}

/// 一个叙事节点。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Beat {
    /// 可读名（日志与诊断用，不参与判定）。
    pub name: String,
    /// 必需前置：进入本节点前必须已完成的节点。
    pub requires: Box<[BeatId]>,
    /// 节点角色。
    pub kind: BeatKind,
}

impl Beat {
    /// 构造普通节点。
    pub fn normal(name: impl Into<String>, requires: impl Into<Box<[BeatId]>>) -> Self {
        Self {
            name: name.into(),
            requires: requires.into(),
            kind: BeatKind::Normal,
        }
    }

    /// 构造起点。
    pub fn root(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            requires: Box::new([]),
            kind: BeatKind::Root,
        }
    }

    /// 构造终点。
    pub fn terminal(name: impl Into<String>, requires: impl Into<Box<[BeatId]>>) -> Self {
        Self {
            name: name.into(),
            requires: requires.into(),
            kind: BeatKind::Terminal,
        }
    }
}
