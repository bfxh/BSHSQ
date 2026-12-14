//! 故事图：节点 + 声明边 + 构建期结构校验。

use std::fmt;

use crate::beat::{Beat, BeatId, BeatKind};
use crate::guard::Guard;

/// 一条声明边。`from -> to` 必须显式登记，运行时只能沿它移动。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Edge {
    /// 出发节点。
    pub from: BeatId,
    /// 到达节点。
    pub to: BeatId,
    /// 通行门禁。
    pub guard: Guard,
}

impl Edge {
    /// 构造边。
    pub fn new(from: BeatId, to: BeatId, guard: Guard) -> Self {
        Self { from, to, guard }
    }
}

/// 结构校验错误码。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GraphCode {
    /// 一个节点都没有。
    Empty,
    /// 起点数量不是 1。
    RootCount,
    /// 起点带了 `requires`。
    RootRequires,
    /// `requires` 指向不存在的节点。
    RequireOutOfRange,
    /// 节点把自己列为前置。
    SelfRequire,
    /// `requires` 成环（永远无法满足）。
    RequireCycle,
    /// 边端点越界。
    EdgeOutOfRange,
    /// 边自环。
    SelfLoop,
    /// 非起点没有任何入边（永远到不了）。
    OrphanBeat,
    /// 终点仍有出边（终态不吸收）。
    TerminalExit,
}

/// 构建期错误：`code` + 首个命中的节点/边下标。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct GraphError {
    /// 错误码。
    pub code: GraphCode,
    /// 首个命中的节点或边下标；`Empty` / `RootCount` 时为 0。
    pub detail: u32,
}

impl fmt::Display for GraphError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "story graph {:?} at {}", self.code, self.detail)
    }
}

impl std::error::Error for GraphError {}

fn err(code: GraphCode, detail: u32) -> GraphError {
    GraphError { code, detail }
}

/// 已校验的故事图。构建后结构不可变。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct StoryGraph {
    beats: Box<[Beat]>,
    edges: Box<[Edge]>,
    out: Box<[Box<[u32]>]>,
    root: BeatId,
}

impl StoryGraph {
    /// 校验并构建。任何结构缺陷都在这里拒绝，不留到运行时。
    pub fn new(beats: Vec<Beat>, edges: Vec<Edge>) -> Result<Self, GraphError> {
        let root = check_beats(&beats)?;
        check_edges(&beats, &edges)?;
        let out = build_out(&beats, &edges);
        Ok(Self {
            beats: beats.into_boxed_slice(),
            edges: edges.into_boxed_slice(),
            out: out.into_boxed_slice(),
            root,
        })
    }

    /// 起点。
    pub fn root(&self) -> BeatId {
        self.root
    }

    /// 节点数。
    pub fn beat_count(&self) -> usize {
        self.beats.len()
    }

    /// 边数。
    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    /// 取节点。
    pub fn beat(&self, id: BeatId) -> Option<&Beat> {
        self.beats.get(id.index())
    }

    /// 取边。
    pub fn edge(&self, id: u32) -> Option<&Edge> {
        self.edges.get(id as usize)
    }

    /// 某节点的出边下标。
    pub fn out_edges(&self, id: BeatId) -> &[u32] {
        match self.out.get(id.index()) {
            Some(slice) => slice,
            None => &[],
        }
    }

    /// 某节点是否终态。
    pub fn is_terminal(&self, id: BeatId) -> bool {
        matches!(self.beat(id), Some(b) if b.kind == BeatKind::Terminal)
    }

    /// 某节点的必需前置。
    pub fn requires(&self, id: BeatId) -> &[BeatId] {
        match self.beat(id) {
            Some(b) => &b.requires,
            None => &[],
        }
    }

    /// 结构可达：沿**声明边**能否从 `from` 走到 `to`（忽略门禁与前置）。
    ///
    /// 这是补演与回滚判断共用的那张图关系：为假时**任何**推进序列都到不了 `to`，
    /// 补演再长也补不回来。门禁过不过、前置满没满不归它管，那是 `advance` 的事。
    pub fn reachable(&self, from: BeatId, to: BeatId) -> bool {
        crate::load_gate::route(self, from, to).is_some()
    }
}

fn check_beats(beats: &[Beat]) -> Result<BeatId, GraphError> {
    if beats.is_empty() {
        return Err(err(GraphCode::Empty, 0));
    }
    let mut root = None;
    for (i, beat) in beats.iter().enumerate() {
        if beat.kind == BeatKind::Root {
            if root.is_some() {
                return Err(err(GraphCode::RootCount, i as u32));
            }
            if !beat.requires.is_empty() {
                return Err(err(GraphCode::RootRequires, i as u32));
            }
            root = Some(BeatId(i as u32));
        }
    }
    let root = match root {
        Some(id) => id,
        None => return Err(err(GraphCode::RootCount, 0)),
    };
    for (i, beat) in beats.iter().enumerate() {
        for need in beat.requires.iter() {
            if need.index() >= beats.len() {
                return Err(err(GraphCode::RequireOutOfRange, i as u32));
            }
            if need.index() == i {
                return Err(err(GraphCode::SelfRequire, i as u32));
            }
        }
    }
    let mut mark = vec![0u8; beats.len()];
    for i in 0..beats.len() {
        if !acyclic(i, beats, &mut mark) {
            return Err(err(GraphCode::RequireCycle, i as u32));
        }
    }
    Ok(root)
}

fn acyclic(id: usize, beats: &[Beat], mark: &mut [u8]) -> bool {
    match mark.get(id) {
        Some(2) => return true,
        Some(1) => return false,
        Some(_) => {}
        None => return false,
    }
    mark[id] = 1;
    for need in beats[id].requires.iter() {
        if !acyclic(need.index(), beats, mark) {
            return false;
        }
    }
    mark[id] = 2;
    true
}

fn check_edges(beats: &[Beat], edges: &[Edge]) -> Result<(), GraphError> {
    let mut has_in = vec![false; beats.len()];
    for (i, edge) in edges.iter().enumerate() {
        if edge.from.index() >= beats.len() || edge.to.index() >= beats.len() {
            return Err(err(GraphCode::EdgeOutOfRange, i as u32));
        }
        if edge.from.index() == edge.to.index() {
            return Err(err(GraphCode::SelfLoop, i as u32));
        }
        if beats[edge.from.index()].kind == BeatKind::Terminal {
            return Err(err(GraphCode::TerminalExit, i as u32));
        }
        has_in[edge.to.index()] = true;
    }
    for (i, beat) in beats.iter().enumerate() {
        if beat.kind != BeatKind::Root && !has_in[i] {
            return Err(err(GraphCode::OrphanBeat, i as u32));
        }
    }
    Ok(())
}

fn build_out(beats: &[Beat], edges: &[Edge]) -> Vec<Box<[u32]>> {
    let mut out = vec![Vec::new(); beats.len()];
    for (i, edge) in edges.iter().enumerate() {
        out[edge.from.index()].push(i as u32);
    }
    out.into_iter().map(Vec::into_boxed_slice).collect()
}
