//! 存档字节格式：图 + 状态 ↔ 一段可落盘的字节。
//!
//! 设计只有一条硬约束：**读回来的运行时必须已经过审计**。所以 [`decode`] 的最后
//! 一步永远是 [`crate::load_gate::load`] —— 形状不对给 [`SaveError::Load`]，审出破损
//! 给 [`LoadError::Damaged`]（拿不到运行时，只能补演或回滚）。编码侧不校验任何东西，
//! 它只把已经在内存里的运行时原样写出去。
//!
//! 格式（小端、定长；`beat_count`/`edge_count`/`flags_len`/`cps_len` 都在头部，读的时候先分配）：
//!
//! ```text
//! magic "VXLS" 4 | version u16 (=2) | flags_len u32 | beat_count u32 | edge_count u32
//! root u32 | cur u32 | epoch u64 | cps_len u32
//! done bitmap ceil(beat_count/8)
//! flags flags_len × u8            (0=Blocked 1=Pending 2=Open)
//! checkpoints cps_len × { cur u32 | epoch u64 | done bitmap | flags flags_len × u8 }
//! beats beat_count × { name u16 + utf8 | kind u8 | requires u16 + u32×n }
//! edges edge_count × { from u32 | to u32 | all u16 + prim×n | any u16 + (group u16 + prim×n)×n }
//! prim  = tag u8 + (flag u16 | beat u32)
//! ```
//!
//! **v2 起检查点栈一起落盘**：读档后回滚能力不归零（`rollback()` / `rollback_to()` 照常能用，
//! 深度就是档里带的份数）。`cps_len > MAX_CHECKPOINTS` 直接按 `Corrupt` 拒，
//! 不让一份恶意档把内存吃掉。
//!
//! 名字用 UTF-8 明文存，不做转义：它只用于日志，不参与判定。

use std::fmt;

use crate::beat::{Beat, BeatId, BeatKind};
use crate::graph::{Edge, GraphError, StoryGraph};
use crate::guard::{Guard, Prim};
use crate::load_gate::{self, LoadError};
use crate::runner::{StoryRunner, MAX_CHECKPOINTS};
use crate::state::Checkpoint;
use crate::tri::Tri;

/// 文件魔数。
pub const MAGIC: [u8; 4] = *b"VXLS";
/// 当前版本。v2 起检查点栈一起落盘。
pub const VERSION: u16 = 2;

/// 归档失败。`Load` 里可能就是 [`LoadError::Damaged`]。
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum SaveError {
    /// 字节不够：被截断或根本不是存档。
    Short,
    /// 魔数不匹配。
    Magic,
    /// 版本不认识。
    Version(u16),
    /// 字段非法（标签越界、UTF-8 坏、头部与内容对不上）。
    Corrupt(&'static str),
    /// 图结构不合法（`StoryGraph::new` 拒绝）。
    Graph(GraphError),
    /// 形状或审计不过；`Damaged` 时没有运行时。
    Load(LoadError),
}

impl SaveError {
    /// 取出破损档（`Load(Damaged)` 时）。
    pub fn into_damaged(self) -> Option<load_gate::Damaged> {
        match self {
            Self::Load(err) => err.into_damaged(),
            _ => None,
        }
    }
}

impl fmt::Display for SaveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Short => write!(f, "save truncated"),
            Self::Magic => write!(f, "save magic mismatch"),
            Self::Version(v) => write!(f, "save version {v} unsupported"),
            Self::Corrupt(why) => write!(f, "save corrupt: {why}"),
            Self::Graph(err) => write!(f, "save graph rejected: {err}"),
            Self::Load(err) => write!(f, "save load rejected: {err}"),
        }
    }
}

impl std::error::Error for SaveError {}

/// 把运行时写成一段字节。不校验、不分配额外缓冲（除返回的 `Vec`）。
pub fn encode(runner: &StoryRunner) -> Vec<u8> {
    let graph = runner.graph();
    let cp = runner.state().checkpoint();
    let beats = graph.beat_count();
    let edges = graph.edge_count();
    let mut out = Vec::with_capacity(40 + beats * 20 + edges * 20);
    out.extend_from_slice(&MAGIC);
    put_u16(&mut out, VERSION);
    put_u32(&mut out, cp.flags().len() as u32);
    put_u32(&mut out, beats as u32);
    put_u32(&mut out, edges as u32);
    put_u32(&mut out, graph.root().0);
    put_u32(&mut out, cp.cur().0);
    put_u64(&mut out, cp.epoch());
    put_u32(&mut out, runner.checkpoints().len() as u32);
    write_bitmap(&mut out, cp.done());
    for &t in cp.flags() {
        out.push(tri_to_u8(t));
    }
    for saved in runner.checkpoints() {
        put_u32(&mut out, saved.cur().0);
        put_u64(&mut out, saved.epoch());
        write_bitmap(&mut out, saved.done());
        for &t in saved.flags() {
            out.push(tri_to_u8(t));
        }
    }
    for i in 0..beats {
        let beat = match graph.beat(BeatId(i as u32)) {
            Some(beat) => beat,
            // 与 `beat_count` 同源，循环必在其内；这里只是不让它成为 panic 口。
            None => continue,
        };
        put_u16(&mut out, beat.name.len().min(u16::MAX as usize) as u16);
        let name_bytes = beat.name.as_bytes();
        out.extend_from_slice(&name_bytes[..beat.name.len().min(u16::MAX as usize)]);
        out.push(kind_to_u8(beat.kind));
        put_u16(&mut out, beat.requires.len() as u16);
        for req in beat.requires.iter() {
            put_u32(&mut out, req.0);
        }
    }
    for i in 0..edges {
        let edge = match graph.edge(i as u32) {
            Some(edge) => edge,
            None => continue,
        };
        put_u32(&mut out, edge.from.0);
        put_u32(&mut out, edge.to.0);
        put_u16(&mut out, edge.guard.all.len() as u16);
        for prim in edge.guard.all.iter() {
            put_prim(&mut out, prim);
        }
        put_u16(&mut out, edge.guard.any.len() as u16);
        for group in edge.guard.any.iter() {
            put_u16(&mut out, group.len() as u16);
            for prim in group.iter() {
                put_prim(&mut out, prim);
            }
        }
    }
    out
}

/// 从字节重建运行时。**最后一步必过审计**（见模块文档）。
pub fn decode(bytes: &[u8]) -> Result<StoryRunner, SaveError> {
    let mut cur = Cursor::new(bytes);
    if cur.take(4)? != MAGIC {
        return Err(SaveError::Magic);
    }
    let version = cur.u16()?;
    if version != VERSION {
        return Err(SaveError::Version(version));
    }
    let flags_len = cur.u32()? as usize;
    let beat_count = cur.u32()? as usize;
    let edge_count = cur.u32()? as usize;
    let root = BeatId(cur.u32()?);
    let at = BeatId(cur.u32()?);
    let epoch = cur.u64()?;
    let cps_len = cur.u32()? as usize;
    if cps_len > MAX_CHECKPOINTS {
        return Err(SaveError::Corrupt(
            "checkpoint count exceeds MAX_CHECKPOINTS",
        ));
    }
    let done = cur.bitmap(beat_count)?;
    let mut flags = Vec::with_capacity(flags_len.min(1 << 20));
    for _ in 0..flags_len {
        flags.push(tri_from_u8(cur.u8()?)?);
    }
    let mut cps = Vec::with_capacity(cps_len);
    for _ in 0..cps_len {
        let cp_cur = BeatId(cur.u32()?);
        let cp_epoch = cur.u64()?;
        let cp_done = cur.bitmap(beat_count)?;
        let mut cp_flags = Vec::with_capacity(flags_len.min(1 << 20));
        for _ in 0..flags_len {
            cp_flags.push(tri_from_u8(cur.u8()?)?);
        }
        cps.push(Checkpoint::from_parts(cp_cur, cp_done, cp_flags, cp_epoch));
    }
    let mut beats = Vec::with_capacity(beat_count.min(1 << 20));
    for _ in 0..beat_count {
        let name = cur.string()?;
        let kind = kind_from_u8(cur.u8()?)?;
        let req_len = cur.u16()? as usize;
        let mut requires = Vec::with_capacity(req_len.min(1 << 16));
        for _ in 0..req_len {
            requires.push(BeatId(cur.u32()?));
        }
        beats.push(Beat {
            name,
            requires: requires.into_boxed_slice(),
            kind,
        });
    }
    let mut edges = Vec::with_capacity(edge_count.min(1 << 20));
    for _ in 0..edge_count {
        let from = BeatId(cur.u32()?);
        let to = BeatId(cur.u32()?);
        let all_len = cur.u16()? as usize;
        let mut all = Vec::with_capacity(all_len.min(1 << 16));
        for _ in 0..all_len {
            all.push(cur.prim()?);
        }
        let any_len = cur.u16()? as usize;
        let mut any = Vec::with_capacity(any_len.min(1 << 16));
        for _ in 0..any_len {
            let group_len = cur.u16()? as usize;
            let mut group = Vec::with_capacity(group_len.min(1 << 16));
            for _ in 0..group_len {
                group.push(cur.prim()?);
            }
            any.push(group.into_boxed_slice());
        }
        edges.push(Edge {
            from,
            to,
            guard: Guard {
                all: all.into_boxed_slice(),
                any: any.into_boxed_slice(),
            },
        });
    }
    let graph = StoryGraph::new(beats, edges).map_err(SaveError::Graph)?;
    if graph.root() != root {
        return Err(SaveError::Corrupt("root does not match stored root"));
    }
    let mut runner = load_gate::load(graph, at, done, flags, epoch).map_err(SaveError::Load)?;
    runner.restore_checkpoints(cps);
    Ok(runner)
}

fn write_bitmap(out: &mut Vec<u8>, done: &[bool]) {
    let mut byte = 0u8;
    for (i, &d) in done.iter().enumerate() {
        if d {
            byte |= 1 << (i % 8);
        }
        if i % 8 == 7 {
            out.push(byte);
            byte = 0;
        }
    }
    if !done.len().is_multiple_of(8) {
        out.push(byte);
    }
}

fn tri_to_u8(t: Tri) -> u8 {
    match t {
        Tri::Blocked => 0,
        Tri::Pending => 1,
        Tri::Open => 2,
    }
}

fn tri_from_u8(v: u8) -> Result<Tri, SaveError> {
    match v {
        0 => Ok(Tri::Blocked),
        1 => Ok(Tri::Pending),
        2 => Ok(Tri::Open),
        _ => Err(SaveError::Corrupt("tri value out of range")),
    }
}

fn kind_to_u8(k: BeatKind) -> u8 {
    match k {
        BeatKind::Root => 0,
        BeatKind::Normal => 1,
        BeatKind::Terminal => 2,
    }
}

fn kind_from_u8(v: u8) -> Result<BeatKind, SaveError> {
    match v {
        0 => Ok(BeatKind::Root),
        1 => Ok(BeatKind::Normal),
        2 => Ok(BeatKind::Terminal),
        _ => Err(SaveError::Corrupt("beat kind out of range")),
    }
}

fn put_prim(out: &mut Vec<u8>, prim: &Prim) {
    match prim {
        Prim::Flag(id) => {
            out.push(0);
            put_u16(out, *id);
        }
        Prim::FlagBlocked(id) => {
            out.push(1);
            put_u16(out, *id);
        }
        Prim::Done(id) => {
            out.push(2);
            put_u32(out, id.0);
        }
        Prim::NotDone(id) => {
            out.push(3);
            put_u32(out, id.0);
        }
    }
}

fn put_u16(out: &mut Vec<u8>, v: u16) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_u64(out: &mut Vec<u8>, v: u64) {
    out.extend_from_slice(&v.to_le_bytes());
}

struct Cursor<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, at: 0 }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], SaveError> {
        let end = self.at.checked_add(n).ok_or(SaveError::Short)?;
        let slice = self.bytes.get(self.at..end).ok_or(SaveError::Short)?;
        self.at = end;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8, SaveError> {
        let [v] = self.take(1)? else {
            return Err(SaveError::Short);
        };
        Ok(*v)
    }

    fn u16(&mut self) -> Result<u16, SaveError> {
        let [a, b] = self.take(2)? else {
            return Err(SaveError::Short);
        };
        Ok(u16::from_le_bytes([*a, *b]))
    }

    fn u32(&mut self) -> Result<u32, SaveError> {
        let [a, b, c, d] = self.take(4)? else {
            return Err(SaveError::Short);
        };
        Ok(u32::from_le_bytes([*a, *b, *c, *d]))
    }

    fn u64(&mut self) -> Result<u64, SaveError> {
        let [a, b, c, d, e, f, g, h] = self.take(8)? else {
            return Err(SaveError::Short);
        };
        Ok(u64::from_le_bytes([*a, *b, *c, *d, *e, *f, *g, *h]))
    }

    fn string(&mut self) -> Result<String, SaveError> {
        let len = self.u16()? as usize;
        let bytes = self.take(len)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| SaveError::Corrupt("bad utf-8"))
    }

    fn bitmap(&mut self, n: usize) -> Result<Vec<bool>, SaveError> {
        let bytes = self.take(n.div_ceil(8))?;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let byte = bytes.get(i / 8).copied().ok_or(SaveError::Short)?;
            out.push((byte >> (i % 8)) & 1 == 1);
        }
        Ok(out)
    }

    fn prim(&mut self) -> Result<Prim, SaveError> {
        let tag = self.u8()?;
        match tag {
            0 => Ok(Prim::Flag(self.u16()?)),
            1 => Ok(Prim::FlagBlocked(self.u16()?)),
            2 => Ok(Prim::Done(BeatId(self.u32()?))),
            3 => Ok(Prim::NotDone(BeatId(self.u32()?))),
            _ => Err(SaveError::Corrupt("prim tag out of range")),
        }
    }
}
