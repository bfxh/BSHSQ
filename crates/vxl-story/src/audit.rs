//! 状态审计：不改状态，只回答“这局的状态还自洽吗”。
//!
//! 反序列化旧存档、脚本跳关、外部误写之后，先审计再决定是回滚还是补救。

use std::fmt;

use crate::beat::BeatId;
use crate::graph::StoryGraph;
use crate::state::StoryState;

/// 一处不变量破损。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Break {
    /// 起点不在已完成集合里。
    RootNotDone,
    /// 当前节点不在已完成集合里（跳过去却没记账）。
    CurrentNotDone(BeatId),
    /// 已完成节点的前置缺失。
    MissingRequires {
        /// 缺前置的节点。
        beat: BeatId,
        /// 缺的那个前置。
        need: BeatId,
    },
}

impl fmt::Display for Break {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RootNotDone => write!(f, "root not completed"),
            Self::CurrentNotDone(id) => write!(f, "current beat {} not completed", id.0),
            Self::MissingRequires { beat, need } => {
                write!(f, "beat {} missing prerequisite {}", beat.0, need.0)
            }
        }
    }
}

/// 全量审计。返回空 Vec 表示自洽。
pub fn audit(graph: &StoryGraph, state: &StoryState) -> Vec<Break> {
    let mut out = Vec::new();
    if !state.is_done(graph.root()) {
        out.push(Break::RootNotDone);
    }
    if !state.is_done(state.cur()) {
        out.push(Break::CurrentNotDone(state.cur()));
    }
    for i in 0..graph.beat_count() {
        let id = BeatId(i as u32);
        if !state.is_done(id) {
            continue;
        }
        for need in graph.requires(id).iter() {
            if !state.is_done(*need) {
                out.push(Break::MissingRequires {
                    beat: id,
                    need: *need,
                });
            }
        }
    }
    out
}
