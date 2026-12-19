//! 闸的成本：每帧一次全量审计到底多少钱。
//!
//! `Runtime::step_gated` 每帧都调 `StoryRunner::audit()`，**故意不缓存** —— 宁可多算一次，
//! 也不让“缓存的健康”骗过闸。这个例子量它值不值：链式图 16 / 256 / 4096 拍，
//! 各跑 2000 次审计，报 µs/次，以及 60 Hz（16 667 µs 一帧）下占多少。
//!
//! 运行：`cargo run --release -p vxl-story --example gate_cost`

use std::hint::black_box;
use std::time::Instant;

use vxl_story::{Beat, BeatId, Edge, Guard, StoryGraph, StoryRunner};

/// 链式图：0 → 1 → … → n-1，每拍的前置就是前一拍。
fn chain(n: u32) -> Option<StoryGraph> {
    let mut beats = Vec::with_capacity(n as usize);
    beats.push(Beat::root("序章"));
    for i in 1..n {
        beats.push(Beat::normal("节点", [BeatId(i - 1)]));
    }
    let mut edges = Vec::with_capacity(n.saturating_sub(1) as usize);
    for i in 0..n.saturating_sub(1) {
        edges.push(Edge::new(BeatId(i), BeatId(i + 1), Guard::open()));
    }
    StoryGraph::new(beats, edges).ok()
}

fn main() {
    const ITERS: u32 = 2000;
    println!("闸的全量审计成本（{ITERS} 次取平均，debug/release 差别很大，请看 release）");
    for n in [16u32, 256, 4096] {
        let graph = match chain(n) {
            Some(graph) => graph,
            None => {
                println!("链 {n} 拍：图构建失败");
                continue;
            }
        };
        let runner = StoryRunner::new(graph);
        // 预热：第一遍包含分支预测与缓存冷启动，不计入。
        for _ in 0..100 {
            black_box(runner.audit());
        }
        let start = Instant::now();
        for _ in 0..ITERS {
            black_box(runner.audit());
        }
        let per_call = start.elapsed().as_secs_f64() / f64::from(ITERS);
        // 60 Hz 一帧 16 666 µs：先把每次的秒换成 µs，再算占比。
        let share = per_call * 1e6 / 16_666.0 * 100.0;
        println!(
            "链 {n:>4} 拍：{:>7.3} µs/次，60 Hz 一帧占 {share:.4}%",
            per_call * 1e6
        );
    }
}
