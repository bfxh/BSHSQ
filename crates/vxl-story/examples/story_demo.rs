//! 叙事守卫演示：跳关被拦、补演清单、坏档审计与回滚。
//!
//! 运行：`cargo run -p vxl-story --example story_demo`

use vxl_story::{
    all, audit, flag, Beat, BeatId, Edge, GraphCode, Guard, StoryGraph, StoryRunner, StoryState,
    Tri, Violation,
};

fn build() -> StoryGraph {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("遇见", [BeatId(0)]),
        Beat::normal("钥匙", [BeatId(1)]),
        Beat::normal("开门", [BeatId(2)]),
        Beat::normal("抉择", [BeatId(3)]),
        Beat::terminal("结局", [BeatId(4)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        Edge::new(BeatId(2), BeatId(3), all([flag(0)])),
        Edge::new(BeatId(3), BeatId(4), Guard::open()),
        Edge::new(BeatId(4), BeatId(5), Guard::open()),
        Edge::new(BeatId(1), BeatId(3), Guard::open()),
    ];
    match StoryGraph::new(beats, edges) {
        Ok(graph) => graph,
        Err(err) => {
            println!("图构建失败：{err}");
            std::process::exit(2);
        }
    }
}

fn main() {
    let mut runner = StoryRunner::new(build());
    println!("== 1. 正常推进 ==");
    report(runner.advance(0));
    if let Err(err) = runner.set_flag(0, Tri::Open) {
        println!("设置标志失败：{err}");
        return;
    }

    println!("\n== 2. 故事里的捷径：1 -> 3，但 3 需要 2 ==");
    report(runner.advance(5));
    println!(
        "   状态仍是 {:?}，epoch {}",
        runner.state().cur(),
        runner.state().epoch()
    );

    println!("\n== 3. 引擎给出补演清单（不是替玩家通关） ==");
    let plan = runner.repair_plan(BeatId(3));
    println!("   还差：{plan:?}");

    println!("\n== 4. 按清单补演 ==");
    for edge in [1u32, 2] {
        report(runner.advance(edge));
    }

    println!("\n== 5. 坏档审计：外部把“抉择”标成已完成，但“开门”没做 ==");
    let graph = build();
    let mut done = vec![false; graph.beat_count()];
    done[0] = true;
    done[4] = true;
    let bad = match StoryState::from_parts(BeatId(4), done, vec![Tri::Open; 8], 4) {
        Ok(state) => state,
        Err(err) => {
            println!("重建失败：{err}");
            return;
        }
    };
    for brk in audit(&graph, &bad) {
        println!("   破损：{brk}");
    }

    println!("\n== 5b. 读档门：歪档拿不到运行时 ==");
    load_gate_demo();

    println!("\n== 6. 检查点 + 回滚到最近安全点 ==");
    runner.checkpoint();
    for edge in [3u32, 4] {
        report(runner.advance(edge));
    }
    let cp = match runner.rollback() {
        Ok(cp) => cp,
        Err(err) => {
            println!("回滚失败：{err}");
            return;
        }
    };
    println!("   回到 {:?}（epoch {}）", cp.cur(), runner.state().epoch());

    println!("\n== 7. 日志：拒绝也留痕 ==");
    for entry in runner.log().iter().rev().take(4) {
        println!("   {entry:?}");
    }

    println!("\n== 8. 终态吸收 ==");
    let terminal_case = StoryGraph::new(
        vec![Beat::root("a"), Beat::terminal("b", [BeatId(0)])],
        vec![
            Edge::new(BeatId(0), BeatId(1), Guard::open()),
            Edge::new(BeatId(1), BeatId(0), Guard::open()),
        ],
    );
    match terminal_case {
        Ok(_) => println!("   不应通过"),
        Err(err) => println!(
            "   构建期拒绝：{:?} at {}（期望 {:?}）",
            err.code,
            err.detail,
            GraphCode::TerminalExit
        ),
    }
}

/// 读档门演示：歪档被拒、补演清单、补演后放行。
fn load_gate_demo() {
    let graph = build();
    let mut done = vec![false; graph.beat_count()];
    for id in [0usize, 1, 3] {
        done[id] = true;
    }
    let err = match vxl_story::load(graph, BeatId(1), done, vec![Tri::Blocked; 8], 3) {
        Ok(_) => {
            println!("   不应放行");
            return;
        }
        Err(err) => err,
    };
    println!("   拒绝放行：{err}");
    let damaged = match err.into_damaged() {
        Some(damaged) => damaged,
        None => {
            println!("   形状就不对，连审计都没做");
            return;
        }
    };
    println!("   补演清单：{:?}", damaged.plan());
    match damaged.salvage() {
        Ok(fixed) => println!(
            "   补演后放行：cur {:?}，epoch {}",
            fixed.state().cur(),
            fixed.state().epoch()
        ),
        Err(back) => println!("   补不动，原样退回：{back}"),
    }
}

fn report(result: Result<vxl_story::Step, Violation>) {
    match result {
        Ok(step) => println!(
            "   通过 {:?} -> {:?}（epoch {}）",
            step.from, step.to, step.epoch
        ),
        Err(err) => println!("   拒绝：{err}"),
    }
}
