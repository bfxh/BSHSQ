//! 最小关卡：把叙事闸挂到运行时上，跑出一条看得见的链路。
//!
//! 顺序是「正常推进 → 捷径被前置拦住 → 终态冻结驱动 → 物理照常 → 回滚解冻 → 读档门」。
//!
//! 运行：`cargo run -p vxl-phys-sim-runtime --example story_scene`

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene};
use vxl_phys_sim::SimId;
use vxl_phys_sim_runtime::Runtime;
use vxl_story::{Beat, BeatId, Edge, Guard, StoryGraph, StoryRunner, Tri};

type Fallible<T> = Result<T, Box<dyn std::error::Error>>;

const PLAYER: SimId = SimId(1);
const BALL: SimId = SimId(2);

fn scene() -> Fallible<Scene> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(6.0, 0.5, 6.0),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Kinematic,
        Shape::Box {
            half: Vec3::new(0.4, 0.4, 0.4),
        },
        Vec3::new(0.0, 1.0, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    scene.push(
        BodyKind::Dynamic,
        Shape::Sphere { radius: 0.4 },
        Vec3::new(0.0, 3.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    )?;
    Ok(scene)
}

fn graph() -> Fallible<StoryGraph> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("上路", [BeatId(0)]),
        Beat::terminal("结局", [BeatId(1)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        // 剧情里真实存在的捷径：0 直达结局。它会被“结局”的前置（1）拦住。
        Edge::new(BeatId(0), BeatId(2), Guard::open()),
    ];
    Ok(StoryGraph::new(beats, edges)?)
}

fn story() -> Fallible<StoryRunner> {
    Ok(StoryRunner::new(graph()?))
}

fn cur_of(runtime: &Runtime) -> Option<BeatId> {
    runtime.story().map(|runner| runner.state().cur())
}

fn stage_drive(runtime: &mut Runtime) -> Fallible<()> {
    println!("\n== 3. 上路之后，玩家驱动放行 ==");
    runtime.set_kinematic_velocity(PLAYER, Vec3::new(0.5, 0.0, 0.0), Vec3::ZERO)?;
    for _ in 0..30 {
        runtime.step();
    }
    let (tick, x) = {
        let snapshot = runtime.snapshot();
        let x = snapshot.body(PLAYER).map(|body| body.position.x);
        (snapshot.tick, x)
    };
    println!("   tick {tick}，玩家 x = {x:?}");
    Ok(())
}

fn stage_terminal(runtime: &mut Runtime) -> Fallible<()> {
    println!("\n== 4. 走到结局：驱动被冻结 ==");
    runtime.advance_story(1)?;
    println!("   现在是 {:?}", cur_of(runtime));
    match runtime.set_kinematic_velocity(PLAYER, Vec3::ZERO, Vec3::ZERO) {
        Ok(()) => println!("   不应放行"),
        Err(err) => println!("   拒绝：{err}"),
    }

    println!("\n== 5. 冻结的是玩家，不是物理 ==");
    let before = runtime.snapshot().tick;
    for _ in 0..40 {
        runtime.step();
    }
    let after = runtime.snapshot().tick;
    let ball_y = runtime.snapshot().body(BALL).map(|body| body.position.y);
    println!("   tick {before} -> {after}，球 y = {ball_y:?}");
    Ok(())
}

fn stage_rollback(runtime: &mut Runtime) -> Fallible<()> {
    println!("\n== 6. 回滚到结局前，驱动恢复 ==");
    let checkpoint = match runtime.story_mut() {
        Some(runner) => runner.rollback()?,
        None => return Err("story detached".into()),
    };
    println!("   回到 {:?}", checkpoint.cur());
    match runtime.set_kinematic_velocity(PLAYER, Vec3::new(-0.5, 0.0, 0.0), Vec3::ZERO) {
        Ok(()) => println!("   驱动已恢复"),
        Err(err) => println!("   仍然被拒：{err}"),
    }
    Ok(())
}

fn stage_load_gate() -> Fallible<()> {
    println!("\n== 7. 读档门：歪档先审后放 ==");
    let graph = graph()?;
    let mut done = vec![false; graph.beat_count()];
    for id in [0usize, 2] {
        done[id] = true;
    }
    match vxl_story::load(graph, BeatId(2), done, vec![Tri::Blocked; 8], 2) {
        Ok(_) => println!("   不应放行"),
        Err(err) => match err.into_damaged() {
            Some(damaged) => println!(
                "   {} 处破损，补演清单 {:?}",
                damaged.breaks().len(),
                damaged.plan()
            ),
            None => println!("   形状就不对，连审计都没做"),
        },
    }
    Ok(())
}

fn main() -> Fallible<()> {
    let mut runtime = Runtime::new(scene()?)?;
    runtime.attach_story(story()?);
    println!("== 1. 接入叙事层 ==");
    let cur = cur_of(&runtime);
    let gate = runtime.story_allows_motion();
    println!("   当前 {cur:?}，驱动闸 {gate:?}");

    println!("\n== 2. 捷径 0 -> 结局：被前置拦住 ==");
    match runtime.advance_story(2) {
        Ok(step) => println!("   不应通过：{step:?}"),
        Err(err) => println!("   拒绝：{err}"),
    }
    println!("   仍在 {:?}", cur_of(&runtime));

    runtime.advance_story(0)?;
    let Some(runner) = runtime.story_mut() else {
        return Err("story detached".into());
    };
    runner.checkpoint();

    stage_drive(&mut runtime)?;
    stage_terminal(&mut runtime)?;
    stage_rollback(&mut runtime)?;
    stage_load_gate()?;
    Ok(())
}
