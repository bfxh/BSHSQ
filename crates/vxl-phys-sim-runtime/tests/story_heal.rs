//! **运行中自愈**：叙事破损时先退回到最近健康检查点，再推进这一帧。
//!
//! 要钉死的三件事：
//! 1. 没坏就不退（`rewound == 0`），行为与 `step_gated` 一样；
//! 2. 坏了退一格，**剧情与物理一起退**，退完审计全绿、这一帧照常推进；
//! 3. 没得退（历史空）就原地冻结报错 —— 世界、时钟、节点一个字节不动。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::Runtime;
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn scene() -> Result<Scene, SceneError> {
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
        BodyKind::Dynamic,
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(0.0, 3.0, 0.0),
        Quat::IDENTITY,
        1000.0,
    )?;
    Ok(scene)
}

/// 四拍链条：序章 → 见门 → 钥匙 → 结局。
fn story() -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let beats = vec![
        Beat::root("序章"),
        Beat::normal("见门", [BeatId(0)]),
        Beat::normal("钥匙", [BeatId(1)]),
        Beat::terminal("结局", [BeatId(2)]),
    ];
    let edges = vec![
        Edge::new(BeatId(0), BeatId(1), Guard::open()),
        Edge::new(BeatId(1), BeatId(2), Guard::open()),
        Edge::new(BeatId(2), BeatId(3), Guard::open()),
    ];
    build(beats, edges)
}

fn y(rt: &Runtime) -> f32 {
    rt.world().bodies.position[1].y
}

#[test]
fn healthy_frame_does_not_rewind() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let tick = rt.world().tick;

    let out = rt.step_recovering()?;
    if out.rewound != 0 {
        return Err(format!("没坏却退了 {} 格", out.rewound).into());
    }
    if rt.world().tick != tick + 1 {
        return Err("健康帧没推进".into());
    }
    if rt.story().map(|s| s.audit().len()) != Some(0) {
        return Err("健康帧之后审计不干净".into());
    }
    Ok(())
}

/// 账本被抹坏（跳拍、少记一拍）→ 退到上一格，剧情与物理一起退，再推进。
#[test]
fn damaged_frame_heals_by_rewinding_both_sides() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    rt.advance_story(0)?;
    rt.step();
    // 世界与剧情都在「见门」这一拍上，记下帧号。
    let at_gate_tick = rt.world().tick;
    // 平行世界：同一条序列只多跑一帧，用来对「退回来再推一帧」的结果。
    let mut twin = Runtime::new(scene()?)?;
    twin.attach_story(story()?);
    twin.step();
    twin.advance_story(0)?;
    twin.step();
    twin.step();
    let expected_y = y(&twin);
    rt.advance_story(1)?;
    for _ in 0..4 {
        rt.step();
    }

    // 抹掉「见门」的记账：当前节点「钥匙」的前置没了 ⇒ 缺前置型破损。
    let erased = match rt.story_mut() {
        Some(runner) => runner.damage_done(BeatId(1)),
        None => false,
    };
    if !erased {
        return Err("伤害没造出来（节点本来就没记账？）".into());
    }
    if rt.step_gated().is_ok() {
        return Err("破损时 step_gated 居然放行".into());
    }

    let out = rt.step_recovering()?;
    if out.rewound != 1 {
        return Err(format!("应退 1 格，实际 {}", out.rewound).into());
    }
    if out.at != BeatId(1) {
        return Err(format!("应退回「见门」(1)，实际 {}", out.at.0).into());
    }
    if rt.story().map(|s| s.audit().len()) != Some(0) {
        return Err("自愈后审计没归零".into());
    }
    if (y(&rt) - expected_y).abs() > 1e-6 {
        return Err(format!("世界没和剧情一起退：期望 {expected_y}，实际 {}", y(&rt)).into());
    }
    if rt.world().tick != at_gate_tick + 1 {
        return Err(format!("应退到帧 {at_gate_tick} 再推一帧，实际 {}", rt.world().tick).into());
    }
    Ok(())
}

/// 历史空（刚接上叙事、一次都没推进）时坏了：退不动，世界与时钟一格不动。
#[test]
fn no_history_means_freeze_not_fake_repair() -> TestResult {
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    rt.step();
    let tick = rt.world().tick;
    let pos = y(&rt);
    let erased = match rt.story_mut() {
        Some(runner) => runner.damage_done(BeatId(0)),
        None => false,
    };
    if !erased {
        return Err("起点本应已完成".into());
    }

    match rt.step_recovering() {
        Err(_) => {}
        Ok(out) => return Err(format!("没历史却退了 {} 格并推进", out.rewound).into()),
    }
    if rt.world().tick != tick || (y(&rt) - pos).abs() > 0.0 {
        return Err("冻结失败：世界动了".into());
    }
    if rt.story().map(|s| s.audit().len()) == Some(0) {
        return Err("破损被抹掉了？".into());
    }
    Ok(())
}
