//! 存档成本实测：`VXLR` v3 的编码 / 解码 / 字节数，随体数与历史深度变化。
//!
//! 用法：
//! ```text
//! cargo run --release -p vxl-phys-sim-runtime --example save_cost -- --bodies 1000,10000,100000
//! ```
//!
//! 说清楚三件事：
//! 1. 每份历史就是一份全量世界（`BODY_BYTES` = 57 B/体），所以档大小 ≈
//!    `(1 + 历史份数) × 体数 × 57`；
//! 2. `depth=0` 与 `depth=SAVE_HISTORY` 的编码时间差，决定自动存档能不能塞进帧预算；
//! 3. 解码要走校验和 + 审计 + 重放历史，是比编码更贵的一侧 —— 读档不在帧循环里，
//!    但要能给出一个可验收的数。

use std::time::Instant;

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, SAVE_HISTORY};
use vxl_story::{build, Beat, BeatId, Edge, Guard};

const REPS: usize = 24;

fn build_scene(n: usize) -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    let side = (n as f64).sqrt().ceil() as usize;
    let span = side.saturating_sub(1) as f32 * 3.0;
    let half = (span * 0.5 + 4.0).max(8.0);
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(half, 0.5, half),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;
    let origin = -span * 0.5;
    for i in 0..n {
        let x = origin + (i % side) as f32 * 3.0;
        let z = origin + ((i / side) % side) as f32 * 3.0;
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.4),
            },
            Vec3::new(x, 0.4, z),
            Quat::IDENTITY,
            1.0,
        )?;
    }
    Ok(scene)
}

/// 4 拍开链：推进三次 → 历史里就有 3 份可带的存档点。
fn story() -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let mut beats = vec![Beat::root("序章")];
    for i in 1..4 {
        beats.push(Beat::normal("节点", [BeatId(i - 1)]));
    }
    let mut edges = Vec::new();
    for i in 0..3 {
        edges.push(Edge::new(BeatId(i), BeatId(i + 1), Guard::open()));
    }
    build(beats, edges)
}

fn pct(samples: &[f64], p: f64) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut sorted = samples.to_vec();
    sorted.sort_by(f64::total_cmp);
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx]
}

fn cost(n: usize, depth: usize) -> Result<(u64, f64, f64), Box<dyn std::error::Error>> {
    let mut rt = Runtime::new(build_scene(n)?)?;
    rt.attach_story(story()?);
    rt.step();
    for edge in 0..3 {
        rt.advance_story(edge)?;
        rt.step();
    }
    let bytes = rt.encode_save_with(depth)?;
    let len = bytes.len() as u64;

    let mut enc = Vec::with_capacity(REPS);
    for _ in 0..REPS {
        let t = Instant::now();
        let out = rt.encode_save_with(depth)?;
        enc.push(t.elapsed().as_secs_f64() * 1e3);
        std::hint::black_box(out.len());
    }

    let mut fresh = Runtime::new(build_scene(n)?)?;
    fresh.attach_story(story()?);
    let mut dec = Vec::with_capacity(REPS);
    for _ in 0..REPS {
        let t = Instant::now();
        fresh.decode_save(&bytes)?;
        dec.push(t.elapsed().as_secs_f64() * 1e3);
    }
    Ok((len, pct(&enc, 0.5), pct(&dec, 0.5)))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!(
        "存档成本（VXLR v5，{} 次取 p50，本机单位 ms）\n\
         {:>8} {:>5} {:>12} {:>10} {:>10}",
        REPS, "体数", "深度", "字节", "编码", "解码"
    );
    for n in [1_000usize, 10_000, 100_000] {
        for depth in [0usize, SAVE_HISTORY] {
            let (len, enc, dec) = cost(n, depth)?;
            println!("{n:>8} {depth:>5} {len:>12} {enc:>10.3} {dec:>10.3}");
        }
    }
    println!(
        "\n每份历史 = 体数 × 57 B；默认深度 {SAVE_HISTORY}，所以档大小 ≈ {} 份全量世界。",
        SAVE_HISTORY + 1
    );
    Ok(())
}
