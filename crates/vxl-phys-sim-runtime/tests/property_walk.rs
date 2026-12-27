//! **随机走查**：把「推进 / 回退 / 存档 / 读档」按随机序列反复打，每一步都验不变量。
//!
//! 单条测试只能证一个场景；真正让玩家崩的是**操作组合**：退两格再推进、读档后退、
//! 退到一半再存、被拒的推进夹在中间。这里用确定性伪随机（xorshift，无外部依赖）
//! 走几百步，只认三条硬约束：
//! 1. 任何成功操作之后，审计必须为空（不存在“跑起来了但账本破了”）；
//! 2. 任何被拒操作之后，帧号 / 剧情节点 / 存档点数 / 高度一律不动（拒绝是原子的）；
//! 3. 存档→读档到全新运行时：节点、帧号、高度、审计全对齐（档自解释）。

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::scene::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::Runtime;
use vxl_story::{build, Beat, BeatId, Edge, Guard};

type Fail = Box<dyn std::error::Error>;

const BEATS: u32 = 6;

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

/// 6 拍：0→1→…→5 的链，外加一条 1→3 的**声明过的捷径**（跳拍合法，跳边才非法）。
fn story() -> Result<vxl_story::StoryRunner, vxl_story::GraphError> {
    let mut beats = vec![Beat::root("序章")];
    for _ in 1..BEATS {
        beats.push(Beat::normal("节点", [BeatId(0)]));
    }
    let mut edges = Vec::new();
    for i in 0..BEATS - 1 {
        edges.push(Edge::new(BeatId(i), BeatId(i + 1), Guard::open()));
    }
    edges.push(Edge::new(BeatId(1), BeatId(3), Guard::open()));
    build(beats, edges)
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn pick(&mut self, n: u32) -> u32 {
        (self.next() % u64::from(n)) as u32
    }
}

#[derive(Clone, Copy, PartialEq)]
struct Snap {
    tick: u64,
    beat: BeatId,
    saves: usize,
    y: f32,
    audit: usize,
}

fn snap(rt: &Runtime) -> Result<Snap, String> {
    let story = rt.story().ok_or("没接叙事层")?;
    Ok(Snap {
        tick: rt.world().tick,
        beat: story.state().cur(),
        saves: rt.save_points(),
        y: rt.world().bodies.position[1].y,
        audit: story.audit().len(),
    })
}

fn same(a: Snap, b: Snap) -> bool {
    a.tick == b.tick
        && a.beat == b.beat
        && a.saves == b.saves
        && (a.y - b.y).abs() <= 1e-6
        && a.audit == b.audit
}

/// 覆盖计数：防止随机序列退化成“什么也没发生”还全绿。
#[derive(Default)]
struct Cover {
    advanced: u32,
    denied: u32,
    rewound: u32,
    rewound_to: u32,
    loaded: u32,
}

fn guard_clean(rt: &Runtime, ctx: &str) -> Result<(), Fail> {
    if snap(rt)?.audit != 0 {
        return Err(format!("{ctx}：审计不为空").into());
    }
    Ok(())
}

fn do_advance(
    rt: &mut Runtime,
    rng: &mut Rng,
    cover: &mut Cover,
    before: Snap,
    ctx: &str,
) -> Result<(), Fail> {
    let edges = (BEATS - 1) + 1;
    match rt.advance_story(rng.pick(edges)) {
        Ok(_) => cover.advanced += 1,
        Err(_) => {
            cover.denied += 1;
            if !same(before, snap(rt)?) {
                return Err(format!("{ctx}：被拒的推进动了状态").into());
            }
        }
    }
    Ok(())
}

fn do_rewind(rt: &mut Runtime, cover: &mut Cover, before: Snap, ctx: &str) -> Result<(), Fail> {
    match rt.rewind() {
        Ok(_) => cover.rewound += 1,
        Err(_) => {
            if !same(before, snap(rt)?) {
                return Err(format!("{ctx}：被拒的回滚动了状态").into());
            }
        }
    }
    Ok(())
}

fn do_rewind_to(
    rt: &mut Runtime,
    rng: &mut Rng,
    cover: &mut Cover,
    before: Snap,
    ctx: &str,
) -> Result<(), Fail> {
    let at = BeatId(rng.pick(BEATS));
    match rt.rewind_to(at) {
        Ok(cp) => {
            cover.rewound_to += 1;
            if cp.cur() != at || rt.story().map(|s| s.state().cur()) != Some(at) {
                return Err(format!("{ctx}：定点回滚落点不对").into());
            }
        }
        Err(_) => {
            if !same(before, snap(rt)?) {
                return Err(format!("{ctx}：被拒的定点回滚动状态").into());
            }
        }
    }
    Ok(())
}

/// 存 → 读进全新运行时：档必须自解释，节点/帧号/高度对齐。
fn do_load(rt: &Runtime, before: Snap, ctx: &str) -> Result<Runtime, Fail> {
    let bytes = rt.encode_save()?;
    let mut fresh = Runtime::new(scene()?)?;
    fresh.attach_story(story()?);
    fresh.decode_save(&bytes)?;
    let after = snap(&fresh)?;
    if after.beat != before.beat || after.tick != before.tick {
        return Err(format!("{ctx}：读档后节点/帧号不符").into());
    }
    if (after.y - before.y).abs() > 1e-6 || after.audit != 0 {
        return Err(format!("{ctx}：读档后世界或审计不符").into());
    }
    Ok(fresh)
}

/// 走 N 步；`seed` 只决定序列，失败信息里带步骤号便于复现。
fn walk(seed: u64, steps: u32) -> Result<Cover, Fail> {
    let mut rng = Rng(seed);
    let mut rt = Runtime::new(scene()?)?;
    rt.attach_story(story()?);
    let mut cover = Cover::default();
    for step in 0..steps {
        let ctx = format!("seed {seed} step {step}");
        let before = snap(&rt)?;
        match rng.pick(8) {
            0 | 1 => rt.step(),
            2 | 3 => do_advance(&mut rt, &mut rng, &mut cover, before, &ctx)?,
            4 => do_rewind(&mut rt, &mut cover, before, &ctx)?,
            5 => do_rewind_to(&mut rt, &mut rng, &mut cover, before, &ctx)?,
            _ => {
                rt = do_load(&rt, before, &ctx)?;
                cover.loaded += 1;
            }
        }
        guard_clean(&rt, &ctx)?;
    }
    Ok(cover)
}

#[test]
fn random_operation_walk_keeps_the_ledger_clean() -> Result<(), Fail> {
    for seed in [1u64, 7, 2026] {
        let cover = walk(seed, 240)?;
        // 覆盖下限：三种成功路径与一种拒绝路径都真的走过。
        if cover.advanced < 3 || cover.denied < 3 || cover.rewound < 3 || cover.loaded < 3 {
            return Err(format!(
                "seed {seed} 覆盖不足：推进 {} 拒 {} 回滚 {} 定点 {} 读档 {}",
                cover.advanced, cover.denied, cover.rewound, cover.rewound_to, cover.loaded
            )
            .into());
        }
    }
    Ok(())
}
