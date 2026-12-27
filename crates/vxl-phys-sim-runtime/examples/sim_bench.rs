//! 模拟器运行时基准：1k / 10k / 100k 体，测构造、每 tick 步进与快照读回。
//!
//! 用法：
//! ```text
//! cargo run --release -p vxl-phys-sim-runtime --example sim_bench -- \
//!   --bodies 1000,10000,100000 --ticks 120 --threads 8
//! ```
//!
//! 场景 = 一块静态地板 + 按 3 m 间距铺开的动态盒（0.8 m 立方），初始贴地。
//! 这是“简单碰撞 / 宽相 + 地面接触”的吞吐基准，不是密堆求解基准；后者应另建场景，
//! 不要把两种读数混在一起。
//!
//! `--phases` 打开逐 tick 分相采样（走 `World::reset_timings` / `timings`）：
//! 回答“p99 尖峰落在哪一段”，以及“阶段和 vs 墙上时间”是否对得上
//!（对不上 = 线程池等待/调度，不是物理算力）。

use std::fmt::Display;
use std::hint::black_box;
use std::str::FromStr;
use std::time::Instant;

use vxl_phys::{PhaseTimings, Quat, Shape, Vec3, World};
use vxl_phys_sim::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

const USAGE: &str = "\
sim_bench [options]
  --bodies <list>   逗号分隔的体数，默认 1000,10000,100000
  --ticks <n>       每个体数跑多少 tick，默认 120
  --threads <n>     worker 线程数（含主线程），默认本机并行度；1 = 串行
  --spacing <m>     盒间距，默认 3.0
  --drop <m>        初始离地高度，默认 0（贴地）
  --substeps <n>    每 tick 子步数，默认跟随 RuntimeConfig；1 用于读单次宽相细分
  --presettle       装载后预沉降（先跑一帧再把落定体置睡），压掉冷启的几十帧
  --awake           全醒最坏帧：每 tick 把全体置醒（零冲量、位置不动），管线整段跑起来
  --awake-frac <f>  每 tick 只强制唤醒 f 比例的体（0..1），模拟「玩家扰动一小片」的真实形状；配合 --presettle
  --awake-rotate    配合 --awake-frac：每 tick 换一片（默认固定同一片，warm start 才跨帧命中）
  --phases          逐 tick 采分相耗时，并打印尖峰分解
  --help            打印本帮助
";

struct Args {
    bodies: Vec<usize>,
    ticks: usize,
    threads: usize,
    spacing: f32,
    drop_height: f32,
    substeps: u32,
    presettle: bool,
    /// **部分活跃 / 全醒**（0 = 关）：每 tick 只强制唤醒这个比例的体（轮转），其余交给物理自己睡。
    /// 真实游戏是"玩家扰动一小片"，不是"全体同时醒"—— 这才是该验收的那一档。
    /// `--awake` = 1.0（全醒上界）。
    awake_frac: f32,
    /// **轮转唤醒**（配合 `--awake-frac`）：每 tick 换一片体醒着。默认固定同一片 ——
    /// 轮转等于每帧全冷启动，是人为最坏值，只用来对比 warm start 的价值。
    awake_rotate: bool,
    phases: bool,
}

fn fail(message: impl Display) -> ! {
    eprintln!("{message}");
    std::process::exit(2);
}

fn next_arg(it: &mut impl Iterator<Item = String>, flag: &str) -> String {
    match it.next() {
        Some(value) => value,
        None => fail(format!("{flag} 缺参数\n{USAGE}")),
    }
}

fn parse_value<T>(value: &str, what: &str) -> T
where
    T: FromStr,
    T::Err: Display,
{
    match value.parse::<T>() {
        Ok(parsed) => parsed,
        Err(err) => fail(format!("非法{what}: {err}\n{USAGE}")),
    }
}

fn validate_args(args: &Args) {
    if args.bodies.is_empty()
        || args.bodies.contains(&0)
        || args.ticks == 0
        || !args.spacing.is_finite()
        || args.spacing <= 0.0
        || !args.drop_height.is_finite()
        || args.drop_height < 0.0
    {
        fail(format!("bodies/ticks/spacing/drop 必须为正\n{USAGE}"));
    }
}

fn parse_args() -> Args {
    let mut args = Args {
        bodies: vec![1000, 10_000, 100_000],
        ticks: 120,
        threads: std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1),
        spacing: 3.0,
        drop_height: 0.0,
        substeps: 0,
        presettle: false,
        awake_frac: 0.0,
        awake_rotate: false,
        phases: false,
    };
    let mut it = std::env::args().skip(1);
    while let Some(flag) = it.next() {
        match flag.as_str() {
            "--bodies" => {
                let value = next_arg(&mut it, "--bodies");
                args.bodies = value
                    .split(',')
                    .map(|s| parse_value::<usize>(s.trim(), "体数"))
                    .collect();
            }
            "--ticks" => args.ticks = parse_value(&next_arg(&mut it, "--ticks"), "tick 数"),
            "--threads" => args.threads = parse_value(&next_arg(&mut it, "--threads"), "线程数"),
            "--spacing" => args.spacing = parse_value(&next_arg(&mut it, "--spacing"), "间距"),
            "--drop" => args.drop_height = parse_value(&next_arg(&mut it, "--drop"), "高度"),
            "--phases" => args.phases = true,
            "--presettle" => args.presettle = true,
            "--awake" => args.awake_frac = 1.0,
            "--awake-rotate" => args.awake_rotate = true,
            "--awake-frac" => {
                args.awake_frac = parse_value(&next_arg(&mut it, "--awake-frac"), "唤醒比例");
                if !(0.0..=1.0).contains(&args.awake_frac) {
                    fail(format!("awake-frac 必须在 [0,1]\n{USAGE}"));
                }
            }
            "--substeps" => {
                args.substeps = parse_value(&next_arg(&mut it, "--substeps"), "子步数");
                if args.substeps == 0 {
                    fail(format!("substeps 必须为正\n{USAGE}"));
                }
            }
            "--help" | "-h" => {
                println!("{USAGE}");
                std::process::exit(0);
            }
            other => fail(format!("未知参数 {other:?}\n{USAGE}")),
        }
    }
    validate_args(&args);
    args
}

fn build_scene(n: usize, spacing: f32, drop_height: f32) -> Result<Scene, SceneError> {
    let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
    let side = (n as f64).sqrt().ceil() as usize;
    let span = side.saturating_sub(1) as f32 * spacing;
    let half_extent = (span * 0.5 + 4.0).max(8.0);
    scene.push(
        BodyKind::Static,
        Shape::Box {
            half: Vec3::new(half_extent, 0.5, half_extent),
        },
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        0.0,
    )?;

    let origin = -span * 0.5;
    for i in 0..n {
        let x = origin + (i % side) as f32 * spacing;
        let z = origin + ((i / side) % side) as f32 * spacing;
        scene.push(
            BodyKind::Dynamic,
            Shape::Box {
                half: Vec3::splat(0.4),
            },
            Vec3::new(x, 0.4 + drop_height, z),
            Quat::IDENTITY,
            1.0,
        )?;
    }
    Ok(scene)
}

fn percentile(samples: &[f64], p: f64) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut sorted = samples.to_vec();
    sorted.sort_by(f64::total_cmp);
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx]
}

/// 一个 tick 的分相耗时（µs）。列序 = 下面的 `PHASE_NAMES`。
#[derive(Clone, Copy, Default)]
struct PhaseSample {
    fields: u64,
    integrate_vel: u64,
    broad: u64,
    narrow: u64,
    solve: u64,
    integrate_pos: u64,
    ccd: u64,
}

const PHASE_NAMES: [&str; 7] = [
    "fields",
    "integrate_vel",
    "broadphase",
    "narrowphase",
    "solve",
    "integrate_pos",
    "ccd",
];

impl PhaseSample {
    fn of(t: PhaseTimings) -> Self {
        Self {
            fields: t.fields_us,
            integrate_vel: t.integrate_vel_us,
            broad: t.broadphase_us,
            narrow: t.narrowphase_us,
            solve: t.solve_us,
            integrate_pos: t.integrate_pos_us,
            ccd: t.ccd_us,
        }
    }

    fn cols(&self) -> [u64; 7] {
        [
            self.fields,
            self.integrate_vel,
            self.broad,
            self.narrow,
            self.solve,
            self.integrate_pos,
            self.ccd,
        ]
    }

    fn total(&self) -> u64 {
        self.cols().iter().copied().sum()
    }
}

fn sample_of(world: &World) -> PhaseSample {
    PhaseSample::of(world.timings())
}

/// 一个 tick 的求解内部记账（`island_diag` 只保最后一个子步，其余是 tick 累计）。
#[derive(Clone, Copy, Default)]
struct SolveDiag {
    islands: u32,
    manifolds: u32,
    groups: u32,
    fill_us: u64,
    scope_us: u64,
    scatter_us: u64,
    aabb_us: u64,
    tree_us: u64,
    query_us: u64,
    sort_us: u64,
    tree_height: u32,
}

fn diag_of(world: &World) -> SolveDiag {
    let d = &world.solver.island_diag;
    let b = world.broad.breakdown_us_tick();
    SolveDiag {
        islands: d.islands,
        manifolds: d.manifolds,
        groups: d.g_count,
        fill_us: d.fill_us,
        scope_us: d.scope_us,
        scatter_us: d.scatter_us,
        aabb_us: b.0,
        tree_us: b.1,
        query_us: b.2,
        sort_us: b.3,
        tree_height: world.broad.tree_height(),
    }
}

fn print_phases(
    n: usize,
    phases: &[PhaseSample],
    diags: &[SolveDiag],
    step_ms: &[f64],
    warm: usize,
) {
    let steady = &phases[warm..];
    let wall = &step_ms[warm..];
    let mut cols: Vec<Vec<f64>> = vec![Vec::with_capacity(steady.len()); PHASE_NAMES.len()];
    let mut sums = Vec::with_capacity(steady.len());
    for p in steady {
        for (k, us) in p.cols().iter().enumerate() {
            cols[k].push(*us as f64 / 1e3);
        }
        sums.push(p.total() as f64 / 1e3);
    }

    println!("\n-- 分相耗时（{n} 体，稳态 {} tick，ms）--", steady.len());
    println!(
        "{:<14}{:>9}{:>9}{:>9}{:>10}{:>9}",
        "phase", "p50", "p99", "max", "p99-p50", "p50占比"
    );
    let sum_p50 = percentile(&sums, 0.50).max(f64::MIN_POSITIVE);
    for (k, name) in PHASE_NAMES.iter().enumerate() {
        let p50 = percentile(&cols[k], 0.50);
        let p99 = percentile(&cols[k], 0.99);
        let max = cols[k].iter().copied().fold(0.0, f64::max);
        println!(
            "{name:<14}{p50:>9.3}{p99:>9.3}{max:>9.3}{:>10.3}{:>8.1}%",
            p99 - p50,
            p50 / sum_p50 * 100.0
        );
    }
    println!(
        "{:<14}{:>9.3}{:>9.3}{:>9.3}{:>10.3}",
        "段和",
        percentile(&sums, 0.50),
        percentile(&sums, 0.99),
        sums.iter().copied().fold(0.0, f64::max),
        percentile(&sums, 0.99) - percentile(&sums, 0.50)
    );
    println!(
        "{:<14}{:>9.3}{:>9.3}{:>9.3}{:>10.3}",
        "墙上step",
        percentile(wall, 0.50),
        percentile(wall, 0.99),
        wall.iter().copied().fold(0.0, f64::max),
        percentile(wall, 0.99) - percentile(wall, 0.50)
    );

    print_spikes(phases, diags, step_ms, warm);
}

fn print_spikes(phases: &[PhaseSample], diags: &[SolveDiag], step_ms: &[f64], warm: usize) {
    let steady = &phases[warm..];
    let wall = &step_ms[warm..];
    let steady_diag = &diags[warm..];
    let mut order: Vec<usize> = (0..steady.len()).collect();
    order.sort_by(|&a, &b| wall[b].total_cmp(&wall[a]));
    println!("\n-- 最慢 6 tick 分相（ms；t = 原始 tick 序号；wall-sum = 不在物理里的那部分）--");
    println!(
        "{:>5}{:>6}{:>10}{:>9}{:>9}{:>9}{:>9}{:>8}{:>8}{:>8}{:>9}{:>10}",
        "rank",
        "t",
        "wall",
        "fields",
        "ivel",
        "broad",
        "narrow",
        "solve",
        "ipos",
        "ccd",
        "sum",
        "wall-sum"
    );
    for (rank, &i) in order.iter().take(6).enumerate() {
        let c = steady[i].cols().map(|us| us as f64 / 1e3);
        let sum = steady[i].total() as f64 / 1e3;
        println!(
            "{:>5}{:>6}{:>10.3}{:>9.3}{:>9.3}{:>9.3}{:>8.3}{:>8.3}{:>8.3}{:>8.3}{:>9.3}{:>10.3}",
            rank + 1,
            i + warm,
            wall[i],
            c[0],
            c[1],
            c[2],
            c[3],
            c[4],
            c[5],
            c[6],
            sum,
            wall[i] - sum
        );
    }

    println!(
        "\n-- 同上 6 tick 的求解内部（ms；islands/manifolds/grp 与 fill/scope/scatter 取末子步）--"
    );
    println!(
        "{:>5}{:>8}{:>10}{:>5}{:>9}{:>9}{:>9}",
        "rank", "islands", "manifolds", "grp", "fill", "scope", "scatter"
    );
    for (rank, &i) in order.iter().take(6).enumerate() {
        let d = steady_diag[i];
        println!(
            "{:>5}{:>8}{:>10}{:>5}{:>9.3}{:>9.3}{:>9.3}",
            rank + 1,
            d.islands,
            d.manifolds,
            d.groups,
            d.fill_us as f64 / 1e3,
            d.scope_us as f64 / 1e3,
            d.scatter_us as f64 / 1e3
        );
    }
    if let Some(&fast) = order.last() {
        let d = steady_diag[fast];
        println!(
            "\n对照（最快 tick，wall {:.3} ms）：islands={} manifolds={} grp={} fill={:.3} scope={:.3} scatter={:.3}",
            wall[fast],
            d.islands,
            d.manifolds,
            d.groups,
            d.fill_us as f64 / 1e3,
            d.scope_us as f64 / 1e3,
            d.scatter_us as f64 / 1e3
        );
    }

    println!("\n-- 同上 6 tick 的宽相内部（ms）--");
    println!(
        "{:>5}{:>6}{:>9}{:>9}{:>9}{:>9}{:>8}",
        "rank", "t", "aabb", "tree", "query", "sort", "树高"
    );
    for (rank, &i) in order.iter().take(6).enumerate() {
        let d = steady_diag[i];
        println!(
            "{:>5}{:>6}{:>9.3}{:>9.3}{:>9.3}{:>9.3}{:>8}",
            rank + 1,
            i + warm,
            d.aabb_us as f64 / 1e3,
            d.tree_us as f64 / 1e3,
            d.query_us as f64 / 1e3,
            d.sort_us as f64 / 1e3,
            d.tree_height
        );
    }

    let spikes: Vec<usize> = (0..steady.len())
        .filter(|&i| wall[i] > 20.0)
        .map(|i| i + warm)
        .take(60)
        .collect();
    println!(
        "\n尖峰 tick（wall > 20 ms）：{} 个（列出前 60）{:?}",
        (0..steady.len()).filter(|&i| wall[i] > 20.0).count(),
        spikes
    );
}

/// 稳态起点：从第一次「连续 `streak` 个 tick 都低于 `threshold`」的位置算起。
///
/// 分位只在稳态上取 —— 冷启沉降期（10 万体同时醒来解接触）是**另一件事**，
/// 混进 p99 会把稳态读数整个盖掉。
fn settle_end(step_ms: &[f64], threshold: f64, streak: usize) -> usize {
    let mut run = 0usize;
    for (i, &ms) in step_ms.iter().enumerate() {
        if ms < threshold {
            run += 1;
            if run >= streak {
                return i + 1 - streak;
            }
        } else {
            run = 0;
        }
    }
    0
}

fn run_one(n: usize, args: &Args) -> Result<(), Box<dyn std::error::Error>> {
    let build_start = Instant::now();
    let scene = build_scene(n, args.spacing, args.drop_height)?;
    let mut cfg = RuntimeConfig::default().with_threads(args.threads);
    if args.substeps > 0 {
        cfg = cfg.with_substeps(args.substeps);
    }
    let mut runtime = Runtime::with_config(scene, cfg)?;
    let build_ms = build_start.elapsed().as_secs_f64() * 1e3;
    if args.presettle {
        let before = Instant::now();
        let slept = runtime.presettle();
        println!(
            "  预沉降：置睡 {slept} 体，耗时 {:.1} ms",
            before.elapsed().as_secs_f64() * 1e3
        );
    }

    let threads = runtime.world().config.threads;
    let substeps = runtime.world().config.substeps;
    let mut step_ms = Vec::with_capacity(args.ticks);
    let mut tick_ms = Vec::with_capacity(args.ticks);
    let mut snapshot_ms = Vec::with_capacity(args.ticks);
    let mut phases: Vec<PhaseSample> = Vec::new();
    let mut diags: Vec<SolveDiag> = Vec::new();
    if args.phases {
        phases.reserve(args.ticks);
        diags.reserve(args.ticks);
    }

    for tick in 0..args.ticks {
        if args.awake_frac > 0.0 {
            // **部分活跃的驱动**（不计入 `step` 读数：真实游戏里这一步是上一层在做）。
            // 每 tick 按 `10000` 分母轮转地强制唤醒 `frac` 比例的体，其余交给物理自己睡——
            // 这才是"玩家扰动一小片"的真实形状。`--awake` = `frac 1.0`（全醒上界）。
            let k = ((args.awake_frac.clamp(0.0, 1.0) * 10000.0).round() as usize).min(10000);
            // `--awake-rotate` 才轮转；默认固定前 k‰ 的体 —— 真实玩家是持续扰动同一片，
            // warm start 才能跨帧命中，不然每帧换人等于人为制造全冷启动。
            let phase = if args.awake_rotate { tick % 10000 } else { 0 };
            let w = runtime.world_mut();
            let n = w.bodies.len();
            if k >= 10000 {
                for a in w.bodies.awake.iter_mut() {
                    *a = true;
                }
            } else if k > 0 {
                for (i, a) in w.bodies.awake.iter_mut().enumerate() {
                    if (i + phase) % 10000 < k {
                        *a = true;
                    }
                }
                let _ = n;
            }
        }
        if args.phases {
            runtime.reset_diagnostics();
        }
        let tick_start = Instant::now();
        runtime.step();
        let step = tick_start.elapsed().as_secs_f64() * 1e3;
        if args.phases {
            phases.push(sample_of(runtime.world()));
            diags.push(diag_of(runtime.world()));
        }

        let snap_start = Instant::now();
        black_box(runtime.snapshot().bodies.len());
        let snap = snap_start.elapsed().as_secs_f64() * 1e3;

        step_ms.push(step);
        snapshot_ms.push(snap);
        tick_ms.push(step + snap);
    }

    // 稳态窗口按曲线自适应：冷启沉降（全体醒着解接触）不算进分位，单列 cold_max。
    let settle = settle_end(&step_ms, percentile(&step_ms, 0.50) * 3.0, 5);
    let warm = settle.min(step_ms.len().saturating_sub(1));
    let steady = &step_ms[warm..];
    let steady_tick = &tick_ms[warm..];
    let cold_max = step_ms[..warm].iter().copied().fold(0.0, f64::max);
    println!(
        "{n:>6}  {threads:>7}  {substeps:>8}  {build_ms:>9.3}  {warm:>6}  {cold_max:>9.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}",
        percentile(steady, 0.50),
        percentile(steady, 0.99),
        percentile(steady_tick, 0.50),
        percentile(steady_tick, 0.99),
        steady_tick.iter().copied().fold(0.0, f64::max),
        percentile(&snapshot_ms[warm..], 0.50),
    );
    if args.phases {
        print_phases(n, &phases, &diags, &step_ms, warm);
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = parse_args();
    println!(
        "# sim_bench: 静态地板 + 0.8 m 动态盒，spacing={} m，drop={} m，ticks={}",
        args.spacing, args.drop_height, args.ticks
    );
    println!(
        "bodies  threads  substeps   build_ms  settle   cold_max  step_p50  step_p99  tick_p50  tick_p99  tick_max  snap_p50"
    );
    for &n in &args.bodies {
        run_one(n, &args)?;
    }
    Ok(())
}
