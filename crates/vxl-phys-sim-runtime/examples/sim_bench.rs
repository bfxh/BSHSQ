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

use std::fmt::Display;
use std::hint::black_box;
use std::str::FromStr;
use std::time::Instant;

use vxl_phys::{Quat, Shape, Vec3};
use vxl_phys_sim::{BodyKind, Scene, SceneError};
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

const USAGE: &str = "\
sim_bench [options]
  --bodies <list>   逗号分隔的体数，默认 1000,10000,100000
  --ticks <n>       每个体数跑多少 tick，默认 120
  --threads <n>     worker 线程数（含主线程），默认本机并行度；1 = 串行
  --spacing <m>     盒间距，默认 3.0
  --drop <m>        初始离地高度，默认 0（贴地）
  --help            打印本帮助
";

struct Args {
    bodies: Vec<usize>,
    ticks: usize,
    threads: usize,
    spacing: f32,
    drop_height: f32,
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

fn run_one(n: usize, args: &Args) -> Result<(), Box<dyn std::error::Error>> {
    let build_start = Instant::now();
    let scene = build_scene(n, args.spacing, args.drop_height)?;
    let mut runtime =
        Runtime::with_config(scene, RuntimeConfig::default().with_threads(args.threads))?;
    let build_ms = build_start.elapsed().as_secs_f64() * 1e3;

    let threads = runtime.world().config.threads;
    let substeps = runtime.world().config.substeps;
    let mut step_ms = Vec::with_capacity(args.ticks);
    let mut tick_ms = Vec::with_capacity(args.ticks);
    let mut snapshot_ms = Vec::with_capacity(args.ticks);

    for _ in 0..args.ticks {
        let tick_start = Instant::now();
        runtime.step();
        let step = tick_start.elapsed().as_secs_f64() * 1e3;

        let snap_start = Instant::now();
        black_box(runtime.snapshot().bodies.len());
        let snap = snap_start.elapsed().as_secs_f64() * 1e3;

        step_ms.push(step);
        snapshot_ms.push(snap);
        tick_ms.push(step + snap);
    }

    // 前 10 tick 含建树/首次接触，单列 build，不作为稳态分位。
    let warm = 10.min(step_ms.len().saturating_sub(1));
    let steady = &step_ms[warm..];
    let steady_tick = &tick_ms[warm..];
    println!(
        "{n:>6}  {threads:>7}  {substeps:>8}  {build_ms:>9.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}  {:>8.3}",
        percentile(steady, 0.50),
        percentile(steady, 0.99),
        percentile(steady_tick, 0.50),
        percentile(steady_tick, 0.99),
        steady_tick.iter().copied().fold(0.0, f64::max),
        percentile(&snapshot_ms[warm..], 0.50),
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = parse_args();
    println!(
        "# sim_bench: 静态地板 + 0.8 m 动态盒，spacing={} m，drop={} m，ticks={}",
        args.spacing, args.drop_height, args.ticks
    );
    println!(
        "bodies  threads  substeps   build_ms  step_p50  step_p99  tick_p50  tick_p99  tick_max  snap_p50"
    );
    for &n in &args.bodies {
        run_one(n, &args)?;
    }
    Ok(())
}
