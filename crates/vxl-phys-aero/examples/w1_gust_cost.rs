//! **W1.1 阵风的代价台架**（`docs/WEATHER-ROADMAP.md` §5.4「每项给出开/关的 ms/tick」）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys-aero --example w1_gust_cost`
//!
//! **测量层级（W1.1b 接线后）**：门面 `World` 有仿真时钟了（`World::sim_time = tick · config.dt`），
//! `world_step/aero.rs` 的 `aero_pass` 每子步先 `AeroState::set_sim_time` **一次**，面元循环只走
//! `AeroState::wind_at`（= `steady_wind_at` + 已预算标量的 `apply_delta`）。所以本台架分三档：
//! ① **接线档** `sweep_wired` —— 接线后的真实热路径，`sin` 每子步一次；② `sweep` 走 `wind_at_time`
//! （同一个 `t` 喂全部面元 ⇒ LLVM 能把阵风提出面元循环）；③ `sweep_no_hoist`（逐面元不同 `t`，
//! 提不动 = W1.2 空间相位风的下界）。
//! ⚠️ 本文件量的是**风场采样路径**，不是 world 级 ms/tick（那要 `vxl-phys` 侧的台架，本 crate 不能吃自己）。
//!
//! 口径同 `vxl-phys/examples/s2_cost_probe.rs`：warmup 20 + 600 tick + 3 跑取最小。
//! 场景：`4096` 个面心（`64×64` 铺开）每 tick 逐面元采一次风。
//! 另有一档**只算风速增量**（`speed_delta_at`）⇒ 把 `sin` + 周期除法那一份从矢量调制里摘出来，
//! 才知道那 35 ns 花在哪。`t` 用 `black_box` 过一道 ⇒ 不许 LLVM 把环不变量提出循环（否则量到空转）。
//!
//! **实测（release / `lto = "thin"` / `codegen-units = 1`，本机 windows-gnu，2026-12-08 = W1.1b 接线后）**：
//!
//! | 档 | ms/tick | ns/面元 | 相对关档 |
//! |---|---|---|---|
//! | 关档 `None`（= 旧 `wind_at`） | 0.0098 | 2.38 | — |
//! | **接线档**：正弦（`aero_pass` 真实走的路径） | 0.0117 | 2.86 | **+20%** |
//! | **接线档**：正弦 + 1/f（4 阶） | 0.0117 | 2.85 | +20% |
//! | 正弦（全路径 `wind_at_time`，LLVM 能 hoist） | 0.0116 | 2.83 | +19% |
//! | 正弦 + 1/f（4 阶，同上） | 0.0117 | 2.85 | +20% |
//! | 只算 `speed_delta_at`（逐面元不同 `t`） | 0.1463 | 35.73 | +1400% |
//! | 正弦（逐面元不同 `t` ⇒ 不可 hoist） | 0.1530 | 37.34 | +1468% |
//! | 正弦 + 1/f（不可 hoist） | 0.2631 | 64.23 | +2596% |
//!
//! ⇒ **省的是指令，不是带宽**：接线档与"可 hoist 全路径"同价（+20%），且交叉验证对得上——
//! "不可 hoist 正弦" − "关档" = 35.0 ns ≈ "只算 delta" 的 35.7 ns ⇒ 把 `t` 塞进面元循环就是每面元
//! 多付一次 `speed_delta_at`；而接线后循环里只剩 `apply_delta` ≈ **+0.47 ns/面元**（`sqrt` + 一次乘除）。
//! ⇒ **接线口径（W1.1b 已按此落地）**：`aero_pass` 每子步**先算一次** `set_sim_time(t)` 再进面元循环
//! ⇒ **+20% 而不是 15×**。W1.2 的空间相位（逐面元不同风相）一进来，也不许把 `t`/相位塞进循环，
//! 要按桶预算标量。
//! ⚠️ 绝对值**机器相关且跑间抖动**：本机 windows-gnu 的 `f32::sin` 走 CRT 实现（35 ns 一支，明显慢于
//! glibc），且"不可 hoist + 1/f"档两轮实测 50 → 64 ns —— **别照抄绝对值**，比例口径（+20% vs 15×）才是结论。
use std::hint::black_box;
use std::time::Instant;

use vxl_phys_aero::{AeroConfig, AeroState, WindGust};
use vxl_phys_core::Vec3;

const FACES: usize = 4096;
const WARMUP: u32 = 20;
const TICKS: u32 = 600;
const REPS: usize = 3;
const AMP: f32 = 3.0;
const PERIOD: f32 = 12.0;

fn air() -> AeroState {
    AeroState::new(AeroConfig {
        air_density: 1.225,
        drag_coefficient: 1.0,
        lift_slope: 5.0,
        wind: [8.0, 0.0, 2.0],
        air_mass: 0.0,
        pressure_coefficient: 0.0, // W1.3 法向风压：关
    })
}

/// 4096 个面心（带 z 起伏 ⇒ 采样点互不重合、不会被折叠成同一条）。
fn points() -> Vec<Vec3> {
    let mut v = Vec::with_capacity(FACES);
    let mut i = 0usize;
    while i < FACES {
        let gx = (i % 64) as f32;
        let gz = (i / 64) as f32;
        v.push(Vec3::new(gx * 0.05 - 1.6, 0.4 + 0.02 * gz, gz * 0.05 - 1.6));
        i += 1;
    }
    v
}

/// 一个 tick 内逐面元采风（返回累加器，防死代码消除）。
fn sweep(st: &AeroState, pts: &[Vec3], gust: Option<WindGust>, t: f32) -> f32 {
    let mut sink = 0.0f32;
    for p in pts {
        let w = st.wind_at_time(*p, t, gust);
        sink += black_box(w.x) * 0.5 + w.y + black_box(w.z) * 0.25;
    }
    sink
}

/// 只量风速增量（矢量调制那一份减掉 ⇒ 差就是 `sqrt` + 一次乘除）。
fn sweep_delta(g: &WindGust, t: f32) -> f32 {
    let mut sink = 0.0f32;
    let tt = black_box(t);
    for i in 0..FACES {
        sink += g.speed_delta_at(tt + i as f32 * 1.0e-6);
    }
    sink
}

/// **防 hoist 版全路径**：逐面元给略微不同的 `t` ⇒ 每面元各算一次阵风（= W1.2 空间相位风的下界）。
/// 与 `sweep` 的差就是"LLVM 能把每 tick 一次的标量提出面元循环"这件事值多少钱。
fn sweep_no_hoist(st: &AeroState, pts: &[Vec3], gust: Option<WindGust>, t: f32) -> f32 {
    let mut sink = 0.0f32;
    let tt = black_box(t);
    for (i, p) in pts.iter().enumerate() {
        let w = st.wind_at_time(*p, tt + i as f32 * 1.0e-6, gust);
        sink += black_box(w.x) * 0.5 + w.y + black_box(w.z) * 0.25;
    }
    sink
}

/// **接线档（W1.1b 的真实热路径）**：`aero_pass` 每子步调一次 `set_sim_time`（那一次 `sin`），
/// 面元循环只剩 `steady_wind_at` + 已预算标量的 `apply_delta` ⇒ 这一行才是接线后付的账。
fn sweep_wired(st: &mut AeroState, pts: &[Vec3], t: f32) -> f32 {
    st.set_sim_time(black_box(t));
    let mut sink = 0.0f32;
    for p in pts {
        let w = st.wind_at(*p);
        sink += black_box(w.x) * 0.5 + w.y + black_box(w.z) * 0.25;
    }
    sink
}

/// warmup + 3 跑取最小 ⇒ **每 tick 毫秒数**（`tick` 收到的是本 tick 的时刻）。
fn bench(mut tick: impl FnMut(f32) -> f32) -> f64 {
    let mut best = f64::INFINITY;
    for _rep in 0..REPS {
        for k in 0..WARMUP {
            black_box(tick(k as f32 * 0.02));
        }
        let t0 = Instant::now();
        let mut sink = 0.0f32;
        for k in 0..TICKS {
            sink += tick(k as f32 * 0.02);
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0 / TICKS as f64;
        black_box(sink);
        if ms < best {
            best = ms;
        }
    }
    best
}

fn main() {
    let st = air();
    let pts = points();
    let sine = WindGust::sine(AMP, PERIOD, 0.0);
    let mixed = WindGust {
        sine_amp: AMP,
        period_s: PERIOD,
        phase: 0.0,
        pink_amp: 1.5,
        octaves: 4,
        base_cell_s: 0.25,
        seed: 0x5EED,
    };
    // 接线档的两份状态：阵风装在 `AeroState` 里，`set_sim_time` 每 tick 被调一次（= `aero_pass` 的口径）。
    let mut st_sine = air();
    st_sine.set_gust(sine);
    let mut st_mixed = air();
    st_mixed.set_gust(mixed);
    let rows = [
        (
            "关档 None（= 旧 `wind_at`）",
            bench(|t| sweep(&st, &pts, None, t)),
        ),
        (
            "接线档：正弦",
            bench(|t| sweep_wired(&mut st_sine, &pts, t)),
        ),
        (
            "接线档：正弦 + 1/f（4 阶）",
            bench(|t| sweep_wired(&mut st_mixed, &pts, t)),
        ),
        (
            "正弦阵风（全路径）",
            bench(|t| sweep(&st, &pts, Some(sine), t)),
        ),
        (
            "正弦 + 1/f（4 阶，全路径）",
            bench(|t| sweep(&st, &pts, Some(mixed), t)),
        ),
        ("只算风速增量（正弦）", bench(|t| sweep_delta(&sine, t))),
        (
            "正弦（逐面元不同 t，不可 hoist）",
            bench(|t| sweep_no_hoist(&st, &pts, Some(sine), t)),
        ),
        (
            "正弦 + 1/f（不可 hoist）",
            bench(|t| sweep_no_hoist(&st, &pts, Some(mixed), t)),
        ),
    ];
    let off = rows[0].1;
    println!("风场采样（{FACES} 面元 × {TICKS} tick，release/lto=thin，3 跑取最小）");
    for (name, ms) in rows {
        println!(
            "  {name:26} {:8.4} ms/tick ｜ 每面元 {:7.2} ns ｜ 相对关档 {:+7.1}%",
            ms,
            ms * 1.0e6 / FACES as f64,
            (ms - off) / off * 100.0
        );
    }
    let wired = rows[1].1;
    println!(
        "  接线口径（W1.1b）：`aero_pass` 每子步 **1 次** `set_sim_time`，面元循环只吃预算好的标量\n  \
         ⇒ 真实热路径见「接线档」两行（每面元 {:+.2} ns）；「不可 hoist」两行是 W1.2 空间相位风的下界。",
        (wired - off) * 1.0e6 / FACES as f64
    );
}
