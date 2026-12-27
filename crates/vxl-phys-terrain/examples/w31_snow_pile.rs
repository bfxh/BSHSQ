//! **W3.1 积雪层金样**（模型 `crates/vxl-phys-terrain/src/snow.rs`；判据 `tests/snow.rs`）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys-terrain --example w31_snow_pile 600`
//!
//! 场景：64×64、间距 0.05 m 的平地上，600 tick 把 40 kg 雪压到中心列（点源堆），再松弛到收敛。
//! 冻结四项读数（位模式）+ 三条物理判据：休止角落带、松弛质量守恒、收敛后无超阈值边。
//! 换代按 ADR-0004：改引擎动了读数 ⇒ 记旧值/新值/理由。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use vxl_phys_terrain::snow::SnowLayer;
use vxl_phys_terrain::HeightField;

const N: u32 = 64;
const SPACING: f32 = 0.05;
const DENSITY: f32 = 300.0;
/// `tan(35°)`：显式常数 ⇒ 冻结链上没有 `tan`。
const REPOSE_TAN: f32 = 0.7;
const MASS_KG: f32 = 40.0;
const BAND_LO_DEG: f32 = 30.0;
const BAND_HI_DEG: f32 = 40.0;
const MASS_TOL: f32 = 5e-3;

struct Frozen {
    slope: u32,
    mass: u32,
    apex: u32,
    passes: usize,
}

fn frozen() -> Frozen {
    Frozen {
        slope: 0x3f33_3333,
        mass: 0x4220_0024,
        apex: 0x3eb3_3332,
        passes: 27,
    }
}

/// 判词（把 4 个内联 `if/else` 从 `main` 里挪出来 ⇒ `main` 的圈复杂度留在软阈内）。
fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(600);
    let base = HeightField::flat(0.0, 0.0, N, N, SPACING, 0.0);
    let mut s = SnowLayer::with_repose_tan(&base, DENSITY, REPOSE_TAN);
    let (cx, cz) = (
        base.origin_x + base.spacing * (N / 2) as f32,
        base.origin_z + base.spacing * (N / 2) as f32,
    );
    for _ in 0..ticks {
        s.deposit_at(cx, cz, MASS_KG / ticks as f32);
    }
    let before = s.total_mass();
    let passes = s.settle(100_000);
    let after = s.total_mass();
    let slope = s.max_slope_tan();
    let apex = s.max_depth();
    let left = s.violations();
    let deg = slope.atan().to_degrees();

    println!("w31_snow_pile：{N}x{N} @ {SPACING} m，中心点源 {MASS_KG} kg / {ticks} tick");
    println!(
        "  松弛 {passes} 遍；最陡坡 tan={slope:.6}（{deg:.3}°）；堆顶 {apex:.6} m；剩余超阈值边 {left}"
    );
    println!(
        "  质量 前 {before:.6} kg / 后 {after:.6} kg（相对差 {:.3e}）",
        (after / before - 1.0).abs()
    );

    let f = frozen();
    let bits = slope.to_bits() == f.slope
        && after.to_bits() == f.mass
        && apex.to_bits() == f.apex
        && passes == f.passes;
    let band = (BAND_LO_DEG..=BAND_HI_DEG).contains(&deg);
    let conserved = (after / before - 1.0).abs() <= MASS_TOL;
    let settled = left == 0;
    if !(bits && band && conserved && settled) {
        eprintln!(
            "❌ 金样基线 FAIL（w31_snow_pile / {ticks} tick）：位模式 {} · 休止角落带 {} · 质量守恒 {} · 收敛 {}",
            verdict(bits, "对", "不符"),
            verdict(band, "在带内", "出带"),
            verdict(conserved, "成立", "不成立"),
            verdict(settled, "无残留", "有残留")
        );
        eprintln!(
            "   实测 slope=0x{:08x} mass=0x{:08x} apex=0x{:08x} passes={passes}",
            slope.to_bits(),
            after.to_bits(),
            apex.to_bits()
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w31_snow_pile / {ticks} tick）");
}
