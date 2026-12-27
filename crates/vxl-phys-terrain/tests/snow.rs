//! **W3.1 积雪层判据**（模型在 `crates/vxl-phys-terrain/src/snow.rs`）。
//!
//! 判据（对应 `docs/WEATHER-ROADMAP.md` 的 W3.1 行「堆积休止角落在 30°–40°；质量守恒误差 < 0.5%」）：
//! 1. **均匀沉积 vs 解析**：按水当量速率沉积 `T` 秒后 `total_mass()` 对 `ρ_w·R·A·T`，±0.5%。
//! 2. **松弛质量守恒**：一堆雪松弛前后 `total_mass()` 相对差 < 0.5%。
//! 3. **休止角落带**：点源堆松弛到收敛后 `atan(max_slope_tan)` ∈ [30°, 40°]。
//! 4. **收敛后无超阈值边**（平坦基底上）。
//! 5. **单调性**：沉积量越大 ⇒ 堆顶越高。
//! 6. **零沉积逐位不动**：零速率 / 零质量 / 零雪层 `settle` ⇒ 雪厚与物化高度场逐位不变。
//! 7. **雪厚不为负**（全列扫描）。
//! 8. **接线**：物化出的高度场当 `CollisionProvider` 用，雪面下方的点拿到正深度
//!    （钉"层真的能进引擎碰撞路径"，不是只当数组）。
//! 9. **各向同性 + 独立复测**：轴向与对角向的最陡坡都在带内，且与模型自测的 `max_slope_tan()` 一致
//!    （只管轴向的话对角会跑到 ~`√2·tanθ` ⇒ 这条会红）。
//! 10. **基底陡于休止角时修不了**：雪不够填平台阶 ⇒ 仍有超阈值边，但雪厚不为负、`settle` 会停。
//! 11. **确定性**：同输入跑两次 ⇒ 物化高度场逐位相同。
//!
//! 新文件 ⇒ `unwrap`/`expect`/`panic!`/`todo!` 一律不用（各棘轮门对新文件零基线）。
use vxl_phys_core::interop::CollisionProvider;
use vxl_phys_core::Vec3;
use vxl_phys_terrain::snow::SnowLayer;
use vxl_phys_terrain::HeightField;

const RHO_W: f32 = 1000.0;
/// 雪体密度（kg/m³）：压实后的湿雪量级。
const DENSITY: f32 = 300.0;
/// `tan(35°)`：显式常数 ⇒ 冻结链上没有 `tan`（位级可复现）。
const REPOSE_TAN: f32 = 0.7;
/// 判据 3/9 的带（度）：路线图要求 30°–40°。
const BAND_LO_DEG: f32 = 30.0;
const BAND_HI_DEG: f32 = 40.0;
const MASS_TOL: f32 = 5e-3;

fn flat_base(n: u32, spacing: f32) -> HeightField {
    HeightField::flat(0.0, 0.0, n, n, spacing, 0.0)
}

/// 层中心（列中心）的世界坐标。
fn center(hf: &HeightField) -> (f32, f32) {
    (
        hf.origin_x + hf.spacing * (hf.nx / 2) as f32,
        hf.origin_z + hf.spacing * (hf.nz / 2) as f32,
    )
}

/// 点源堆：`ticks` 次把 `mass` 均分压到中心列。
fn build_pile(s: &mut SnowLayer, mass: f32, ticks: usize) {
    let (cx, cz) = center(s.surface());
    for _ in 0..ticks {
        s.deposit_at(cx, cz, mass / ticks as f32);
    }
}

/// **独立**复测：直接从物化高度场算（轴向最陡坡，对角最陡坡）——不复用模型自己的 `column_edges`。
fn independent_slopes(hf: &HeightField) -> (f32, f32) {
    let (nx, nz, sp) = (hf.nx as usize, hf.nz as usize, hf.spacing);
    let diag = sp * std::f32::consts::SQRT_2;
    let (mut axis, mut diagonal) = (0.0f32, 0.0f32);
    for iz in 0..nz {
        for ix in 0..nx {
            let h = hf.heights[iz * nx + ix];
            for (dx, dz) in [(1i32, 0i32), (0, 1)] {
                let jx = ix as i32 + dx;
                let jz = iz as i32 + dz;
                if jx < 0 || jz < 0 || jx as usize >= nx || jz as usize >= nz {
                    continue;
                }
                let k = (jz as usize) * nx + jx as usize;
                axis = axis.max((h - hf.heights[k]) / sp);
            }
            for (dx, dz) in [(1i32, 1i32), (1, -1)] {
                let jx = ix as i32 + dx;
                let jz = iz as i32 + dz;
                if jx < 0 || jz < 0 || jx as usize >= nx || jz as usize >= nz {
                    continue;
                }
                let k = (jz as usize) * nx + jx as usize;
                diagonal = diagonal.max((h - hf.heights[k]) / diag);
            }
        }
    }
    (axis, diagonal)
}

#[test]
fn uniform_deposit_matches_analytic_mass() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(16, 0.05), DENSITY, REPOSE_TAN);
    let (rate, dt, ticks) = (5.0f32, 1.0f32 / 60.0, 600usize);
    for _ in 0..ticks {
        s.deposit_rate(rate, dt);
    }
    let exact = RHO_W * (rate * 1e-3 / 3600.0) * s.area() * dt * ticks as f32;
    let got = s.total_mass();
    println!("均匀沉积 {ticks} tick @ {rate} mm/h：实测 {got:.6} kg / 解析 {exact:.6} kg");
    assert!(
        (got / exact - 1.0).abs() <= MASS_TOL,
        "沉积质量对不上解析：实测 {got:.6} / 解析 {exact:.6}"
    );
}

#[test]
fn settle_conserves_mass() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    let before = s.total_mass();
    let passes = s.settle(100_000);
    let after = s.total_mass();
    println!("松弛 {passes} 遍：前 {before:.6} kg / 后 {after:.6} kg");
    assert!(passes > 0, "40 kg 的点源堆应当需要松弛");
    assert!(
        (after / before - 1.0).abs() <= MASS_TOL,
        "松弛不守恒：前 {before:.6} / 后 {after:.6}"
    );
}

#[test]
fn settled_pile_reaches_repose_angle_band() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    s.settle(100_000);
    let slope = s.max_slope_tan();
    let deg = slope.atan().to_degrees();
    println!("收敛后最陡坡 tan={slope:.6} ⇒ {deg:.3}°（带 {BAND_LO_DEG}°–{BAND_HI_DEG}°）");
    assert!(
        (BAND_LO_DEG..=BAND_HI_DEG).contains(&deg),
        "休止角 {deg:.3}° 不在 {BAND_LO_DEG}°–{BAND_HI_DEG}° 带内（tan={slope:.6}）"
    );
}

#[test]
fn settled_pile_has_no_violations_on_flat_base() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    s.settle(100_000);
    let left = s.violations();
    println!("收敛后剩余超阈值边：{left}");
    assert!(left == 0, "平坦基底上收敛后不该剩超阈值边，实测 {left}");
}

#[test]
fn more_snow_means_a_taller_pile() {
    let mut low = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    let mut high = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut low, 20.0, 600);
    build_pile(&mut high, 40.0, 600);
    low.settle(100_000);
    high.settle(100_000);
    println!(
        "堆顶：20 kg ⇒ {:.6} m / 40 kg ⇒ {:.6} m",
        low.max_depth(),
        high.max_depth()
    );
    assert!(
        high.max_depth() > low.max_depth(),
        "沉积加倍堆顶反而没变高：{:.6} vs {:.6}",
        high.max_depth(),
        low.max_depth()
    );
}

#[test]
fn zero_deposit_leaves_everything_bit_identical() {
    let base = flat_base(16, 0.05);
    let mut s = SnowLayer::with_repose_tan(&base, DENSITY, REPOSE_TAN);
    let before: Vec<u32> = s.surface().heights.iter().map(|h| h.to_bits()).collect();
    s.deposit_rate(0.0, 1.0 / 60.0);
    s.deposit_uniform(0.0);
    s.deposit_at(0.5, 0.5, 0.0);
    let passes = s.settle(10);
    let after: Vec<u32> = s.surface().heights.iter().map(|h| h.to_bits()).collect();
    assert!(passes == 0, "零雪层不该松弛，实测 {passes} 遍");
    assert!(s.total_mass() == 0.0, "零沉积却有质量 {}", s.total_mass());
    assert!(before == after, "零沉积改了高度场位模式");
}

#[test]
fn depth_never_goes_negative() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    s.settle(100_000);
    let lo = s.min_depth();
    println!("收敛后最小雪厚 {lo:.9} m");
    assert!(lo >= 0.0, "出现负雪厚 {lo}");
}

#[test]
fn materialized_surface_works_as_a_collision_provider() {
    let base = flat_base(64, 0.05);
    let mut s = SnowLayer::with_repose_tan(&base, DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    s.settle(100_000);
    // 逐列对账：物化表面必须**逐位**等于「基底 + 模型自报雪厚」——参照物是模型自己的 `depth`，
    // 不是被测的 `surface()`（拿被测表面当参照 ⇒ 表面少加了雪也照样自洽，这一条就白写了）。
    let (nx, nz) = (base.nx as usize, base.nz as usize);
    let (mut apex_ix, mut apex_iz, mut apex) = (0usize, 0usize, 0.0f32);
    for iz in 0..nz {
        for ix in 0..nx {
            let d = s.depth_ix(ix, iz);
            let got = s.surface().height_ix(ix as u32, iz as u32);
            let want = base.height_ix(ix as u32, iz as u32) + d;
            assert!(
                got == want,
                "列 ({ix},{iz}) 物化表面 {got} ≠ 基底+雪厚 {want}（surface() 没把雪加上去）"
            );
            if d > apex {
                apex = d;
                apex_ix = ix;
                apex_iz = iz;
            }
        }
    }
    println!("堆顶雪厚 {apex:.6} m @ 列 ({apex_ix},{apex_iz})；{nx}×{nz} 列物化表面逐位对账通过");
    assert!(apex > 0.0, "堆没堆起来（最大雪厚 {apex}）");
    // 探针放在**基底之上、雪面之下**：只有雪真的进了高度场，才拿得到正深度。
    let px = base.origin_x + base.spacing * apex_ix as f32;
    let pz = base.origin_z + base.spacing * apex_iz as f32;
    let lift = apex * 0.5;
    let below = apex - lift;
    let probe = Vec3::new(
        px,
        base.height_ix(apex_ix as u32, apex_iz as u32) + lift,
        pz,
    );
    let mut out = Vec::new();
    let ok = s.surface().contacts_point(probe, 0.0, &mut out);
    println!(
        "探针在基底上方 {lift:.6} m（雪面下 {below:.6} m）⇒ 接触 {} 条",
        out.len()
    );
    assert!(ok, "contacts_point 应当返回 true");
    assert!(
        out.iter().any(|c| c.depth > 0.0),
        "雪面下方的点没拿到正深度：{out:?}"
    );
}

#[test]
fn axis_and_diagonal_slopes_both_stay_in_band() {
    let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
    build_pile(&mut s, 40.0, 600);
    s.settle(100_000);
    let model = s.max_slope_tan();
    let (axis, diagonal) = independent_slopes(s.surface());
    let (deg_axis, deg_diag) = (axis.atan().to_degrees(), diagonal.atan().to_degrees());
    println!(
        "模型自测 tan={model:.6}；独立复测 轴向 {axis:.6}（{deg_axis:.3}°）/ 对角 {diagonal:.6}（{deg_diag:.3}°）"
    );
    assert!(
        (BAND_LO_DEG..=BAND_HI_DEG).contains(&deg_axis),
        "轴向坡 {deg_axis:.3}° 出带"
    );
    assert!(
        (BAND_LO_DEG..=BAND_HI_DEG).contains(&deg_diag),
        "对角坡 {deg_diag:.3}° 出带（只管轴向的松弛会把它放到 ~√2·tanθ）"
    );
    assert!(
        (model - axis.max(diagonal)).abs() <= 1e-5,
        "模型自测 {model:.6} 与独立复测 {:.6} 不一致",
        axis.max(diagonal)
    );
}

#[test]
fn snow_cannot_fix_a_base_cliff_but_stays_non_negative() {
    // 0.05 m 间距上放 1 m 的台阶 ⇒ 基底坡度 20 ≫ tan35°=0.7，雪填不平。
    let mut base = HeightField::flat(0.0, 0.0, 16, 16, 0.05, 0.0);
    for iz in 0..16u32 {
        for ix in 8..16u32 {
            base.set_height(ix, iz, 1.0);
        }
    }
    let mut s = SnowLayer::with_repose_tan(&base, DENSITY, REPOSE_TAN);
    s.deposit_uniform(0.5 * s.area() * DENSITY * 0.02);
    let passes = s.settle(100_000);
    let left = s.violations();
    println!(
        "台阶基底 + 薄雪：松弛 {passes} 遍后仍剩 {left} 条超阈值边，最小雪厚 {:.9}",
        s.min_depth()
    );
    assert!(s.min_depth() >= 0.0, "出现负雪厚 {}", s.min_depth());
    assert!(passes < 100_000, "settle 没停：{passes} 遍");
    assert!(left > 0, "薄雪填不平 1 m 台阶，应当如实留下超阈值边");
}

#[test]
fn same_input_gives_bit_identical_surface() {
    let run = || {
        let mut s = SnowLayer::with_repose_tan(&flat_base(64, 0.05), DENSITY, REPOSE_TAN);
        build_pile(&mut s, 40.0, 600);
        s.settle(100_000);
        s.surface()
            .heights
            .iter()
            .map(|h| h.to_bits())
            .collect::<Vec<u32>>()
    };
    let (a, b) = (run(), run());
    assert!(a == b, "同输入两次跑出不同的位模式");
}
