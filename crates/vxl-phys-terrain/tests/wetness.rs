//! **W2.2 地面湿度三值栅格判据**（模型在 `crates/vxl-phys-terrain/src/wetness.rs`）。
//!
//! 判据（对应 `docs/WEATHER-ROADMAP.md` 的 W2.2 行「三值栅格的守恒：雨强积分 = 状态迁移总量
//! （逐格对账，误差 0）」，与 `docs/PLAN-WEATHER-CEILING.md` §3.3-A 的「逐格守恒误差 0；关档逐位
//! 不变；栅格内存口径写清」）：
//! 1. **解析积分对账**：均匀雨跑满 `T` 秒，逐格入账量子数与解析 `R·T` 的差 < 1 量子
//!    （解析值独立用 f64 算，不读模型账本）。
//! 2. **逐格守恒（误差 0）**：非均匀雨 + 蒸发 + 径流跑完后，逐格 `入账 == 在格 + 蒸发 + 径流`
//!    （整数精确等，零容差）；且三条账都非零（否则这条判据没碰到径流与蒸发的分支）。
//! 3. **相态与水深带一致**：逐格 `phase()` 落在独立写死的三段带里（< 4 干 / 4–11 湿 / ≥ 12 积水），
//!    没有任何格落在保留码 3；打包字节数 = ⌈格数/4⌉。
//! 4. **只下雨时相态单调不降**：逐 tick 逐格扫，`干 → 湿 → 积水` 只升不降。
//! 5. **径流只从满格出**：水深恒 ≤ 上限；径流只在达到上限的格上增加。
//! 6. **亚量子雨不丢**：每 tick 不足 1 量子的雨强跑够时间后仍入账（余量留账，不是逐 tick 截断）。
//! 7. **零输入逐位不动**：零雨 / 负值 / 非有限输入 / 空场 / 零时长 ⇒ 深度、相态字节、账本逐位不变
//!    （默认档零影响）。
//! 8. **可复现**：同输入跑两次 ⇒ 打包字节与逐格快照逐位相同。
//! 9. **三态都可达且可逆**：雨能把干格推到积水（并出径流），蒸发能把它降回干。
//! 10. **打包口径**：2 bit/格、格 0 在低位、跨字节边界读回一致（三档码各出现一次）。
//! 11. **扣不到的蒸发需求不攒债**：干格长时间蒸发后没有蒸发账，随后的雨几乎全额留在格里
//!     （单 tick 蒸发最多扣 1 量子，而不是把历史需求一次扣光）。
//!
//! 新文件 ⇒ `unwrap`/`expect`/`panic!`/`todo!` 一律不用（各棘轮门对新文件零基线）。
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid, DRY, FLOODED, WET};

/// 一格水深 1 量子 = 1 µm（**独立写死**，不读模型的常量 ⇒ 模型改口径这条会红）。
const QUANTUM_M: f64 = 1e-6;
/// 1 mm/h 持续 1 s 折成多少量子。
const QUANTA_PER_MM_PER_H_S: f64 = 1e-3 / 3600.0 / QUANTUM_M;
/// 步长（s）：60 Hz。
const DT: f32 = 1.0 / 60.0;
/// 三段带的阈值（量子）：与模型配置同值，但这里**独立写死**成字面量。
const WET_Q: u32 = 4;
const FLOOD_Q: u32 = 12;
const POND_Q: u32 = 20;
/// 判据 2 的蒸发速率（mm/h）。
const EVAP_MM_PER_H: f32 = 2.0;
/// 判据 6 的亚量子雨强（mm/h）：每 tick 只有 9.3e-4 量子。
const SUB_RATE: f32 = 0.2;

fn cfg() -> WetnessConfig {
    WetnessConfig {
        wet_q: WET_Q,
        flood_q: FLOOD_Q,
        pond_q: POND_Q,
    }
}

fn grid(nx: usize, nz: usize) -> WetnessGrid {
    WetnessGrid::new(nx, nz, cfg())
}

/// 按列给非均匀雨强（mm/h）：从暴雨到毛毛雨八档，行主序铺满。
fn column_rates(nx: usize, nz: usize) -> Vec<f32> {
    const BASE: [f32; 8] = [300.0, 120.0, 60.0, 30.0, 15.0, 6.0, 4.0, 1.0];
    let mut v = Vec::with_capacity(nx * nz);
    for _ in 0..nz {
        for ix in 0..nx {
            v.push(BASE[ix % BASE.len()]);
        }
    }
    v
}

/// 逐格快照（水深 / 相态 / 三本账）。
fn snapshot(g: &WetnessGrid, nx: usize, nz: usize) -> Vec<(u32, u8, u64, u64, u64)> {
    let mut v = Vec::with_capacity(nx * nz);
    for iz in 0..nz {
        for ix in 0..nx {
            let l = g.ledger(ix, iz);
            v.push((
                g.depth_q(ix, iz),
                g.phase(ix, iz),
                l.inflow_q,
                l.evap_q,
                l.runoff_q,
            ));
        }
    }
    v
}

fn phases(g: &WetnessGrid, nx: usize, nz: usize) -> Vec<u8> {
    let mut v = Vec::with_capacity(nx * nz);
    for iz in 0..nz {
        for ix in 0..nx {
            v.push(g.phase(ix, iz));
        }
    }
    v
}

fn runoffs(g: &WetnessGrid, nx: usize, nz: usize) -> Vec<u64> {
    let mut v = Vec::with_capacity(nx * nz);
    for iz in 0..nz {
        for ix in 0..nx {
            v.push(g.ledger(ix, iz).runoff_q);
        }
    }
    v
}

/// 守恒恒等式：入账 == 在格 + 蒸发 + 径流（整数 ⇒ 零容差）。
fn assert_reconciles(g: &WetnessGrid, nx: usize, nz: usize) {
    for iz in 0..nz {
        for ix in 0..nx {
            let l = g.ledger(ix, iz);
            assert_eq!(
                l.inflow_q,
                u64::from(g.depth_q(ix, iz)) + l.evap_q + l.runoff_q,
                "格 ({ix},{iz}) 不守恒：入账 {} ≠ 在格 {} + 蒸发 {} + 径流 {}",
                l.inflow_q,
                g.depth_q(ix, iz),
                l.evap_q,
                l.runoff_q
            );
        }
    }
}

#[test]
fn uniform_rain_matches_analytic_integral() {
    let (nx, nz, ticks, rate) = (4usize, 4usize, 600usize, 300.0f32);
    let mut g = grid(nx, nz);
    for _ in 0..ticks {
        g.rain(rate, DT);
    }
    let analytic = rate as f64 * QUANTA_PER_MM_PER_H_S * DT as f64 * ticks as f64;
    for iz in 0..nz {
        for ix in 0..nx {
            let got = g.ledger(ix, iz).inflow_q as f64;
            assert!(
                (got - analytic).abs() < 1.0,
                "格 ({ix},{iz}) 入账 {got} 量子 vs 解析 {analytic}"
            );
        }
    }
    assert_reconciles(&g, nx, nz);
}

#[test]
fn per_cell_conservation_is_exact() {
    let (nx, nz, ticks) = (8usize, 4usize, 120usize);
    let mut g = grid(nx, nz);
    let rates = column_rates(nx, nz);
    for _ in 0..ticks {
        g.rain_field(&rates, DT);
        g.evaporate(EVAP_MM_PER_H, DT);
    }
    assert_reconciles(&g, nx, nz);
    let (mut inflow, mut evap, mut runoff) = (0u64, 0u64, 0u64);
    for iz in 0..nz {
        for ix in 0..nx {
            let l = g.ledger(ix, iz);
            inflow += l.inflow_q;
            evap += l.evap_q;
            runoff += l.runoff_q;
        }
    }
    assert!(
        inflow > 0 && evap > 0 && runoff > 0,
        "三条账不能全为零（入账 {inflow} / 蒸发 {evap} / 径流 {runoff}）——否则这条判据是空的"
    );
}

#[test]
fn phase_follows_depth_bands() {
    let (nx, nz) = (5usize, 3usize);
    let mut g = grid(nx, nz);
    let rates = column_rates(nx, nz);
    for _ in 0..30 {
        g.rain_field(&rates, DT);
    }
    assert_eq!(g.packed_bytes().len(), 4, "15 格 ⇒ ⌈15/4⌉ = 4 字节");
    let (mut dry, mut wet, mut flooded) = (0usize, 0usize, 0usize);
    for iz in 0..nz {
        for ix in 0..nx {
            let d = g.depth_q(ix, iz);
            let p = g.phase(ix, iz);
            assert!(p <= FLOODED, "格 ({ix},{iz}) 落在保留码 {p}");
            if d < WET_Q {
                assert_eq!(p, DRY, "格 ({ix},{iz}) 水深 {d} 应为干");
                dry += 1;
            } else if d < FLOOD_Q {
                assert_eq!(p, WET, "格 ({ix},{iz}) 水深 {d} 应为湿");
                wet += 1;
            } else {
                assert_eq!(p, FLOODED, "格 ({ix},{iz}) 水深 {d} 应为积水");
                flooded += 1;
            }
        }
    }
    assert!(
        dry > 0 && wet > 0 && flooded > 0,
        "三段带要各占几格（干 {dry} / 湿 {wet} / 积水 {flooded}）——否则这条判据是空的"
    );
}

#[test]
fn rain_only_never_lowers_phase() {
    let (nx, nz) = (8usize, 2usize);
    let mut g = grid(nx, nz);
    let rates = column_rates(nx, nz);
    let mut prev = phases(&g, nx, nz);
    for _ in 0..200 {
        g.rain_field(&rates, DT);
        let cur = phases(&g, nx, nz);
        for i in 0..prev.len() {
            assert!(
                cur[i] >= prev[i],
                "第 {i} 格相态从 {} 降到 {}（只下雨不该降）",
                prev[i],
                cur[i]
            );
        }
        prev = cur;
    }
}

#[test]
fn runoff_only_from_ponded_cells() {
    let (nx, nz) = (8usize, 2usize);
    let mut g = grid(nx, nz);
    let rates = column_rates(nx, nz);
    let mut prev = runoffs(&g, nx, nz);
    for _ in 0..200 {
        g.rain_field(&rates, DT);
        let cur = runoffs(&g, nx, nz);
        for iz in 0..nz {
            for ix in 0..nx {
                let i = iz * nx + ix;
                assert!(
                    g.depth_q(ix, iz) <= POND_Q,
                    "格 ({ix},{iz}) 水深 {} 超上限 {POND_Q}",
                    g.depth_q(ix, iz)
                );
                if cur[i] > prev[i] {
                    assert_eq!(g.depth_q(ix, iz), POND_Q, "格 ({ix},{iz}) 没满就出径流");
                }
            }
        }
        prev = cur;
    }
}

#[test]
fn sub_quantum_rain_still_accumulates() {
    let (nx, nz, ticks) = (2usize, 2usize, 1800usize);
    let mut g = grid(nx, nz);
    for _ in 0..ticks {
        g.rain(SUB_RATE, DT);
    }
    let analytic = SUB_RATE as f64 * QUANTA_PER_MM_PER_H_S * DT as f64 * ticks as f64;
    for iz in 0..nz {
        for ix in 0..nx {
            let got = g.ledger(ix, iz).inflow_q;
            assert_eq!(
                got, 1,
                "格 ({ix},{iz}) 亚量子雨被逐 tick 截断（解析 {analytic}）"
            );
            assert!(
                (got as f64 - analytic).abs() < 1.0,
                "格 ({ix},{iz}) 入账 {got} vs 解析 {analytic}"
            );
        }
    }
}

#[test]
fn zero_and_non_finite_input_leave_grid_untouched() {
    let (nx, nz) = (4usize, 4usize);
    let mut g = grid(nx, nz);
    g.rain(60.0, DT);
    let before = snapshot(&g, nx, nz);
    let before_bytes = g.packed_bytes().to_vec();
    g.rain(0.0, DT);
    g.rain(-5.0, DT);
    g.rain(f32::NAN, DT);
    g.rain(f32::INFINITY, DT);
    g.evaporate(0.0, DT);
    g.evaporate(-1.0, DT);
    g.evaporate(f32::NAN, DT);
    g.rain_field(&[], DT);
    g.rain_field(&[0.0; 16], DT);
    g.rain_field(&[10.0; 16], 0.0);
    assert_eq!(before, snapshot(&g, nx, nz), "零/非有限输入改动了栅格");
    assert_eq!(
        before_bytes,
        g.packed_bytes(),
        "零/非有限输入改动了相态字节"
    );
    // 亚量子余量被 NaN 污染的话，后续雨会整片吞掉（floor(NaN) = NaN ⇒ 入账恒 0），当场看不出来。
    let ticks = 600usize;
    for _ in 0..ticks {
        g.rain(60.0, DT);
    }
    let analytic = 60.0 * QUANTA_PER_MM_PER_H_S * DT as f64 * (ticks + 1) as f64;
    for iz in 0..nz {
        for ix in 0..nx {
            let got = g.ledger(ix, iz).inflow_q as f64;
            assert!(
                (got - analytic).abs() < 1.0,
                "格 ({ix},{iz}) 入账 {got} vs 解析 {analytic}（余量被非有限输入污染？）"
            );
        }
    }
}

#[test]
fn same_input_gives_identical_bytes() {
    let run = || {
        let (nx, nz) = (8usize, 4usize);
        let mut g = grid(nx, nz);
        let rates = column_rates(nx, nz);
        for _ in 0..150 {
            g.rain_field(&rates, DT);
            g.evaporate(EVAP_MM_PER_H, DT);
        }
        (g.packed_bytes().to_vec(), snapshot(&g, nx, nz))
    };
    let (bytes_a, snap_a) = run();
    let (bytes_b, snap_b) = run();
    assert_eq!(bytes_a, bytes_b, "同输入两次打包字节不同");
    assert_eq!(snap_a, snap_b, "同输入两次逐格快照不同");
}

#[test]
fn all_three_phases_reachable_and_reversible() {
    let mut g = grid(1, 1);
    assert_eq!(g.phase(0, 0), DRY, "新栅格应全干");
    for _ in 0..41 {
        g.rain(60.0, DT);
    }
    assert_eq!(g.phase(0, 0), WET, "41 tick × 0.278 量子应落在湿带");
    for _ in 0..40 {
        g.rain(60.0, DT);
    }
    assert_eq!(g.phase(0, 0), FLOODED, "再 40 tick 应推到积水");
    assert!(g.ledger(0, 0).runoff_q > 0, "越过积水上限应出径流");
    for _ in 0..400 {
        g.evaporate(60.0, DT);
    }
    assert_eq!(g.phase(0, 0), DRY, "蒸发应把它降回干");
    assert_eq!(g.depth_q(0, 0), 0, "蒸发到干后水深应精确为 0");
    assert_reconciles(&g, 1, 1);
}

#[test]
fn unpaid_evaporation_demand_is_not_banked() {
    let mut g = grid(1, 1);
    for _ in 0..600 {
        g.evaporate(60.0, DT);
    }
    assert_eq!(g.ledger(0, 0).evap_q, 0, "干格不该有蒸发账");
    for _ in 0..73 {
        g.rain(60.0, DT);
    }
    assert_eq!(g.ledger(0, 0).inflow_q, 20, "73 tick × 0.278 量子应入账 20");
    g.evaporate(60.0, DT);
    assert!(
        g.ledger(0, 0).evap_q <= 1,
        "单 tick 蒸发扣了 {} 量子——历史蒸发需求被攒成债一次扣光",
        g.ledger(0, 0).evap_q
    );
    assert!(
        g.depth_q(0, 0) >= 19,
        "水深只剩 {}——雨被历史蒸发需求吞了",
        g.depth_q(0, 0)
    );
    assert_reconciles(&g, 1, 1);
}

#[test]
fn packing_layout_is_lsb_first_and_covers_all_codes() {
    let mut g = grid(5, 1);
    let rates = [300.0f32, 60.0, 0.5, 300.0, 300.0];
    for _ in 0..30 {
        g.rain_field(&rates, DT);
    }
    assert_eq!(g.packed_bytes().len(), 2, "5 格 ⇒ 2 字节");
    assert_eq!(g.phase(0, 0), FLOODED, "格 0 应为积水");
    assert_eq!(g.phase(1, 0), WET, "格 1 应为湿");
    assert_eq!(g.phase(2, 0), DRY, "格 2 应为干");
    assert_eq!(g.phase(3, 0), FLOODED, "格 3 应为积水（跨字节）");
    assert_eq!(g.phase(4, 0), FLOODED, "格 4 应为积水（跨字节）");
    assert_eq!(
        g.packed_bytes(),
        &[134u8, 2u8][..],
        "格 0 在低位：2 | 1<<2 | 0<<4 | 2<<6 = 134；格 4 落在第二字节 = 2"
    );
}
