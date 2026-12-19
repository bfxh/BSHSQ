//! **W2.3 积水 → 流体（地形侧）判据**（模型在 `crates/vxl-phys-terrain/src/pond.rs`）。
//!
//! 判据（对应 `docs/WEATHER-ROADMAP.md` 的 W2.3 行「生成量与阈值超调量单调；关闭时逐位不变」）：
//! 1. **生成量 = ⌊超调量 / 每粒量子⌋**：同一配置下扫超调量 0..=100，生成粒子数与独立算出的
//!    `over / qpp` **整数精确相等**，且随超调量单调不降。
//! 2. **关档逐位不动**：`quanta_per_particle == 0` ⇒ 返回 0、输出缓冲清空、栅格（水深 / 相态字节 /
//!    三本账）逐位不变。
//! 3. **整数守恒**：逐格 `抽走 == 生成 × 每粒量子 + 债务`（零容差），且栅格侧
//!    `入账 == 在格 + 蒸发 + 径流` 恒等式仍成立（一滴水不丢）。
//! 4. **只抽阈值以上**：抽完每格水深恰好落在 `spawn_q`；超调量为 0 的栅格一粒不抽、逐位不动。
//! 5. **不串格**：只有超调的格被抽，其余格的水深 / 相态 / 账本一字不动。
//! 6. **亚粒子水不丢**：每 tick 超调量远小于一粒时，债务累加后仍能生成粒子（不是逐 tick 截断）。
//! 7. **可复现**：同输入跑两次 ⇒ 输出序列与全部账逐位相同。
//! 8. **输出序**：`(格索引, 粒子数)` 按格索引**严格升序**，且只含真有生成的格。
//!
//! 新文件 ⇒ `unwrap`/`expect`/`panic!`/`todo!`/`.clone()`/glob `use` 一律不用（各棘轮门零基线）。
use vxl_phys_terrain::pond::{PondConfig, PondSpawner};
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid, DRY};

const NX: usize = 4;
const NZ: usize = 2;
/// 每粒量子（判据里独立写死，不读模型配置）。
const QPP: u32 = 10;
/// 夹具雨强：`360 mm/h × 1 s = 100` 量子（1 mm/h·1 s = 1e-3/3600 m = 0.2778 µm）。
const FIXTURE_RATE: f32 = 360.0;

fn wet_cfg() -> WetnessConfig {
    WetnessConfig {
        wet_q: 4,
        flood_q: 12,
        pond_q: 1_000_000,
    }
}

fn pond_cfg(spawn_q: u32) -> PondConfig {
    PondConfig {
        spawn_q,
        quanta_per_particle: QPP,
    }
}

/// 满雨栅格（每格水深约 100 量子；实测值由调用方读 `depth_q` 后再定阈值）。
fn wet_grid() -> WetnessGrid {
    let mut g = WetnessGrid::new(NX, NZ, wet_cfg());
    g.rain_field(&[FIXTURE_RATE; NX * NZ], 1.0);
    g
}

/// 只有第 0 列下雨的栅格（其余格全干）。
fn column_grid() -> WetnessGrid {
    let mut g = WetnessGrid::new(NX, NZ, wet_cfg());
    let mut rates = vec![0.0f32; NX * NZ];
    for iz in 0..NZ {
        rates[iz * NX] = FIXTURE_RATE;
    }
    g.rain_field(&rates, 1.0);
    g
}

fn snapshot(g: &WetnessGrid) -> Vec<(u32, u8, u64, u64, u64)> {
    let mut v = Vec::with_capacity(NX * NZ);
    for iz in 0..NZ {
        for ix in 0..NX {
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

/// 生成器侧守恒：抽走 == 生成 × 每粒量子 + 债务（整数 ⇒ 零容差）。
fn assert_spawner_conserves(sp: &PondSpawner) {
    for iz in 0..NZ {
        for ix in 0..NX {
            assert_eq!(
                sp.taken_q(ix, iz),
                sp.spawned(ix, iz) * u64::from(QPP) + u64::from(sp.debt_q(ix, iz)),
                "格 ({ix},{iz}) 不守恒：抽走 {} ≠ 生成 {} × {QPP} + 债务 {}",
                sp.taken_q(ix, iz),
                sp.spawned(ix, iz),
                sp.debt_q(ix, iz)
            );
            assert!(
                sp.debt_q(ix, iz) < QPP,
                "债务 {} 超过一粒",
                sp.debt_q(ix, iz)
            );
        }
    }
}

/// 栅格侧守恒：入账 == 在格 + 蒸发 + 径流（整数 ⇒ 零容差）。
fn assert_grid_conserves(g: &WetnessGrid) {
    for iz in 0..NZ {
        for ix in 0..NX {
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
fn spawned_count_is_floor_of_overshoot_and_monotone() {
    let d = wet_grid().depth_q(0, 0);
    assert!(d >= 100, "夹具水深 {d} 不够扫 0..=100 的超调量");
    let mut prev = 0usize;
    for over in 0..=100u32 {
        let mut g = wet_grid();
        let mut sp = PondSpawner::new(NX, NZ, pond_cfg(d - over));
        let mut out = Vec::new();
        let total = sp.drain(&mut g, &mut out);
        let want = NX * NZ * (over / QPP) as usize;
        assert_eq!(
            total,
            want,
            "超调 {over} 量子 × {} 格应生成 {want} 粒（每格 ⌊{over}/{QPP}⌋）",
            NX * NZ
        );
        assert!(total >= prev, "生成量随超调量下降：{prev} → {total}");
        prev = total;
    }
    assert_eq!(prev, NX * NZ * 10, "超调 100 量子应每格生成 10 粒");
}

#[test]
fn off_switch_leaves_grid_bit_identical() {
    let mut g = wet_grid();
    let before = snapshot(&g);
    let before_bytes = g.packed_bytes().to_vec();
    let mut sp = PondSpawner::new(
        NX,
        NZ,
        PondConfig {
            spawn_q: 1,
            quanta_per_particle: 0,
        },
    );
    let mut out = vec![(0usize, 7u32)];
    assert_eq!(sp.drain(&mut g, &mut out), 0, "关档不该生成粒子");
    assert!(out.is_empty(), "关档也要清空输出缓冲");
    assert_eq!(before, snapshot(&g), "关档改动了栅格");
    assert_eq!(before_bytes, g.packed_bytes(), "关档改动了相态字节");
    for iz in 0..NZ {
        for ix in 0..NX {
            assert_eq!(sp.taken_q(ix, iz), 0, "关档不该有抽水账");
            assert_eq!(sp.spawned(ix, iz), 0, "关档不该有生成账");
        }
    }
}

#[test]
fn water_is_conserved_in_integers() {
    let mut g = wet_grid();
    let d = g.depth_q(0, 0);
    let mut sp = PondSpawner::new(NX, NZ, pond_cfg(d - 37));
    let mut out = Vec::new();
    let total = sp.drain(&mut g, &mut out);
    assert_eq!(total, (NX * NZ) * 3, "37 量子 × 8 格 ⇒ 每格 3 粒");
    assert_spawner_conserves(&sp);
    assert_grid_conserves(&g);
    for iz in 0..NZ {
        for ix in 0..NX {
            assert_eq!(sp.taken_q(ix, iz), 37, "抽走量应等于超调量");
            assert_eq!(sp.spawned(ix, iz), 3);
            assert_eq!(sp.debt_q(ix, iz), 7, "37 − 3×10 = 7 量子留在债务里");
        }
    }
}

#[test]
fn only_water_above_threshold_leaves_the_grid() {
    let mut g = wet_grid();
    let d = g.depth_q(0, 0);
    let spawn_q = d - 37;
    let mut sp = PondSpawner::new(NX, NZ, pond_cfg(spawn_q));
    let mut out = Vec::new();
    sp.drain(&mut g, &mut out);
    for iz in 0..NZ {
        for ix in 0..NX {
            assert_eq!(g.depth_q(ix, iz), spawn_q, "抽完应恰好停在阈值上");
        }
    }
    // 超调量为 0（阈值 == 水深）⇒ 一粒不抽、逐位不动。
    let mut g2 = wet_grid();
    let before = snapshot(&g2);
    let mut sp2 = PondSpawner::new(NX, NZ, pond_cfg(d));
    let mut out2 = vec![(0usize, 1u32)];
    assert_eq!(sp2.drain(&mut g2, &mut out2), 0);
    assert!(out2.is_empty());
    assert_eq!(before, snapshot(&g2), "阈值等于水深时不该动栅格");
}

#[test]
fn cells_below_threshold_are_untouched() {
    let mut g = column_grid();
    let d = g.depth_q(0, 0);
    let before = snapshot(&g);
    let mut sp = PondSpawner::new(NX, NZ, pond_cfg(d - 30));
    let mut out = Vec::new();
    let total = sp.drain(&mut g, &mut out);
    assert_eq!(total, NZ * 3, "只有第 0 列超调 ⇒ 2 格 × 3 粒");
    for iz in 0..NZ {
        for ix in 0..NX {
            if ix == 0 {
                assert_eq!(g.depth_q(ix, iz), d - 30, "超调格应被抽到阈值");
                continue;
            }
            assert_eq!(g.depth_q(ix, iz), 0, "干格不该有水");
            assert_eq!(g.phase(ix, iz), DRY);
            assert_eq!(g.ledger(ix, iz), g.ledger(1, 0), "干格账本应保持全零");
            assert_eq!(sp.taken_q(ix, iz), 0);
            assert_eq!(sp.spawned(ix, iz), 0);
        }
    }
    assert_ne!(
        before,
        snapshot(&g),
        "夹具必须真的造出差异（否则这条判据是空的）"
    );
    assert_spawner_conserves(&sp);
}

#[test]
fn sub_particle_water_is_banked_not_truncated() {
    // 每 tick 只加约 3 量子（远小于一粒 10 量子）：债务累加后仍应生成粒子。
    let mut g = WetnessGrid::new(NX, NZ, wet_cfg());
    let base = g.depth_q(0, 0);
    let mut sp = PondSpawner::new(NX, NZ, pond_cfg(base));
    let mut out = Vec::new();
    let mut total = 0usize;
    for _ in 0..40 {
        g.rain_field(&[FIXTURE_RATE * 0.03; NX * NZ], 1.0);
        total += sp.drain(&mut g, &mut out);
    }
    assert!(total > 0, "亚粒子水被逐 tick 截断了（生成 {total} 粒）");
    assert_spawner_conserves(&sp);
    assert_grid_conserves(&g);
    let taken: u64 = (0..NX * NZ).map(|i| sp.taken_q(i % NX, i / NX)).sum();
    assert_eq!(
        taken,
        u64::from(total as u32) * u64::from(QPP)
            + (0..NX * NZ)
                .map(|i| u64::from(sp.debt_q(i % NX, i / NX)))
                .sum::<u64>(),
        "全栅格合计也必须守恒"
    );
}

#[test]
fn same_input_gives_identical_output() {
    let run = || {
        let mut g = column_grid();
        let d = g.depth_q(0, 0);
        let mut sp = PondSpawner::new(NX, NZ, pond_cfg(d - 47));
        let mut out = Vec::new();
        let total = sp.drain(&mut g, &mut out);
        (total, out, snapshot(&g), g.packed_bytes().to_vec())
    };
    let (ta, oa, sa, ba) = run();
    let (tb, ob, sb, bb) = run();
    assert_eq!(ta, tb, "两次生成总数不同");
    assert_eq!(oa, ob, "两次输出序列不同");
    assert_eq!(sa, sb, "两次栅格快照不同");
    assert_eq!(ba, bb, "两次相态字节不同");
}

#[test]
fn output_is_strictly_ascending_and_only_spawning_cells() {
    let mut g = column_grid();
    let d = g.depth_q(0, 0);
    let mut sp = PondSpawner::new(NX, NZ, pond_cfg(d - 30));
    let mut out = Vec::new();
    let total = sp.drain(&mut g, &mut out);
    assert!(!out.is_empty(), "夹具必须真的生成粒子");
    for w in out.windows(2) {
        assert!(
            w[0].0 < w[1].0,
            "格索引必须严格升序：{} → {}",
            w[0].0,
            w[1].0
        );
    }
    for &(i, k) in &out {
        assert!(k > 0, "格 {i} 不该出现在输出里（粒子数 0）");
        assert_eq!(i % NX, 0, "只有第 0 列超调，格 {i} 却出现在输出里");
        assert_eq!(sp.spawned(i % NX, i / NX), u64::from(k));
    }
    assert_eq!(out.iter().map(|e| e.1 as usize).sum::<usize>(), total);
}
