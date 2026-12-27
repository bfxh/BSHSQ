//! **W2.2 地面湿度三值栅格金样**（模型 `crates/vxl-phys-terrain/src/wetness.rs`；判据 `tests/wetness.rs`）。
//!
//! 跑法：`cargo run --release -q -p vxl-phys-terrain --example w22_wetness 600`
//!
//! 场景：8×4 栅格（32 格 ⇒ 8 字节打包），按列给非均匀雨强 `[300,120,60,30,15,6,4,1]` mm/h，
//! 每 tick 雨 + 蒸发 2 mm/h，跑满配方 tick。
//! 冻结读数（三态格数 / 四列代表水深与一列相态 / 入账·蒸发·径流合计 / 打包字节 FNV-1a）+ 四条物理
//! 判据：逐格守恒误差 0、三态都出现、解析积分对账 < 1 量子/格、打包字节数 = ⌈格数/4⌉。
//! 换代按 ADR-0004：改引擎动了读数 ⇒ 记旧值/新值/理由。
//!
//! 新文件：各棘轮门零基线 ⇒ 显式导入、不用 `unwrap`/`expect`/`panic!`。
use vxl_phys_terrain::wetness::{WetnessConfig, WetnessGrid, DRY, WET};

const NX: usize = 8;
const NZ: usize = 4;
const DT: f32 = 1.0 / 60.0;
const EVAP_MM_PER_H: f32 = 2.0;
/// 按列雨强（mm/h）：从暴雨到毛毛雨八档。
const RATES: [f32; 8] = [300.0, 120.0, 60.0, 30.0, 15.0, 6.0, 4.0, 1.0];
/// 量子换算（独立写死，不读模型常量）：1 mm/h 持续 1 s = `1e-3 / 3600` m ÷ 1 µm。
const QUANTA_PER_MM_PER_H_S: f64 = 1e-3 / 3600.0 / 1e-6;

struct Frozen {
    dry: usize,
    wet: usize,
    flooded: usize,
    depth_300: u32,
    depth_15: u32,
    depth_6: u32,
    depth_1: u32,
    phase_6: u8,
    inflow: u64,
    evap: u64,
    runoff: u64,
    packed_fnv: u64,
}

fn frozen() -> Frozen {
    Frozen {
        dry: 4,
        wet: 8,
        flooded: 20,
        depth_300: 20,
        depth_15: 20,
        depth_6: 11,
        depth_1: 0,
        phase_6: 1,
        inflow: 5940,
        evap: 148,
        runoff: 5324,
        packed_fnv: 0xe8c8_e2e3_029c_4805,
    }
}

struct Readings {
    dry: usize,
    wet: usize,
    flooded: usize,
    depth_300: u32,
    depth_15: u32,
    depth_6: u32,
    depth_1: u32,
    phase_6: u8,
    inflow: u64,
    evap: u64,
    runoff: u64,
    packed_len: usize,
    packed_fnv: u64,
    conserved: bool,
    integral_ok: bool,
}

/// 按列铺满雨强（行主序）。
fn column_rates() -> Vec<f32> {
    let mut v = Vec::with_capacity(NX * NZ);
    for _ in 0..NZ {
        for ix in 0..NX {
            v.push(RATES[ix % RATES.len()]);
        }
    }
    v
}

fn fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// 逐格扫一遍：累计三态格数与三本账，并独立判两条逐格判据（守恒恒等式 / 解析积分 < 1 量子）。
fn scan(g: &WetnessGrid, ticks: usize) -> Readings {
    let (mut dry, mut wet, mut flooded) = (0usize, 0usize, 0usize);
    let (mut inflow, mut evap, mut runoff) = (0u64, 0u64, 0u64);
    let (mut conserved, mut integral_ok) = (true, true);
    for iz in 0..NZ {
        for ix in 0..NX {
            let l = g.ledger(ix, iz);
            let d = g.depth_q(ix, iz);
            inflow += l.inflow_q;
            evap += l.evap_q;
            runoff += l.runoff_q;
            if l.inflow_q != u64::from(d) + l.evap_q + l.runoff_q {
                conserved = false;
            }
            match g.phase(ix, iz) {
                DRY => dry += 1,
                WET => wet += 1,
                _ => flooded += 1,
            }
            let analytic =
                RATES[ix % RATES.len()] as f64 * QUANTA_PER_MM_PER_H_S * DT as f64 * ticks as f64;
            if (l.inflow_q as f64 - analytic).abs() >= 1.0 {
                integral_ok = false;
            }
        }
    }
    let bytes = g.packed_bytes();
    Readings {
        dry,
        wet,
        flooded,
        depth_300: g.depth_q(0, 0),
        depth_15: g.depth_q(4, 0),
        depth_6: g.depth_q(5, 0),
        depth_1: g.depth_q(7, 0),
        phase_6: g.phase(5, 0),
        inflow,
        evap,
        runoff,
        packed_len: bytes.len(),
        packed_fnv: fnv1a(bytes),
        conserved,
        integral_ok,
    }
}

/// 判词（把内联 `if/else` 从 `main` 里挪出来 ⇒ `main` 的圈复杂度留在软阈内）。
fn verdict(ok: bool, yes: &'static str, no: &'static str) -> &'static str {
    if ok {
        yes
    } else {
        no
    }
}

fn matches(r: &Readings, f: &Frozen) -> bool {
    r.dry == f.dry
        && r.wet == f.wet
        && r.flooded == f.flooded
        && r.depth_300 == f.depth_300
        && r.depth_15 == f.depth_15
        && r.depth_6 == f.depth_6
        && r.depth_1 == f.depth_1
        && r.phase_6 == f.phase_6
        && r.inflow == f.inflow
        && r.evap == f.evap
        && r.runoff == f.runoff
        && r.packed_fnv == f.packed_fnv
}

fn main() {
    let ticks: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(600);
    let cfg = WetnessConfig {
        wet_q: 4,
        flood_q: 12,
        pond_q: 20,
    };
    let mut g = WetnessGrid::new(NX, NZ, cfg);
    let rates = column_rates();
    for _ in 0..ticks {
        g.rain_field(&rates, DT);
        g.evaporate(EVAP_MM_PER_H, DT);
    }
    let r = scan(&g, ticks);

    println!("w22_wetness：{NX}x{NZ} 栅格（{} 字节打包），按列雨强 {RATES:?} mm/h + 蒸发 {EVAP_MM_PER_H} mm/h / {ticks} tick", r.packed_len);
    println!(
        "  三态格数：干 {} / 湿 {} / 积水 {}",
        r.dry, r.wet, r.flooded
    );
    println!(
        "  代表列水深（量子）：300→{} 15→{} 6→{} 1→{}；6 mm/h 列相态 {}",
        r.depth_300, r.depth_15, r.depth_6, r.depth_1, r.phase_6
    );
    println!(
        "  合计：入账 {} / 蒸发 {} / 径流 {}；打包字节 FNV-1a 0x{:016x}",
        r.inflow, r.evap, r.runoff, r.packed_fnv
    );

    let f = frozen();
    let bits = matches(&r, &f);
    let three = r.dry > 0 && r.wet > 0 && r.flooded > 0;
    let packed_len = r.packed_len == NX * NZ / 4;
    if !(bits && r.conserved && three && r.integral_ok && packed_len) {
        eprintln!(
            "❌ 金样基线 FAIL（w22_wetness / {ticks} tick）：读数 {} · 逐格守恒 {} · 三态都出现 {} · 解析积分 {} · 打包字节数 {}",
            verdict(bits, "对", "不符"),
            verdict(r.conserved, "误差 0", "不守恒"),
            verdict(three, "是", "否"),
            verdict(r.integral_ok, "< 1 量子", "超差"),
            verdict(packed_len, "对", "不符")
        );
        eprintln!(
            "   实测 dry={} wet={} flooded={} depth=({},{},{},{}) phase6={} inflow={} evap={} runoff={} fnv=0x{:016x}",
            r.dry,
            r.wet,
            r.flooded,
            r.depth_300,
            r.depth_15,
            r.depth_6,
            r.depth_1,
            r.phase_6,
            r.inflow,
            r.evap,
            r.runoff,
            r.packed_fnv
        );
        std::process::exit(1);
    }
    println!("✅ 金样基线 PASS（w22_wetness / {ticks} tick）");
}
