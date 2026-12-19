//! **S1 判据**（`docs/PLAN-WEATHER-CEILING.md` §7 的 S1 行 / §8 步骤 0 前置 ①）：
//! 冲击事件流**持久化**——① 同场景两遍，事件序列逐字相同；② 漏读一 tick 后再读能补回。
//! 反证同样两条：**关掉持久化 ⇒ 补读为空**；把 flush 做成非幂等 ⇒ 同一批记两遍。
//!
//! 场景与 `vxl-phys-acoustics/tests/a1_paths.rs` 同款（体素 provider + 一只下落的盒子）——
//! 冲击只来自 `Shape::Provider` 接触，这是本层既有口径（`docs/PLAN-WEATHER-CEILING.md` §1.3 缺口 1）。
//!
//! 另钉两条"不干扰"：开日志**不改**末态 `state_hash`（零干扰契约的日志版），以及
//! `cap` 是**硬**上界（超出的剪最老、条数如实计入 `dropped`）。

use vxl_phys::{
    BodyBuildExt, DiagExt, ImpactExt, ImpactRecord, PhysConfig, Quat, Shape, Vec3, World,
};

/// 事件的可比较形态：**逐位**（f32 取 `to_bits`）⇒ "逐字相同"不是近似比较。
type Bits = (u32, u32, [u32; 3], u32, [u32; 3]);

fn bits(rec: &ImpactRecord) -> Bits {
    (
        rec.provider,
        rec.body,
        [
            rec.point.x.to_bits(),
            rec.point.y.to_bits(),
            rec.point.z.to_bits(),
        ],
        rec.approach.to_bits(),
        [
            rec.velocity.x.to_bits(),
            rec.velocity.y.to_bits(),
            rec.velocity.z.to_bits(),
        ],
    )
}

/// 只搭场景、不步进：盒子以 −6 m/s 落到 8×1×8 的体素地面上，`journal_cap` = 日志上界
/// （`0` = 关，即默认档）。
fn scene(journal_cap: usize) -> World {
    let mut w = World::new(PhysConfig::default());
    let mut vol =
        vxl_phys_terrain::voxel::VoxelVolume::new(Vec3::new(-1.0, -0.25, -1.0), 0.25, 8, 1, 8);
    vol.fill_box(Vec3::new(-1.0, -0.25, -1.0), Vec3::new(1.0, 0.0, 1.0));
    w.add_voxel(vol);
    let b = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.25),
        },
        Vec3::new(0.0, 1.5, 0.0),
        Quat::IDENTITY,
        1000.0,
    );
    w.bodies.linvel[b as usize] = Vec3::new(0.0, -6.0, 0.0);
    w.set_impact_journal(journal_cap);
    w
}

/// 跑满 `ticks` 个 tick（**不**提前 break：提前 break 会让"跑到第几个 tick 才停"取决于运行到
/// 那一刻是否已有冲击，那是判据要证的量）。
fn run(journal_cap: usize, ticks: u64) -> World {
    let mut w = scene(journal_cap);
    for _ in 0..ticks {
        w.step();
    }
    // 末 tick 的记录默认要等下个 tick 首子步才并入；显式 flush 让"跑 N 个 tick"就是 N 个 tick。
    w.flush_impact_journal();
    w
}

/// 每步之后的**当帧视图**序列（`World::impacts()`，逐位）——用来对照开日志有没有干扰既有口径。
fn views_per_tick(journal_cap: usize, ticks: u64) -> Vec<Vec<Bits>> {
    let mut w = scene(journal_cap);
    let mut out = Vec::new();
    for _ in 0..ticks {
        w.step();
        out.push(w.impacts().iter().map(bits).collect::<Vec<_>>());
    }
    out
}

/// **判据 ①**：同场景两遍 ⇒ 事件序列（tick、序、逐位数值）**完全相同**。
#[test]
fn journal_sequence_is_bitwise_reproducible() {
    let a = run(4096, 60);
    let b = run(4096, 60);
    let ja: Vec<(u64, _)> = a
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    let jb: Vec<(u64, _)> = b
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    assert!(!ja.is_empty(), "场景没产生冲击 ⇒ 判据空洞");
    assert_eq!(ja, jb, "两遍的事件序列不同 ⇒ 日志不是确定性的");
    assert_eq!(a.impact_journal_dropped(), b.impact_journal_dropped());
}

/// **判据 ②**：漏读一 tick 后再读能补回——消费方只记"读到哪个 tick"，下次从那儿续。
#[test]
fn missed_tick_is_recoverable_from_the_journal() {
    let mut w = scene(4096); // 只搭场景，不步进
    let mut cursor = 0u64;
    let mut seen: Vec<u64> = Vec::new();
    // 每 tick 读一次，但**故意跳过**中间那些 tick 的"当帧视图"（只按游标续读日志）。
    for _ in 0..40 {
        w.step();
        w.flush_impact_journal();
        let fresh = w.impact_journal_from(cursor);
        for (t, _) in fresh {
            seen.push(*t);
            cursor = cursor.max(*t + 1);
        }
    }
    assert!(!seen.is_empty(), "40 个 tick 里一条事件都没补到 ⇒ 判据空洞");
    // 续读不得重复、不得倒退：游标推进后 `from(cursor)` 必须是更晚的 tick。
    for pair in seen.windows(2) {
        assert!(pair[1] >= pair[0], "日志按 tick 升序被破坏：{pair:?}");
    }
    // 已读过的窗口里那条冲击确实在（"补回"成立）：全量日志与逐次续读的条数一致。
    let mut again = run(4096, 40);
    again.flush_impact_journal();
    assert_eq!(
        seen.len(),
        again.impact_journal().len(),
        "逐次续读与一次全量读到的条数不同 ⇒ 有 tick 被静默跳过"
    );
}

/// **反证**：关掉持久化（`cap = 0`，默认档）⇒ 补读为空，但**本 tick 视图照旧**有冲击。
#[test]
fn journal_off_is_the_default_and_reads_empty() {
    let on = run(4096, 60);
    let off = run(0, 60);
    assert_eq!(off.impact_journal_cap(), 0);
    assert!(
        off.impact_journal().is_empty(),
        "关了还有日志 ⇒ 默认档不是零保留"
    );
    assert!(
        off.impact_journal_from(0).is_empty(),
        "关了之后补读必须为空（S1 的反证就在这条）"
    );
    assert!(!on.impact_journal().is_empty(), "开了却是空 ⇒ 正向判据空洞");
    // **逐 tick** 的当帧视图不受开关影响（不是只看末 tick：末 tick 盒子已静止，两遍都空 ⇒ 空转）。
    let v_on = views_per_tick(4096, 60);
    let v_off = views_per_tick(0, 60);
    assert_eq!(v_on, v_off, "开日志改了当帧冲击视图 ⇒ 干扰了既有口径");
    assert!(
        v_on.iter().any(|frame| !frame.is_empty()),
        "60 个 tick 的当帧视图全空 ⇒ 上面那条等价是空转"
    );
}

/// **自动并入**：宿主一次都不手动 flush，中间 tick 的峰值也必须留在日志里。
///
/// 这条专钉 `record_impacts` 首子步里那次 `begin_tick` ⇒ 把它剪掉只剩末 tick（`ticks.len() == 1`），
/// 与判据 ②"漏读可补回"直接矛盾——只靠 `flush_impact_journal` 撑起来的实现过不了这里。
#[test]
fn ticks_are_kept_without_any_host_flush() {
    let mut w = scene(4096); // 只搭场景，之后的 40 步全程不 flush
    for _ in 0..40 {
        w.step();
    }
    let mut ticks: Vec<u64> = w.impact_journal().iter().map(|(t, _)| *t).collect();
    ticks.dedup();
    assert!(!ticks.is_empty(), "40 步一次没并 ⇒ 自动并入通路根本没接上");
    assert!(
        ticks.iter().any(|t| *t < 39),
        "日志里只有末 tick：{ticks:?} ⇒ 跨 tick 保留没生效，漏读照样丢"
    );
    assert!(
        ticks.windows(2).all(|p| p[1] > p[0]),
        "tick 段不严格升序：{ticks:?}"
    );
}

/// **零干扰**：开 / 关日志的末态 `state_hash` 逐位相同（日志只读侧记录，不进物理）。
#[test]
fn journal_does_not_change_the_final_state_hash() {
    let mut a = run(0, 60);
    let mut b = run(4096, 60);
    assert_eq!(
        a.state_hash().to_le_bytes(),
        b.state_hash().to_le_bytes(),
        "开日志改了末态哈希 ⇒ 违反零干扰契约"
    );
    assert_eq!(a.tick, b.tick);
}

/// **预算**：`cap` 是硬上界；超出剪最老，剪掉的条数如实计入 `dropped`（不静默丢）。
#[test]
fn cap_is_a_hard_bound_and_reports_drops() {
    let mut w = run(2, 60);
    w.flush_impact_journal();
    assert!(
        w.impact_journal().len() <= 2,
        "cap=2 却留了更多 ⇒ 上界不是硬的"
    );
    if !w.impacts().is_empty() {
        // 只有真产生了溢出才要求 `dropped > 0`；没溢出就必须是 0（不许虚报）。
        assert!(w.impact_journal_dropped() > 0, "留了窗口却没记账丢弃数");
    }
    // 剩下的必须是**最新**的那几条（剪的是最老，不是随机）：与宽窗口那遍的尾部逐位相同。
    let kept: Vec<u64> = w.impact_journal().iter().map(|(t, _)| *t).collect();
    for pair in kept.windows(2) {
        assert!(pair[1] >= pair[0], "剪完顺序乱了：{pair:?}");
    }
    let full = run(4096, 60);
    let all: Vec<(u64, _)> = full
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    let narrow: Vec<(u64, _)> = w
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    assert!(
        all.len() > 2,
        "宽窗口只留了 {} 条 ⇒ 溢出判据空洞",
        all.len()
    );
    assert_eq!(
        narrow,
        all[all.len() - 2..],
        "cap=2 留下的不是最末两条 ⇒ 剪错了方向"
    );
    assert_eq!(
        w.impact_journal_dropped(),
        all.len() - 2,
        "丢弃条数与总产出对不上账"
    );

    // 收缩上界：立刻剪到新界，且剪掉的计入 dropped。
    let mut w2 = run(4096, 60);
    w2.flush_impact_journal();
    let before = w2.impact_journal().len();
    let dropped_before = w2.impact_journal_dropped();
    w2.set_impact_journal(1);
    assert_eq!(w2.impact_journal().len(), 1.min(before));
    assert_eq!(
        w2.impact_journal_dropped(),
        dropped_before + before - 1.min(before),
        "收缩剪掉的条数没如实入账"
    );
}

/// **幂等**：同一批记录 flush 两次不许进两遍（先手动 flush、后 `begin_tick` 是最常见的误用序）。
#[test]
fn flush_is_idempotent() {
    let mut w = run(4096, 20);
    w.flush_impact_journal();
    let snapshot: Vec<(u64, _)> = w
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    assert!(!snapshot.is_empty(), "20 个 tick 没攒下事件 ⇒ 判据空洞");

    w.flush_impact_journal();
    w.flush_impact_journal();
    let after: Vec<(u64, _)> = w
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    assert_eq!(after, snapshot, "flush 不幂等 ⇒ 同一批记了两遍");

    // 再走一步 + flush：旧那批必须原样在前缀里（整批重复会在这里现形），且确实进来了新东西或
    // 本就没有新冲击（末 tick 静止 ⇒ 允许没新增，但绝不许重复旧的）。
    w.step();
    w.flush_impact_journal();
    let grown: Vec<(u64, _)> = w
        .impact_journal()
        .iter()
        .map(|(t, r)| (*t, bits(r)))
        .collect();
    assert!(grown.len() >= snapshot.len());
    assert_eq!(
        &grown[..snapshot.len()],
        &snapshot[..],
        "旧批次被挪动或重复 ⇒ 前缀不再稳定"
    );
}
