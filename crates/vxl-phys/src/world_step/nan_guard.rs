//! 运行期 **NaN 隔离**（安全审计 F-08 第 3 点）。
//!
//! 审计读数：一具 NaN 速度的体放在 5 箱堆里 ⇒ **5 具全污染**；`dt`/`gravity` 为 NaN ⇒ 全世界
//! 7/7 NaN。F-08 的前两点（入口收口）在 2026-10 的两轮里修掉了：`PhysConfig` 的 `dt`/重力在
//! 门面构造时收口（`world_build/config_guard.rs`）。剩下的是**运行期**那一半：体状态在跑动
//! 中被写脏（`set_linvel(NaN)`、外力数值爆掉、用户直接改 `bodies` 数组）。
//!
//! **隔离语义（本件定的口径，写清不是漏）**：
//!
//! - **就地冻结这一子步**：发现 `position` / 线速度 / 角速度 / 姿态有非有限分量 ⇒ 速度清零、
//!   姿态与位置里的非有限分量钳成**有限**（位置分量→0、四元数→单位），并置 `awake = false`。
//!   这既挡住了对邻居的污染（窄相/解算器不再看到 NaN 法线或 NaN 深度），也不改动体的
//!   `inv_mass`。
//! - **不做永久隔离**：故意**不**把 `inv_mass` 清零——那会把该体变成一个"隐形墙"（本仓在睡眠
//!   门那条线上专门讨论过这个病理）。调用方用 `set_linvel`（会唤醒）给回一个有限速度即可恢复。
//! - **观测口径**（判据只钉稳定可观测的那几条）：隔离发生在**子步开头**，所以同一 tick 的
//!   物理会在之后照常推进该体 ⇒ 它的速度/`awake` **不是**稳定读数。稳定读数是：
//!   `World::health().nan_bodies == 0`（跑过 step 之后）、全世界有限、`inv_mass` 未变。
//!   判据 `tests/nan_guard.rs` 把这三条钉住（第一版判据错在把"被冻结当 tick 的速度为零"
//!   当成稳定读数，实测该体在 tick 末已按物理正常下落）。
//! - **确定性**：逐体按体号升序、只做"有限化"与清零，不引入任何依赖平台的分支。

use vxl_phys_core::{Quat, Vec3};

use crate::World;

#[inline(always)]
fn finite_bits(x: f32) -> bool {
    (x.to_bits() & 0x7f80_0000) != 0x7f80_0000
}

/// 单条 32B 位姿记录（pos+rot）与 32B 速度记录（lin+ang）是否全有限。
/// 直接读原始记录并按位判指数，避免重复索引与分支短路（热路径按体跑 100k 次）。
#[inline(always)]
fn records_finite(p: &vxl_phys_core::Pose32, v: &vxl_phys_core::Vel32) -> bool {
    finite_bits(p.pos.x)
        & finite_bits(p.pos.y)
        & finite_bits(p.pos.z)
        & finite_bits(p.rot.x)
        & finite_bits(p.rot.y)
        & finite_bits(p.rot.z)
        & finite_bits(p.rot.w)
        & finite_bits(v.lin.x)
        & finite_bits(v.lin.y)
        & finite_bits(v.lin.z)
        & finite_bits(v.ang.x)
        & finite_bits(v.ang.y)
        & finite_bits(v.ang.z)
}

/// 位置 / 姿态 / 两侧速度里是否有非有限分量。
fn dirty(world: &World, i: usize) -> bool {
    let p = &world.bodies.position.as_records()[i];
    let v = &world.bodies.linvel.as_records()[i];
    !records_finite(p, v)
}

/// 有限化：非有限分量→0（四元数→单位四元数、位置→0），保证下游看到的全是有限值。
fn finitize(v: Vec3) -> Vec3 {
    let f = |x: f32| if x.is_finite() { x } else { 0.0 };
    Vec3::new(f(v.x), f(v.y), f(v.z))
}

fn finitize_quat(q: Quat) -> Quat {
    if q.x.is_finite() && q.y.is_finite() && q.z.is_finite() && q.w.is_finite() {
        q
    } else {
        Quat::IDENTITY
    }
}

/// 每 tick 首子步：全表扫一次（外部可直接改 `bodies` 数组，含睡眠体），把脏体冻结/有限化，
/// 同一趟顺手收集清醒的动态/运动学活跃索引（升序）——合并两趟全表扫描。
pub(crate) fn guard_collect(world: &mut World, active: &mut Vec<u32>) {
    active.clear();
    let n = world.bodies.len();
    let mut bad: Vec<u32> = Vec::new();
    {
        let poses = world.bodies.position.as_records();
        let vels = world.bodies.linvel.as_records();
        for i in 0..n {
            if !records_finite(&poses[i], &vels[i]) {
                bad.push(i as u32);
            }
            if world.bodies.is_dynamic_or_kinematic(i) && world.bodies.awake[i] {
                active.push(i as u32);
            }
        }
    }
    world.arenas.repaired.clear();
    for &i in &bad {
        guard_one(world, i as usize);
    }
    // 被冻结的脏体原来可能已在 active 里（本趟先收集再修）：active 只保留清醒者。
    if !bad.is_empty() {
        active.retain(|&ii| world.bodies.awake[ii as usize]);
    }
}

/// 只检查本拍外部写过的精确体号（含睡眠/静态体），不再全表扫。
pub(crate) fn guard_ids(world: &mut World, ids: &[u32]) {
    let n = world.bodies.len() as u32;
    for &ii in ids {
        if ii < n {
            guard_one(world, ii as usize);
        }
    }
}

/// 首子步但热组未被外部改过：只需扫清醒标志收集活跃体，并对活跃体做脏值保护。
pub(crate) fn collect_active(world: &mut World, active: &mut Vec<u32>) {
    active.clear();
    // 先按 awake 位图整表扫一遍（bitvec 迭代比逐位索引快），只碰醒着体的 body_type；
    // 再只对候选中真正活跃的体做脏值检查（99% 睡眠体不付 records_finite 的钱）。
    for (i, &awake) in world.bodies.awake.iter().enumerate() {
        if awake && world.bodies.is_dynamic_or_kinematic(i) {
            active.push(i as u32);
        }
    }
    let mut w = 0usize;
    for r in 0..active.len() {
        let ii = active[r];
        let i = ii as usize;
        guard_one(world, i);
        if world.bodies.awake[i] {
            active[w] = ii;
            w += 1;
        }
    }
    active.truncate(w);
}

/// 活跃子集版本（非首子步）：只查活跃体；被冻结的体（awake → false）从列表中原地剔除。
pub(crate) fn guard_active(world: &mut World, active: &mut Vec<u32>) {
    let mut w = 0usize;
    for r in 0..active.len() {
        let ii = active[r];
        let i = ii as usize;
        guard_one(world, i);
        if world.bodies.is_dynamic_or_kinematic(i) && world.bodies.awake[i] {
            active[w] = ii;
            w += 1;
        }
    }
    active.truncate(w);
}

#[inline]
fn guard_one(world: &mut World, i: usize) {
    if !dirty(world, i) {
        return;
    }
    let p = world.bodies.position[i];
    let q = world.bodies.rot(i);
    let was_awake = world.bodies.awake[i];
    world.bodies.position[i] = finitize(p);
    world.bodies.set_rot(i, finitize_quat(q));
    world.bodies.linvel[i] = Vec3::ZERO;
    world.bodies.set_angvel_raw(i, Vec3::ZERO);
    world.bodies.awake[i] = false;
    world.arenas.changed.mark(i);
    world.arenas.repaired.push(i as u32);
    if was_awake {
        world.arenas.versions.sleep = world.arenas.versions.sleep.wrapping_add(1);
    }
}
