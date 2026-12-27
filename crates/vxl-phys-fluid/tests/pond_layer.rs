//! **W2.3 积水 → 流体（流体侧）判据**（`vxl_phys_fluid::fluid_access::pond_layer::spawn_fluid_particles`）。
//!
//! 判据：
//! ① **空批次逐位不动**：返回 0，流体/边界两段的位置·速度·质量与 `n_fluid` 一字不变（关档零影响）；
//! ② **插在流体前缀末尾**：旧流体原样在前、新粒子按给定顺序居中、**边界后缀逐位不动**，
//!    `boundary_count()` / `boundary_bodies()` 不变（段表重基的公开面）；
//! ③ **新粒子初始化**：速度 / 加速度 / 密度 / 压力归零，质量 = 流体单粒质量；
//! ④ **真参与推进**：插入的粒子会被邻域密度轮看见（同一位置原有粒子的密度因它们而变），
//!    `len()` 不丢；
//! ⑤ **确定性**：同序列两次 ⇒ 全部数组逐位相同；
//! ⑥ **多次插入保序累积**：两批插入 ⇒ 前缀顺序 = 原流体 ++ 批 A ++ 批 B，`n_fluid` 累加。
//!
//! 段表 `(体 id, 原点, start, end)` 的重基只能在仓内读（`dom` 是 `pub(crate)`）⇒ 那条判据在
//! `src/fluid_access/pond_layer.rs` 的单元测试里。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()` / glob `use`（新文件零基线）。
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::{Quat, Shape, Vec3};
use vxl_phys_fluid::fluid_access::pond_layer::spawn_fluid_particles;
use vxl_phys_fluid::{BodyPose, FluidConfig, FluidSystem};

const DT: f32 = 1.0 / 60.0;

/// 4³ 水块（间距 0.05，零重力）。
fn block() -> FluidSystem {
    let cfg = FluidConfig {
        gravity: Vec3::ZERO,
        ..FluidConfig::default()
    };
    FluidSystem::new(cfg, Vec3::new(-0.1, 0.2, -0.1), [4, 4, 4], 0.05)
}

/// 水块 + 一个盒子的两层边界粒子（2b 后缀）。
fn block_with_boundary() -> FluidSystem {
    let mut f = block();
    let body = (
        7u32,
        Shape::Box {
            half: Vec3::splat(0.15),
        },
        BodyPose {
            pos: Vec3::new(0.0, 0.55, 0.0),
            rot: Quat::IDENTITY,
            linvel: Vec3::ZERO,
            angvel: Vec3::ZERO,
        },
    );
    let nb = f.set_boundary_particles(&[body]);
    assert!(nb > 0, "夹具应当造出边界粒子");
    f
}

/// 待插入的粒子位置（贴着水块顶面、与顶层同格距 ⇒ 落在核半径内）。
fn spawn_positions(y: f32) -> Vec<Vec3> {
    vec![
        Vec3::new(-0.075, y, -0.075),
        Vec3::new(-0.025, y, -0.075),
        Vec3::new(0.025, y, -0.075),
        Vec3::new(0.075, y, -0.075),
    ]
}

/// 全量快照（流体前缀 + 边界后缀）。
fn snapshot(f: &FluidSystem) -> (Vec<Vec3>, Vec<Vec3>, Vec<f32>, Vec<f32>, usize, usize) {
    let (pos, vel, pmass, n) = f.raw_particles();
    (
        pos.to_vec(),
        vel.to_vec(),
        pmass.to_vec(),
        f.densities().to_vec(),
        n,
        f.boundary_count(),
    )
}

#[test]
fn empty_batch_leaves_everything_bit_identical() {
    let mut f = block_with_boundary();
    let before = snapshot(&f);
    assert_eq!(spawn_fluid_particles(&mut f, &[]), 0, "空批次应返回 0");
    assert_eq!(before, snapshot(&f), "空批次改动了系统");
}

#[test]
fn inserts_at_fluid_prefix_and_keeps_boundary_suffix() {
    let mut f = block_with_boundary();
    let (pos0, vel0, pmass0, _, n0, nb0) = snapshot(&f);
    let bodies0: Vec<u32> = f.boundary_bodies().collect();
    let add = spawn_positions(0.425);
    let k = spawn_fluid_particles(&mut f, &add);
    assert_eq!(k, add.len());
    let (pos1, vel1, pmass1, _, n1, nb1) = snapshot(&f);
    assert_eq!(n1, n0 + k, "流体前缀应增长 k");
    assert_eq!(nb1, nb0, "边界粒子数不该变");
    assert_eq!(pos1.len(), pos0.len() + k);
    assert_eq!(&pos1[..n0], &pos0[..n0], "原流体粒子被改动了");
    assert_eq!(&pos1[n0..n0 + k], &add[..], "新粒子应按给定顺序居中");
    assert_eq!(&pos1[n0 + k..], &pos0[n0..], "边界后缀位置被改动了");
    assert_eq!(&vel1[n0 + k..], &vel0[n0..], "边界后缀速度被改动了");
    assert_eq!(&pmass1[n0 + k..], &pmass0[n0..], "边界后缀质量被改动了");
    let bodies1: Vec<u32> = f.boundary_bodies().collect();
    assert_eq!(bodies0, bodies1, "边界体清单不该变");
}

#[test]
fn new_particles_start_at_rest_with_fluid_mass() {
    let mut f = block();
    let n0 = f.len();
    let add = spawn_positions(0.425);
    spawn_fluid_particles(&mut f, &add);
    let mass = f.particle_mass();
    assert!(mass > 0.0, "单粒质量应为正");
    let (_, vel, pmass, n) = f.raw_particles();
    let (acc, dens, press) = (f.accelerations(), f.densities(), f.pressures());
    for (i, m) in pmass.iter().enumerate().take(n).skip(n0) {
        assert_eq!(*m, mass, "新粒子 {i} 的质量应等于流体单粒质量");
        assert_eq!(vel[i], Vec3::ZERO, "新粒子 {i} 应静止");
        assert_eq!(acc[i], Vec3::ZERO, "新粒子 {i} 加速度应为零");
        assert_eq!(dens[i], 0.0, "新粒子 {i} 密度应为零");
        assert_eq!(press[i], 0.0, "新粒子 {i} 压力应为零");
    }
}

#[test]
fn inserted_particles_take_part_in_density_pass() {
    // 对照组：不插入直接推进一步。
    let mut base = block();
    base.step(DT, &NoProviders);
    let dens_base = base.densities().to_vec();
    // 实验组：先插入贴顶的 4 个粒子再推进同样一步。
    let mut f = block();
    let n0 = f.len();
    let add = spawn_positions(0.425);
    spawn_fluid_particles(&mut f, &add);
    f.step(DT, &NoProviders);
    assert_eq!(f.len(), n0 + add.len(), "推进不该丢粒子");
    let dens = f.densities();
    for (i, d) in dens.iter().enumerate().skip(n0).take(add.len()) {
        assert!(*d > 0.0, "新粒子 {i} 密度为 0 ⇒ 没进密度轮");
        assert!(d.is_finite(), "新粒子 {i} 密度非有限");
    }
    let changed = (0..n0).filter(|&i| dens[i] != dens_base[i]).count();
    assert!(
        changed > 0,
        "插入的粒子没被任何原有粒子看见（原有粒子密度全部不变）⇒ 它们是死粒子"
    );
}

#[test]
fn same_sequence_gives_identical_arrays() {
    let run = || {
        let mut f = block_with_boundary();
        spawn_fluid_particles(&mut f, &spawn_positions(0.425));
        spawn_fluid_particles(&mut f, &[Vec3::new(0.0, 0.5, 0.0)]);
        f.step(DT, &NoProviders);
        let (pos, vel, pmass, dens, _, _) = snapshot(&f);
        (pos, vel, pmass, dens, f.accelerations().to_vec())
    };
    let a = run();
    let b = run();
    assert_eq!(a.0, b.0, "两次位置不同");
    assert_eq!(a.1, b.1, "两次速度不同");
    assert_eq!(a.2, b.2, "两次质量不同");
    assert_eq!(a.3, b.3, "两次密度不同");
    assert_eq!(a.4, b.4, "两次加速度不同");
}

#[test]
fn repeated_insertions_accumulate_in_order() {
    let mut f = block_with_boundary();
    let n0 = f.len();
    let a = spawn_positions(0.425);
    let b = vec![Vec3::new(0.0, 0.5, 0.0), Vec3::new(0.05, 0.5, 0.0)];
    assert_eq!(spawn_fluid_particles(&mut f, &a), a.len());
    assert_eq!(spawn_fluid_particles(&mut f, &b), b.len());
    assert_eq!(f.len(), n0 + a.len() + b.len());
    let (pos, _, _, n) = f.raw_particles();
    assert_eq!(n, n0 + a.len() + b.len());
    assert_eq!(&pos[n0..n0 + a.len()], &a[..]);
    assert_eq!(&pos[n0 + a.len()..n], &b[..]);
    assert_eq!(
        pos.len(),
        n + f.boundary_count(),
        "边界后缀必须仍在最末（流体前缀 ++ 边界后缀）"
    );
}
