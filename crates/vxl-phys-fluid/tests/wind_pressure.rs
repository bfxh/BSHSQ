//! **液面法向风压判据**（`vxl_phys_fluid::fluid_access::wind_pressure::surface_pressure`，W1.3）。
//!
//! 判据链：
//! ① **两粒子解析对拍**：两个粒子沿 `z` 排开 ⇒ 各自的外法线**恰好**是 `∓ẑ`（邻居只有一端），
//!    风沿 `+z` ⇒ `u_n = ∓U` ⇒ 净注入动量解析可算 `2·½ρ·Cp·A·U²·dt`，且**两粒都被推向 `+z`**
//!    —— 一个被压进流体、一个被吸出来，这正是 Jeffreys 遮蔽（迎风受压 / 背风受吸）；
//! ② **风速平方律逐位精确**：`U → 2U` ⇒ 注入动量**逐位** `4×`（`f32` 乘 2 的幂是精确的）；
//! ③ **只在自由表面**：密度最实的内部粒子（`ρ ≥ ρ0`）**逐位不动**；
//! ④ **反作用**：介质侧吸收量 = −流体侧净注入动量（逐位）；
//! ⑤ **关档**：默认 `Cp = 0` ⇒ 空操作、速度**逐位不变**；`U = 0` 且水静止 ⇒ 注入逐位为 0；
//! ⑥ **梯度退化**：孤立粒子（无近邻 ⇒ `|∇ρ| = 0`）⇒ 不驱动、不出 NaN；
//! ⑦ **双向账**（`air_mass > 0`）：`ΣΔp_水 + M·Δv_空气 = 0`。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()`（新文件零基线）。
use vxl_phys_core::interop::{MediumField, MediumSample, NoProviders};
use vxl_phys_core::Vec3;
use vxl_phys_fluid::fluid_access::wind_pressure::{surface_pressure, SurfacePressure};
use vxl_phys_fluid::{FluidConfig, FluidSystem};

/// 均匀空气夹具（判据里密度/风速都是显式常量，不依赖 aero crate）。
struct Air {
    v: Vec3,
    rho: f32,
    absorbed: Vec3,
    /// 动量槽的等效空气质量（0 = 运动学背景：吸收不改风速）。
    mass: f32,
}

impl MediumField for Air {
    fn sample(&self, _x: Vec3) -> MediumSample {
        let mut velocity = self.v;
        if self.mass > 0.0 {
            velocity += self.absorbed * (1.0 / self.mass);
        }
        MediumSample {
            density: self.rho,
            velocity,
            viscosity: 0.0,
            temperature: 0.0,
            occupied: 1.0,
        }
    }
    fn deposit(&mut self, _x: Vec3, momentum: Vec3, _mass: f32, _pressure_work: f32) {
        self.absorbed += momentum;
    }
}

fn sys(dims: [usize; 3], spacing: f32) -> FluidSystem {
    FluidSystem::new(FluidConfig::default(), Vec3::splat(-0.2), dims, spacing)
}

fn air(v: Vec3) -> Air {
    Air {
        v,
        rho: 1.25,
        absorbed: Vec3::ZERO,
        mass: 0.0,
    }
}

/// ① 两粒子：外法线恰好 `∓ẑ` ⇒ 注入动量解析可算；两粒同向（遮蔽机制）。
#[test]
fn two_particles_get_the_analytic_sheltering_impulse() {
    let mut f = sys([1, 1, 2], 0.05);
    f.step(1.0 / 600.0, &NoProviders); // 密度快照就绪；小 dt ⇒ 几何不散
    assert_eq!(f.len(), 2);
    let sep = (f.positions()[1] - f.positions()[0]).length();
    assert!(
        sep > 0.02,
        "两粒必须仍沿 z 排开（否则法线不再是 ∓ẑ）：sep={sep}"
    );
    f.set_velocities(&[Vec3::ZERO, Vec3::ZERO]);

    let mut a = air(Vec3::new(0.0, 0.0, 2.0));
    let cfg = SurfacePressure {
        cp: 0.8,
        surface_ratio: 0.9,
    };
    let dt = 1.0f32 / 240.0;
    let injected = surface_pressure(&mut f, &mut a, cfg, dt);

    let area = f.particle_spacing() * f.particle_spacing();
    // 每粒：`F = n̂·½ρ·Cp·A·u_n|u_n|`，`|u_n| = U` ⇒ |F| = ½ρ·Cp·A·U²，两粒同向 +z。
    let want = 2.0 * 0.5 * a.rho * cfg.cp * area * 4.0 * dt;
    let rel = ((injected.z - want) / want).abs();
    assert!(
        rel < 1e-5,
        "两粒注入动量应解析可算：rel={rel:e}（got={injected:?} want={want:e}）"
    );
    assert!(
        injected.x.abs() < 1e-6 * want && injected.y.abs() < 1e-6 * want,
        "法线沿 z ⇒ 横向注入必须为零：{injected:?}"
    );
    let v = f.velocities();
    assert!(
        v[0].z > 0.0 && v[1].z > 0.0,
        "两粒法线相反却**同向**被推（迎风压进 / 背风吸出）：v0={:?} v1={:?}",
        v[0],
        v[1]
    );
    assert_eq!(a.absorbed, -injected, "反作用等大反向（逐位）");
}

/// ② 风速平方律：`U → 2U` ⇒ 注入动量逐位 `4×`。
#[test]
fn injected_momentum_scales_with_wind_squared_bitwise() {
    let mut f = sys([8, 8, 8], 0.05);
    f.step(1.0 / 600.0, &NoProviders);
    let cfg = SurfacePressure {
        cp: 1.0,
        surface_ratio: 0.9,
    };
    let dt = 1.0f32 / 240.0;

    f.set_velocities(&vec![Vec3::ZERO; f.len()]);
    let mut a1 = air(Vec3::new(1.0, 0.0, 0.0));
    let j1 = surface_pressure(&mut f, &mut a1, cfg, dt);
    assert!(
        j1.x > 0.0,
        "用例非平凡：风沿 +x ⇒ 迎风面被压进、背风面被吸出 ⇒ 净注入 +x：{j1:?}"
    );

    f.set_velocities(&vec![Vec3::ZERO; f.len()]);
    let mut a2 = air(Vec3::new(2.0, 0.0, 0.0));
    let j2 = surface_pressure(&mut f, &mut a2, cfg, dt);

    for (k, (p, q)) in [j1.x, j1.y, j1.z]
        .iter()
        .zip([j2.x, j2.y, j2.z])
        .enumerate()
    {
        assert_eq!(
            q.to_bits(),
            (4.0 * p).to_bits(),
            "分量 {k}：U→2U 必须逐位 4×（got={q:e} want={:e}）",
            4.0 * p
        );
    }
}

/// ③ 只驱动自由表面（内部粒子逐位不动）；④ 反作用逐位反向。
#[test]
fn only_free_surface_particles_are_driven() {
    let mut f = sys([8, 8, 8], 0.05);
    f.step(1.0 / 60.0, &NoProviders);
    let surface = 0.9 * f.config().rest_density;
    let d = f.densities();
    let (mut imax, mut imin) = (0usize, 0usize);
    for i in 1..d.len() {
        if d[i] > d[imax] {
            imax = i;
        }
        if d[i] < d[imin] {
            imin = i;
        }
    }
    assert!(
        d[imax] >= surface,
        "区块内部必须被邻居补齐（否则场景无分辨力）：max ρ={}，阈值={surface}",
        d[imax]
    );
    assert!(
        d[imin] < surface,
        "角点必须是密度亏的自由表面：ρ={}，阈值={surface}",
        d[imin]
    );

    f.set_velocities(&vec![Vec3::ZERO; f.len()]);
    let mut a = air(Vec3::new(1.0, 0.0, 0.0));
    let injected = surface_pressure(
        &mut f,
        &mut a,
        SurfacePressure {
            cp: 1.0,
            surface_ratio: 0.9,
        },
        1.0 / 240.0,
    );
    assert!(
        f.velocities()[imin].length() > 0.0,
        "自由表面粒子应被风压驱动：v={:?}",
        f.velocities()[imin]
    );
    assert_eq!(
        f.velocities()[imax],
        Vec3::ZERO,
        "内部粒子（ρ ≥ ρ0）必须逐位不动"
    );
    assert_eq!(a.absorbed, -injected, "反作用等大反向（逐位）");
}

/// ⑤ 关档：`Cp = 0`（默认）空操作；`U = 0` 且水静止 ⇒ 注入逐位 0。
#[test]
fn default_is_off_and_still_air_injects_nothing() {
    let mut f = sys([8, 8, 8], 0.05);
    f.step(1.0 / 60.0, &NoProviders);
    assert_eq!(SurfacePressure::default().cp, 0.0, "默认档必须关");
    let before: Vec<Vec3> = f.velocities().to_vec();

    let mut a = air(Vec3::new(3.0, 0.0, 0.0));
    let j = surface_pressure(&mut f, &mut a, SurfacePressure::default(), 1.0 / 240.0);
    assert_eq!(j, Vec3::ZERO, "Cp = 0 ⇒ 空操作");
    assert_eq!(a.absorbed, Vec3::ZERO, "关档不许记账");
    assert_eq!(f.velocities(), &before[..], "关档速度逐位不变");

    f.set_velocities(&vec![Vec3::ZERO; f.len()]);
    let mut still = air(Vec3::ZERO);
    let j0 = surface_pressure(
        &mut f,
        &mut still,
        SurfacePressure {
            cp: 1.0,
            surface_ratio: 0.9,
        },
        1.0 / 240.0,
    );
    assert_eq!(j0, Vec3::ZERO, "无风 + 水静止 ⇒ u_n ≡ 0 ⇒ 注入逐位 0");
    assert_eq!(f.velocities(), &vec![Vec3::ZERO; f.len()][..], "水保持静止");
}

/// ⑥ 梯度退化：孤立粒子没有近邻 ⇒ `|∇ρ| = 0` ⇒ 不驱动、不出 NaN。
#[test]
fn degenerate_gradient_is_skipped() {
    let mut f = sys([1, 1, 1], 0.05);
    f.step(1.0 / 60.0, &NoProviders);
    f.set_velocities(&[Vec3::ZERO]);
    let mut a = air(Vec3::new(0.0, -5.0, 0.0));
    let j = surface_pressure(
        &mut f,
        &mut a,
        SurfacePressure {
            cp: 1.0,
            surface_ratio: 0.9,
        },
        1.0 / 240.0,
    );
    assert_eq!(j, Vec3::ZERO, "无近邻 ⇒ 没有表面朝向 ⇒ 不驱动");
    let v = f.velocities()[0];
    assert!(v.x == 0.0 && v.y == 0.0 && v.z == 0.0, "不许出 NaN：{v:?}");
}

/// ⑦ 双向账（`air_mass > 0`）：`ΣΔp_水 + M·Δv_空气 = 0`。
#[test]
fn two_way_ledger_conserves_momentum() {
    let mut f = sys([8, 8, 8], 0.05);
    f.step(1.0 / 60.0, &NoProviders);
    f.set_velocities(&vec![Vec3::ZERO; f.len()]);
    let m = f.particle_mass();
    let mut a = Air {
        v: Vec3::new(2.0, 0.0, 0.0),
        rho: 1.25,
        absorbed: Vec3::ZERO,
        mass: 8.0,
    };
    let cfg = SurfacePressure {
        cp: 1.0,
        surface_ratio: 0.9,
    };
    for _ in 0..4 {
        surface_pressure(&mut f, &mut a, cfg, 1.0 / 240.0);
    }
    let mut dp_water = Vec3::ZERO;
    for v in f.velocities() {
        dp_water += *v * m;
    }
    assert!(
        dp_water.x > 0.0,
        "用例非平凡：水确实被推走（Δp={dp_water:?}）"
    );
    let resid = (dp_water + a.absorbed).length();
    let scale = dp_water.length().max(1e-12);
    assert!(
        resid / scale < 1e-5,
        "动量账应闭合：resid/scale={:.2e}",
        resid / scale
    );
    assert!(
        a.sample(Vec3::ZERO).velocity.x < 2.0,
        "大气沿 +x 变慢（动量槽生效）"
    );
}
