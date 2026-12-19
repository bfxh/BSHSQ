//! **液面法向风压**（`ROUTE.md` §4「风 × 液」那一格的第二片，W1.3）。
//!
//! 物理：任何 `MediumField`（生产路径上是 `vxl_phys_aero::AeroState` = 空气）被逐粒采样，只对
//! **自由表面**粒子施加 **Jeffreys 遮蔽风压**（法向那一半，切向阻力 `wind.rs` 给不了）
//!   `F = n̂ · ½·ρ_air·Cp·A·u_n·|u_n|`，`u_n = (v_air − vᵢ)·n̂`，`A = spacing²`
//! `n̂` = 自由表面外法线，取密度梯度反方向：`∇ρᵢ = Σ_j m_j ∇ᵢW_spiky`，`n̂ = −∇ρ/|∇ρ|`。
//!
//! **为什么这一腿是能量源而阻力不是**：小坡度展开 `n̂ ≈ (−η_x, 1)`、`u_n ≈ −U·η_x` ⇒
//! `f_y ≈ −K·η_x·|η_x|`（`K = ½ρ_air·Cp·A·U²`）；对行进波 `η_t = −c·η_x` ⇒ 做功
//! `f_y·η_t = K·c·η_x²·|η_x| ≥ 0` **恒正** —— 迎风面受压、背风面受吸，风把能量泵进波里
//! （Jeffreys 1925）。切向阻力只剪切，`f·η_t` 不定号。
//!
//! 口径与边界：
//! - 邻域遍历复用 `fluid_medium::scan::for_each_neighbor`（27 格、既定次序 ⇒ 确定性同序），
//!   `n_fluid` 传 `usize::MAX` ⇒ **把边界粒子算进梯度**：靠壁粒子因此拿到"背离壁面"的法线，
//!   不会被误判成自由表面而吃到指向壁内的假风压；
//! - `Cp ≤ 0`（**默认**） / `dt ≤ 0` / 无流体 / 网格未建 ⇒ 空操作（零成本短路）；
//! - `ρᵢ ≥ surface_ratio·ρ0` 或 `ρᵢ ≤ 0`（含 NaN = 密度快照还没算过）⇒ 不驱动（同 `wind.rs`）；
//! - `|∇ρ| = 0` 或非有限 ⇒ 该粒子**不驱动**（梯度退化处没有"表面朝向"可言）；
//! - 返回**流体侧净注入动量** `Σ F·dt`（N·s），反作用 `−F·dt` 沉积回介质（同 `wind.rs`）；
//! - 确定性：按粒子索引序、无分配、纯 f32。
use crate::fluid_medium::scan::for_each_neighbor;
use crate::FluidSystem;
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

/// 法向风压参数。
#[derive(Clone, Copy, Debug)]
pub struct SurfacePressure {
    /// 风压系数（Jeffreys 遮蔽；生产路径取自 `AeroConfig::pressure_coefficient`）。
    /// **默认 0 = 关** ⇒ 默认档逐位不变。
    pub cp: f32,
    /// **自由表面阈值**：`ρᵢ < surface_ratio·ρ0` 的粒子按自由表面驱动（同 `SurfaceDrag`）。
    pub surface_ratio: f32,
}

impl Default for SurfacePressure {
    fn default() -> Self {
        Self {
            cp: 0.0,
            surface_ratio: 0.9,
        }
    }
}

/// 自由表面外法线 `n̂ = −∇ρ/|∇ρ|`（spiky 梯度核；含边界粒子）。梯度退化 ⇒ `None`。
fn outward_normal(sys: &FluidSystem, i: usize, x: Vec3) -> Option<Vec3> {
    let kern = &sys.dom.kern;
    let mut g = Vec3::ZERO;
    for_each_neighbor(
        &sys.dom.grid,
        &sys.dom.ps.pos,
        x,
        kern.h2,
        kern.k6,
        usize::MAX,
        |j, _w| {
            if j == i {
                return;
            }
            let d = sys.dom.ps.pos[j] - x;
            let r2 = d.length_squared();
            if r2 <= 0.0 {
                return;
            }
            let r = r2.sqrt();
            let t = kern.h - r;
            // ∇ᵢW_spiky = −ks·(h−r)²·(xᵢ−xⱼ)/r = +ks·(h−r)²·d/r（d = xⱼ−xᵢ）⇒ 指向邻居（更密处）
            g += d * (sys.dom.ps.pmass[j] * kern.ks * t * t / r);
        },
    );
    let len = g.length();
    if !len.is_finite() || len <= 0.0 {
        return None;
    }
    Some(g * (-1.0 / len))
}

/// 逐粒法向风压（返回值 = 流体侧净注入动量，N·s）。
pub fn surface_pressure(
    sys: &mut FluidSystem,
    medium: &mut dyn MediumField,
    cfg: SurfacePressure,
    dt: f32,
) -> Vec3 {
    let n = sys.n_fluid;
    if cfg.cp <= 0.0 || dt <= 0.0 || n == 0 || sys.dom.grid.nz == 0 {
        return Vec3::ZERO;
    }
    let area = sys.particle_spacing() * sys.particle_spacing();
    let surface = cfg.surface_ratio * sys.cfg.rest_density;
    let mut injected = Vec3::ZERO;
    for i in 0..n {
        // 自由表面 = **密度亏超过阈值**；`ρ ≤ 0`（含 NaN）= 还没算过密度 ⇒ 不驱动。
        let rho = sys.dom.ps.dens[i];
        if rho.is_nan() || rho <= 0.0 || rho >= surface {
            continue;
        }
        let m = sys.dom.ps.pmass[i];
        if m.is_nan() || m <= 0.0 {
            continue;
        }
        let x = sys.dom.ps.pos[i];
        let Some(nrm) = outward_normal(sys, i, x) else {
            continue;
        };
        let s = medium.sample(x);
        if s.density <= 0.0 || s.occupied <= 0.0 {
            continue;
        }
        let un = (s.velocity - sys.dom.ps.vel[i]).dot(nrm);
        if un == 0.0 {
            continue;
        }
        let dp = nrm * (0.5 * s.density * cfg.cp * area * un * un.abs() * dt);
        sys.dom.ps.vel[i] += dp * (1.0 / m);
        injected += dp;
        medium.deposit(x, -dp, 0.0, 0.0);
    }
    injected
}
