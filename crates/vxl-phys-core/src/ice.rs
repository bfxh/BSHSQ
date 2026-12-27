//! 冰面摩擦档位（W3.3；路线图 `docs/WEATHER-ROADMAP.md` §3）。
//!
//! 摩擦系数是**对**属性（冰 × 对侧材料），而引擎按 `√(μ₁·μ₂)` 组合两个体的材质
//! （[`Material::combine_friction`]）。所以本模块给两条路：
//! - [`IceTier::mu`] + [`IceTier::material`]：冰侧**逐体** μ，与引擎组合律同口径；
//! - [`body_mu_for_pair`]：反解——要让**对 μ** 恰好等于实测值，冰侧该挂多少。
//!
//! 档位值是**工程取值**（落在常见实测区间内，不是某一篇文献的复现），区间见
//! [`IceTier::mu_range`]。**不建模**：温度与滑动速度的连续依赖、融水膜动力学、表面粗糙度。
//!
//! 引擎实测缺口（如实登记，判据在 `crates/vxl-phys/tests/w33_ice_contracts.rs`）：
//! 各向同性摩擦在**单接触点**精确（`μ_eff/μ = 1.0000`），**多点接触**下四角接触点带着
//! 净和相消的扭转分量、共享预算的圆锥把它们记在账上而挤掉主轴额度（盒半底边 0.5 ⇒
//! `μ_eff/μ = 0.8675`，与 μ、迭代数、子步数无关）——与 `vxl-phys-solver/src/helpers.rs`
//! 对各向异性分支的描述同源；**本模块不修引擎**（修它会动冻结哈希）。

#![forbid(unsafe_code)]

use crate::config::FrictionModel;
use crate::material::Material;

/// 冰面档位（按表面状态离散）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IceTier {
    /// 干冷硬冰（表面温度 ≲ −15 ℃）。
    Cold,
    /// 路冰（−15 ℃ ≲ 表面温度 < 0 ℃）。
    Temperate,
    /// 融水膜冰（表面有水膜）。
    Wet,
    /// 霜/粒雪覆盖的冰。
    Frosted,
}

impl IceTier {
    /// 全部档位（判据/金样遍历用）。
    pub const ALL: [IceTier; 4] = [
        IceTier::Cold,
        IceTier::Temperate,
        IceTier::Wet,
        IceTier::Frosted,
    ];

    /// 冰侧逐体 μ（引擎几何平均口径下的冰侧贡献）。
    pub const fn mu(self) -> f32 {
        match self {
            IceTier::Cold => 0.08,
            IceTier::Temperate => 0.05,
            IceTier::Wet => 0.02,
            IceTier::Frosted => 0.20,
        }
    }

    /// 常见实测区间（`mu()` 落在区间内）。
    pub const fn mu_range(self) -> (f32, f32) {
        match self {
            IceTier::Cold => (0.05, 0.15),
            IceTier::Temperate => (0.03, 0.10),
            IceTier::Wet => (0.01, 0.05),
            IceTier::Frosted => (0.15, 0.40),
        }
    }

    /// 表面状态 → 档位。优先级：霜 > 融水/零上 > 干冷 > 路冰。
    ///
    /// `temp_c` 为 NaN 时按 `Temperate`（中档）处理——不 panic、不产出 NaN。
    pub fn from_surface_state(temp_c: f32, meltwater: bool, frost: bool) -> IceTier {
        if frost {
            IceTier::Frosted
        } else if meltwater || temp_c >= 0.0 {
            IceTier::Wet
        } else if temp_c <= -15.0 {
            IceTier::Cold
        } else {
            IceTier::Temperate
        }
    }

    /// 该档位的冰侧材质（库仑、恢复系数 0）——把档位 μ 当**冰侧逐体值**挂上去，
    /// 对 μ 由引擎按 `√(μ_冰·μ_对侧)` 组合。
    pub const fn material(self) -> Material {
        Material::new(FrictionModel::Coulomb { mu: self.mu() }, 0.0)
    }

    /// 该档位的冰侧材质，且**钉住对 μ = 档位 μ**（对侧逐体 μ = `other_mu`）——**推荐口径**：
    /// 摩擦系数是**对**属性，引擎的几何平均只是组合约定，实测值应当钉在对上。
    pub fn material_for_pair(self, other_mu: f32) -> Material {
        Material::new(
            FrictionModel::Coulomb {
                mu: body_mu_for_pair(self.mu(), other_mu),
            },
            0.0,
        )
    }
}

/// 引擎组合律（**同一真源** [`Material::combine_friction`]）：对 μ = `√(μ_冰·μ_对侧)`。
///
/// 非有限或负输入 ⇒ `0.0`（不 panic、不产出 NaN）。
pub fn pair_mu(ice_mu: f32, other_mu: f32) -> f32 {
    if !ice_mu.is_finite() || !other_mu.is_finite() || ice_mu < 0.0 || other_mu < 0.0 {
        return 0.0;
    }
    Material::combine_friction(
        &FrictionModel::Coulomb { mu: ice_mu },
        &FrictionModel::Coulomb { mu: other_mu },
    )
}

/// 反解：要让**对 μ** 恰好等于 `target`，冰侧该挂多少（`√(x·other) = target ⇒ x = target²/other`）。
///
/// `other_mu ≤ 0` 或输入非有限/负 ⇒ `0.0`（对 μ 只能是 0，不除零）。
pub fn body_mu_for_pair(target: f32, other_mu: f32) -> f32 {
    if !target.is_finite() || !other_mu.is_finite() || target < 0.0 || other_mu <= 0.0 {
        return 0.0;
    }
    (target * target) / other_mu
}

/// 临界滑出角（弧度）：`tanθ_c = μ`。`μ ≤ 0` 或非有限 ⇒ `0.0`。
///
/// ⚠️ 判据与金样的冻结链**不用**本函数（`atan` 跨平台不保证逐位）：斜面夹具直接把
/// 坡度当 `tanθ` 用，重力偏转只走 `sqrt`。
pub fn slip_angle_rad(mu: f32) -> f32 {
    if !mu.is_finite() || mu <= 0.0 {
        return 0.0;
    }
    mu.atan()
}
