//! **空间剪切风**（W1.2，`docs/WEATHER-ROADMAP.md` §1）：在 `AeroState` 之上叠
//! ① **高度线性分层**（`v(y) = base + shear·(y − y0)`）与 ② **Rankine 涡**（核内刚体
//! 旋转 `v_θ = V·r/R`、核外势涡 `v_θ = V·R/r`）。
//!
//! **默认关**：不叠任何一项 ⇒ [`ShearWind::sample`] 直接把 `base.sample(x)` 原样返回
//! ⇒ 与既有 `AeroState` 介质档**逐位一致**（与 `WindGust::OFF` 同款先例）。
//!
//! 为什么不往 `AeroState`/`AeroConfig` 加字段：那两个类型在 god 基线上是「只准减」
//! （`world_struct.rs` 的 `max_fn_lines` 基线为 0 ⇒ 连一次合法交换的预算都没有），所以
//! 剪切风做成一个**独立的 `MediumField` 组合子** —— 由消费方自己决定要不要套、套几层。
//!
//! 判据（先于实现写死；落地后逐条对拍，见 `tests/shear_wind.rs` 与
//! `examples/w12_shear_vortex.rs`）：
//! 1. 单粒子在涡场里**无阻尼**走满一个解析周期 `T = 2πr/|v_θ(r)|` ⇒ 回到出发点
//!    （闭合误差 < 1%）；半个周期落在**对径点**；半径全程不变。
//! 2. 分层剖面精确等于 `base + shear·(y − y0)`，且沿高度**单调**。
//! 3. 涡场水平散度为 0（切向流不可压）。
//! 4. 关档 ⇒ 与 `AeroState::sample` **逐位**相同（默认档零代际）。

use crate::AeroState;
use vxl_phys_core::interop::{MediumField, MediumSample};
use vxl_phys_core::Vec3;

/// 轴上（`r → 0`）切向方向未定义：半径不大于它时直接给零速度，避免 `1/r`。
const AXIS_EPS: f32 = 1.0e-6;

/// **Rankine 涡**：竖直轴、水平面内的切向速度场（`docs/WEATHER-ROADMAP.md` W1.2）。
///
/// `r ≤ R`（涡核）：`v_θ = V·r/R`（刚体旋转，角速度 `V/R` 恒定）；
/// `r > R`（核外）：`v_θ = V·R/r`（势涡，角速度随 `1/r²` 衰减）。
/// `V` 取负即顺时针；`V = 0` ⇒ 场恒零。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RankineVortex {
    center: Vec3,
    core_radius: f32,
    max_speed: f32,
}

impl RankineVortex {
    /// 参数非法（中心/核半径/最大风速含非有限值，或核半径 ≤ 0）⇒ `None`。
    /// **显式拒绝**，不静默夹到合法值。
    pub fn new(center: Vec3, core_radius: f32, max_speed: f32) -> Option<Self> {
        if !center.is_finite() || !core_radius.is_finite() || !max_speed.is_finite() {
            return None;
        }
        if core_radius <= 0.0 {
            return None;
        }
        Some(Self {
            center,
            core_radius,
            max_speed,
        })
    }

    pub fn center(&self) -> Vec3 {
        self.center
    }

    pub fn core_radius(&self) -> f32 {
        self.core_radius
    }

    pub fn max_speed(&self) -> f32 {
        self.max_speed
    }

    /// 距轴 `r` 处的切向速率（带符号；`r ≤ R` 线性、`r > R` 反比）。
    pub fn tangential_speed(&self, r: f32) -> f32 {
        if r <= self.core_radius {
            self.max_speed * (r / self.core_radius)
        } else {
            self.max_speed * (self.core_radius / r)
        }
    }

    /// 半径 `r` 处绕行一周的解析周期 `T = 2πr/|v_θ(r)|`（s）。
    /// 轴上（`r ≤ AXIS_EPS`）或零强度（`|v_θ| = 0`）⇒ 轨道未定义，返回 `None`。
    pub fn period_s(&self, r: f32) -> Option<f32> {
        if r <= AXIS_EPS {
            return None;
        }
        let speed = self.tangential_speed(r).abs();
        if !speed.is_finite() || speed <= 0.0 {
            return None;
        }
        Some(core::f32::consts::TAU * r / speed)
    }

    /// `x` 处的涡旋速度：水平切向（绕 `+y` 逆时针），**竖直分量为 0**；轴上为 0。
    pub fn velocity_at(&self, x: Vec3) -> Vec3 {
        let d = Vec3::new(x.x - self.center.x, 0.0, x.z - self.center.z);
        let r = d.length();
        if r <= AXIS_EPS {
            return Vec3::ZERO;
        }
        let tangent = Vec3::new(-d.z, 0.0, d.x) * (1.0 / r);
        tangent * self.tangential_speed(r)
    }
}

/// **空间剪切风场** = 基准 [`AeroState`]（常量风 + 阵风 + 尾流 + 动量槽）
/// + 高度线性分层 + 若干 Rankine 涡。
///
/// **默认关**：`ShearWind::new(base)` 不叠任何项 ⇒ [`is_identity`](Self::is_identity)
/// 为真 ⇒ 采样逐位等同 `base`。
#[derive(Clone, Debug)]
pub struct ShearWind {
    base: AeroState,
    shear: Vec3,
    reference_height: f32,
    vortices: Vec<RankineVortex>,
}

impl ShearWind {
    /// 关档：只包住 `base`，不叠任何空间结构。
    pub fn new(base: AeroState) -> Self {
        Self {
            base,
            shear: Vec3::ZERO,
            reference_height: 0.0,
            vortices: Vec::new(),
        }
    }

    /// 叠上线性高度分层：`v(y) = base + shear·(y − reference_height)`
    /// （`shear` 单位 m/s per m）。参数含非有限值 ⇒ `None`（显式拒绝）。
    pub fn with_shear(mut self, shear: Vec3, reference_height: f32) -> Option<Self> {
        if !shear.is_finite() || !reference_height.is_finite() {
            return None;
        }
        self.shear = shear;
        self.reference_height = reference_height;
        Some(self)
    }

    /// 叠上一个 Rankine 涡（多个涡按注册序求和）。
    pub fn with_vortex(mut self, vortex: RankineVortex) -> Self {
        self.vortices.push(vortex);
        self
    }

    pub fn base(&self) -> &AeroState {
        &self.base
    }

    pub fn shear(&self) -> Vec3 {
        self.shear
    }

    pub fn reference_height(&self) -> f32 {
        self.reference_height
    }

    pub fn vortices(&self) -> &[RankineVortex] {
        &self.vortices
    }

    /// 是否等于「什么都不叠」（关档）。真 ⇒ 采样走短路，逐位等同 `base`。
    pub fn is_identity(&self) -> bool {
        self.shear == Vec3::ZERO && self.vortices.is_empty()
    }

    /// 叠在基准风上的**空间偏移**（分层 + 涡）。不含基准风本身。
    fn offset_at(&self, x: Vec3) -> Vec3 {
        let mut offset = self.shear * (x.y - self.reference_height);
        for vortex in &self.vortices {
            offset += vortex.velocity_at(x);
        }
        offset
    }

    /// `x` 处的总风速。关档 ⇒ 逐位等于 `base.wind_at(x)`。
    pub fn velocity_at(&self, x: Vec3) -> Vec3 {
        let base = self.base.wind_at(x);
        if self.is_identity() {
            return base;
        }
        base + self.offset_at(x)
    }
}

impl MediumField for ShearWind {
    fn sample(&self, x: Vec3) -> MediumSample {
        let base = self.base.sample(x);
        if self.is_identity() || base.density <= 0.0 {
            return base;
        }
        // `base.velocity` 就是 `base.wind_at(x)` ⇒ 与 [`ShearWind::velocity_at`] 逐位同源。
        MediumSample {
            velocity: base.velocity + self.offset_at(x),
            ..base
        }
    }

    fn deposit(&mut self, _x: Vec3, momentum: Vec3, _mass: f32, _pressure_work: f32) {
        self.base.absorbed += momentum;
    }
}
