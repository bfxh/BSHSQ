//! **时变风（阵风）** —— 天气线 W1.1（`docs/WEATHER-ROADMAP.md` §1「风场」第一项）。
//!
//! 把 `AeroConfig::wind` 那根**常量**风推广成 `f(t)`：均匀风 + 正弦阵风 + 1/f 噪声。
//! 三条硬口径（同文件 §0）：**默认关**、**确定性**、**判据先于实现**。
//!
//! **模型**：只调制**幅值**，不改风向（改向是 W1.2 空间剪切的事）——
//! `speed(t) = |base| + sine_amp·sin(2π t / period + phase) + pink_amp·pink(t)`，
//! `wind(t) = base · speed(t)/|base|`。`pink` 是逐倍频叠加的一维值噪声：octave `k`
//! 的格点间距 ×2、权重 ×½ ⇒ 幅度谱 ∝ 1/f（功率谱 ∝ 1/f²）。每格的随机数由 `seed`
//! 的整数散列取 u24 ⇒ 同一 `(seed, t)` 必得同一个数，双端可复算（无 RNG 状态）。
//!
//! **为什么不给 `AeroConfig` 加字段**：`AeroConfig` 在 god 基线里是"字段数只准减"，
//! 且既有测试用**逐字段字面量**构造它。阵风是**每帧可换的时变输入**而不是常量配置，
//! 所以走调用点显式传入的 `Option<WindGust>`（`None = 关`），与 `wakes` 空表同款语义。
//!
//! **默认零换代**：`gust = None` 或 `WindGust::OFF` ⇒ [`AeroState::wind_at_time`] 原样返回
//! [`AeroState::wind_at`]，与接线前逐位一致。
use crate::AeroState;
use vxl_phys_core::Vec3;

/// 阵风参数。**全 0 = 关**（[`WindGust::OFF`]）。
#[derive(Clone, Copy, Debug)]
pub struct WindGust {
    /// 正弦阵风幅值（m/s，叠在基准风速上，可为负）。`0` = 这一项关。
    pub sine_amp: f32,
    /// 正弦周期（s）。`<= 0` 视为这一项关（不引入除零）。
    pub period_s: f32,
    /// 正弦相位（rad）。
    pub phase: f32,
    /// 1/f 噪声幅值（m/s）。`0` = 这一项关。
    pub pink_amp: f32,
    /// 噪声倍频数（有效上限 8；`0` = 关）。
    pub octaves: u32,
    /// 最低频 octave 的格点间距（s）。`<= 0` 视为关。
    pub base_cell_s: f32,
    /// 噪声种子。同种子同序列；换种子换一片阵风，不改统计特性。
    pub seed: u32,
}

#[rustfmt::skip]
impl WindGust {
    /// 全关：`speed_delta_at` 恒等于 `0.0`，`wind_at` 原样返回基准风。
    pub const OFF: Self = Self { sine_amp: 0.0, period_s: 0.0, phase: 0.0, pink_amp: 0.0, octaves: 0, base_cell_s: 0.0, seed: 0 };
    /// 纯正弦阵风（判据要的是**可解析对拍**的包络，所以金样走这一支）。
    #[must_use] pub fn sine(amp: f32, period_s: f32, phase: f32) -> Self { Self { sine_amp: amp, period_s, phase, ..Self::OFF } }
    /// 纯 1/f 噪声阵风（确定性由 `seed` 钉死）。
    #[must_use] pub fn pink(amp: f32, cell_s: f32, octaves: u32, seed: u32) -> Self { Self { pink_amp: amp, base_cell_s: cell_s, octaves: octaves.min(8), seed, ..Self::OFF } }
    /// 整条关（正弦与噪声都关）。
    #[must_use] pub const fn off(&self) -> bool { self.sine_amp == 0.0 && self.pink_amp == 0.0 }
    /// 风速增量（m/s，可正可负）。`off()` ⇒ 精确 `0.0`。
    #[must_use] pub fn speed_delta_at(&self, t_s: f32) -> f32 {
        if self.off() { return 0.0; }
        let mut d = 0.0f32;
        if self.sine_amp != 0.0 && self.period_s > 0.0 {
            d += self.sine_amp * (core::f32::consts::TAU * t_s / self.period_s + self.phase).sin();
        }
        if self.pink_amp != 0.0 && self.octaves > 0 && self.base_cell_s > 0.0 {
            d += self.pink_amp * pink(t_s / self.base_cell_s, self.octaves, self.seed);
        }
        d
    }
    /// 沿基准风方向调制，**方向严格不变**。`off()` 或基准风 ≈ 0 ⇒ 原样返回（逐位）。
    #[must_use] pub fn wind_at(&self, base: Vec3, t_s: f32) -> Vec3 {
        if self.off() { return base; }
        let len = base.length();
        if len <= 1e-12 { return base; }
        base * ((len + self.speed_delta_at(t_s)).max(0.0) / len)
    }
}

/// 整数散列 → `[0, 1)`（u24 尾数，口径同 `vxl-phys-acoustics` 的 LCG 取数）。
#[inline]
fn hash1(i: i32, seed: u32) -> f32 {
    let mut x = (i as u32).wrapping_mul(0x9E37_79B9) ^ seed;
    x ^= x >> 16;
    x = x.wrapping_mul(0x7FEB_352D);
    x ^= x >> 15;
    (x >> 8) as f32 / 16_777_216.0
}

/// 一维值噪声（smoothstep 插值），返回 `[-1, 1]`。
#[inline]
fn lattice(u: f32, seed: u32) -> f32 {
    let i = u.floor();
    let f = u - i;
    let s = f * f * (3.0 - 2.0 * f);
    let k = i as i32;
    (hash1(k, seed) + (hash1(k + 1, seed) - hash1(k, seed)) * s) * 2.0 - 1.0
}

/// **1/f 噪声**：octave `k` 频率减半、权重减半；按权重和归一 ⇒ 落在 `[-1, 1]` 附近。
fn pink(u: f32, octaves: u32, seed: u32) -> f32 {
    let mut sum = 0.0f32;
    let mut norm = 0.0f32;
    let mut k = 0u32;
    while k < octaves {
        let w = 0.5f32.powi(k as i32);
        sum += w * lattice(u / (1u32 << k) as f32, seed ^ k.wrapping_mul(0x85EB_CA6B));
        norm += w;
        k += 1;
    }
    if norm > 0.0 {
        sum / norm
    } else {
        0.0
    }
}

impl AeroState {
    /// **时变风场**（W1.1 的接线口子）：把 `wind_at(x)` 那根空间风叠上时间阵风。
    ///
    /// `gust = None` ⇒ 直接返回 [`AeroState::wind_at`]，与接线前**逐位一致**（默认档零影响）。
    /// `t_s` 是仿真**秒**（与 `World::tick` 同源的连续量），不是"一天的小数"。
    #[must_use]
    pub fn wind_at_time(&self, x: Vec3, t_s: f32, gust: Option<WindGust>) -> Vec3 {
        match gust {
            None => self.wind_at(x),
            Some(g) => g.wind_at(self.wind_at(x), t_s),
        }
    }
}
