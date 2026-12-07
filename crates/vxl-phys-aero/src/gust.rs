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
//! **W1.1b 接线后**（物理侧自己吃阵风）：`AeroState` 带 `gust`（模型）与 `gust_delta`
//! （本子步预算出的标量）两个运行态字段——`AeroConfig` 的字段账仍然一字未动。两条入口并存、
//! 各不叠加：显式传参的 [`AeroState::wind_at_time`]（渲染侧/判据对拍用）与吃缓存的
//! [`AeroState::wind_at`]（门面 `aero_pass` 每子步的采样路径）。
//!
//! **默认零换代**：`gust = None` 或 `WindGust::OFF` ⇒ [`AeroState::wind_at_time`] 原样返回
//! [`AeroState::steady_wind_at`]；接线后 `gust` 默认 `OFF` ⇒ [`AeroState::wind_at`] 也原样返回
//! 同一支，与接线前逐位一致。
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
    #[must_use] pub fn wind_at(&self, base: Vec3, t_s: f32) -> Vec3 { WindGust::apply_delta(base, self.speed_delta_at(t_s)) }
    /// **已算好的风速增量**调制基准风（方向严格不变，不碰 `t`）——接线用的那一半。
    ///
    /// 为什么要和 [`WindGust::wind_at`] 拆开：`speed_delta_at` 含 `sin` + 周期除法（本机实测
    /// 35 ns/次），而一次阵风在物理侧是**每子步一个标量**，面元循环里只剩乘除（≈0.3 ns）。
    /// 接线方每子步算一次 `delta`、逐面元调这一支，就不会把 `sin` 塞进面元循环
    /// （口径出处：`examples/w1_gust_cost.rs` 的读数与"接线口径（给 W1.1b 的硬约束）"）。
    ///
    /// `delta == 0`（含整条关）或基准风 ≈ 0 ⇒ **原样返回**，与调制前逐位一致。
    #[must_use] pub fn apply_delta(base: Vec3, delta: f32) -> Vec3 {
        if delta == 0.0 { return base; }
        let len = base.length();
        if len <= 1e-12 { return base; }
        base * ((len + delta).max(0.0) / len)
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
    /// 当前阵风参数（默认 [`WindGust::OFF`]）。
    #[must_use]
    pub fn gust(&self) -> WindGust {
        self.gust
    }

    /// **接上阵风参数**：只换模型，不改时序——增量在下一次 [`AeroState::set_sim_time`] 生效
    /// （门面 `aero_pass` 每子步调一次）。未步进就读取 ⇒ 拿到的是上一子步的增量（与 `set_aero`
    /// 的"快照在下一子步重写"同口径）。
    pub fn set_gust(&mut self, gust: WindGust) {
        self.gust = gust;
    }

    /// **每子步一次的预算点**：把阵风在 `t_s` 的风速增量算成标量存下来。全域只有这里碰
    /// `speed_delta_at`（⇒ 只有这里付 `sin`），风场采样一律读 [`AeroState::gust_delta`]。
    pub fn set_sim_time(&mut self, t_s: f32) {
        self.gust_delta = self.gust.speed_delta_at(t_s);
    }

    /// 本子步的风速增量（m/s，可正可负）。`gust` 关 ⇒ 精确 `0.0`。
    #[must_use]
    pub fn gust_delta(&self) -> f32 {
        self.gust_delta
    }

    /// **时变风场**（W1.1 的接线口子）：把 `steady_wind_at(x)` 那根空间风叠上时间阵风。
    ///
    /// 走的是**不含域内缓存增量**的静态采样（[`AeroState::steady_wind_at`]），所以与
    /// [`AeroState::wind_at`]（吃 `set_sim_time` 预算的那份）互不叠加、不会算两遍。
    /// `gust = None` ⇒ 直接返回 [`AeroState::steady_wind_at`]，与接线前**逐位一致**（默认档零影响）。
    /// `t_s` 是仿真**秒**（门面侧口径见 `World::sim_time`），不是"一天的小数"。
    #[must_use]
    pub fn wind_at_time(&self, x: Vec3, t_s: f32, gust: Option<WindGust>) -> Vec3 {
        match gust {
            None => self.steady_wind_at(x),
            Some(g) => g.wind_at(self.steady_wind_at(x), t_s),
        }
    }
}
