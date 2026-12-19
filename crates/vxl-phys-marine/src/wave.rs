//! `wave`：W4.2 深水 **Stokes 二阶规则波**（几何 + Bernoulli 压强），**零 libm 超越函数**。
//!
//! **口径（Lean 验证锚点 `D:/KF/BSHSQ-lean`；本文件与之一一对应）**：
//! - Stokes 二阶自由面（深水、沿 +x 传播、静水面 y = 0、重力 −y）：
//!   `η(θ) = A·cosθ + ½·k·A²·cos2θ`，`θ = k·x − ω·t`，`ω = √(g·k)`；
//!   斜率 `∂η/∂x = −k·A·(sinθ + (k·A)·sin2θ)`（≡ `−kA·(s + 2·ε·s·c)`，`sin2θ = 2sc`）；
//! - 压强（Bernoulli 一致，**不是**「静水-at-η」`ρg(η − y)` —— 后者与 Stokes 二阶差
//!   `−ρg·k·A²·c²`，Lean `hydrostatic_vs_stokes_surface_gap`）：
//!   `p = ρ·g·(A·E·c − ½·k·A²·E² − y)`，`E = e^{k·y}`；Lean
//!   `corrected_pressure_surface_third_order`：代到 `y = η` 上 A⁰/A¹/A² 项恒 0
//!   （首项 `A³·(3/2)c(c²−1)k²`）⇒ 自由面常压条件到二阶成立；
//! - 波陡 `ε = k·A`：判据只在 `ε ≤ 3/10` 档用（Lean 主定理
//!   `normSlope_abs_le_six_fifths`：`|s + 2εsc| ≤ 6/5` ⇒ 与线性参考 `kA` 差 < 20%；
//!   `ε = 0.3` 处最大斜率 +13.65%，`witness_three_tenths`）。
//!
//! **冻结链上无 libm 超越函数**（跨平台逐位可复现，同 W2.2/W3.3/W4.1 口径）：
//! - `sin`/`cos` = 象限归约（`|y| ≤ π/4`）+ Taylor 奇/偶多项式（只用 + − × ÷）；
//! - `e^{k·y}` = 5 次 Taylor 多项式（`|k·y| ≤ 0.3` 内相对误差 < 2e-6）。

use vxl_phys_core::{BodySet, Quat, Shape, Vec3};

/// `2/π`（f32，象限归约用）。
const FRAC_2_OVER_PI: f32 = core::f32::consts::FRAC_2_PI;
/// `π/2`（f32）。
const FRAC_PI_2: f32 = core::f32::consts::FRAC_PI_2;

/// 象限归约：`x = n·(π/2) + y`，`|y| ≤ π/4`；返回 `(y, n mod 4)`。
fn reduce_quadrant(x: f32) -> (f32, i32) {
    let u = x * FRAC_2_OVER_PI;
    let n = if u >= 0.0 {
        (u + 0.5) as i32
    } else {
        (u - 0.5) as i32
    };
    let y = x - (n as f32) * FRAC_PI_2;
    (y, n.rem_euclid(4))
}

/// `sin y` 的 Taylor 多项式（`|y| ≤ π/4`）：`y − y³/6 + y⁵/120 − y⁷/5040 + y⁹/362880 − y¹¹/39916800`。
fn sin_poly(y: f32) -> f32 {
    let y2 = y * y;
    y * (1.0
        + y2 * (-1.0 / 6.0
            + y2 * (1.0 / 120.0
                + y2 * (-1.0 / 5040.0 + y2 * (1.0 / 362880.0 + y2 * (-1.0 / 39916800.0))))))
}

/// `cos y` 的 Taylor 多项式（`|y| ≤ π/4`）：`1 − y²/2 + y⁴/24 − y⁶/720 + y⁸/40320 − y¹⁰/3628800`。
fn cos_poly(y: f32) -> f32 {
    let y2 = y * y;
    1.0 + y2
        * (-1.0 / 2.0
            + y2 * (1.0 / 24.0
                + y2 * (-1.0 / 720.0 + y2 * (1.0 / 40320.0 + y2 * (-1.0 / 3628800.0)))))
}

/// 多项式 `(sin x, cos x)`：象限归约 + Taylor。全量程误差受归约舍入限制（`|x| ≤ 50` 内 ≤ 2e-5）。
pub fn sin_cos(x: f32) -> (f32, f32) {
    let (y, q) = reduce_quadrant(x);
    let (s, c) = (sin_poly(y), cos_poly(y));
    match q {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// 5 次 Taylor 多项式 `1 + x + x²/2 + x³/6 + x⁴/24 + x⁵/120` 近似 `e^x`
/// （`|x| ≤ 0.3` 内相对误差 < 2e-6；压强采样只在 `|k·y|` 工作域内用它）。
pub fn poly_exp(x: f32) -> f32 {
    1.0 + x * (1.0 + x * (0.5 + x * (1.0 / 6.0 + x * (1.0 / 24.0 + x * (1.0 / 120.0)))))
}

/// 深水 **Stokes 二阶规则波**（沿 +x 传播，静水面 y = 0，重力沿 −y）。
#[derive(Debug, PartialEq)]
pub struct StokesWave {
    amplitude: f32,
    wave_number: f32,
    omega: f32,
    gravity: f32,
    density: f32,
}

impl StokesWave {
    /// 构造：`amplitude ≥ 0`、`wave_number > 0`、`gravity > 0`、`density > 0`，全有限；否则 `None`。
    /// 色散 `ω = √(g·k)`（`sqrt` 是 IEEE 精确舍入）。
    pub fn new(amplitude: f32, wave_number: f32, gravity: f32, density: f32) -> Option<Self> {
        let ok = amplitude.is_finite()
            && amplitude >= 0.0
            && wave_number.is_finite()
            && wave_number > 0.0
            && gravity.is_finite()
            && gravity > 0.0
            && density.is_finite()
            && density > 0.0;
        if !ok {
            return None;
        }
        Some(Self {
            amplitude,
            wave_number,
            omega: (gravity * wave_number).sqrt(),
            gravity,
            density,
        })
    }

    /// 振幅 `A`（m）。
    pub fn amplitude(&self) -> f32 {
        self.amplitude
    }

    /// 波数 `k`（1/m）。
    pub fn wave_number(&self) -> f32 {
        self.wave_number
    }

    /// 圆频率 `ω = √(g·k)`（rad/s）。
    pub fn omega(&self) -> f32 {
        self.omega
    }

    /// 重力加速度 `g`（m/s²）。
    pub fn gravity(&self) -> f32 {
        self.gravity
    }

    /// 流体密度 `ρ`（kg/m³）。
    pub fn density(&self) -> f32 {
        self.density
    }

    /// 波陡 `ε = k·A`（无量纲）。
    pub fn steepness(&self) -> f32 {
        self.wave_number * self.amplitude
    }

    /// 相位 `θ = k·x − ω·t`（rad）。
    pub fn phase(&self, x: f32, t: f32) -> f32 {
        self.wave_number * x - self.omega * t
    }

    /// 自由面 `η(x, t) = A·c + ½·k·A²·(2c² − 1)`（`cos2θ = 2c² − 1`，不必再调一次 `cos`）。
    pub fn elevation(&self, x: f32, t: f32) -> f32 {
        let theta = self.phase(x, t);
        let (_, c) = sin_cos(theta);
        let a = self.amplitude;
        a * c + 0.5 * self.wave_number * a * a * (2.0 * c * c - 1.0)
    }

    /// 自由面斜率 `∂η/∂x = −k·A·(s + 2·ε·s·c)`（`sin2θ = 2·s·c`）。
    pub fn slope(&self, x: f32, t: f32) -> f32 {
        let theta = self.phase(x, t);
        let (s, c) = sin_cos(theta);
        let eps = self.steepness();
        -self.wave_number * self.amplitude * (s + 2.0 * eps * s * c)
    }

    /// Bernoulli 一致的 Stokes 压强（Pa）：`p = ρ·g·(A·E·c − ½·k·A²·E² − y)`，`E = poly_exp(k·y)`。
    ///
    /// ⚠️ 与「静水-at-η」`ρg(η − y)` 不是一回事（差在二阶，见模块头）。自由面处 `p` 到二阶为 0。
    pub fn pressure(&self, x: f32, y: f32, t: f32) -> f32 {
        let theta = self.phase(x, t);
        let (_, c) = sin_cos(theta);
        let e = poly_exp(self.wave_number * y);
        let a = self.amplitude;
        self.density * self.gravity * (a * e * c - 0.5 * self.wave_number * a * a * e * e - y)
    }

    /// 单个盒体的波压合力与力矩（力矩臂相对 `pos`）：6 面各 `n × n` 中点求积，只计 `p > 0`
    /// 的湿区（水不抗拉）。世界系点 `w = pos + R·local`，压力 `p(w.x, w.y, t)`。
    fn box_force(&self, pos: Vec3, rot: Quat, h: [f32; 3], t: f32, n: usize) -> (Vec3, Vec3) {
        let (mut f, mut tau) = (Vec3::ZERO, Vec3::ZERO);
        let per_face = n * n;
        let nf = n as f32;
        for face in 0..6usize {
            let axis = face / 2;
            let sgn = if face % 2 == 0 { 1.0f32 } else { -1.0f32 };
            let ua = (axis + 1) % 3;
            let va = (axis + 2) % 3;
            let du = 2.0 * h[ua] / nf;
            let dv = 2.0 * h[va] / nf;
            let area = du * dv;
            let mut nl = [0.0f32; 3];
            nl[axis] = sgn;
            let normal = rot.rotate_vec3(Vec3::new(nl[0], nl[1], nl[2]));
            for s_i in 0..per_face {
                let i = (s_i / n) as f32;
                let j = (s_i % n) as f32;
                let mut lp = [0.0f32; 3];
                lp[axis] = sgn * h[axis];
                lp[ua] = -h[ua] + (i + 0.5) * du;
                lp[va] = -h[va] + (j + 0.5) * dv;
                let w = pos + rot.rotate_vec3(Vec3::new(lp[0], lp[1], lp[2]));
                let p = self.pressure(w.x, w.y, t);
                if p > 0.0 {
                    let df = normal * (-p * area);
                    f += df;
                    tau += (w - pos).cross(df);
                }
            }
        }
        (f, tau)
    }

    /// 给刚体注入**波压**（整 tick 的冲量 ÷ `h_sub`：力累加器每子步被消费并清零 ⇒ 口径同
    /// W4.1 `Tornado::apply_bodies` / W2.1 `strike_bodies`）。只支持 `Shape::Box`：6 面各
    /// `samples × samples` 中点求积、只计 `p > 0` 湿区；写 `force[k]` / `torque[k]`
    /// （力矩臂相对 `position[k]`）。非动态 / 休眠 / 非盒形 / `samples == 0` 跳过。
    /// 返回被触及的体数。
    pub fn apply_bodies(
        &self,
        bodies: &mut BodySet,
        t: f32,
        dt: f32,
        h_sub: f32,
        samples: u32,
    ) -> usize {
        if bodies.is_empty() || dt <= 0.0 || h_sub <= 0.0 || samples == 0 {
            return 0;
        }
        let scale = dt / h_sub;
        let n = samples as usize;
        let mut touched = 0usize;
        for k in 0..bodies.len() {
            if !bodies.is_dynamic(k) || !bodies.awake[k] {
                continue;
            }
            let Shape::Box { half } = bodies.shape[k] else {
                continue;
            };
            let (pos, rot) = (bodies.position[k], bodies.rot(k));
            let (f, tau) = self.box_force(pos, rot, [half.x, half.y, half.z], t, n);
            bodies.force[k] += f * scale;
            bodies.torque[k] += tau * scale;
            touched += 1;
        }
        touched
    }
}
