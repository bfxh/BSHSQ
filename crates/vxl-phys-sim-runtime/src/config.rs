//! 运行时配置：把 BSHSQ `PhysConfig` 的旋钮带到模拟器层。
//!
//! `RuntimeConfig` 只做**配置搬运**，不解释物理；真正的入口收口仍在
//! [`vxl_phys::World`] 的 `config_guard`（非法步长、迭代上限、线程上限等）。
//! 因此构造后请读 `runtime.world().config` 看**实际生效**的值，而不是只看这里。

use vxl_phys::{PhysConfig, Preset};

/// 模拟器运行时配置。
///
/// `phys.gravity` 会被 [`crate::Runtime::with_config`] 用场景重力覆盖：重力只有
/// `Scene` 一个真源，避免“场景一个重力、配置另一个重力”。
#[derive(Clone, Debug, PartialEq)]
pub struct RuntimeConfig {
    /// 底层 BSHSQ 物理配置。
    pub phys: PhysConfig,
}

impl RuntimeConfig {
    /// 使用 BSHSQ 默认物理配置（串行、2 子步、3 次速度迭代）。
    pub fn new() -> Self {
        Self {
            phys: PhysConfig::default(),
        }
    }

    /// 从 BSHSQ 的真实度预设开始配置（街机 / 平衡 / 真实 / 极致）。
    pub fn from_preset(preset: Preset) -> Self {
        Self {
            phys: PhysConfig::from_preset(preset),
        }
    }

    /// 设置 worker 线程数（含主线程）。`0` 与 `1` 都按串行处理。
    ///
    /// 实际上限由 `World::new` 的入口收口按本机并行度钳制；构造后读
    /// `runtime.world().config.threads` 获取生效值。
    pub fn with_threads(mut self, threads: usize) -> Self {
        self.phys.threads = threads.max(1);
        self
    }

    /// 设置每 60 Hz 帧的子步数（BSHSQ 合法档为 1/2/4/8/16）。
    pub fn with_substeps(mut self, substeps: u32) -> Self {
        self.phys.substeps = substeps;
        self
    }

    /// 设置每子步的速度迭代次数（BSHSQ 合法档为 1/4/8/16/32/64）。
    pub fn with_velocity_iterations(mut self, iterations: u32) -> Self {
        self.phys.velocity_iterations = iterations;
        self
    }

    /// 设置接触 speculative skin（米）。
    pub fn with_contact_skin(mut self, skin: f32) -> Self {
        self.phys.contact_skin = skin;
        self
    }

    /// 设置 CCD 触发速度阈值（m/s）；`f32::INFINITY` 表示显式关闭。
    pub fn with_ccd_speed_threshold(mut self, threshold: f32) -> Self {
        self.phys.ccd_speed_threshold = threshold;
        self
    }
}

impl Default for RuntimeConfig {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::RuntimeConfig;
    use vxl_phys::{PhysConfig, Preset};

    #[test]
    fn default_matches_phys_default() {
        assert_eq!(RuntimeConfig::default().phys, PhysConfig::default());
    }

    #[test]
    fn builder_chains_and_normalizes_threads() {
        let cfg = RuntimeConfig::from_preset(Preset::Arcade)
            .with_threads(0)
            .with_substeps(4)
            .with_velocity_iterations(8)
            .with_contact_skin(0.01)
            .with_ccd_speed_threshold(3.0);
        assert_eq!(cfg.phys.threads, 1);
        assert_eq!(cfg.phys.substeps, 4);
        assert_eq!(cfg.phys.velocity_iterations, 8);
        assert_eq!(cfg.phys.contact_skin, 0.01);
        assert_eq!(cfg.phys.ccd_speed_threshold, 3.0);
    }
}
