//! `world_step::wind`：**风的下发**（把同一份 `AeroConfig` 交给各受体的两条腿）。
//!
//! 为什么单开文件：`world_step/aero.rs` 在 god 门 file_lines 基线上（78 行 / 最长函数 33）
//! ⇒ 加行必须让最长函数**变短**；把两条受体腿搬出来既守住门账，也让 aero 那边只剩
//! "体元施力 + 快照"。
//!
//! - **布 × 风**：`cfg` 幂等下发到每张布（`cloth.aero.enabled` 由 `set_aero` 的语义决定）；
//! - **液 × 风**：自由表面逐粒表面驱动（`vxl_phys_fluid::fluid_access::wind::surface_drag`），
//!   反作用沉积回 [`vxl_phys_aero::AeroState`] 的 `absorbed` 审计量。
//!
//! 两条腿都**只在 `set_aero` 开着时被调用**（`aero_pass` 的 `Option` 短路）⇒ 默认档零成本。
// 显式导入（不用 `use super::*`——glob-gate：新文件零通配）。
use super::fluid_stepper::FluidSlot;

/// 布 × 风：同一份风配置下发到每张布（每子步重写同一份 ⇒ 幂等）。
///
/// `delta` = **本子步**的阵风风速增量（m/s，来自 `AeroState::gust_delta`，由 `aero_pass` 每子步
/// 预算一次）⇒ 基准风**只调幅值、不调向**。`delta == 0`（阵风关，默认）⇒ `apply_delta` 原样返回
/// ⇒ 下发的 `cfg.wind` 与接线前逐位相同（`m4_flag` 金样不动）。
/// 这里**不许**调 `speed_delta_at`：那是每子步一次的标量，不是每张布一次（`aero_face.rs` 同口径）。
pub(crate) fn config_cloths(
    cloths: &mut [vxl_phys_soft::ClothSheet],
    cfg: vxl_phys_aero::AeroConfig,
    delta: f32,
) {
    let wind = vxl_phys_core::Vec3::new(cfg.wind[0], cfg.wind[1], cfg.wind[2]);
    let g = vxl_phys_aero::WindGust::apply_delta(wind, delta);
    let gusted = [g.x, g.y, g.z];
    let cfg = vxl_phys_aero::AeroConfig {
        wind: gusted,
        ..cfg
    };
    for cloth in cloths.iter_mut() {
        cloth.aero.enabled = true;
        cloth.aero.cfg = cfg;
    }
}

/// 液 × 风：逐流体槽对**自由表面**粒子施加表面驱动（`dt` = 体子步，与面元气动同段位）。
///
/// 两条腿（同一份 `cfg` 下发）：**切向阻力** `surface_drag`（`AeroConfig::drag_coefficient`）；
/// **法向风压** `surface_pressure`（`AeroConfig::pressure_coefficient`，**默认 0 = 关**
/// ⇒ 首行短路 ⇒ 默认档逐位不变）。
///
/// 介质采样走 `AeroState` 实现的 [`vxl_phys_core::interop::MediumField`] ⇒ 阵风增量已经在
/// `wind_at` 里（`medium.rs`），这一条腿不需要额外参数。
pub(crate) fn drive_liquids(
    liquids: &mut [FluidSlot],
    medium: &mut dyn vxl_phys_core::interop::MediumField,
    cfg: vxl_phys_aero::AeroConfig,
    dt: f32,
) {
    let drag = vxl_phys_fluid::fluid_access::wind::SurfaceDrag {
        cd: cfg.drag_coefficient,
        ..Default::default()
    };
    let press = vxl_phys_fluid::fluid_access::wind_pressure::SurfacePressure {
        cp: cfg.pressure_coefficient,
        ..Default::default()
    };
    for slot in liquids.iter_mut() {
        vxl_phys_fluid::fluid_access::wind::surface_drag(&mut slot.0, medium, drag, dt);
        vxl_phys_fluid::fluid_access::wind_pressure::surface_pressure(
            &mut slot.0,
            medium,
            press,
            dt,
        );
    }
}
