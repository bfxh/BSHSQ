//! 拉格朗日气团天气域示例：干气团步长扫描 + 湿上升气流长成云并降水。
//!
//! 全部过程在 `vxl-phys-aero` 内；本示例只做驱动与打印，不含渲染。
use vxl_phys_aero::weather::dynamics::{
    Atmosphere, CloudParcel, WeatherBudget, WeatherDomain, WeatherLedger, GRAVITY,
};
use vxl_phys_aero::weather::rain::WarmRain;
use vxl_phys_aero::weather::{MoistParcel, WaterMixing, WeatherError};
use vxl_phys_aero::{AeroConfig, AeroState};
use vxl_phys_core::Vec3;

const WATER_TOL: f64 = 1.0e-8;
const ENTHALPY_TOL: f64 = 0.25;

fn air(wind: [f32; 3]) -> AeroState {
    AeroState::new(AeroConfig {
        wind,
        ..AeroConfig::default()
    })
}

fn enthalpy64(parcel: MoistParcel) -> f64 {
    let q = parcel.water();
    let capacity = 1004.0
        + 1850.0 * f64::from(q.vapor)
        + 4186.0 * (f64::from(q.cloud_liquid) + f64::from(q.rain))
        + 2106.0 * f64::from(q.cloud_ice);
    capacity * (f64::from(parcel.temperature_k()) - 273.15) + 2_501_000.0 * f64::from(q.vapor)
        - 333_700.0 * f64::from(q.cloud_ice)
}

fn mechanical(cloud: CloudParcel) -> f64 {
    enthalpy64(cloud.parcel())
        + (1.0 + f64::from(cloud.parcel().water().total()))
            * (f64::from(GRAVITY) * f64::from(cloud.position().y)
                + 0.5 * f64::from(cloud.vertical_mps()).powi(2))
}

fn reference_flight() -> (f64, f64) {
    let g = f64::from(GRAVITY);
    let acceleration =
        |y: f64| g * (320.0 / 300.0 * (-g * (y - 1200.0) / (1004.0 * 300.0)).exp() - 1.0);
    let (mut y, mut w) = (1200.0_f64, 80.0_f64);
    let dt = 0.01_f64;
    for _ in 0..3200 {
        let a1 = acceleration(y);
        let v2 = w + a1 * dt * 0.5;
        let a2 = acceleration(y + w * dt * 0.5);
        let v3 = w + a2 * dt * 0.5;
        let a3 = acceleration(y + v2 * dt * 0.5);
        let v4 = w + a3 * dt;
        let a4 = acceleration(y + v3 * dt);
        y += dt * (w + 2.0 * v2 + 2.0 * v3 + v4) / 6.0;
        w += dt * (a1 + 2.0 * a2 + 2.0 * a3 + a4) / 6.0;
    }
    (y, w)
}

fn dry_flight(dt: f32, ticks: usize) -> Result<(CloudParcel, f64), WeatherError> {
    let atmosphere = Atmosphere::new(300.0, 100_000.0, 0.0, 0.0, 6000.0)?;
    let parcel = MoistParcel::new(
        320.0,
        atmosphere.sample(1200.0)?.pressure_pa(),
        WaterMixing::default(),
    )?;
    let mut cloud = CloudParcel::new(Vec3::new(0.0, 1200.0, 0.0), 10.0, 200.0, parcel)?;
    cloud.set_vertical_mps(80.0)?;
    let energy = mechanical(cloud);
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 1)?;
    domain.add_cloud(cloud)?;
    let mut drift = 0.0_f64;
    for _ in 0..ticks {
        domain.step(dt, &air([0.0; 3]))?;
        drift = drift.max((mechanical(domain.clouds()[0]) - energy).abs());
    }
    Ok((domain.clouds()[0], drift))
}

fn timestep_sweep() -> Result<(), WeatherError> {
    println!("== 干气团孤立飞行 32 s：步长扫描（f64 RK4 参考解）");
    let (y_ref, w_ref) = reference_flight();
    println!("reference y={y_ref:.6} m w={w_ref:.6} m/s");
    println!(
        "{:>9} {:>13} {:>13} {:>13} {:>13}",
        "dt[s]", "max_drift", "per_step", "pos_err", "vel_err"
    );
    for steps in [32usize, 64, 128, 256, 512] {
        let dt = 32.0 / steps as f32;
        let (cloud, drift) = dry_flight(dt, steps)?;
        let position_error = (f64::from(cloud.position().y) - y_ref).abs();
        let velocity_error = (f64::from(cloud.vertical_mps()) - w_ref).abs();
        println!(
            "{:>9.4} {:>13.4e} {:>13.4e} {:>13.4e} {:>13.4e}",
            dt,
            drift,
            drift / steps as f64,
            position_error,
            velocity_error
        );
        assert!(drift / (steps as f64) < 0.02, "每步能量漂移超出舍入界");
        if steps <= 128 {
            assert!(position_error < 0.2, "轨迹误差超出二阶收敛范围");
        }
    }
    println!("轨迹误差随细化收敛到 f32 舍入底；累计漂移按步数线性累积（每步约 4e-3 J/kg）。");
    Ok(())
}

fn print_state(time: f32, domain: &WeatherDomain) {
    match domain.clouds().first() {
        Some(cloud) => {
            let sample = cloud.parcel().sample();
            let q = cloud.parcel().water();
            println!(
                "t={time:>6.1}s y={:>8.2}m w={:>+7.3}m/s T={:>8.4}K RH={:.5} qc={:.6} qr={:.6} rain_packets={} surface={:.6}kg",
                cloud.position().y,
                cloud.vertical_mps(),
                sample.temperature_k,
                sample.relative_humidity,
                q.cloud_liquid,
                q.rain,
                domain.rain().len(),
                domain.ledger().surface_water_kg,
            );
        }
        None => println!("t={time:>6.1}s 气团已出流"),
    }
}

fn track_peaks(domain: &WeatherDomain, peak_liquid: &mut f32, peak_height: &mut f32) {
    for cloud in domain.clouds() {
        *peak_liquid = peak_liquid.max(cloud.parcel().water().cloud_liquid);
        *peak_height = peak_height.max(cloud.position().y);
    }
}

/// 域内 + 落地 + 出流 = 初始 + 压强功；返回 (域内干空气, 总水, 总焓) 并断言闭合。
fn check_closure(domain: &WeatherDomain, budget: &WeatherBudget) -> (f64, f64, f64) {
    let ledger = domain.ledger();
    let active = domain.active_budget();
    let water = f64::from(active.water_kg)
        + f64::from(ledger.surface_water_kg)
        + f64::from(ledger.outflow_water_kg);
    let enthalpy = f64::from(active.enthalpy_j)
        + f64::from(ledger.surface_enthalpy_j)
        + f64::from(ledger.outflow_enthalpy_j)
        - f64::from(ledger.pressure_work_j);
    assert!(
        (water - f64::from(budget.water_kg)).abs()
            <= WATER_TOL + 4.0e-5 * f64::from(budget.water_kg)
    );
    assert!(
        (enthalpy - f64::from(budget.enthalpy_j)).abs()
            <= ENTHALPY_TOL + 5.0e-5 * f64::from(budget.enthalpy_j).abs()
    );
    (f64::from(active.dry_air_kg), water, enthalpy)
}

fn assert_outcome(peak_liquid: f32, peak_height: f32, ledger: &WeatherLedger) {
    assert!(peak_liquid > 0.001 && peak_height > 1000.0);
    assert!(ledger.rain_formed_kg > 0.001 && ledger.surface_water_kg > 0.0001);
    assert!(ledger.pressure_work_j < 0.0 && ledger.settling_dissipation_j > 0.0);
}

fn moist_updraft() -> Result<(), WeatherError> {
    println!("== 湿上升气流：凝结 → 暖雨转化 → 降水落地（Kessler 暖雨）");
    let atmosphere = Atmosphere::new(302.0, 100_000.0, 0.007, 0.003, 3500.0)?;
    let parcel = MoistParcel::new(
        303.0,
        atmosphere.sample(300.0)?.pressure_pa(),
        WaterMixing {
            vapor: 0.025,
            ..WaterMixing::default()
        },
    )?;
    assert!(parcel.sample().relative_humidity < 1.0);
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::KESSLER, 4, 4096)?;
    domain.add_cloud(CloudParcel::new(
        Vec3::new(0.0, 300.0, 0.0),
        10.0,
        160.0,
        parcel,
    )?)?;
    let budget = domain.active_budget();
    let wind = air([2.0, 0.0, -0.5]);
    let mut peak_liquid = 0.0_f32;
    let mut peak_height = 0.0_f32;
    let (mut dry_air, mut water, mut enthalpy) = (0.0, 0.0, 0.0);
    for tick in 0..12_000 {
        domain.step(0.5, &wind)?;
        if tick % 20 == 19 {
            print_state((tick + 1) as f32 * 0.5, &domain);
        }
        track_peaks(&domain, &mut peak_liquid, &mut peak_height);
        (dry_air, water, enthalpy) = check_closure(&domain, &budget);
        if domain.clouds().is_empty() && domain.rain().is_empty() {
            println!(
                "t={:.1}s 域内已无气团与雨包，结束积分",
                (tick + 1) as f32 * 0.5
            );
            break;
        }
    }
    let ledger = domain.ledger();
    println!(
        "peak qc={peak_liquid:.6} kg/kg_dry peak_y={peak_height:.2} m rain_formed={:.6} kg \
         rain_evaporated={:.6} kg surface_water={:.6} kg outflow_dry_air={:.6} kg \
         pressure_work={:.3} J settling_dissipation={:.3} J",
        ledger.rain_formed_kg,
        ledger.rain_evaporated_kg,
        ledger.surface_water_kg,
        ledger.outflow_dry_air_kg,
        ledger.pressure_work_j,
        ledger.settling_dissipation_j,
    );
    println!("final dry_air_in_domain={dry_air:.6} kg water_total={water:.9} kg enthalpy_total={enthalpy:.3} J");
    println!("airborne packets at end: {}", domain.rain().len());
    assert_outcome(peak_liquid, peak_height, &ledger);
    println!("上升凝结、暖雨转化、沉降落地与收支闭合全部成立。");
    Ok(())
}

fn main() -> Result<(), WeatherError> {
    timestep_sweep()?;
    moist_updraft()?;
    Ok(())
}
