mod common;
use common::{air, background, cloud, enthalpy64, near, TestResult};
use vxl_phys_aero::weather::dynamics::{Atmosphere, CloudParcel, WeatherDomain, GRAVITY};
use vxl_phys_aero::weather::rain::WarmRain;
use vxl_phys_aero::weather::{MoistParcel, WaterMixing, WeatherError};
use vxl_phys_aero::{WakeSource, WindGust};
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

#[test]
fn hydrostatic_lapse_profile_matches_f64_pressure() -> TestResult {
    let atmosphere = Atmosphere::new(302.0, 100_000.0, 0.006, 0.004, 3000.0)?;
    let gas = (287.05 + 461.5 * 0.004) / 1.004;
    let mut previous = 100_001.0;
    for y in [0.0, 100.0, 700.0, 1500.0, 3000.0] {
        let parcel = atmosphere.sample(y)?;
        let t = 302.0 - f64::from(0.006_f32) * f64::from(y);
        let p = 100_000.0 * (t / 302.0).powf(f64::from(GRAVITY) / gas / f64::from(0.006_f32));
        near(f64::from(parcel.temperature_k()), t, 3.0e-5, 0.0);
        near(f64::from(parcel.pressure_pa()), p, 0.01, 2.0e-6);
        assert!(parcel.pressure_pa() < previous);
        assert!(parcel.sample().relative_humidity < 1.0);
        assert!(parcel.temperature_k() >= 273.15);
        assert_eq!(parcel.water().vapor, 0.004);
        previous = parcel.pressure_pa();
    }
    assert_eq!(atmosphere.ceiling_m(), 3000.0);
    Ok(())
}

#[test]
fn hydrostatic_isothermal_limit_and_input_validation() -> TestResult {
    let atmosphere = background()?;
    let gas = (287.05 + 461.5 * 0.004) / 1.004;
    for y in [0.0, 500.0, 2000.0] {
        let p = 100_000.0 * (-f64::from(GRAVITY) * f64::from(y) / (gas * 300.0)).exp();
        near(
            f64::from(atmosphere.sample(y)?.pressure_pa()),
            p,
            0.01,
            2.0e-6,
        );
        assert_eq!(atmosphere.sample(y)?.temperature_k(), 300.0);
    }
    for y in [-1.0, 2001.0, f32::NAN, f32::INFINITY] {
        assert_eq!(atmosphere.sample(y), Err(WeatherError::InvalidAtmosphere));
    }
    for lapse in [-0.001, 0.013, f32::NAN] {
        assert!(Atmosphere::new(300.0, 100_000.0, lapse, 0.004, 2000.0).is_err());
    }
    assert!(Atmosphere::new(300.0, 100_000.0, 0.006, 0.02, 3000.0).is_err());
    assert!(Atmosphere::new(280.0, 100_000.0, 0.01, 0.0, 1000.0).is_err());
    assert!(Atmosphere::new(300.0, 100_000.0, 0.0, 0.0, 0.0).is_err());
    Ok(())
}

#[test]
fn dry_adiabatic_ascent_descent_and_pressure_work_match_poisson() -> TestResult {
    let start = MoistParcel::new(302.0, 100_000.0, WaterMixing::default())?;
    let (lifted, work) = start.adiabatic_to_pressure(80_000.0)?;
    let temperature = 302.0 * 0.8_f64.powf(287.05 / 1004.0);
    near(f64::from(lifted.temperature_k()), temperature, 1.0e-4, 0.0);
    near(f64::from(work), 1004.0 * (temperature - 302.0), 0.15, 0.0);
    near(
        f64::from(lifted.enthalpy() - start.enthalpy()),
        f64::from(work),
        0.02,
        0.0,
    );
    assert!(lifted.temperature_k() < start.temperature_k());
    assert!(work < 0.0);
    assert_eq!(lifted.water(), start.water());
    let (returned, descent_work) = lifted.adiabatic_to_pressure(100_000.0)?;
    assert!(descent_work > 0.0);
    assert!(returned.temperature_k() > lifted.temperature_k());
    near(f64::from(returned.temperature_k()), 302.0, 2.0e-4, 0.0);
    assert_eq!(returned.water(), start.water());
    assert_eq!(
        start.adiabatic_to_pressure(start.pressure_pa())?,
        (start, 0.0)
    );
    assert_eq!(
        start.adiabatic_to_pressure(f32::NAN),
        Err(WeatherError::PressureOutOfRange)
    );
    Ok(())
}

#[test]
fn moist_lift_releases_latent_heat_without_double_counting_work() -> TestResult {
    let start = MoistParcel::new(
        300.0,
        100_000.0,
        WaterMixing {
            vapor: 0.02,
            ..WaterMixing::default()
        },
    )?;
    let (lifted, work) = start.adiabatic_to_pressure(80_000.0)?;
    let unadjusted = 300.0 * 0.8_f64.powf((287.05 + 461.5 * 0.02) / (1004.0 + 1850.0 * 0.02));
    assert!(f64::from(lifted.temperature_k()) > unadjusted + 3.0);
    assert!(lifted.water().cloud_liquid > 0.003);
    assert!(lifted.water().vapor < start.water().vapor);
    near(
        f64::from(lifted.water().total()),
        f64::from(start.water().total()),
        4.0e-9,
        0.0,
    );
    near(
        enthalpy64(lifted) - enthalpy64(start),
        f64::from(work),
        0.2,
        0.0,
    );
    near(
        f64::from(lifted.sample().relative_humidity),
        1.0,
        6.0e-5,
        0.0,
    );
    Ok(())
}

fn buoyancy_parcels(atmosphere: Atmosphere) -> Result<[CloudParcel; 4], WeatherError> {
    let ambient = atmosphere.sample(500.0)?;
    Ok([
        cloud(atmosphere, 500.0, 300.0, ambient.water(), 100.0)?,
        cloud(atmosphere, 500.0, 303.0, ambient.water(), 100.0)?,
        cloud(atmosphere, 500.0, 297.0, ambient.water(), 100.0)?,
        cloud(
            atmosphere,
            500.0,
            300.0,
            WaterMixing {
                rain: 0.01,
                ..ambient.water()
            },
            100.0,
        )?,
    ])
}

#[test]
fn density_loading_and_temperature_control_buoyancy_and_motion() -> TestResult {
    let atmosphere = background()?;
    let [neutral, warm, cold, loaded] = buoyancy_parcels(atmosphere)?;
    assert_eq!(neutral.buoyancy(atmosphere)?, 0.0);
    near(
        f64::from(warm.buoyancy(atmosphere)?),
        f64::from(GRAVITY) * 0.01,
        2.0e-6,
        0.0,
    );
    near(
        f64::from(loaded.buoyancy(atmosphere)?),
        f64::from(GRAVITY) * (1.004 / 1.014 - 1.0),
        2.0e-6,
        0.0,
    );
    assert!(cold.buoyancy(atmosphere)? < 0.0);
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 3, 8)?;
    for c in [neutral, warm, cold] {
        domain.add_cloud(c)?;
    }
    domain.step(1.0, &air([0.0; 3]))?;
    assert_eq!(domain.clouds()[0].position().y, 500.0);
    assert!(domain.clouds()[1].position().y > 500.0 && domain.clouds()[1].vertical_mps() > 0.0);
    assert!(domain.clouds()[2].position().y < 500.0 && domain.clouds()[2].vertical_mps() < 0.0);
    Ok(())
}

fn rejects_invalid_geometry_and_phase(atmosphere: Atmosphere, p: MoistParcel) {
    for (mass, depth) in [
        (0.0, 10.0),
        (1.0, 0.0),
        (f32::NAN, 10.0),
        (1.0, f32::INFINITY),
    ] {
        assert!(CloudParcel::new(Vec3::new(0.0, 500.0, 0.0), mass, depth, p).is_err());
    }
    assert!(CloudParcel::new(Vec3::new(f32::NAN, 500.0, 0.0), 1.0, 10.0, p).is_err());
    for (t, ice) in [(273.0, 0.0), (300.0, 0.001)] {
        assert_eq!(
            cloud(
                atmosphere,
                500.0,
                t,
                WaterMixing {
                    cloud_ice: ice,
                    ..WaterMixing::default()
                },
                10.0
            ),
            Err(WeatherError::UnsupportedPhase)
        );
    }
}

fn admits_only_full_boxes_and_matching_pressure(
    atmosphere: Atmosphere,
    p: MoistParcel,
    valid: CloudParcel,
    domain: &mut WeatherDomain,
) -> TestResult {
    for y in [49.0, 1951.0] {
        assert_eq!(
            domain.add_cloud(cloud(atmosphere, y, 300.0, p.water(), 100.0)?),
            Err(WeatherError::InvalidGeometry)
        );
    }
    let bad = MoistParcel::new(300.0, p.pressure_pa() * 1.0001, p.water())?;
    assert_eq!(
        domain.add_cloud(CloudParcel::new(valid.position(), 1.0, 100.0, bad)?),
        Err(WeatherError::InvalidAtmosphere)
    );
    let allowed = MoistParcel::new(300.0, p.pressure_pa() * 1.00001, p.water())?;
    domain.add_cloud(CloudParcel::new(valid.position(), 1.0, 100.0, allowed)?)?;
    domain.add_cloud(cloud(atmosphere, 50.0, 300.0, p.water(), 100.0)?)?;
    domain.add_cloud(cloud(atmosphere, 1950.0, 300.0, p.water(), 100.0)?)?;
    assert_eq!(domain.clouds().len(), 3);
    Ok(())
}

#[test]
fn cloud_validation_preserves_state_and_requires_full_box_and_pressure_match() -> TestResult {
    let atmosphere = background()?;
    let p = atmosphere.sample(500.0)?;
    rejects_invalid_geometry_and_phase(atmosphere, p);
    let mut valid = cloud(atmosphere, 500.0, 300.0, p.water(), 100.0)?;
    valid.set_vertical_mps(3.0)?;
    assert_eq!(
        valid.set_vertical_mps(f32::NAN),
        Err(WeatherError::InvalidVelocity)
    );
    assert_eq!(valid.vertical_mps(), 3.0);
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 4, 4)?;
    admits_only_full_boxes_and_matching_pressure(atmosphere, p, valid, &mut domain)?;
    Ok(())
}

#[test]
fn spatial_wake_and_passed_gust_drive_midpoint_transport() -> TestResult {
    let atmosphere = background()?;
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 1)?;
    domain.add_cloud(cloud(
        atmosphere,
        500.0,
        300.0,
        atmosphere.sample(500.0)?.water(),
        100.0,
    )?)?;
    let mut wind = air([8.0, 0.0, 0.0]);
    wind.wakes.push(WakeSource::new(
        Vec3::new(-5.0, 500.0, 0.0),
        100.0,
        30.0,
        0.75,
    ));
    wind.set_gust(WindGust::sine(2.0, 4.0, 0.0));
    let mut changed = false;
    for tick in 0..12 {
        wind.set_sim_time(tick as f32 * 0.25);
        let start = domain.clouds()[0].position();
        let first = wind.sample(start).velocity;
        let midpoint = start + first * 0.25;
        let sampled = wind.sample(midpoint).velocity;
        assert!(sampled.x > first.x);
        changed |= (sampled.x - wind.steady_wind_at(midpoint).x).abs() > 0.5;
        let target = start + sampled * 0.5;
        domain.step(0.5, &wind)?;
        near(
            f64::from(domain.clouds()[0].position().x),
            f64::from(target.x),
            2.0e-5,
            0.0,
        );
        assert_eq!(domain.clouds()[0].position().y, 500.0);
    }
    assert!(changed);
    assert!(domain.clouds()[0].position().x < 8.0 * 6.0);
    assert_eq!(wind.absorbed, Vec3::ZERO);
    Ok(())
}

fn mechanical_energy(c: CloudParcel) -> f64 {
    enthalpy64(c.parcel())
        + (1.0 + f64::from(c.parcel().water().total()))
            * (f64::from(GRAVITY) * f64::from(c.position().y)
                + 0.5 * f64::from(c.vertical_mps()).powi(2))
}

fn dry_flight(dt: f32, ticks: usize) -> Result<(CloudParcel, f64), WeatherError> {
    let atmosphere = Atmosphere::new(300.0, 100_000.0, 0.0, 0.0, 6000.0)?;
    let mut c = cloud(atmosphere, 1200.0, 320.0, WaterMixing::default(), 200.0)?;
    c.set_vertical_mps(80.0)?;
    let energy = mechanical_energy(c);
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 1)?;
    domain.add_cloud(c)?;
    let mut drift = 0.0_f64;
    for _ in 0..ticks {
        domain.step(dt, &air([0.0; 3]))?;
        assert_eq!(domain.clouds().len(), 1);
        c = domain.clouds()[0];
        assert!((1000.0..5000.0).contains(&c.position().y));
        assert_eq!(c.parcel().water(), WaterMixing::default());
        assert_eq!(c.dry_air_kg(), 10.0);
        drift = drift.max((mechanical_energy(c) - energy).abs());
    }
    assert!(domain.rain().is_empty());
    assert_eq!(domain.ledger().outflow_dry_air_kg, 0.0);
    Ok((c, drift))
}

fn dry_reference() -> (f64, f64) {
    let g = f64::from(GRAVITY);
    let acceleration =
        |y: f64| g * (320.0 / 300.0 * (-g * (y - 1200.0) / (1004.0 * 300.0)).exp() - 1.0);
    let (mut y, mut w) = (1200.0, 80.0);
    let dt = 0.01;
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

#[test]
fn isolated_dry_flight_bounds_energy_drift_and_refines_timestep() -> TestResult {
    let (coarse, coarse_drift) = dry_flight(1.0, 32)?;
    let (fine, fine_drift) = dry_flight(0.25, 128)?;
    let (y, w) = dry_reference();
    let coarse_error = (f64::from(coarse.position().y) - y).abs();
    let fine_error = (f64::from(fine.position().y) - y).abs();
    assert!(
        coarse_drift < 2.0 && fine_drift < 2.0,
        "drift: coarse={coarse_drift}, fine={fine_drift}"
    );
    // 严格 f32 下温度项每步带约 0.004 J/kg 的舍入偏置（实测），累计漂移随步数线性增长，
    // 所以细化步长不保证漂移更小；这里钉的是每步漂移有界，轨迹精度另行按细化收敛断言。
    assert!(
        coarse_drift / 32.0 < 0.02 && fine_drift / 128.0 < 0.02,
        "per-step drift: coarse={}, fine={}",
        coarse_drift / 32.0,
        fine_drift / 128.0
    );
    assert!(
        fine_error <= 0.8 * coarse_error + 0.05,
        "position: coarse={coarse_error}, fine={fine_error}"
    );
    near(f64::from(fine.position().y), y, 0.2, 0.0);
    near(f64::from(fine.vertical_mps()), w, 0.01, 0.0);
    assert!(fine.position().y > 3500.0 && fine.vertical_mps() > 70.0);
    Ok(())
}
