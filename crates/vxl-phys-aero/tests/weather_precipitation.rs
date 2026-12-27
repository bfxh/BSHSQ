mod common;
use common::{
    air, background, closed, cloud, growth_domain, inventory, near, seeded_domain, snapshot,
    TestResult,
};
use std::sync::atomic::{AtomicUsize, Ordering};
use vxl_phys_aero::weather::dynamics::{Atmosphere, CloudParcel, WeatherDomain, WeatherLedger};
use vxl_phys_aero::weather::rain::{terminal_speed, WarmRain};
use vxl_phys_aero::weather::{WaterMixing, WeatherError};
use vxl_phys_aero::{AeroState, WindGust};
use vxl_phys_core::interop::{MediumField, MediumSample};
use vxl_phys_core::Vec3;

#[test]
fn clear_moist_updraft_grows_cloud_rain_packets_and_surface_water() -> TestResult {
    let mut domain = growth_domain(WarmRain::KESSLER)?;
    let initial = inventory(&domain);
    let mut max_cloud = 0.0_f32;
    let mut max_height = 300.0_f32;
    let mut rising_rain = false;
    let mut airborne = false;
    let mut ground = false;
    for _ in 0..1600 {
        domain.step(0.5, &air([2.0, 0.0, -0.5]))?;
        for c in domain.clouds() {
            max_cloud = max_cloud.max(c.parcel().water().cloud_liquid);
            max_height = max_height.max(c.position().y);
            rising_rain |= c.vertical_mps() > 1.0 && c.parcel().water().rain > 0.0;
        }
        airborne |= !domain.rain().is_empty();
        ground |= !domain.ground_hits().is_empty();
        closed(&domain, initial);
    }
    assert!(max_cloud > 0.001 && max_height > 1000.0);
    assert!(rising_rain && airborne && ground);
    let ledger = domain.ledger();
    assert!(ledger.rain_formed_kg > 0.001);
    assert!(ledger.surface_water_kg > 0.0001);
    assert!(ledger.outflow_dry_air_kg > 0.0 && ledger.outflow_water_kg > 0.0);
    assert!(ledger.settling_dissipation_j > 0.0 && ledger.pressure_work_j < 0.0);
    Ok(())
}

#[test]
fn off_disables_conversion_but_not_lift_condensation_or_advection() -> TestResult {
    let mut domain = growth_domain(WarmRain::OFF)?;
    let mut max_liquid = 0.0_f32;
    let mut moved = false;
    for _ in 0..240 {
        domain.step(0.5, &air([2.0, 0.0, 0.0]))?;
        for c in domain.clouds() {
            max_liquid = max_liquid.max(c.parcel().water().cloud_liquid);
            moved |= c.position().x > 20.0 && c.position().y > 600.0;
        }
        assert!(domain.rain().is_empty());
    }
    assert!(max_liquid > 0.001 && moved);
    assert_eq!(domain.ledger().rain_formed_kg, 0.0);
    assert_eq!(domain.ledger().rain_evaporated_kg, 0.0);
    Ok(())
}

#[test]
fn finite_box_flux_uses_si_terminal_speed_and_releases_at_bottom_face() -> TestResult {
    let atmosphere = background()?;
    let q = WaterMixing {
        rain: 0.005,
        ..WaterMixing::default()
    };
    let mut seed = cloud(atmosphere, 100.0, 301.5, q, 20.0)?;
    seed.set_vertical_mps(3.0)?;
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 16)?;
    domain.add_cloud(seed)?;
    let initial = inventory(&domain);
    let wind = air([2.0, 0.0, -1.0]);
    domain.step(0.25, &wind)?;
    assert_eq!(domain.rain().len(), 1);
    let source = domain.clouds()[0];
    let packet = domain.rain()[0];
    let rho = f64::from(source.parcel().sample().dry_air_density);
    let vt = 36.34 * (0.001 * rho * f64::from(q.rain)).powf(0.1364) * (1.16 / rho).sqrt();
    let transfer = 10.0 * f64::from(q.rain) * vt * 0.25 / 20.0;
    near(f64::from(packet.mass_kg()), transfer, 1.0e-8, 3.0e-6);
    near(
        f64::from(source.parcel().water().rain),
        f64::from(q.rain) - transfer / 10.0,
        2.0e-9,
        0.0,
    );
    assert_eq!(
        packet.position(),
        source.position() - Vec3::new(0.0, 10.0, 0.0)
    );
    assert_eq!(packet.temperature_k(), source.parcel().temperature_k());
    near(
        f64::from(packet.velocity().y),
        f64::from(source.vertical_mps()) - vt,
        2.0e-5,
        0.0,
    );
    near(
        f64::from(packet.enthalpy_j()),
        f64::from(packet.mass_kg()) * 4186.0 * (f64::from(packet.temperature_k()) - 273.15),
        0.001,
        2.0e-6,
    );
    let ambient_rho = f64::from(
        atmosphere
            .sample(packet.position().y)?
            .sample()
            .dry_air_density,
    );
    let next_vt = vt * (rho / ambient_rho).sqrt();
    domain.step(0.25, &wind)?;
    let advanced = domain.rain()[0];
    near(
        f64::from(advanced.position().y),
        f64::from(packet.position().y) - next_vt * 0.25,
        3.0e-5,
        0.0,
    );
    near(
        f64::from(advanced.position().x),
        f64::from(packet.position().x) + 0.5,
        1.0e-6,
        0.0,
    );
    near(f64::from(advanced.velocity().y), -next_vt, 2.0e-5, 0.0);
    assert_eq!(advanced.mass_kg().to_bits(), packet.mass_kg().to_bits());
    assert_eq!(
        advanced.temperature_k().to_bits(),
        packet.temperature_k().to_bits()
    );
    assert_eq!(domain.ledger().rain_formed_kg, 0.0);
    assert_eq!(domain.ledger().rain_evaporated_kg, 0.0);
    closed(&domain, initial);
    Ok(())
}

#[test]
fn ground_trajectory_uses_fractional_flight_and_cumulative_ledger() -> TestResult {
    let atmosphere = background()?;
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 8)?;
    domain.add_cloud(cloud(
        atmosphere,
        12.0,
        301.5,
        WaterMixing {
            rain: 0.005,
            ..WaterMixing::default()
        },
        20.0,
    )?)?;
    let initial = inventory(&domain);
    let wind = air([2.0, 0.0, -1.0]);
    domain.step(0.25, &wind)?;
    let packet = domain.rain()[0];
    let source = domain.clouds()[0];
    let speed = source.vertical_mps() - packet.velocity().y;
    let rho = source.parcel().sample().dry_air_density;
    let ambient = atmosphere
        .sample(packet.position().y)?
        .sample()
        .dry_air_density;
    let elapsed = packet.position().y / (speed * (rho / ambient).sqrt());
    assert!(elapsed > 0.0 && elapsed < 0.5);
    let step = domain.step(0.5, &wind)?;
    assert_eq!(domain.ground_hits().len(), 1);
    let hit = domain.ground_hits()[0];
    assert_eq!(hit.position().y, 0.0);
    near(
        f64::from(hit.position().x),
        f64::from(packet.position().x + 2.0 * elapsed),
        2.0e-5,
        0.0,
    );
    near(
        f64::from(hit.position().z),
        f64::from(packet.position().z - elapsed),
        2.0e-5,
        0.0,
    );
    assert_eq!(hit.mass_kg(), packet.mass_kg());
    assert_eq!(hit.enthalpy_j(), packet.enthalpy_j());
    assert_eq!(step.surface_water_kg, hit.mass_kg());
    assert_eq!(domain.ledger().outflow_dry_air_kg, 0.0);
    let surface = domain.ledger().surface_water_kg;
    domain.step(0.001, &wind)?;
    assert!(domain.ground_hits().is_empty());
    assert_eq!(domain.ledger().surface_water_kg, surface);
    closed(&domain, initial);
    Ok(())
}

#[test]
fn in_cloud_rain_evaporation_cools_and_closes_water_and_enthalpy() -> TestResult {
    let atmosphere = background()?;
    let seed = cloud(
        atmosphere,
        500.0,
        301.5,
        WaterMixing {
            rain: 0.005,
            ..WaterMixing::default()
        },
        100.0,
    )?;
    let mut on = WeatherDomain::new(atmosphere, WarmRain::KESSLER, 1, 8)?;
    let mut off = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 8)?;
    on.add_cloud(seed)?;
    off.add_cloud(seed)?;
    let initial = inventory(&on);
    on.step(0.5, &air([0.0; 3]))?;
    off.step(0.5, &air([0.0; 3]))?;
    assert!(on.ledger().rain_evaporated_kg > 0.0);
    assert!(on.clouds()[0].parcel().water().vapor > 0.0);
    assert!(on.clouds()[0].parcel().temperature_k() < off.clouds()[0].parcel().temperature_k());
    assert_eq!(on.ledger().rain_formed_kg, 0.0);
    closed(&on, initial);
    closed(&off, initial);
    Ok(())
}

#[test]
fn gas_box_exit_is_outflow_not_precipitation_at_either_boundary() -> TestResult {
    let atmosphere = background()?;
    for (height, speed) in [(51.0, -4.0), (1949.0, 4.0)] {
        let mut seed = cloud(
            atmosphere,
            height,
            300.0,
            atmosphere.sample(height)?.water(),
            100.0,
        )?;
        seed.set_vertical_mps(speed)?;
        let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 1)?;
        domain.add_cloud(seed)?;
        let initial = inventory(&domain);
        let step = domain.step(0.5, &air([0.0; 3]))?;
        assert!(
            domain.clouds().is_empty()
                && domain.rain().is_empty()
                && domain.ground_hits().is_empty()
        );
        assert_eq!(step.outflow_dry_air_kg, 10.0);
        assert!(step.outflow_water_kg > 0.0 && step.outflow_enthalpy_j > 0.0);
        assert_eq!(step.surface_water_kg, 0.0);
        assert_eq!(step.surface_enthalpy_j, 0.0);
        assert!(step.pressure_work_j * speed < 0.0);
        closed(&domain, initial);
    }
    Ok(())
}

#[test]
fn lofted_free_rain_leaves_ceiling_as_water_only_outflow() -> TestResult {
    let atmosphere = Atmosphere::new(300.0, 100_000.0, 0.0, 0.0, 100.0)?;
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 8)?;
    domain.add_cloud(cloud(
        atmosphere,
        50.0,
        301.5,
        WaterMixing {
            rain: 0.005,
            ..WaterMixing::default()
        },
        80.0,
    )?)?;
    let initial = inventory(&domain);
    domain.step(0.25, &air([0.0; 3]))?;
    assert_eq!(domain.rain().len(), 1);
    domain.step(0.5, &air([0.0, 30.0, 0.0]))?;
    assert!(domain.clouds().is_empty());
    assert_eq!(domain.rain().len(), 1);
    let packet = domain.rain()[0];
    let step = domain.step(1.0, &air([1.0, 100.0, 0.0]))?;
    assert_eq!(step.outflow_water_kg, packet.mass_kg());
    assert_eq!(step.outflow_enthalpy_j, packet.enthalpy_j());
    assert_eq!(step.outflow_dry_air_kg, 0.0);
    assert_eq!(step.surface_water_kg, 0.0);
    assert!(domain.rain().is_empty() && domain.ground_hits().is_empty());
    closed(&domain, initial);
    Ok(())
}

#[test]
fn zero_and_invalid_steps_preserve_every_visible_bit_including_hits() -> TestResult {
    let mut domain = seeded_domain(16)?;
    let before = snapshot(&domain);
    let invalid_wind = air([f32::NAN, 0.0, 0.0]);
    assert_eq!(domain.step(0.0, &invalid_wind)?, WeatherLedger::default());
    assert_eq!(snapshot(&domain), before);
    for dt in [-0.1, 1.0001, f32::NAN, f32::INFINITY] {
        assert_eq!(
            domain.step(dt, &air([0.0; 3])),
            Err(WeatherError::InvalidTimeStep)
        );
        assert_eq!(snapshot(&domain), before);
    }
    Ok(())
}

struct LateBadWind {
    base: AeroState,
    good_samples: AtomicUsize,
}

impl MediumField for LateBadWind {
    fn sample(&self, position: Vec3) -> MediumSample {
        let mut sample = self.base.sample(position);
        if position.x > 50.0 {
            sample.velocity.z = f32::NAN;
        } else {
            self.good_samples.fetch_add(1, Ordering::Relaxed);
        }
        sample
    }
    fn deposit(&mut self, p: Vec3, momentum: Vec3, mass: f32, work: f32) {
        self.base.deposit(p, momentum, mass, work);
    }
}

#[test]
fn late_nan_wind_rolls_back_packets_clouds_hits_and_counters() -> TestResult {
    let mut domain = seeded_domain(16)?;
    let mut control = seeded_domain(16)?;
    let atmosphere = background()?;
    let second = CloudParcel::new(
        Vec3::new(100.0, 500.0, 0.0),
        2.0,
        100.0,
        atmosphere.sample(500.0)?,
    )?;
    domain.add_cloud(second)?;
    control.add_cloud(second)?;
    let before = snapshot(&domain);
    let bad = LateBadWind {
        base: air([2.0, 0.0, -1.0]),
        good_samples: AtomicUsize::new(0),
    };
    assert_eq!(domain.step(0.25, &bad), Err(WeatherError::InvalidVelocity));
    assert!(bad.good_samples.load(Ordering::Relaxed) >= 4);
    assert_eq!(snapshot(&domain), before);
    domain.step(0.25, &bad.base)?;
    control.step(0.25, &bad.base)?;
    assert_eq!(snapshot(&domain), snapshot(&control));
    Ok(())
}

#[test]
fn capacity_exhaustion_is_atomic_and_never_discards_rain() -> TestResult {
    let atmosphere = background()?;
    for (clouds, rain) in [(0, 1), (1, 0), (4097, 1), (1, 65_537)] {
        assert!(matches!(
            WeatherDomain::new(atmosphere, WarmRain::OFF, clouds, rain),
            Err(WeatherError::CapacityExceeded)
        ));
    }
    let _maximum = WeatherDomain::new(atmosphere, WarmRain::OFF, 4096, 65_536)?;
    let mut one = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 1)?;
    let seed = cloud(
        atmosphere,
        500.0,
        300.0,
        atmosphere.sample(500.0)?.water(),
        100.0,
    )?;
    one.add_cloud(seed)?;
    let before_add = snapshot(&one);
    assert_eq!(one.add_cloud(seed), Err(WeatherError::CapacityExceeded));
    assert_eq!(snapshot(&one), before_add);
    let mut domain = seeded_domain(1)?;
    let before = snapshot(&domain);
    assert_eq!(
        domain.step(0.25, &air([2.0, 0.0, -1.0])),
        Err(WeatherError::CapacityExceeded)
    );
    assert_eq!(snapshot(&domain), before);
    let surface = domain.ledger().surface_water_kg;
    domain.step(1.0, &air([2.0, 0.0, -1.0]))?;
    assert!(domain.ledger().surface_water_kg > surface);
    assert_eq!(domain.rain().len(), 1);
    Ok(())
}

#[test]
fn transport_and_rain_courant_fail_without_clamping_then_allow_smaller_steps() -> TestResult {
    let atmosphere = background()?;
    let mut fast = cloud(
        atmosphere,
        500.0,
        300.0,
        atmosphere.sample(500.0)?.water(),
        1.0,
    )?;
    fast.set_vertical_mps(2.0)?;
    let wet = cloud(
        atmosphere,
        500.0,
        301.5,
        WaterMixing {
            rain: 0.005,
            ..WaterMixing::default()
        },
        0.5,
    )?;
    assert!(terminal_speed(wet.parcel().sample().dry_air_density, 0.005)? / wet.depth_m() > 1.0);
    for seed in [fast, wet] {
        let mut domain = WeatherDomain::new(atmosphere, WarmRain::OFF, 1, 4)?;
        domain.add_cloud(seed)?;
        let before = snapshot(&domain);
        assert_eq!(
            domain.step(1.0, &air([0.0; 3])),
            Err(WeatherError::UnstableStep)
        );
        assert_eq!(snapshot(&domain), before);
        domain.step(0.01, &air([0.0; 3]))?;
        assert_ne!(snapshot(&domain), before);
        assert_eq!(domain.clouds().len(), 1);
    }
    Ok(())
}

#[test]
fn complete_sequence_replays_bitwise_with_gusts_rain_hits_and_failed_steps() -> TestResult {
    let mut a = growth_domain(WarmRain::KESSLER)?;
    let mut b = growth_domain(WarmRain::KESSLER)?;
    let mut wind = air([2.0, 0.0, -0.5]);
    wind.set_gust(WindGust::pink(0.7, 1.0, 4, 0x5eed));
    let mut saw_hits = false;
    let mut saw_packets = false;
    for tick in 0..1600 {
        wind.set_sim_time(tick as f32 * 0.5);
        assert_eq!(a.step(0.5, &wind)?, b.step(0.5, &wind)?);
        assert_eq!(snapshot(&a), snapshot(&b));
        saw_hits |= !a.ground_hits().is_empty();
        saw_packets |= !a.rain().is_empty();
        if tick % 97 == 0 {
            let before = snapshot(&a);
            assert_eq!(a.step(-1.0, &wind), Err(WeatherError::InvalidTimeStep));
            assert_eq!(b.step(-1.0, &wind), Err(WeatherError::InvalidTimeStep));
            assert_eq!(a.step(0.0, &wind)?, WeatherLedger::default());
            assert_eq!(snapshot(&a), before);
            assert_eq!(snapshot(&a), snapshot(&b));
        }
    }
    assert!(saw_hits && saw_packets);
    assert!(a.ledger().rain_formed_kg > 0.0 && a.ledger().outflow_dry_air_kg > 0.0);
    Ok(())
}
