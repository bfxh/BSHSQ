#![allow(dead_code)]

use vxl_phys_aero::weather::dynamics::{Atmosphere, CloudParcel, WeatherDomain};
use vxl_phys_aero::weather::rain::WarmRain;
use vxl_phys_aero::weather::{saturation_pressure_pa, MoistParcel, WaterMixing, WeatherError};
use vxl_phys_aero::{AeroConfig, AeroState};
use vxl_phys_core::Vec3;

pub type TestResult = Result<(), WeatherError>;

pub fn air(wind: [f32; 3]) -> AeroState {
    AeroState::new(AeroConfig {
        wind,
        ..AeroConfig::default()
    })
}

pub fn background() -> Result<Atmosphere, WeatherError> {
    Atmosphere::new(300.0, 100_000.0, 0.0, 0.004, 2000.0)
}

pub fn cloud(
    atmosphere: Atmosphere,
    y: f32,
    t: f32,
    water: WaterMixing,
    depth: f32,
) -> Result<CloudParcel, WeatherError> {
    let parcel = MoistParcel::new(t, atmosphere.sample(y)?.pressure_pa(), water)?;
    CloudParcel::new(Vec3::new(0.0, y, 0.0), 10.0, depth, parcel)
}

pub fn near(a: f64, b: f64, absolute: f64, relative: f64) {
    let limit = absolute + relative * b.abs();
    assert!(
        (a - b).abs() <= limit,
        "actual={a:e}, target={b:e}, limit={limit:e}"
    );
}

pub fn enthalpy64(parcel: MoistParcel) -> f64 {
    let q = parcel.water();
    let cp = 1004.0
        + 1850.0 * f64::from(q.vapor)
        + 4186.0 * (f64::from(q.cloud_liquid) + f64::from(q.rain))
        + 2106.0 * f64::from(q.cloud_ice);
    cp * (f64::from(parcel.temperature_k()) - 273.15) + 2_501_000.0 * f64::from(q.vapor)
        - 333_700.0 * f64::from(q.cloud_ice)
}

pub fn inventory(domain: &WeatherDomain) -> [f64; 3] {
    let mut total = [0.0; 3];
    for c in domain.clouds() {
        let m = f64::from(c.dry_air_kg());
        let q = c.parcel().water();
        total[0] += m;
        total[1] += m
            * (f64::from(q.vapor)
                + f64::from(q.cloud_liquid)
                + f64::from(q.cloud_ice)
                + f64::from(q.rain));
        total[2] += m * enthalpy64(c.parcel());
    }
    for r in domain.rain() {
        total[1] += f64::from(r.mass_kg());
        total[2] += f64::from(r.mass_kg()) * 4186.0 * (f64::from(r.temperature_k()) - 273.15);
    }
    total
}

pub fn closed(domain: &WeatherDomain, initial: [f64; 3]) {
    let now = inventory(domain);
    let ledger = domain.ledger();
    let public = domain.active_budget();
    near(f64::from(public.dry_air_kg), now[0], 1.0e-6, 4.0e-5);
    near(f64::from(public.water_kg), now[1], 1.0e-8, 4.0e-5);
    near(f64::from(public.enthalpy_j), now[2], 0.25, 4.0e-5);
    near(
        now[0] + f64::from(ledger.outflow_dry_air_kg),
        initial[0],
        1.0e-6,
        4.0e-5,
    );
    near(
        now[1] + f64::from(ledger.surface_water_kg) + f64::from(ledger.outflow_water_kg),
        initial[1],
        1.0e-8,
        4.0e-5,
    );
    // Cumulative f32 sums and saturation projections are not exact arithmetic.
    near(
        now[2] + f64::from(ledger.surface_enthalpy_j) + f64::from(ledger.outflow_enthalpy_j),
        initial[2] + f64::from(ledger.pressure_work_j),
        0.25,
        5.0e-5,
    );
}

pub fn snapshot(domain: &WeatherDomain) -> Vec<u32> {
    let mut bits = vec![
        domain.clouds().len() as u32,
        domain.rain().len() as u32,
        domain.ground_hits().len() as u32,
    ];
    for c in domain.clouds() {
        let p = c.position();
        let parcel = c.parcel();
        let q = parcel.water();
        bits.extend(
            [
                p.x,
                p.y,
                p.z,
                c.dry_air_kg(),
                c.depth_m(),
                c.vertical_mps(),
                parcel.temperature_k(),
                parcel.pressure_pa(),
                parcel.enthalpy(),
                q.vapor,
                q.cloud_liquid,
                q.cloud_ice,
                q.rain,
            ]
            .map(f32::to_bits),
        );
    }
    for r in domain.rain().iter().chain(domain.ground_hits()) {
        let p = r.position();
        let v = r.velocity();
        bits.extend(
            [
                p.x,
                p.y,
                p.z,
                v.x,
                v.y,
                v.z,
                r.mass_kg(),
                r.temperature_k(),
                r.enthalpy_j(),
            ]
            .map(f32::to_bits),
        );
    }
    let l = domain.ledger();
    let b = domain.active_budget();
    bits.extend(
        [
            l.surface_water_kg,
            l.surface_enthalpy_j,
            l.outflow_dry_air_kg,
            l.outflow_water_kg,
            l.outflow_enthalpy_j,
            l.pressure_work_j,
            l.settling_dissipation_j,
            l.rain_formed_kg,
            l.rain_evaporated_kg,
            b.dry_air_kg,
            b.water_kg,
            b.enthalpy_j,
        ]
        .map(f32::to_bits),
    );
    bits
}

pub fn growth_domain(microphysics: WarmRain) -> Result<WeatherDomain, WeatherError> {
    let atmosphere = Atmosphere::new(302.0, 100_000.0, 0.007, 0.003, 3500.0)?;
    let seed = cloud(
        atmosphere,
        300.0,
        303.0,
        WaterMixing {
            vapor: 0.025,
            ..WaterMixing::default()
        },
        160.0,
    )?;
    assert!(seed.parcel().sample().relative_humidity < 1.0);
    let mut domain = WeatherDomain::new(atmosphere, microphysics, 4, 4096)?;
    domain.add_cloud(seed)?;
    Ok(domain)
}

pub fn seeded_domain(capacity: usize) -> Result<WeatherDomain, WeatherError> {
    let atmosphere = background()?;
    let p = atmosphere.sample(12.0)?.pressure_pa();
    let es = saturation_pressure_pa(300.0)?;
    let q = WaterMixing {
        vapor: (287.05 / 461.5) * es / (p - es),
        cloud_liquid: 0.004,
        rain: 0.005,
        ..WaterMixing::default()
    };
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::KESSLER, 4, capacity)?;
    domain.add_cloud(cloud(atmosphere, 12.0, 300.0, q, 20.0)?)?;
    domain.step(0.25, &air([2.0, 0.0, -1.0]))?;
    domain.step(0.5, &air([2.0, 0.0, -1.0]))?;
    assert!(!domain.rain().is_empty());
    assert!(!domain.ground_hits().is_empty());
    assert!(domain.ledger().rain_formed_kg > 0.0);
    Ok(domain)
}
