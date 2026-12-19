use vxl_phys_aero::weather::{MoistParcel, WaterMixing, WeatherError};

const HEAT_TOL: f32 = 0.15; // J/kg dry air
const WATER_TOL: f32 = 2.0e-9; // kg/kg dry air
const RADIUS_M: f32 = 10.0e-6;
const PATH_M: f32 = 100.0;

fn report(label: &str, parcel: MoistParcel) -> Result<(), WeatherError> {
    let sample = parcel.sample();
    let tau = parcel.liquid_optical_depth(RADIUS_M, PATH_M)?;
    let direct = (-tau).exp();
    assert!((0.0..=1.0).contains(&direct));
    println!(
        "{label}: T={:.5} K p={:.0} Pa RH={:.6} LWC={:.8} kg/m^3 tau={tau:.6} direct={direct:.8e}",
        sample.temperature_k,
        sample.pressure_pa,
        sample.relative_humidity,
        sample.liquid_water_content,
    );
    Ok(())
}

fn apply_heat_and_equilibrate(
    label: &str,
    parcel: &mut MoistParcel,
    heat: f32,
) -> Result<f32, WeatherError> {
    let before = *parcel;
    parcel.add_heat(heat)?;
    let explicit_temperature = parcel.temperature_k();
    assert_eq!(parcel.water(), before.water());
    assert_eq!(
        parcel.pressure_pa().to_bits(),
        before.pressure_pa().to_bits()
    );
    assert!((parcel.enthalpy() - before.enthalpy() - heat).abs() <= HEAT_TOL);
    let heated_enthalpy = parcel.enthalpy();
    let delta = parcel.equilibrate()?;
    let water_error = parcel.water().total() - before.water().total();
    let heat_error = parcel.enthalpy() - before.enthalpy() - heat;
    assert!(water_error.abs() <= WATER_TOL);
    assert!(heat_error.abs() <= HEAT_TOL);
    assert!((parcel.enthalpy() - heated_enthalpy).abs() <= HEAT_TOL);
    assert_eq!(
        parcel.pressure_pa().to_bits(),
        before.pressure_pa().to_bits()
    );
    assert_eq!(
        parcel.water().cloud_ice.to_bits(),
        before.water().cloud_ice.to_bits()
    );
    assert_eq!(parcel.water().rain.to_bits(), before.water().rain.to_bits());
    assert!(
        (delta - (parcel.water().cloud_liquid - before.water().cloud_liquid)).abs() <= WATER_TOL
    );
    println!(
        "{label}: heat={heat:+.1} J/kg_dry T_before_equilibrium={explicit_temperature:.5} K \
         delta_liquid={delta:+.8} kg/kg_dry water_error={water_error:+.3e} heat_error={heat_error:+.3e}"
    );
    report(label, *parcel)?;
    Ok(delta)
}

fn cost(initial: MoistParcel, enabled: bool) -> Result<(), WeatherError> {
    let start = std::time::Instant::now();
    for _ in 0..10_000 {
        let mut parcel = std::hint::black_box(initial);
        if enabled {
            std::hint::black_box(parcel.equilibrate()?);
        }
        std::hint::black_box(parcel);
    }
    let ms = start.elapsed().as_secs_f64() * 1000.0;
    println!(
        "cost: enabled={enabled} parcels=10000 ms={ms:.3} ns_per_parcel={:.1}",
        ms * 100.0
    );
    Ok(())
}

fn main() -> Result<(), WeatherError> {
    let mut parcel = MoistParcel::new(
        293.15,
        90_000.0,
        WaterMixing {
            vapor: 0.012,
            ..WaterMixing::default()
        },
    )?;
    let initial = parcel;
    println!("Single isobaric parcel; no transport, ice nucleation, or rain conversion.");
    println!("Liquid droplet radius={RADIUS_M:e} m, path={PATH_M:.1} m.");
    println!("direct=exp(-tau) is unscattered direct transmittance, not cloud color.");
    assert!(parcel.sample().relative_humidity < 1.0);
    assert_eq!(parcel.equilibrate()?, 0.0);
    report("initial clear", parcel)?;

    let condensed = apply_heat_and_equilibrate("cooled cloud", &mut parcel, -12_000.0)?;
    assert!(condensed > 0.001);
    assert!(parcel.temperature_k() < initial.temperature_k());
    assert!(parcel.sample().liquid_water_content > 0.0);
    assert!((parcel.sample().relative_humidity - 1.0).abs() <= 5.0e-5);
    assert!(parcel.liquid_optical_depth(RADIUS_M, PATH_M)? > 0.0);
    let cold_temperature = parcel.temperature_k();

    let evaporated = apply_heat_and_equilibrate("warmed clear", &mut parcel, 12_000.0)?;
    assert!(evaporated < -0.001);
    assert!(parcel.temperature_k() > cold_temperature);
    assert_eq!(parcel.water().cloud_liquid, 0.0);
    assert_eq!(parcel.liquid_optical_depth(RADIUS_M, PATH_M)?, 0.0);
    assert!(parcel.sample().relative_humidity < 1.0);
    assert!((parcel.water().total() - initial.water().total()).abs() <= WATER_TOL);
    assert!((parcel.enthalpy() - initial.enthalpy()).abs() <= HEAT_TOL);
    assert!((parcel.temperature_k() - initial.temperature_k()).abs() <= 0.003);
    println!("Cooling/warming cycle: water and prescribed-heat budgets satisfied.");
    let mut cooled = initial;
    cooled.add_heat(-12_000.0)?;
    cost(cooled, false)?;
    cost(cooled, true)?;
    Ok(())
}
