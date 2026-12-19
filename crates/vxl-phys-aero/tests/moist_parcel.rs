use vxl_phys_aero::weather::{saturation_pressure_pa, MoistParcel, WaterMixing, WeatherError};

const WATER_TOL: f32 = 2.0e-9; // kg/kg dry air
const HEAT_TOL: f32 = 0.15; // J/kg dry air
const TEMP_TOL: f32 = 0.003; // K
const REFERENCE_WATER_TOL: f32 = 2.0e-8; // f32 输入/公式对实数参考值；不是水量收支容差。

fn close(got: f32, want: f32, tolerance: f32) {
    assert!(
        got.is_finite() && (got - want).abs() <= tolerance,
        "got {got:e}, want {want:e}, tolerance {tolerance:e}"
    );
}

fn water(vapor: f32, cloud_liquid: f32) -> WaterMixing {
    WaterMixing {
        vapor,
        cloud_liquid,
        ..WaterMixing::default()
    }
}

fn water_bits(w: WaterMixing) -> [u32; 4] {
    [
        w.vapor.to_bits(),
        w.cloud_liquid.to_bits(),
        w.cloud_ice.to_bits(),
        w.rain.to_bits(),
    ]
}

fn parcel_bits(parcel: MoistParcel) -> [u32; 7] {
    let w = parcel.water();
    [
        parcel.temperature_k().to_bits(),
        parcel.pressure_pa().to_bits(),
        w.vapor.to_bits(),
        w.cloud_liquid.to_bits(),
        w.cloud_ice.to_bits(),
        w.rain.to_bits(),
        parcel.enthalpy().to_bits(),
    ]
}

fn sample_bits(parcel: MoistParcel) -> [u32; 8] {
    let s = parcel.sample();
    [
        s.temperature_k.to_bits(),
        s.pressure_pa.to_bits(),
        s.dry_air_density.to_bits(),
        s.vapor_density.to_bits(),
        s.liquid_water_content.to_bits(),
        s.ice_water_content.to_bits(),
        s.rain_water_content.to_bits(),
        s.relative_humidity.to_bits(),
    ]
}

fn heat_capacity(w: WaterMixing) -> f32 {
    1004.0 + 1850.0 * w.vapor + 4186.0 * (w.cloud_liquid + w.rain) + 2106.0 * w.cloud_ice
}

fn saturation_mixing(temperature: f32, pressure: f32) -> Result<f32, WeatherError> {
    let es = saturation_pressure_pa(temperature)?;
    Ok((287.05 / 461.5) * es / (pressure - es))
}

fn conserved(before: MoistParcel, after: MoistParcel, heat: f32) {
    let a = before.water();
    let b = after.water();
    close(b.total(), a.total(), WATER_TOL);
    close(
        b.vapor + b.cloud_liquid,
        a.vapor + a.cloud_liquid,
        WATER_TOL,
    );
    let warm = a.vapor + a.cloud_liquid;
    let next = f32::from_bits(warm.to_bits() + 1);
    let representation_error = 0.5 * (f64::from(next) - f64::from(warm));
    let actual_before = f64::from(a.vapor) + f64::from(a.cloud_liquid);
    let actual_after = f64::from(b.vapor) + f64::from(b.cloud_liquid);
    assert!((actual_after - actual_before).abs() <= f64::from(WATER_TOL).max(representation_error));
    close(after.enthalpy(), before.enthalpy() + heat, HEAT_TOL);
    assert_eq!(b.cloud_ice.to_bits(), a.cloud_ice.to_bits());
    assert_eq!(b.rain.to_bits(), a.rain.to_bits());
    assert_eq!(
        after.pressure_pa().to_bits(),
        before.pressure_pa().to_bits()
    );
}

fn equilibrium(parcel: MoistParcel) -> Result<(), WeatherError> {
    assert!((233.15..=323.15).contains(&parcel.temperature_k()));
    let w = parcel.water();
    for amount in [w.vapor, w.cloud_liquid, w.cloud_ice, w.rain] {
        assert!(amount.is_finite() && amount >= 0.0);
    }
    assert!(w.total() <= 0.1);
    let qs = saturation_mixing(parcel.temperature_k(), parcel.pressure_pa())?;
    if w.cloud_liquid > 0.0 {
        close(w.vapor, qs, qs * 5.0e-5);
        close(parcel.sample().relative_humidity, 1.0, 5.0e-5);
    } else {
        assert!(w.vapor <= qs + WATER_TOL);
    }
    Ok(())
}

fn equilibrium_energy_bounds(parcel: MoistParcel) -> (f64, f64) {
    let w = parcel.water();
    let warm = f64::from(w.vapor) + f64::from(w.cloud_liquid);
    let ice = f64::from(w.cloud_ice);
    let rain = f64::from(w.rain);
    let enthalpy_at = |t: f64| {
        let low = 53.878 - 1331.22 / t - 9.44523 * t.ln() + 0.014025 * t;
        let e = (54.842763 - 6763.22 / t - 4.21 * t.ln()
            + 0.000367 * t
            + (0.0415 * (t - 218.8)).tanh() * low)
            .exp();
        let vapor = warm.min((287.05 / 461.5) * e / (f64::from(parcel.pressure_pa()) - e));
        let capacity = 1004.0 + 1850.0 * vapor + 4186.0 * (warm - vapor + rain) + 2106.0 * ice;
        capacity * (t - 273.15) + 2_501_000.0 * vapor - 333_700.0 * ice
    };
    (enthalpy_at(233.15), enthalpy_at(323.15))
}

fn fixed_point(mut parcel: MoistParcel) -> Result<(), WeatherError> {
    let state = parcel_bits(parcel);
    let sample = sample_bits(parcel);
    for _ in 0..64 {
        assert_eq!(parcel.equilibrate()?, 0.0);
        assert_eq!(parcel_bits(parcel), state);
        assert_eq!(sample_bits(parcel), sample);
    }
    Ok(())
}

#[test]
fn total_water_includes_each_phase() {
    assert_eq!(WaterMixing::default().total(), 0.0);
    let w = WaterMixing {
        vapor: 0.001,
        cloud_liquid: 0.002,
        cloud_ice: 0.003,
        rain: 0.004,
    };
    close(w.total(), 0.01, WATER_TOL);
}

#[test]
fn saturation_pressure_matches_independent_reference_pressures() -> Result<(), WeatherError> {
    for (temperature, pressure) in [
        (253.15, 125.504_17),
        (273.15, 611.212_7),
        (293.15, 2339.399),
    ] {
        close(
            saturation_pressure_pa(temperature)?,
            pressure,
            pressure * 5.0e-5,
        );
    }
    Ok(())
}

#[test]
fn shifted_saturation_formula_matches_original_over_supported_range() -> Result<(), WeatherError> {
    let mut previous = 0.0;
    for index in 0..=360 {
        let temperature = 233.15 + index as f32 * 0.25;
        let t = f64::from(temperature);
        let low = 53.878 - 1331.22 / t - 9.44523 * t.ln() + 0.014025 * t;
        let logarithm = 54.842763 - 6763.22 / t - 4.21 * t.ln()
            + 0.000367 * t
            + (0.0415 * (t - 218.8)).tanh() * low;
        let reference = logarithm.exp();
        let pressure = saturation_pressure_pa(temperature)?;
        assert!((f64::from(pressure) / reference - 1.0).abs() < 3.0e-6);
        assert!(pressure > previous);
        previous = pressure;
    }
    Ok(())
}

#[test]
fn saturation_pressure_checks_its_closed_temperature_range() -> Result<(), WeatherError> {
    let low = saturation_pressure_pa(233.15)?;
    let high = saturation_pressure_pa(323.15)?;
    assert!(low > 0.0 && high > low && high < 20_000.0);
    for temperature in [
        f32::from_bits(233.15_f32.to_bits() - 1),
        f32::from_bits(323.15_f32.to_bits() + 1),
        0.0,
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        assert!(saturation_pressure_pa(temperature).is_err());
    }
    Ok(())
}

#[test]
fn constructor_accepts_closed_temperature_pressure_and_water_bounds() -> Result<(), WeatherError> {
    let inventories = [
        WaterMixing::default(),
        water(0.1, 0.0),
        water(0.0, 0.1),
        WaterMixing {
            cloud_ice: 0.1,
            ..WaterMixing::default()
        },
        WaterMixing {
            rain: 0.1,
            ..WaterMixing::default()
        },
        WaterMixing {
            vapor: 0.025,
            cloud_liquid: 0.025,
            cloud_ice: 0.025,
            rain: 0.025,
        },
    ];
    for (temperature, pressure) in [
        (233.15, 20_000.0),
        (233.15, 110_000.0),
        (323.15, 20_000.0),
        (323.15, 110_000.0),
    ] {
        for w in inventories {
            let parcel = MoistParcel::new(temperature, pressure, w)?;
            assert_eq!(parcel.temperature_k().to_bits(), temperature.to_bits());
            assert_eq!(parcel.pressure_pa().to_bits(), pressure.to_bits());
            assert_eq!(water_bits(parcel.water()), water_bits(w));
        }
    }
    Ok(())
}

#[test]
fn constructor_rejects_invalid_temperature_and_pressure() {
    for temperature in [
        f32::from_bits(233.15_f32.to_bits() - 1),
        f32::from_bits(323.15_f32.to_bits() + 1),
        -1.0,
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        assert!(MoistParcel::new(temperature, 100_000.0, water(0.004, 0.0)).is_err());
    }
    for pressure in [
        f32::from_bits(20_000.0_f32.to_bits() - 1),
        f32::from_bits(110_000.0_f32.to_bits() + 1),
        0.0,
        -1.0,
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        assert!(MoistParcel::new(283.15, pressure, water(0.004, 0.0)).is_err());
    }
}

#[test]
fn constructor_rejects_invalid_individual_and_combined_water() {
    for amount in [
        -f32::from_bits(1),
        -0.001,
        f32::from_bits(0.1_f32.to_bits() + 1),
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        for w in [
            water(amount, 0.0),
            water(0.0, amount),
            WaterMixing {
                cloud_ice: amount,
                ..WaterMixing::default()
            },
            WaterMixing {
                rain: amount,
                ..WaterMixing::default()
            },
        ] {
            assert!(MoistParcel::new(283.15, 100_000.0, w).is_err());
        }
    }
    let excessive = WaterMixing {
        vapor: 0.03,
        cloud_liquid: 0.03,
        cloud_ice: 0.03,
        rain: 0.03,
    };
    assert!(MoistParcel::new(283.15, 100_000.0, excessive).is_err());
}

#[test]
fn enthalpy_contains_sensible_latent_and_inert_phase_terms() -> Result<(), WeatherError> {
    let w = WaterMixing {
        vapor: 0.01,
        cloud_liquid: 0.002,
        cloud_ice: 0.003,
        rain: 0.004,
    };
    close(
        MoistParcel::new(273.15, 100_000.0, w)?.enthalpy(),
        24_008.9,
        HEAT_TOL,
    );
    close(
        MoistParcel::new(288.15, 100_000.0, w)?.enthalpy(),
        39_817.91,
        HEAT_TOL,
    );
    for temperature in [233.15, 258.15, 323.15] {
        let parcel = MoistParcel::new(temperature, 100_000.0, w)?;
        let h = heat_capacity(w) * (temperature - 273.15) + 2_501_000.0 * w.vapor
            - 333_700.0 * w.cloud_ice;
        close(parcel.enthalpy(), h, HEAT_TOL);
    }
    Ok(())
}

#[test]
fn condensation_heats_and_matches_independent_equilibrium() -> Result<(), WeatherError> {
    let before = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0))?;
    let mut parcel = before;
    let delta = parcel.equilibrate()?;
    assert!(delta > 0.002 && parcel.temperature_k() > before.temperature_k() + 4.0);
    close(parcel.temperature_k(), 288.062_62, TEMP_TOL);
    close(parcel.water().vapor, 0.011_948_426, REFERENCE_WATER_TOL);
    close(
        parcel.water().cloud_liquid,
        0.002_051_574,
        REFERENCE_WATER_TOL,
    );
    close(delta, parcel.water().cloud_liquid, WATER_TOL);
    conserved(before, parcel, 0.0);
    equilibrium(parcel)?;
    fixed_point(parcel)
}

#[test]
fn partial_evaporation_cools_but_retains_saturated_liquid() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.01))?;
    let mut parcel = before;
    let delta = parcel.equilibrate()?;
    assert!(delta < -0.001 && parcel.temperature_k() < before.temperature_k() - 1.0);
    assert!(parcel.water().cloud_liquid > 0.001);
    assert!(parcel.water().cloud_liquid < before.water().cloud_liquid);
    assert!(parcel.water().vapor > before.water().vapor);
    close(
        delta,
        parcel.water().cloud_liquid - before.water().cloud_liquid,
        WATER_TOL,
    );
    conserved(before, parcel, 0.0);
    equilibrium(parcel)?;
    fixed_point(parcel)
}

#[test]
fn complete_evaporation_cools_and_matches_independent_equilibrium() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.003))?;
    let mut parcel = before;
    let delta = parcel.equilibrate()?;
    close(parcel.temperature_k(), 285.909_88, TEMP_TOL);
    close(parcel.water().vapor, 0.007, WATER_TOL);
    assert_eq!(parcel.water().cloud_liquid, 0.0);
    close(delta, -0.003, WATER_TOL);
    assert!(parcel.temperature_k() < before.temperature_k() - 7.0);
    assert!(parcel.sample().relative_humidity < 0.9);
    conserved(before, parcel, 0.0);
    equilibrium(parcel)?;
    fixed_point(parcel)
}

#[test]
fn supercooled_reference_retains_ice_and_rain_bitwise() -> Result<(), WeatherError> {
    let w = WaterMixing {
        vapor: 0.004,
        cloud_liquid: 0.001,
        cloud_ice: 0.002,
        rain: 0.003,
    };
    let before = MoistParcel::new(258.15, 80_000.0, w)?;
    let mut parcel = before;
    let delta = parcel.equilibrate()?;
    assert!(delta > 0.001 && parcel.temperature_k() < 273.15);
    close(parcel.temperature_k(), 262.671_42, TEMP_TOL);
    close(parcel.water().vapor, 0.002_151_748_7, REFERENCE_WATER_TOL);
    close(
        parcel.water().cloud_liquid,
        0.002_848_251_3,
        REFERENCE_WATER_TOL,
    );
    conserved(before, parcel, 0.0);
    equilibrium(parcel)?;
    fixed_point(parcel)
}

#[test]
fn supercooled_condensation_does_not_nucleate_ice_or_rain() -> Result<(), WeatherError> {
    let before = MoistParcel::new(258.15, 80_000.0, water(0.004, 0.0))?;
    let mut parcel = before;
    assert!(parcel.equilibrate()? > 0.001);
    assert!(parcel.temperature_k() > before.temperature_k());
    assert!(parcel.temperature_k() < 273.15);
    assert!(parcel.water().cloud_liquid > 0.001);
    assert_eq!(parcel.water().cloud_ice.to_bits(), 0.0_f32.to_bits());
    assert_eq!(parcel.water().rain.to_bits(), 0.0_f32.to_bits());
    conserved(before, parcel, 0.0);
    equilibrium(parcel)
}

#[test]
fn dry_and_undersaturated_clear_states_are_exact_no_ops() -> Result<(), WeatherError> {
    for w in [
        WaterMixing::default(),
        water(0.004, 0.0),
        WaterMixing {
            vapor: 0.004,
            cloud_liquid: 0.0,
            cloud_ice: 0.002,
            rain: 0.003,
        },
    ] {
        let parcel = MoistParcel::new(293.15, 100_000.0, w)?;
        assert!(parcel.sample().relative_humidity < 1.0);
        fixed_point(parcel)?;
    }
    Ok(())
}

#[test]
fn exactly_saturated_states_are_exact_no_ops_at_multiple_pressures() -> Result<(), WeatherError> {
    for (temperature, pressure) in [(253.15, 110_000.0), (273.15, 60_000.0), (293.15, 20_000.0)] {
        let qs = saturation_mixing(temperature, pressure)?;
        for liquid in [0.0, 0.002] {
            let parcel = MoistParcel::new(temperature, pressure, water(qs, liquid))?;
            close(parcel.sample().relative_humidity, 1.0, 5.0e-5);
            fixed_point(parcel)?;
        }
    }
    Ok(())
}

#[test]
fn isobaric_heat_is_explicit_and_closes_the_enthalpy_budget() -> Result<(), WeatherError> {
    let w = WaterMixing {
        vapor: 0.004,
        cloud_liquid: 0.003,
        cloud_ice: 0.002,
        rain: 0.001,
    };
    for heat in [-4000.0, 9000.0] {
        let before = MoistParcel::new(293.15, 100_000.0, w)?;
        let mut parcel = before;
        parcel.add_heat(heat)?;
        assert_eq!(water_bits(parcel.water()), water_bits(w));
        close(
            parcel.temperature_k(),
            before.temperature_k() + heat / heat_capacity(w),
            TEMP_TOL,
        );
        conserved(before, parcel, heat);
        let heated = parcel;
        parcel.equilibrate()?;
        conserved(heated, parcel, 0.0);
        conserved(before, parcel, heat);
        equilibrium(parcel)?;
    }
    Ok(())
}

#[test]
fn zero_heat_is_bitwise_no_op_without_equilibrating() -> Result<(), WeatherError> {
    let mut parcel = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0))?;
    let before = parcel_bits(parcel);
    parcel.add_heat(0.0)?;
    assert_eq!(parcel_bits(parcel), before);
    assert!(parcel.sample().relative_humidity > 1.0);
    Ok(())
}

#[test]
fn invalid_or_out_of_range_heat_is_atomic() -> Result<(), WeatherError> {
    let initial = MoistParcel::new(283.15, 90_000.0, water(0.004, 0.003))?;
    for heat in [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::MAX,
        -f32::MAX,
        1.0e6,
        -1.0e6,
    ] {
        let mut parcel = initial;
        assert!(parcel.add_heat(heat).is_err());
        assert_eq!(parcel_bits(parcel), parcel_bits(initial));
    }
    for (temperature, heat) in [(233.15, -1.0), (323.15, 1.0)] {
        let mut parcel = MoistParcel::new(temperature, 100_000.0, water(0.004, 0.001))?;
        let before = parcel_bits(parcel);
        assert!(parcel.add_heat(heat).is_err());
        assert_eq!(parcel_bits(parcel), before);
    }
    Ok(())
}

#[test]
fn out_of_range_equilibrium_is_atomic_in_both_directions() -> Result<(), WeatherError> {
    for (temperature, w) in [(233.15, water(0.0, 0.001)), (323.15, water(0.1, 0.0))] {
        let mut parcel = MoistParcel::new(temperature, 110_000.0, w)?;
        let before = parcel_bits(parcel);
        assert!(parcel.equilibrate().is_err());
        assert_eq!(parcel_bits(parcel), before);
        assert!(parcel.equilibrate().is_err());
        assert_eq!(parcel_bits(parcel), before);
    }
    Ok(())
}

#[test]
fn repeated_runs_in_the_same_binary_are_bitwise_identical() -> Result<(), WeatherError> {
    let mut a = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0))?;
    let mut b = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0))?;
    for heat in [0.0, -2000.0, 1000.0, 1000.0] {
        a.add_heat(heat)?;
        b.add_heat(heat)?;
        let da = a.equilibrate()?;
        let db = b.equilibrate()?;
        assert_eq!(da.to_bits(), db.to_bits());
        assert_eq!(parcel_bits(a), parcel_bits(b));
        assert_eq!(sample_bits(a), sample_bits(b));
        assert_eq!(
            a.liquid_optical_depth(10.0e-6, 100.0)?.to_bits(),
            b.liquid_optical_depth(10.0e-6, 100.0)?.to_bits()
        );
        fixed_point(a)?;
    }
    Ok(())
}

#[test]
fn humidity_is_vapor_pressure_ratio_not_mixing_ratio_fraction() -> Result<(), WeatherError> {
    let parcel = MoistParcel::new(313.15, 20_000.0, water(0.09, 0.0))?;
    let es = saturation_pressure_pa(parcel.temperature_k())?;
    let e = parcel.pressure_pa() * 0.09 / (287.05 / 461.5 + 0.09);
    let rh = parcel.sample().relative_humidity;
    close(rh, e / es, 2.0e-6);
    let mixing_fraction = 0.09 / saturation_mixing(313.15, 20_000.0)?;
    assert!((rh - mixing_fraction).abs() > 0.05);
    let supersaturated = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0))?;
    assert!(supersaturated.sample().relative_humidity > 1.0);
    Ok(())
}

#[test]
fn sample_separates_dry_air_vapor_liquid_ice_and_rain_density() -> Result<(), WeatherError> {
    let w = WaterMixing {
        vapor: 0.004,
        cloud_liquid: 0.001,
        cloud_ice: 0.002,
        rain: 0.003,
    };
    let parcel = MoistParcel::new(283.15, 90_000.0, w)?;
    let before = parcel_bits(parcel);
    let s = parcel.sample();
    let dry_density = 90_000.0 / ((287.05 + 461.5 * w.vapor) * 283.15);
    assert_eq!(s.temperature_k.to_bits(), parcel.temperature_k().to_bits());
    assert_eq!(s.pressure_pa.to_bits(), parcel.pressure_pa().to_bits());
    close(s.dry_air_density, dry_density, dry_density * 2.0e-6);
    close(s.vapor_density, dry_density * w.vapor, 2.0e-9);
    close(s.liquid_water_content, dry_density * w.cloud_liquid, 2.0e-9);
    close(s.ice_water_content, dry_density * w.cloud_ice, 2.0e-9);
    close(s.rain_water_content, dry_density * w.rain, 2.0e-9);
    let clear = MoistParcel::new(283.15, 90_000.0, water(w.vapor, 0.0))?.sample();
    assert_eq!(s.dry_air_density.to_bits(), clear.dry_air_density.to_bits());
    assert_eq!(s.vapor_density.to_bits(), clear.vapor_density.to_bits());
    assert_eq!(
        s.relative_humidity.to_bits(),
        clear.relative_humidity.to_bits()
    );
    assert_eq!(clear.liquid_water_content, 0.0);
    assert_eq!(clear.ice_water_content, 0.0);
    assert_eq!(clear.rain_water_content, 0.0);
    assert_eq!(parcel_bits(parcel), before);
    Ok(())
}

#[test]
fn optical_depth_has_known_units_and_scales_with_liquid_path_and_radius() -> Result<(), WeatherError>
{
    let parcel = MoistParcel::new(300.0, 287.05 * 300.0, water(0.0, 0.001))?;
    close(parcel.sample().dry_air_density, 1.0, 1.0e-6);
    close(parcel.sample().liquid_water_content, 0.001, 1.0e-9);
    let tau = parcel.liquid_optical_depth(10.0e-6, 100.0)?;
    close(tau, 15.0, 2.0e-5);
    close(
        parcel.liquid_optical_depth(10.0e-6, 200.0)?,
        2.0 * tau,
        4.0e-5,
    );
    close(
        parcel.liquid_optical_depth(5.0e-6, 100.0)?,
        2.0 * tau,
        4.0e-5,
    );
    let double_water = MoistParcel::new(300.0, 287.05 * 300.0, water(0.0, 0.002))?;
    close(
        double_water.liquid_optical_depth(10.0e-6, 100.0)?,
        2.0 * tau,
        4.0e-5,
    );
    Ok(())
}

#[test]
fn clear_or_zero_path_has_zero_liquid_optical_depth() -> Result<(), WeatherError> {
    let inert = WaterMixing {
        vapor: 0.004,
        cloud_liquid: 0.0,
        cloud_ice: 0.002,
        rain: 0.003,
    };
    let clear = MoistParcel::new(283.15, 90_000.0, inert)?;
    assert_eq!(clear.liquid_optical_depth(10.0e-6, 100.0)?, 0.0);
    let cloudy = MoistParcel::new(283.15, 90_000.0, water(0.004, 0.001))?;
    assert_eq!(cloudy.liquid_optical_depth(10.0e-6, 0.0)?, 0.0);
    assert_eq!(cloudy.liquid_optical_depth(f32::from_bits(1), 0.0)?, 0.0);
    Ok(())
}

#[test]
fn optical_depth_rejects_invalid_inputs_and_nonfinite_results_without_mutation(
) -> Result<(), WeatherError> {
    for liquid in [0.0, 0.001] {
        let parcel = MoistParcel::new(283.15, 90_000.0, water(0.004, liquid))?;
        let before = parcel_bits(parcel);
        for radius in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(parcel.liquid_optical_depth(radius, 100.0).is_err());
            assert_eq!(parcel_bits(parcel), before);
        }
        for distance in [
            -f32::from_bits(1),
            -1.0,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
        ] {
            assert!(parcel.liquid_optical_depth(10.0e-6, distance).is_err());
            assert_eq!(parcel_bits(parcel), before);
        }
    }
    let parcel = MoistParcel::new(283.15, 90_000.0, water(0.004, 0.001))?;
    let before = parcel_bits(parcel);
    for (radius, distance) in [(f32::from_bits(1), 1.0), (1.0e-6, f32::MAX)] {
        assert!(parcel.liquid_optical_depth(radius, distance).is_err());
        assert_eq!(parcel_bits(parcel), before);
    }
    Ok(())
}

#[test]
fn redistribution_at_water_limit_remains_constructible() -> Result<(), WeatherError> {
    for (temperature, pressure, vapor, liquid) in [
        (280.0, 100_000.0, 0.01, 0.09),
        (280.0, 100_000.0, 0.02, 0.08),
        (323.15, 20_000.0, 0.095, 0.005),
    ] {
        let before = MoistParcel::new(temperature, pressure, water(vapor, liquid))?;
        let mut parcel = before;
        assert!(parcel.equilibrate()?.abs() > 0.001);
        assert_eq!(
            parcel.water().total().to_bits(),
            before.water().total().to_bits()
        );
        let restored =
            MoistParcel::new(parcel.temperature_k(), parcel.pressure_pa(), parcel.water())?;
        assert_eq!(parcel_bits(restored), parcel_bits(parcel));
        conserved(before, parcel, 0.0);
        fixed_point(parcel)?;
    }
    Ok(())
}

#[test]
fn high_water_condensation_closes_enthalpy_after_f32_rounding() -> Result<(), WeatherError> {
    let before = MoistParcel::new(273.15, 100_000.0, water(0.1, 0.0))?;
    let mut parcel = before;
    assert!(parcel.equilibrate()? > 0.01);
    conserved(before, parcel, 0.0);
    equilibrium(parcel)?;
    fixed_point(parcel)
}

#[test]
fn admitted_parameter_sweep_preserves_budgets_or_fails_atomically() -> Result<(), WeatherError> {
    let inventories = [
        WaterMixing::default(),
        water(0.000_01, 0.0),
        water(0.004, 0.003),
        water(0.014, 0.0),
        WaterMixing {
            vapor: 0.004,
            cloud_liquid: 0.001,
            cloud_ice: 0.002,
            rain: 0.003,
        },
        WaterMixing {
            vapor: 0.0,
            cloud_liquid: 0.05,
            cloud_ice: 0.025,
            rain: 0.025,
        },
        water(0.1, 0.0),
        water(0.0, 0.1),
    ];
    let mut successes = 0;
    let mut failures = 0;
    let mut condensations = 0;
    let mut evaporations = 0;
    for temperature in [233.15, 243.15, 258.15, 273.15, 293.15, 313.15, 323.15] {
        for pressure in [20_000.0, 60_000.0, 80_000.0, 110_000.0] {
            for w in inventories {
                let before = MoistParcel::new(temperature, pressure, w)?;
                let mut parcel = before;
                let (low, high) = equilibrium_energy_bounds(before);
                let h = f64::from(before.enthalpy());
                let tolerance = f64::from(HEAT_TOL);
                match parcel.equilibrate() {
                    Ok(delta) => {
                        assert!(h >= low - tolerance && h <= high + tolerance);
                        conserved(before, parcel, 0.0);
                        equilibrium(parcel)?;
                        fixed_point(parcel)?;
                        let restored = MoistParcel::new(
                            parcel.temperature_k(),
                            parcel.pressure_pa(),
                            parcel.water(),
                        )?;
                        assert_eq!(parcel_bits(restored), parcel_bits(parcel));
                        close(
                            delta,
                            parcel.water().cloud_liquid - w.cloud_liquid,
                            WATER_TOL,
                        );
                        successes += 1;
                        condensations += usize::from(delta > 0.0);
                        evaporations += usize::from(delta < 0.0);
                    }
                    Err(_) => {
                        assert!(h < low + tolerance || h > high - tolerance);
                        assert_eq!(parcel_bits(parcel), parcel_bits(before));
                        failures += 1;
                    }
                }
            }
        }
    }
    assert_eq!(successes + failures, 224);
    assert!(successes > 0 && failures > 0 && condensations > 0 && evaporations > 0);
    Ok(())
}
