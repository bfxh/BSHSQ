use vxl_phys_aero::weather::rain::{terminal_speed, RainChange, WarmRain};
use vxl_phys_aero::weather::{MoistParcel, WaterMixing, WeatherError};

fn water(vapor: f32, cloud_liquid: f32, rain: f32) -> WaterMixing {
    WaterMixing {
        vapor,
        cloud_liquid,
        rain,
        cloud_ice: 0.0,
    }
}

fn close(got: f64, want: f64, tolerance: f64) {
    assert!(
        got.is_finite() && (got - want).abs() <= tolerance,
        "got {got:e}, want {want:e}, tolerance {tolerance:e}"
    );
}

fn ulp(value: f32) -> f64 {
    let magnitude = value.abs();
    f64::from(f32::from_bits(magnitude.to_bits() + 1)) - f64::from(magnitude)
}

fn bits(parcel: MoistParcel) -> [u32; 7] {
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

// Independent original Murphy-Koop expression, rather than the production
// recentered f32 formula. All reference arithmetic below is f64.
fn saturation(t: f64, p: f64) -> f64 {
    let low = 53.878 - 1331.22 / t - 9.44523 * t.ln() + 0.014025 * t;
    let e = (54.842763 - 6763.22 / t - 4.21 * t.ln()
        + 0.000367 * t
        + (0.0415 * (t - 218.8)).tanh() * low)
        .exp();
    (287.05 / 461.5) * e / (p - e)
}

fn saturated(t: f32, p: f32, cloud: f32, rain: f32) -> Result<MoistParcel, WeatherError> {
    let vapor = saturation(f64::from(t), f64::from(p)) as f32;
    MoistParcel::new(t, p, water(vapor, cloud, rain))
}

fn capacity(w: WaterMixing) -> f64 {
    1004.0
        + 1850.0 * f64::from(w.vapor)
        + 4186.0 * (f64::from(w.cloud_liquid) + f64::from(w.rain))
        + 2106.0 * f64::from(w.cloud_ice)
}

fn enthalpy(parcel: MoistParcel) -> f64 {
    let w = parcel.water();
    capacity(w) * (f64::from(parcel.temperature_k()) - 273.15) + 2_501_000.0 * f64::from(w.vapor)
        - 333_700.0 * f64::from(w.cloud_ice)
}

fn total(w: WaterMixing) -> f64 {
    f64::from(w.vapor) + f64::from(w.cloud_liquid) + f64::from(w.cloud_ice) + f64::from(w.rain)
}

fn conserved(before: MoistParcel, after: MoistParcel) {
    let a = before.water();
    let b = after.water();
    // Three possible rounded pair redistributions: vapor/cloud, cloud/rain,
    // then vapor/rain. Compare actual constituent sums, not f32 total().
    let mass_bound = 2.0
        * (ulp(a.vapor + a.cloud_liquid) + ulp(a.cloud_liquid + a.rain) + ulp(b.vapor + b.rain));
    close(total(b), total(a), mass_bound);
    let heat_bound = capacity(a) * ulp(before.temperature_k())
        + capacity(b) * ulp(after.temperature_k())
        + 2.0 * (ulp(before.enthalpy()) + ulp(after.enthalpy()))
        + 2_501_000.0 * (ulp(a.vapor) + ulp(b.vapor));
    close(enthalpy(after), enthalpy(before), heat_bound);
    assert_eq!(
        before.pressure_pa().to_bits(),
        after.pressure_pa().to_bits()
    );
    assert_eq!(a.cloud_ice.to_bits(), b.cloud_ice.to_bits());
    for q in [b.vapor, b.cloud_liquid, b.cloud_ice, b.rain] {
        assert!(q.is_finite() && q >= 0.0);
    }
    assert!(b.total() <= 0.1);
}

fn evaporation_rate(t: f64, p: f64, vapor: f64, rain: f64) -> f64 {
    let rho = p / ((287.05 + 461.5 * vapor) * t) * 0.001;
    let qs = saturation(t, p);
    let ventilation = 1.6 + 124.9 * (rho * rain).powf(0.2046);
    let deficit = (1.0 - vapor / qs).max(0.0);
    deficit * ventilation * (rho * rain).powf(0.525) / (rho * (5.4e5 + 2.55e6 / (0.01 * p * qs)))
}

fn evaporation_only() -> WarmRain {
    WarmRain {
        evaporation: true,
        ..WarmRain::OFF
    }
}

#[test]
fn presets_and_default_drive_real_conversion() -> Result<(), WeatherError> {
    assert_eq!(WarmRain::default(), WarmRain::KESSLER);
    assert_eq!(WarmRain::KESSLER.autoconversion_rate, 0.001);
    assert_eq!(WarmRain::KESSLER.cloud_threshold, 0.001);
    assert_eq!(WarmRain::KESSLER.accretion_rate, 2.2);
    const { assert!(WarmRain::KESSLER.evaporation) };
    assert_eq!(WarmRain::OFF.autoconversion_rate, 0.0);
    assert_eq!(WarmRain::OFF.accretion_rate, 0.0);
    assert_eq!(WarmRain::OFF.cloud_threshold, 0.001);
    const { assert!(!WarmRain::OFF.evaporation) };
    let before = saturated(293.15, 100_000.0, 0.003, 0.0)?;
    let (after, change) = WarmRain::default().step(before, 1.0)?;
    assert!(change.formed > 0.0 && after.water().rain > 0.0);
    assert_eq!(change.evaporated, 0.0);
    conserved(before, after);
    Ok(())
}

#[test]
fn threshold_does_not_form_rain_at_or_below_it() -> Result<(), WeatherError> {
    for cloud in [0.0, 0.0005, 0.001] {
        let before = saturated(293.15, 100_000.0, cloud, 0.0)?;
        let (after, change) = WarmRain::KESSLER.step(before, 1.0)?;
        assert_eq!(change, RainChange::default());
        assert_eq!(bits(after), bits(before));
    }
    Ok(())
}

#[test]
fn autoconversion_matches_independent_explicit_rate() -> Result<(), WeatherError> {
    let before = saturated(293.15, 100_000.0, 0.004, 0.0)?;
    let model = WarmRain {
        evaporation: false,
        ..WarmRain::KESSLER
    };
    let (after, change) = model.step(before, 0.25)?;
    let expected = f64::from(model.autoconversion_rate)
        * (f64::from(before.water().cloud_liquid) - f64::from(model.cloud_threshold))
        * 0.25;
    assert!(expected > 7.0e-7 && change.formed > 0.0);
    close(
        f64::from(change.formed),
        expected,
        ulp(before.water().cloud_liquid),
    );
    close(
        f64::from(after.water().rain),
        expected,
        ulp(before.water().cloud_liquid),
    );
    assert_eq!(change.evaporated, 0.0);
    conserved(before, after);
    Ok(())
}

#[test]
fn existing_rain_enhances_accretion_even_below_threshold() -> Result<(), WeatherError> {
    let model = WarmRain {
        autoconversion_rate: 0.0,
        evaporation: false,
        ..WarmRain::KESSLER
    };
    let clear_rain = saturated(293.15, 100_000.0, 0.0005, 0.0)?;
    assert_eq!(model.step(clear_rain, 1.0)?.1.formed, 0.0);
    let before = saturated(293.15, 100_000.0, 0.0005, 0.005)?;
    let (after, change) = model.step(before, 1.0)?;
    let expected = f64::from(model.accretion_rate)
        * f64::from(before.water().cloud_liquid)
        * f64::from(before.water().rain).powf(0.875);
    assert!(change.formed > 1.0e-5);
    close(
        f64::from(change.formed),
        expected,
        2.0 * ulp(before.water().cloud_liquid),
    );
    assert!(after.water().rain > before.water().rain);
    conserved(before, after);
    Ok(())
}

#[test]
fn explicit_conversion_is_limited_by_cloud_donor() -> Result<(), WeatherError> {
    let model = WarmRain {
        autoconversion_rate: 10.0,
        cloud_threshold: 0.0,
        accretion_rate: 10.0,
        evaporation: false,
    };
    let before = saturated(293.15, 100_000.0, 0.004, 0.001)?;
    let (after, change) = model.step(before, 1.0)?;
    assert_eq!(after.water().cloud_liquid, 0.0);
    assert_eq!(
        change.formed.to_bits(),
        before.water().cloud_liquid.to_bits()
    );
    assert_eq!(
        after.water().rain,
        before.water().rain + before.water().cloud_liquid
    );
    assert_eq!(change.evaporated, 0.0);
    conserved(before, after);
    Ok(())
}

#[test]
fn conversion_does_not_release_latent_heat() -> Result<(), WeatherError> {
    let model = WarmRain {
        autoconversion_rate: 5.0,
        evaporation: false,
        ..WarmRain::KESSLER
    };
    for (t, p) in [
        (273.15, 110_000.0),
        (293.15, 100_000.0),
        (313.15, 110_000.0),
    ] {
        let before = saturated(t, p, 0.004, 0.003)?;
        let (after, change) = model.step(before, 1.0)?;
        assert!(change.formed > 0.003);
        assert_eq!(
            after.water().vapor.to_bits(),
            before.water().vapor.to_bits()
        );
        close(f64::from(after.temperature_k()), f64::from(t), ulp(t));
        close(
            f64::from(after.water().cloud_liquid) + f64::from(after.water().rain),
            f64::from(before.water().cloud_liquid) + f64::from(before.water().rain),
            ulp(before.water().cloud_liquid + before.water().rain),
        );
        conserved(before, after);
    }
    Ok(())
}

#[test]
fn saturation_adjustment_precedes_autoconversion() -> Result<(), WeatherError> {
    let before = MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0, 0.0))?;
    let h = enthalpy(before);
    let available = total(before.water());
    let mut low = 283.0;
    let mut high = 300.0;
    for _ in 0..80 {
        let t = (low + high) * 0.5;
        let vapor = saturation(t, 90_000.0).min(available);
        let trial_h = (1004.0 + 1850.0 * vapor + 4186.0 * (available - vapor)) * (t - 273.15)
            + 2_501_000.0 * vapor;
        if trial_h < h {
            low = t;
        } else {
            high = t;
        }
    }
    let reference_cloud = available - saturation((low + high) * 0.5, 90_000.0);
    assert!(reference_cloud > 0.002);
    let (after, change) = WarmRain::KESSLER.step(before, 1.0)?;
    let expected = f64::from(WarmRain::KESSLER.autoconversion_rate)
        * (reference_cloud - f64::from(WarmRain::KESSLER.cloud_threshold));
    close(f64::from(change.formed), expected, 1.0e-9);
    assert!(change.formed > 0.0 && after.temperature_k() > before.temperature_k() + 4.0);
    assert_eq!(change.evaporated, 0.0);
    conserved(before, after);
    Ok(())
}

#[test]
fn cloud_evaporates_first_and_is_not_consumed_twice() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.003, 0.002))?;
    let vapor = f64::from(before.water().vapor) + f64::from(before.water().cloud_liquid);
    let rain = f64::from(before.water().rain);
    let t = 273.15
        + (enthalpy(before) - 2_501_000.0 * vapor) / (1004.0 + 1850.0 * vapor + 4186.0 * rain);
    assert!(vapor < saturation(t, 100_000.0));
    let expected = evaporation_rate(t, 100_000.0, vapor, rain);
    let model = WarmRain {
        autoconversion_rate: 10.0,
        accretion_rate: 10.0,
        cloud_threshold: 0.0,
        evaporation: true,
    };
    let (after, change) = model.step(before, 1.0)?;
    assert_eq!(change.formed, 0.0);
    assert_eq!(after.water().cloud_liquid, 0.0);
    assert!(change.evaporated > 0.0 && after.temperature_k() < before.temperature_k() - 6.0);
    close(
        f64::from(change.evaporated),
        expected,
        3.0 * ulp(before.water().rain),
    );
    close(
        f64::from(after.water().vapor),
        vapor + expected,
        3.0 * ulp(after.water().vapor),
    );
    conserved(before, after);
    Ok(())
}

#[test]
fn evaporation_matches_cgs_reference_not_public_humidity() -> Result<(), WeatherError> {
    for (t, p, vapor, rain) in [
        (293.15, 100_000.0, 0.004, 0.002),
        (313.15, 20_000.0, 0.04, 0.01),
    ] {
        let before = MoistParcel::new(t, p, water(vapor, 0.0, rain))?;
        let rate = evaporation_rate(
            f64::from(t),
            f64::from(p),
            f64::from(vapor),
            f64::from(rain),
        );
        let (after, change) = evaporation_only().step(before, 0.25)?;
        assert!(rate > 1.0e-5 && rate < f64::from(rain));
        close(
            f64::from(change.evaporated),
            rate * 0.25,
            2.0 * ulp(rain) + rate * 0.25 * 5.0e-6,
        );
        let mixing_fraction = f64::from(vapor) / saturation(f64::from(t), f64::from(p));
        let wrong_rate =
            rate * (1.0 - f64::from(before.sample().relative_humidity)) / (1.0 - mixing_fraction);
        assert!((wrong_rate - rate).abs() > 10.0 * ulp(rain));
        assert_eq!(change.formed, 0.0);
        conserved(before, after);
    }
    Ok(())
}

#[test]
fn disabling_evaporation_leaves_undersaturated_rain_untouched() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, 0.002))?;
    let disabled = WarmRain {
        evaporation: false,
        ..WarmRain::KESSLER
    };
    let (off, change) = disabled.step(before, 1.0)?;
    assert_eq!(change, RainChange::default());
    assert_eq!(bits(off), bits(before));
    let (on, change) = WarmRain::KESSLER.step(before, 1.0)?;
    assert!(change.evaporated > 0.0 && on.temperature_k() < before.temperature_k());
    Ok(())
}

#[test]
fn latent_evaporation_cools_at_constant_constituent_enthalpy() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, 0.002))?;
    let (after, change) = evaporation_only().step(before, 1.0)?;
    let t = 273.15
        + (enthalpy(before) - 2_501_000.0 * f64::from(after.water().vapor))
            / capacity(after.water());
    assert!(change.evaporated > 1.0e-5);
    assert!(after.temperature_k() < before.temperature_k() - 0.02);
    close(
        f64::from(after.temperature_k()),
        t,
        2.0 * ulp(after.temperature_k()),
    );
    close(
        f64::from(after.water().vapor) - f64::from(before.water().vapor),
        f64::from(change.evaporated),
        ulp(before.water().vapor + before.water().rain),
    );
    conserved(before, after);
    Ok(())
}

#[test]
fn evaporation_exhausts_small_rain_donor_without_negative_rain() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.0, 0.0, 1.0e-9))?;
    let reference = evaporation_rate(f64::from(before.temperature_k()), 100_000.0, 0.0, 1.0e-9);
    assert!(reference > f64::from(before.water().rain));
    let (after, change) = evaporation_only().step(before, 1.0)?;
    assert_eq!(after.water().rain, 0.0);
    assert_eq!(change.evaporated.to_bits(), before.water().rain.to_bits());
    assert_eq!(after.water().vapor.to_bits(), before.water().rain.to_bits());
    conserved(before, after);
    Ok(())
}

#[test]
fn numerical_near_saturation_band_suppresses_evaporation() -> Result<(), WeatherError> {
    let saturated = saturated(293.15, 100_000.0, 0.0, 0.003)?;
    for fraction in [1.0, 1.0 - 1.0e-5] {
        let before = MoistParcel::new(
            293.15,
            100_000.0,
            water(saturated.water().vapor * fraction, 0.0, 0.003),
        )?;
        let (after, change) = evaporation_only().step(before, 1.0)?;
        assert_eq!(change.evaporated, 0.0);
        assert_eq!(bits(after), bits(before));
    }
    let below_band = MoistParcel::new(
        293.15,
        100_000.0,
        water(saturated.water().vapor * 0.999, 0.0, 0.003),
    )?;
    assert!(evaporation_only().step(below_band, 1.0)?.1.evaporated > 0.0);
    Ok(())
}

#[test]
fn repeated_evaporation_approaches_saturation_without_overshoot() -> Result<(), WeatherError> {
    let saturated = saturated(293.15, 100_000.0, 0.0, 0.02)?;
    let before = MoistParcel::new(
        293.15,
        100_000.0,
        water(saturated.water().vapor * 0.99, 0.0, 0.02),
    )?;
    let mut parcel = before;
    let mut moving_steps = 0;
    for _ in 0..2000 {
        let (next, change) = evaporation_only().step(parcel, 1.0)?;
        let qs = saturation(
            f64::from(next.temperature_k()),
            f64::from(next.pressure_pa()),
        );
        assert!(f64::from(next.water().vapor) <= qs * (1.0 + 3.0e-6));
        assert!(change.evaporated >= 0.0 && next.water().rain > 0.0);
        assert_eq!(next.water().cloud_liquid, 0.0);
        conserved(parcel, next);
        moving_steps += usize::from(change.evaporated > 0.0);
        parcel = next;
    }
    assert!(moving_steps > 10 && moving_steps < 2000);
    assert!(parcel.temperature_k() < before.temperature_k());
    assert!(parcel.water().vapor > before.water().vapor);
    let deficit = 1.0
        - f64::from(parcel.water().vapor)
            / saturation(f64::from(parcel.temperature_k()), 100_000.0);
    // Donor/complement rounding can stop a sub-ULP transfer before the band.
    assert!((0.0..=1.0e-4).contains(&deficit));
    assert_eq!(evaporation_only().step(parcel, 1.0)?.1.evaporated, 0.0);
    Ok(())
}

#[test]
fn maximum_water_inventory_preserves_f64_budgets() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.0, 0.0, 0.1))?;
    let (after, change) = WarmRain::KESSLER.step(before, 1.0)?;
    assert!(change.evaporated > 1.0e-4 && after.water().vapor > 0.0);
    assert_eq!(change.formed, 0.0);
    assert_eq!(
        after.water().total().to_bits(),
        before.water().total().to_bits()
    );
    conserved(before, after);
    MoistParcel::new(after.temperature_k(), after.pressure_pa(), after.water())?;
    Ok(())
}

#[test]
fn zero_time_is_bitwise_identity_without_equilibration() -> Result<(), WeatherError> {
    let before = MoistParcel::new(283.15, 90_000.0, water(0.014, -0.0, 0.002))?;
    assert!(before.sample().relative_humidity > 1.0);
    for dt in [0.0, -0.0] {
        let (after, change) = WarmRain::KESSLER.step(before, dt)?;
        assert_eq!(bits(after), bits(before));
        assert_eq!(change, RainChange::default());
    }
    Ok(())
}

#[test]
fn off_is_bitwise_identity_even_for_out_of_equilibrium_parcels() -> Result<(), WeatherError> {
    for before in [
        MoistParcel::new(283.15, 90_000.0, water(0.014, 0.0, 0.003))?,
        MoistParcel::new(293.15, 100_000.0, water(0.0, 0.004, 0.003))?,
        MoistParcel::new(323.15, 110_000.0, water(0.1, 0.0, 0.0))?,
    ] {
        let (after, change) = WarmRain::OFF.step(before, 1.0)?;
        assert_eq!(bits(after), bits(before));
        assert_eq!(change, RainChange::default());
    }
    Ok(())
}

#[test]
fn coefficients_are_validated_even_at_zero_time() -> Result<(), WeatherError> {
    let before = saturated(293.15, 100_000.0, 0.002, 0.001)?;
    for invalid in [
        -f32::from_bits(1),
        -1.0,
        f32::from_bits(10.0_f32.to_bits() + 1),
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        for model in [
            WarmRain {
                autoconversion_rate: invalid,
                ..WarmRain::KESSLER
            },
            WarmRain {
                accretion_rate: invalid,
                ..WarmRain::KESSLER
            },
        ] {
            for dt in [0.0, 1.0] {
                assert_eq!(
                    model.step(before, dt),
                    Err(WeatherError::InvalidRainParameters)
                );
            }
        }
    }
    for invalid in [
        -f32::from_bits(1),
        f32::from_bits(0.1_f32.to_bits() + 1),
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        let model = WarmRain {
            cloud_threshold: invalid,
            ..WarmRain::OFF
        };
        for dt in [0.0, 1.0] {
            assert_eq!(
                model.step(before, dt),
                Err(WeatherError::InvalidRainParameters)
            );
        }
    }
    Ok(())
}

#[test]
fn closed_coefficient_and_time_bounds_are_accepted() -> Result<(), WeatherError> {
    let before = saturated(293.15, 100_000.0, 0.002, 0.0)?;
    for threshold in [0.0, 0.1] {
        let model = WarmRain {
            autoconversion_rate: 10.0,
            accretion_rate: 10.0,
            cloud_threshold: threshold,
            evaporation: false,
        };
        let (after, change) = model.step(before, 1.0)?;
        if threshold == 0.0 {
            assert!(change.formed > 0.0);
        } else {
            assert_eq!(change.formed, 0.0);
        }
        conserved(before, after);
        assert_eq!(bits(model.step(before, 0.0)?.0), bits(before));
    }
    Ok(())
}

#[test]
fn invalid_times_are_rejected_also_when_off() -> Result<(), WeatherError> {
    let before = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, 0.003))?;
    let original = bits(before);
    for dt in [
        -f32::from_bits(1),
        -1.0,
        f32::from_bits(1.0_f32.to_bits() + 1),
        f32::MAX,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        for model in [WarmRain::OFF, WarmRain::KESSLER] {
            assert_eq!(model.step(before, dt), Err(WeatherError::InvalidTimeStep));
            assert_eq!(bits(before), original);
        }
    }
    Ok(())
}

#[test]
fn cold_or_icy_parcels_are_rejected_before_identity_paths() -> Result<(), WeatherError> {
    for before in [
        MoistParcel::new(
            f32::from_bits(273.15_f32.to_bits() - 1),
            100_000.0,
            water(0.0, 0.0, 0.0),
        )?,
        MoistParcel::new(
            293.15,
            100_000.0,
            WaterMixing {
                cloud_ice: f32::from_bits(1),
                ..water(0.0, 0.0, 0.0)
            },
        )?,
    ] {
        for model in [WarmRain::OFF, WarmRain::KESSLER] {
            for dt in [0.0, 1.0] {
                assert_eq!(model.step(before, dt), Err(WeatherError::UnsupportedPhase));
            }
        }
    }
    let warm = MoistParcel::new(273.15, 100_000.0, water(0.0, 0.0, 0.0))?;
    assert_eq!(bits(WarmRain::KESSLER.step(warm, 1.0)?.0), bits(warm));
    Ok(())
}

#[test]
fn invalid_temperature_and_water_cannot_enter_rain_step() -> Result<(), WeatherError> {
    for t in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 233.0, 324.0] {
        let result = MoistParcel::new(t, 100_000.0, water(0.004, 0.0, 0.003))
            .and_then(|parcel| WarmRain::KESSLER.step(parcel, 1.0));
        assert_eq!(result, Err(WeatherError::TemperatureOutOfRange));
    }
    for q in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.001, 0.11] {
        let result = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, q))
            .and_then(|parcel| WarmRain::KESSLER.step(parcel, 1.0));
        assert_eq!(result, Err(WeatherError::InvalidWater));
    }
    let parcel = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, 0.003))?;
    assert!(WarmRain::KESSLER.step(parcel, 1.0)?.1.evaporated > 0.0);
    Ok(())
}

#[test]
fn cloud_adjustment_crossing_freezing_is_atomic_error() -> Result<(), WeatherError> {
    let before = MoistParcel::new(273.15, 100_000.0, water(0.0, 0.001, 0.001))?;
    let original = bits(before);
    let mut adjusted = before;
    assert!(adjusted.equilibrate()? < 0.0);
    assert!(adjusted.temperature_k() < 273.15);
    assert_eq!(
        WarmRain::KESSLER.step(before, 1.0),
        Err(WeatherError::UnsupportedPhase)
    );
    assert_eq!(bits(before), original);
    Ok(())
}

#[test]
fn predicted_rain_cooling_below_freezing_is_atomic_error() -> Result<(), WeatherError> {
    let before = MoistParcel::new(273.15, 100_000.0, water(0.0, 0.0, 0.01))?;
    let original = bits(before);
    assert!(evaporation_rate(f64::from(before.temperature_k()), 100_000.0, 0.0, 0.01) > 2.0e-5);
    assert_eq!(
        evaporation_only().step(before, 1.0),
        Err(WeatherError::UnsupportedPhase)
    );
    assert_eq!(bits(before), original);
    assert_eq!(bits(evaporation_only().step(before, 0.0)?.0), original);
    Ok(())
}

#[test]
fn saturation_adjustment_errors_are_not_swallowed() -> Result<(), WeatherError> {
    let before = MoistParcel::new(323.15, 110_000.0, water(0.1, 0.0, 0.0))?;
    let original = bits(before);
    assert!(before.sample().relative_humidity > 1.0);
    assert_eq!(
        WarmRain::KESSLER.step(before, 1.0),
        Err(WeatherError::EquilibriumOutOfRange)
    );
    assert_eq!(bits(before), original);
    Ok(())
}

#[test]
fn smaller_steps_converge_toward_analytic_autoconversion() -> Result<(), WeatherError> {
    let before = saturated(293.15, 100_000.0, 0.02, 0.001)?;
    let model = WarmRain {
        autoconversion_rate: 0.3,
        accretion_rate: 0.0,
        evaporation: false,
        ..WarmRain::KESSLER
    };
    let threshold = f64::from(model.cloud_threshold);
    let exact = threshold
        + (f64::from(before.water().cloud_liquid) - threshold)
            * (-f64::from(model.autoconversion_rate)).exp();
    let mut previous_error = 1.0;
    for count in [1, 2, 4, 8] {
        let mut parcel = before;
        for _ in 0..count {
            let (next, change) = model.step(parcel, 1.0 / count as f32)?;
            assert!(change.formed > 0.0);
            conserved(parcel, next);
            parcel = next;
        }
        let error = (f64::from(parcel.water().cloud_liquid) - exact).abs();
        assert!(error > 1.0e-6 && error < previous_error * 0.55);
        previous_error = error;
    }
    Ok(())
}

#[test]
fn repeated_identical_calls_are_bitwise_deterministic() -> Result<(), WeatherError> {
    let mut a = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.003, 0.002))?;
    let mut b = a;
    for _ in 0..16 {
        let (next_a, change_a) = WarmRain::KESSLER.step(a, 0.25)?;
        let (next_b, change_b) = WarmRain::KESSLER.step(b, 0.25)?;
        assert!(change_a.evaporated > 0.0);
        assert_eq!(bits(next_a), bits(next_b));
        assert_eq!(change_a.formed.to_bits(), change_b.formed.to_bits());
        assert_eq!(change_a.evaporated.to_bits(), change_b.evaporated.to_bits());
        a = next_a;
        b = next_b;
    }
    Ok(())
}

#[test]
fn terminal_speed_matches_known_cgs_conversion_values() -> Result<(), WeatherError> {
    for (rho, rain, expected) in [
        (1.16, 0.001, 5.633_483_059_740_269),
        (1.0, 0.001, 5.945_849_573_126_792),
        (0.58, 0.001, 7.248_222_210_203_793),
        (1.16, 0.01, 7.712_177_076_771_149),
        (1.16, 0.1, 10.557_886_592_139_072),
    ] {
        let speed = terminal_speed(rho, rain)?;
        close(f64::from(speed), expected, expected * 2.0e-6);
        let reference = 36.34
            * (0.001 * f64::from(rho) * f64::from(rain)).powf(0.1364)
            * (1.16 / f64::from(rho)).sqrt();
        close(f64::from(speed), reference, reference * 2.0e-6);
        let missing_cgs_factor = reference / 0.001_f64.powf(0.1364);
        assert!(missing_cgs_factor > 2.5 * f64::from(speed));
    }
    Ok(())
}

#[test]
fn terminal_speed_has_spectrum_and_density_scaling() -> Result<(), WeatherError> {
    let base = terminal_speed(1.16, 0.001)?;
    let more_rain = terminal_speed(1.16, 0.01)?;
    let thin_air = terminal_speed(0.58, 0.001)?;
    close(f64::from(more_rain / base), 10.0_f64.powf(0.1364), 3.0e-6);
    close(f64::from(thin_air / base), 2.0_f64.powf(0.3636), 3.0e-6);
    let parcel = MoistParcel::new(293.15, 100_000.0, water(0.004, 0.0, 0.002))?;
    let speed = terminal_speed(parcel.sample().dry_air_density, parcel.water().rain)?;
    assert!(speed > 5.0 && speed < 8.0);
    Ok(())
}

#[test]
fn terminal_speed_validates_before_zero_rain_fast_path() -> Result<(), WeatherError> {
    for rho in [0.0, -0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for rain in [0.0, 0.001] {
            assert_eq!(
                terminal_speed(rho, rain),
                Err(WeatherError::InvalidRainParameters)
            );
        }
    }
    for rain in [
        -f32::from_bits(1),
        f32::from_bits(0.1_f32.to_bits() + 1),
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        assert_eq!(
            terminal_speed(1.16, rain),
            Err(WeatherError::InvalidRainParameters)
        );
    }
    for rho in [f32::from_bits(1), 1.16, f32::MAX] {
        assert_eq!(terminal_speed(rho, 0.0)?.to_bits(), 0.0_f32.to_bits());
    }
    Ok(())
}

#[test]
fn terminal_speed_handles_extreme_finite_densities_without_intermediate_overflow(
) -> Result<(), WeatherError> {
    for rho in [f32::from_bits(1), f32::MIN_POSITIVE, f32::MAX] {
        for rain in [f32::from_bits(1), 0.001, 0.1] {
            let speed = terminal_speed(rho, rain)?;
            let reference = 36.34
                * (0.001 * f64::from(rho) * f64::from(rain)).powf(0.1364)
                * (1.16 / f64::from(rho)).sqrt();
            assert!(speed.is_finite() && speed > 0.0);
            close(f64::from(speed), reference, reference * 1.0e-5);
        }
    }
    Ok(())
}
