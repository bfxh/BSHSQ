//! Local, ice-free Kessler rain processes; no sedimentation or external heat.
//!
//! Equations and cgs conversions follow the ERF Kessler description
//! (Klemp & Wilhelmson, 1978):
//! <https://erf.readthedocs.io/en/latest/theory/Microphysics.html>.

use super::{
    from_enthalpy, saturation_mixing, validate_dt, warm_phase, MoistParcel, WaterMixing,
    WeatherError, LATENT_VAPORIZATION,
};

/// Coefficients for explicit cloud-to-rain conversion and rain evaporation.
///
/// Rates must be finite and in 0..=10 s^-1; the cloud threshold must be in
/// 0..=0.1 kg/kg dry air. The rate ceiling bounds the explicit products, not
/// the transfer: the cloud reservoir also bounds every conversion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WarmRain {
    pub autoconversion_rate: f32,
    pub cloud_threshold: f32,
    pub accretion_rate: f32,
    pub evaporation: bool,
}

/// Transfers during this step, in kg water / kg dry air.
/// Saturation adjustment of cloud water is not counted as rain evaporation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RainChange {
    pub formed: f32,
    pub evaporated: f32,
}

impl Default for WarmRain {
    fn default() -> Self {
        Self::KESSLER
    }
}

impl WarmRain {
    pub const OFF: Self = Self {
        autoconversion_rate: 0.0,
        cloud_threshold: 0.001,
        accretion_rate: 0.0,
        evaporation: false,
    };

    pub const KESSLER: Self = Self {
        autoconversion_rate: 0.001,
        cloud_threshold: 0.001,
        accretion_rate: 2.2,
        evaporation: true,
    };

    /// Saturation-adjust, convert cloud liquid, then evaporate rain at fixed h.
    ///
    /// Accepts finite dt in 0..=1 s and ice-free T >= 273.15 K. Validation
    /// precedes both identity paths. OFF does not saturation-adjust the parcel.
    /// A predicted evaporation endpoint below freezing is an explicit error;
    /// this scheme neither freezes water nor silently clips cooling at 273.15 K.
    /// The by-value operation exposes no partially updated parcel on failure.
    pub fn step(
        self,
        parcel: MoistParcel,
        dt: f32,
    ) -> Result<(MoistParcel, RainChange), WeatherError> {
        self.validate()?;
        validate_dt(dt)?;
        warm_phase(parcel)?;
        if dt == 0.0
            || (self.autoconversion_rate == 0.0 && self.accretion_rate == 0.0 && !self.evaporation)
        {
            return Ok((parcel, RainChange::default()));
        }
        let enthalpy = parcel.enthalpy();
        let mut next = parcel;
        next.equilibrate()?;
        warm_phase(next)?;
        let (next, formed) = self.convert(next, dt, enthalpy)?;
        let (next, evaporated) = if self.evaporation {
            evaporate(next, dt, enthalpy)?
        } else {
            (next, 0.0)
        };
        Ok((next, RainChange { formed, evaporated }))
    }

    fn validate(self) -> Result<(), WeatherError> {
        if !self.autoconversion_rate.is_finite()
            || !(0.0..=10.0).contains(&self.autoconversion_rate)
            || !self.accretion_rate.is_finite()
            || !(0.0..=10.0).contains(&self.accretion_rate)
            || !self.cloud_threshold.is_finite()
            || !(0.0..=0.1).contains(&self.cloud_threshold)
        {
            return Err(WeatherError::InvalidRainParameters);
        }
        Ok(())
    }

    fn convert(
        self,
        parcel: MoistParcel,
        dt: f32,
        enthalpy: f32,
    ) -> Result<(MoistParcel, f32), WeatherError> {
        let water = parcel.water();
        let automatic =
            self.autoconversion_rate * (water.cloud_liquid - self.cloud_threshold).max(0.0);
        let collected = self.accretion_rate * water.cloud_liquid * water.rain.powf(0.875);
        let transfer = water.cloud_liquid.min((automatic + collected) * dt);
        let cloud_liquid = water.cloud_liquid - transfer;
        if cloud_liquid == water.cloud_liquid {
            return Ok((parcel, 0.0));
        }
        // Both reservoirs are liquid: use the donor difference and complement,
        // preserving their combined heat capacity without adding latent heat.
        let rain = (water.cloud_liquid + water.rain) - cloud_liquid;
        let next = from_enthalpy(
            parcel.pressure_pa(),
            WaterMixing {
                cloud_liquid,
                rain,
                ..water
            },
            enthalpy,
        )?;
        warm_phase(next)?;
        Ok((next, water.cloud_liquid - cloud_liquid))
    }
}

fn evaporate(
    parcel: MoistParcel,
    dt: f32,
    enthalpy: f32,
) -> Result<(MoistParcel, f32), WeatherError> {
    let water = parcel.water();
    let saturated = saturation_mixing(parcel.temperature_k(), parcel.pressure_pa());
    // This is qv/qs, NOT the public relative humidity e/es. Suppress the
    // same numerical near-saturation band used by cloud adjustment.
    let deficit = (1.0 - water.vapor / saturated).max(0.0);
    if water.rain == 0.0 || deficit <= 2.0e-5 {
        return Ok((parcel, 0.0));
    }
    let density_cgs = parcel.sample().dry_air_density * 0.001; // g/cm^3
    let pressure_hpa = parcel.pressure_pa() * 0.01;
    let rain_density = density_cgs * water.rain;
    let ventilation = 1.6 + 124.9 * rain_density.powf(0.2046);
    let resistance = 5.4e5 + 2.55e6 / (pressure_hpa * saturated);
    let rate = (1.0 / density_cgs) * deficit * ventilation * rain_density.powf(0.525) / resistance;
    let limit = water.rain.min(rate * dt);
    let endpoint = evaporation_at(parcel, limit, enthalpy)?;
    if endpoint.water().vapor <= saturation_mixing(endpoint.temperature_k(), endpoint.pressure_pa())
    {
        return Ok((endpoint, water.rain - endpoint.water().rain));
    }
    // Latent cooling lowers qs. Keep an admissible endpoint, not the
    // midpoint of the final bracket; never apply cloud adjustment again.
    let mut low = 0.0;
    let mut high = limit;
    let mut next = parcel;
    for _ in 0..24 {
        let middle = low + (high - low) * 0.5;
        let candidate = evaporation_at(parcel, middle, enthalpy)?;
        if candidate.water().vapor
            <= saturation_mixing(candidate.temperature_k(), candidate.pressure_pa())
        {
            low = middle;
            next = candidate;
        } else {
            high = middle;
        }
    }
    Ok((next, water.rain - next.water().rain))
}

fn evaporation_at(
    parcel: MoistParcel,
    transfer: f32,
    enthalpy: f32,
) -> Result<MoistParcel, WeatherError> {
    let water = parcel.water();
    let rain = water.rain - transfer;
    if rain == water.rain {
        return Ok(parcel);
    }
    let vapor = (water.vapor + water.rain) - rain;
    if vapor <= water.vapor {
        // A transfer smaller than the receiver's f32 resolution is a no-op.
        return Ok(parcel);
    }
    // At freezing, ice-free enthalpy is Lv*qv. Check before construction so
    // even cooling below the parent's temperature domain reports warm phase.
    if enthalpy < LATENT_VAPORIZATION * vapor {
        return Err(WeatherError::UnsupportedPhase);
    }
    let next = from_enthalpy(
        parcel.pressure_pa(),
        WaterMixing {
            vapor,
            rain,
            ..water
        },
        enthalpy,
    )?;
    warm_phase(next)?;
    Ok(next)
}

/// Bulk-spectrum terminal fall speed in m/s; dry density is kg/m^3 and rain
/// is kg/kg dry air. Requires finite density > 0 and rain in 0..=0.1.
///
/// Kessler: 36.34 * (0.001*rho*qr)^0.1364 * sqrt(1.16/rho).
/// The 0.001 converts kg/m^3 to g/cm^3. Factoring the powers avoids spurious
/// overflow/underflow of intermediate products for finite scalar inputs.
pub fn terminal_speed(dry_density: f32, rain_mixing: f32) -> Result<f32, WeatherError> {
    if !dry_density.is_finite()
        || dry_density <= 0.0
        || !rain_mixing.is_finite()
        || !(0.0..=0.1).contains(&rain_mixing)
    {
        return Err(WeatherError::InvalidRainParameters);
    }
    if rain_mixing == 0.0 {
        return Ok(0.0);
    }
    let spectrum = 0.001_f32.powf(0.1364) * rain_mixing.powf(0.1364);
    let speed = 36.34 * spectrum * 1.16_f32.sqrt() * dry_density.powf(-0.3636);
    if !speed.is_finite() {
        return Err(WeatherError::InvalidRainParameters);
    }
    Ok(speed)
}
