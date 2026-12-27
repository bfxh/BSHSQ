use super::{warm_phase, MoistParcel, WaterMixing, WeatherError};

pub const GRAVITY: f32 = 9.80665;

/// 恒水汽混合比、线性温度递减的静力背景；高度沿 +Y，地面为 0 m。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Atmosphere {
    surface_temperature_k: f32,
    surface_pressure_pa: f32,
    lapse_k_per_m: f32,
    vapor: f32,
    ceiling_m: f32,
}

impl Atmosphere {
    pub fn new(
        surface_temperature_k: f32,
        surface_pressure_pa: f32,
        lapse_k_per_m: f32,
        vapor: f32,
        ceiling_m: f32,
    ) -> Result<Self, WeatherError> {
        if !(0.0..=0.012).contains(&lapse_k_per_m) || !ceiling_m.is_finite() || ceiling_m <= 0.0 {
            return Err(WeatherError::InvalidAtmosphere);
        }
        let atmosphere = Self {
            surface_temperature_k,
            surface_pressure_pa,
            lapse_k_per_m,
            vapor,
            ceiling_m,
        };
        for height in [0.0, ceiling_m] {
            let parcel = atmosphere.sample(height)?;
            warm_phase(parcel)?;
            if parcel.sample().relative_humidity > 1.0 {
                return Err(WeatherError::InvalidAtmosphere);
            }
        }
        Ok(atmosphere)
    }

    pub fn ceiling_m(&self) -> f32 {
        self.ceiling_m
    }

    pub fn sample(&self, height_m: f32) -> Result<MoistParcel, WeatherError> {
        if !(0.0..=self.ceiling_m).contains(&height_m) {
            return Err(WeatherError::InvalidAtmosphere);
        }
        let gas_per_moist_mass = (287.05 + 461.5 * self.vapor) / (1.0 + self.vapor);
        let temperature = self.surface_temperature_k - self.lapse_k_per_m * height_m;
        let logarithm = if self.lapse_k_per_m == 0.0 {
            -GRAVITY * height_m / (gas_per_moist_mass * self.surface_temperature_k)
        } else {
            let change = -self.lapse_k_per_m * height_m / self.surface_temperature_k;
            GRAVITY * change.ln_1p() / (gas_per_moist_mass * self.lapse_k_per_m)
        };
        let pressure = self.surface_pressure_pa * logarithm.exp();
        MoistParcel::new(
            temperature,
            pressure,
            WaterMixing {
                vapor: self.vapor,
                ..WaterMixing::default()
            },
        )
    }
}
