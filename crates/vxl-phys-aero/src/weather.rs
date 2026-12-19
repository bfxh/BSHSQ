//! 湿空气包与显式开启的局地天气过程；默认物理步进不消费本模块。

mod atmosphere;
pub mod dynamics;
mod fallout;
pub mod rain;

const MIN_TEMPERATURE: f32 = 233.15;
const MAX_TEMPERATURE: f32 = 323.15;
const REFERENCE_TEMPERATURE: f32 = 273.15;
const DRY_GAS_CONSTANT: f32 = 287.05;
const VAPOR_GAS_CONSTANT: f32 = 461.5;
const EPSILON: f32 = DRY_GAS_CONSTANT / VAPOR_GAS_CONSTANT;
const LATENT_VAPORIZATION: f32 = 2_501_000.0;
const LATENT_FUSION: f32 = 333_700.0;

/// 各物种质量 / 干空气质量（kg/kg）；不是比湿，也不是 kg/m³。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WaterMixing {
    pub vapor: f32,
    pub cloud_liquid: f32,
    pub cloud_ice: f32,
    pub rain: f32,
}

impl WaterMixing {
    pub fn total(self) -> f32 {
        self.vapor + self.cloud_liquid + self.cloud_ice + self.rain
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeatherError {
    TemperatureOutOfRange,
    PressureOutOfRange,
    InvalidWater,
    InvalidHeat,
    EquilibriumOutOfRange,
    InvalidOptics,
    InvalidTimeStep,
    InvalidRainParameters,
    UnsupportedPhase,
    InvalidAtmosphere,
    InvalidGeometry,
    InvalidVelocity,
    CapacityExceeded,
    UnstableStep,
}

impl core::fmt::Display for WeatherError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::TemperatureOutOfRange => "temperature must be within 233.15..=323.15 K",
            Self::PressureOutOfRange => "pressure must be within 20000..=110000 Pa",
            Self::InvalidWater => {
                "water must be finite, nonnegative and total <= 0.1 kg/kg dry air"
            }
            Self::InvalidHeat => "heat must be finite",
            Self::EquilibriumOutOfRange => {
                "equilibrium lies outside the supported temperature range"
            }
            Self::InvalidOptics => {
                "radius must be positive, path nonnegative and optical depth finite"
            }
            Self::InvalidTimeStep => "time step must be finite and within 0..=1 second",
            Self::InvalidRainParameters => "invalid warm-rain parameters",
            Self::UnsupportedPhase => {
                "warm-rain dynamics requires ice-free air at or above 273.15 K"
            }
            Self::InvalidAtmosphere => "invalid hydrostatic background atmosphere",
            Self::InvalidGeometry => "invalid parcel geometry or mass",
            Self::InvalidVelocity => "velocity must be finite",
            Self::CapacityExceeded => "weather parcel or rain capacity exceeded",
            Self::UnstableStep => "step exceeds the prescribed transport limit",
        })
    }
}

impl std::error::Error for WeatherError {}

/// 温度 K，压力 Pa；组分密度均为 kg/m³，relative_humidity 是水面 e/es（允许 >1）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeatherSample {
    pub temperature_k: f32,
    pub pressure_pa: f32,
    pub dry_air_density: f32,
    pub vapor_density: f32,
    pub liquid_water_content: f32,
    pub ice_water_content: f32,
    pub rain_water_content: f32,
    pub relative_humidity: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoistParcel {
    temperature_k: f32,
    pressure_pa: f32,
    water: WaterMixing,
}

impl MoistParcel {
    pub fn new(
        temperature_k: f32,
        pressure_pa: f32,
        water: WaterMixing,
    ) -> Result<Self, WeatherError> {
        validate_temperature(temperature_k)?;
        if !(20_000.0..=110_000.0).contains(&pressure_pa) {
            return Err(WeatherError::PressureOutOfRange);
        }
        let amounts = [water.vapor, water.cloud_liquid, water.cloud_ice, water.rain];
        if !amounts.iter().all(|q| q.is_finite() && *q >= 0.0) || water.total() > 0.1 {
            return Err(WeatherError::InvalidWater);
        }
        Ok(Self {
            temperature_k,
            pressure_pa,
            water,
        })
    }

    pub fn temperature_k(&self) -> f32 {
        self.temperature_k
    }

    pub fn pressure_pa(&self) -> f32 {
        self.pressure_pa
    }

    pub fn water(&self) -> WaterMixing {
        self.water
    }

    /// J/kg 干空气；常比热混合物焓，以 273.15 K 的液水为水物种零点。
    pub fn enthalpy(&self) -> f32 {
        heat_capacity(self.water) * (self.temperature_k - REFERENCE_TEMPERATURE)
            + LATENT_VAPORIZATION * self.water.vapor
            - LATENT_FUSION * self.water.cloud_ice
    }

    /// 外部定压热输入（J/kg 干空气）；相变需另调 equilibrate，失败不修改状态。
    pub fn add_heat(&mut self, j_per_kg_dry: f32) -> Result<(), WeatherError> {
        if !j_per_kg_dry.is_finite() {
            return Err(WeatherError::InvalidHeat);
        }
        let temperature = self.temperature_k + j_per_kg_dry / heat_capacity(self.water);
        validate_temperature(temperature)?;
        self.temperature_k = temperature;
        Ok(())
    }

    /// 定压饱和调整；按 f32 混合比和守恒，返回凝结量（kg/kg 干空气，蒸发为负）；失败不改状态。
    pub fn equilibrate(&mut self) -> Result<f32, WeatherError> {
        let saturated = saturation_mixing(self.temperature_k, self.pressure_pa);
        if (self.water.vapor - saturated).abs() <= 2.0e-5 * saturated
            || (self.water.cloud_liquid == 0.0 && self.water.vapor <= saturated)
        {
            return Ok(0.0);
        }
        let target = self.enthalpy();
        let mut low = MIN_TEMPERATURE;
        let mut high = MAX_TEMPERATURE;
        if self.equilibrium_at(low).enthalpy() > target
            || self.equilibrium_at(high).enthalpy() < target
        {
            return Err(WeatherError::EquilibriumOutOfRange);
        }
        for _ in 0..32 {
            let middle = low + (high - low) * 0.5;
            if self.equilibrium_at(middle).enthalpy() < target {
                low = middle;
            } else {
                high = middle;
            }
        }
        let a = self.equilibrium_at(low);
        let b = self.equilibrium_at(high);
        let mut next = if (a.enthalpy() - target).abs() <= (b.enthalpy() - target).abs() {
            a
        } else {
            b
        };
        // f32 温度间距不能同时精确闭合饱和压与焓；最后按焓投影，饱和残差走固定容差。
        next.temperature_k = REFERENCE_TEMPERATURE
            + (target - LATENT_VAPORIZATION * next.water.vapor
                + LATENT_FUSION * next.water.cloud_ice)
                / heat_capacity(next.water);
        validate_temperature(next.temperature_k)?;
        let condensed = next.water.cloud_liquid - self.water.cloud_liquid;
        *self = next;
        Ok(condensed)
    }

    fn equilibrium_at(&self, temperature_k: f32) -> Self {
        let warm_water = self.water.vapor + self.water.cloud_liquid;
        let vapor = warm_water.min(saturation_mixing(temperature_k, self.pressure_pa));
        let liquid = warm_water - vapor;
        // 以较大库存的补量闭合总量，避免重新求和时跨过最大含水量的一个 ULP。
        let vapor = warm_water - liquid;
        Self {
            temperature_k,
            water: WaterMixing {
                vapor,
                cloud_liquid: liquid,
                ..self.water
            },
            ..*self
        }
    }

    /// 四个固定压强子步：绝热压强功后做等焓饱和调整，返回新状态与 J/kg 干空气的压强功。
    pub fn adiabatic_to_pressure(self, pressure_pa: f32) -> Result<(Self, f32), WeatherError> {
        Self::new(self.temperature_k, pressure_pa, self.water)?;
        if pressure_pa == self.pressure_pa {
            return Ok((self, 0.0));
        }
        let mut parcel = self;
        let mut work = 0.0;
        let log_ratio = (pressure_pa / self.pressure_pa).ln();
        for slice in 1..=4 {
            let pressure = if slice == 4 {
                pressure_pa
            } else {
                self.pressure_pa * (log_ratio * (slice as f32 / 4.0)).exp()
            };
            let capacity = heat_capacity(parcel.water);
            let gas = DRY_GAS_CONSTANT + VAPOR_GAS_CONSTANT * parcel.water.vapor;
            let temperature =
                parcel.temperature_k * (pressure / parcel.pressure_pa).powf(gas / capacity);
            work += capacity * (temperature - parcel.temperature_k);
            parcel = Self::new(temperature, pressure, parcel.water)?;
            parcel.equilibrate()?;
        }
        Ok((parcel, work))
    }

    pub fn sample(&self) -> WeatherSample {
        let dry_air_density = self.pressure_pa
            / ((DRY_GAS_CONSTANT + VAPOR_GAS_CONSTANT * self.water.vapor) * self.temperature_k);
        let vapor_pressure = self.pressure_pa * self.water.vapor / (EPSILON + self.water.vapor);
        WeatherSample {
            temperature_k: self.temperature_k,
            pressure_pa: self.pressure_pa,
            dry_air_density,
            vapor_density: dry_air_density * self.water.vapor,
            liquid_water_content: dry_air_density * self.water.cloud_liquid,
            ice_water_content: dry_air_density * self.water.cloud_ice,
            rain_water_content: dry_air_density * self.water.rain,
            relative_humidity: vapor_pressure / liquid_saturation_pressure(self.temperature_k),
        }
    }

    /// 均匀云滴段、Q_ext≈2 的无量纲 τ；半径与路程用 m，不包括冰与雨的消光。
    pub fn liquid_optical_depth(
        &self,
        effective_radius_m: f32,
        distance_m: f32,
    ) -> Result<f32, WeatherError> {
        if !effective_radius_m.is_finite() || effective_radius_m <= 0.0 {
            return Err(WeatherError::InvalidOptics);
        }
        if !distance_m.is_finite() || distance_m < 0.0 {
            return Err(WeatherError::InvalidOptics);
        }
        if distance_m == 0.0 || self.water.cloud_liquid == 0.0 {
            return Ok(0.0);
        }
        let extinction = 1.5 * self.sample().liquid_water_content / 1000.0 / effective_radius_m;
        let depth = extinction * distance_m;
        if !depth.is_finite() {
            return Err(WeatherError::InvalidOptics);
        }
        Ok(depth)
    }
}

/// Murphy & Koop (2005) 水面饱和压（Pa）；此实现仅接受 233.15..=323.15 K。
pub fn saturation_pressure_pa(temperature_k: f32) -> Result<f32, WeatherError> {
    validate_temperature(temperature_k)?;
    Ok(liquid_saturation_pressure(temperature_k))
}

fn validate_temperature(temperature_k: f32) -> Result<(), WeatherError> {
    if !(MIN_TEMPERATURE..=MAX_TEMPERATURE).contains(&temperature_k) {
        return Err(WeatherError::TemperatureOutOfRange);
    }
    Ok(())
}

fn liquid_saturation_pressure(t: f32) -> f32 {
    // 原式在 273 K 重心化，避免几十量级相减吞掉 f32 的有效位；常数由原式解析求值。
    let delta = t - 273.0;
    let inverse_delta = delta / (273.0 * t);
    let log_ratio = (delta / 273.0).ln_1p();
    let low = -0.152_190_01 + 1331.22 * inverse_delta - 9.44523 * log_ratio + 0.014025 * delta;
    let log_pressure = 6.553_378 + 6763.22 * inverse_delta - 4.21 * log_ratio
        + 0.000367 * delta
        + (0.0415 * (t - 218.8)).tanh() * low;
    log_pressure.exp()
}

fn saturation_mixing(temperature_k: f32, pressure_pa: f32) -> f32 {
    let pressure = liquid_saturation_pressure(temperature_k);
    EPSILON * pressure / (pressure_pa - pressure)
}

fn from_enthalpy(
    pressure_pa: f32,
    water: WaterMixing,
    enthalpy: f32,
) -> Result<MoistParcel, WeatherError> {
    let temperature = REFERENCE_TEMPERATURE
        + (enthalpy - LATENT_VAPORIZATION * water.vapor + LATENT_FUSION * water.cloud_ice)
            / heat_capacity(water);
    MoistParcel::new(temperature, pressure_pa, water)
}

fn validate_dt(dt: f32) -> Result<(), WeatherError> {
    if !(0.0..=1.0).contains(&dt) {
        return Err(WeatherError::InvalidTimeStep);
    }
    Ok(())
}

fn warm_phase(parcel: MoistParcel) -> Result<(), WeatherError> {
    if parcel.water.cloud_ice != 0.0 || parcel.temperature_k < REFERENCE_TEMPERATURE {
        return Err(WeatherError::UnsupportedPhase);
    }
    Ok(())
}

fn heat_capacity(water: WaterMixing) -> f32 {
    1004.0
        + 1850.0 * water.vapor
        + 4186.0 * (water.cloud_liquid + water.rain)
        + 2106.0 * water.cloud_ice
}
