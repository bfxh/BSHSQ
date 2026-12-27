//! 单向背景上的拉格朗日暖云气团；不解扰动压强、湍流或气团间的流体相互作用。

pub use super::atmosphere::{Atmosphere, GRAVITY};
use super::fallout::Destination;
pub use super::fallout::RainPacket;
use super::rain::{terminal_speed, WarmRain};
use super::{validate_dt, warm_phase, MoistParcel, WeatherError};
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CloudParcel {
    position: Vec3,
    dry_air_kg: f32,
    depth_m: f32,
    vertical_mps: f32,
    parcel: MoistParcel,
}

impl CloudParcel {
    /// depth_m 是均匀混合控制体的竖向厚度；水平面积由气体体积 / 厚度导出。
    pub fn new(
        position: Vec3,
        dry_air_kg: f32,
        depth_m: f32,
        parcel: MoistParcel,
    ) -> Result<Self, WeatherError> {
        warm_phase(parcel)?;
        if !finite_vec(position)
            || !dry_air_kg.is_finite()
            || dry_air_kg <= 0.0
            || !depth_m.is_finite()
            || depth_m <= 0.0
            || !(dry_air_kg * parcel.enthalpy()).is_finite()
            || !(dry_air_kg / parcel.sample().dry_air_density / depth_m).is_finite()
        {
            return Err(WeatherError::InvalidGeometry);
        }
        Ok(Self {
            position,
            dry_air_kg,
            depth_m,
            vertical_mps: 0.0,
            parcel,
        })
    }

    pub fn position(&self) -> Vec3 {
        self.position
    }

    pub fn dry_air_kg(&self) -> f32 {
        self.dry_air_kg
    }

    pub fn depth_m(&self) -> f32 {
        self.depth_m
    }

    pub fn vertical_mps(&self) -> f32 {
        self.vertical_mps
    }

    pub fn parcel(&self) -> MoistParcel {
        self.parcel
    }

    pub fn set_vertical_mps(&mut self, speed: f32) -> Result<(), WeatherError> {
        if !speed.is_finite() {
            return Err(WeatherError::InvalidVelocity);
        }
        self.vertical_mps = speed;
        Ok(())
    }

    pub fn buoyancy(&self, atmosphere: Atmosphere) -> Result<f32, WeatherError> {
        let ambient = atmosphere.sample(self.position.y)?;
        let background_density = ambient.sample().dry_air_density * (1.0 + ambient.water().total());
        let loaded_density =
            self.parcel.sample().dry_air_density * (1.0 + self.parcel.water().total());
        Ok(GRAVITY * (background_density / loaded_density - 1.0))
    }

    fn advance(
        mut self,
        dt: f32,
        atmosphere: Atmosphere,
        wind: &dyn MediumField,
    ) -> Result<(Self, f32, bool), WeatherError> {
        let buoyancy = self.buoyancy(atmosphere)?;
        let vertical = self.vertical_mps + buoyancy * dt * 0.5;
        let start_velocity = wind_velocity(wind, self.position)? + Vec3::new(0.0, vertical, 0.0);
        let midpoint = self.position + start_velocity * (dt * 0.5);
        if !finite_vec(midpoint) {
            return Err(WeatherError::UnstableStep);
        }
        let velocity = wind_velocity(wind, midpoint)? + Vec3::new(0.0, vertical, 0.0);
        let displacement = velocity * dt;
        if !finite_vec(displacement) || displacement.y.abs() > self.depth_m {
            return Err(WeatherError::UnstableStep);
        }
        let lower = self.depth_m * 0.5;
        let upper = atmosphere.ceiling_m() - lower;
        let (fraction, exited) = exit_fraction(self.position.y, lower, upper, displacement.y);
        self.position += displacement * fraction;
        self.position.y = self.position.y.clamp(lower, upper);
        if !finite_vec(self.position) {
            return Err(WeatherError::UnstableStep);
        }
        let pressure = atmosphere.sample(self.position.y)?.pressure_pa();
        let (parcel, pressure_work) = self.parcel.adiabatic_to_pressure(pressure)?;
        warm_phase(parcel)?;
        self.parcel = parcel;
        let acceleration = 0.5 * (buoyancy + self.buoyancy(atmosphere)?);
        self.vertical_mps += acceleration * dt * fraction;
        if !self.vertical_mps.is_finite() {
            return Err(WeatherError::UnstableStep);
        }
        Ok((self, pressure_work * self.dry_air_kg, exited))
    }

    fn shed_rain(
        &mut self,
        dt: f32,
        wind: &dyn MediumField,
    ) -> Result<Option<RainPacket>, WeatherError> {
        let mut water = self.parcel.water();
        if water.rain == 0.0 {
            return Ok(None);
        }
        let density = self.parcel.sample().dry_air_density;
        let speed = terminal_speed(density, water.rain)?;
        let courant = speed * dt / self.depth_m;
        if !courant.is_finite() || courant > 1.0 {
            return Err(WeatherError::UnstableStep);
        }
        let remaining = water.rain * (1.0 - courant);
        let transferred = water.rain - remaining;
        if transferred == 0.0 {
            return Ok(None);
        }
        water.rain = remaining;
        let temperature = self.parcel.temperature_k();
        let packet = RainPacket {
            position: self.position - Vec3::new(0.0, self.depth_m * 0.5, 0.0),
            mass_kg: transferred * self.dry_air_kg,
            temperature_k: temperature,
            fall_speed_ref: speed / (1.16 / density).sqrt(),
            velocity: wind_velocity(wind, self.position)?
                + Vec3::new(0.0, self.vertical_mps - speed, 0.0),
        };
        if !packet.mass_kg.is_finite() || packet.mass_kg <= 0.0 || !packet.enthalpy_j().is_finite()
        {
            return Err(WeatherError::UnstableStep);
        }
        self.parcel = MoistParcel::new(temperature, self.parcel.pressure_pa(), water)?;
        Ok(Some(packet))
    }
}

/// 水量 kg、热焓/功 J；落地与出流是显式边界通量，阻力耗散不等同于气团焓源。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WeatherLedger {
    pub surface_water_kg: f32,
    pub surface_enthalpy_j: f32,
    pub outflow_dry_air_kg: f32,
    pub outflow_water_kg: f32,
    pub outflow_enthalpy_j: f32,
    pub pressure_work_j: f32,
    pub settling_dissipation_j: f32,
    pub rain_formed_kg: f32,
    pub rain_evaporated_kg: f32,
}

impl WeatherLedger {
    fn add(&mut self, step: Self) -> Result<(), WeatherError> {
        self.surface_water_kg += step.surface_water_kg;
        self.surface_enthalpy_j += step.surface_enthalpy_j;
        self.outflow_dry_air_kg += step.outflow_dry_air_kg;
        self.outflow_water_kg += step.outflow_water_kg;
        self.outflow_enthalpy_j += step.outflow_enthalpy_j;
        self.pressure_work_j += step.pressure_work_j;
        self.settling_dissipation_j += step.settling_dissipation_j;
        self.rain_formed_kg += step.rain_formed_kg;
        self.rain_evaporated_kg += step.rain_evaporated_kg;
        let values = [
            self.surface_water_kg,
            self.surface_enthalpy_j,
            self.outflow_dry_air_kg,
            self.outflow_water_kg,
            self.outflow_enthalpy_j,
            self.pressure_work_j,
            self.settling_dissipation_j,
            self.rain_formed_kg,
            self.rain_evaporated_kg,
        ];
        if !values.iter().all(|value| value.is_finite()) {
            return Err(WeatherError::UnstableStep);
        }
        Ok(())
    }

    fn export_cloud(&mut self, cloud: CloudParcel) {
        self.outflow_dry_air_kg += cloud.dry_air_kg;
        self.outflow_water_kg += cloud.dry_air_kg * cloud.parcel.water().total();
        self.outflow_enthalpy_j += cloud.dry_air_kg * cloud.parcel.enthalpy();
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WeatherBudget {
    pub dry_air_kg: f32,
    pub water_kg: f32,
    pub enthalpy_j: f32,
}

pub struct WeatherDomain {
    atmosphere: Atmosphere,
    microphysics: WarmRain,
    max_clouds: usize,
    max_rain: usize,
    clouds: Vec<CloudParcel>,
    rain: Vec<RainPacket>,
    ground_hits: Vec<RainPacket>,
    ledger: WeatherLedger,
}

impl WeatherDomain {
    pub fn new(
        atmosphere: Atmosphere,
        microphysics: WarmRain,
        max_clouds: usize,
        max_rain: usize,
    ) -> Result<Self, WeatherError> {
        if max_clouds == 0 || max_clouds > 4096 || max_rain == 0 || max_rain > 65_536 {
            return Err(WeatherError::CapacityExceeded);
        }
        microphysics.step(atmosphere.sample(0.0)?, 0.0)?;
        Ok(Self {
            atmosphere,
            microphysics,
            max_clouds,
            max_rain,
            clouds: Vec::new(),
            rain: Vec::new(),
            ground_hits: Vec::new(),
            ledger: WeatherLedger::default(),
        })
    }

    pub fn add_cloud(&mut self, cloud: CloudParcel) -> Result<(), WeatherError> {
        if self.clouds.len() >= self.max_clouds {
            return Err(WeatherError::CapacityExceeded);
        }
        if cloud.position.y < cloud.depth_m * 0.5
            || cloud.position.y + cloud.depth_m * 0.5 > self.atmosphere.ceiling_m()
        {
            return Err(WeatherError::InvalidGeometry);
        }
        let pressure = self.atmosphere.sample(cloud.position.y)?.pressure_pa();
        if (cloud.parcel.pressure_pa() / pressure - 1.0).abs() > 2.0e-5 {
            return Err(WeatherError::InvalidAtmosphere);
        }
        let before = self.active_budget();
        let totals = [
            before.dry_air_kg + cloud.dry_air_kg,
            before.water_kg + cloud.dry_air_kg * cloud.parcel.water().total(),
            before.enthalpy_j + cloud.dry_air_kg * cloud.parcel.enthalpy(),
        ];
        if !totals.iter().all(|value| value.is_finite()) {
            return Err(WeatherError::InvalidGeometry);
        }
        self.clouds.push(cloud);
        Ok(())
    }

    pub fn clouds(&self) -> &[CloudParcel] {
        &self.clouds
    }

    pub fn rain(&self) -> &[RainPacket] {
        &self.rain
    }

    /// 仅最近一次成功 step 的落地记录；累积量在 ledger 中，dt=0 不清记录。
    pub fn ground_hits(&self) -> &[RainPacket] {
        &self.ground_hits
    }

    pub fn ledger(&self) -> WeatherLedger {
        self.ledger
    }

    pub fn active_budget(&self) -> WeatherBudget {
        let mut budget = WeatherBudget::default();
        for cloud in &self.clouds {
            budget.dry_air_kg += cloud.dry_air_kg;
            budget.water_kg += cloud.dry_air_kg * cloud.parcel.water().total();
            budget.enthalpy_j += cloud.dry_air_kg * cloud.parcel.enthalpy();
        }
        for packet in &self.rain {
            budget.water_kg += packet.mass_kg;
            budget.enthalpy_j += packet.enthalpy_j();
        }
        budget
    }

    /// 背景风通过既有 MediumField 采样；状态与收支一起提交，任一步失败均不修改域。
    pub fn step(&mut self, dt: f32, wind: &dyn MediumField) -> Result<WeatherLedger, WeatherError> {
        validate_dt(dt)?;
        if dt == 0.0 {
            return Ok(WeatherLedger::default());
        }
        let mut pending = PendingStep {
            clouds: Vec::with_capacity(self.clouds.len()),
            rain: Vec::with_capacity(self.rain.len()),
            hits: Vec::new(),
            ledger: WeatherLedger::default(),
        };
        for packet in &self.rain {
            let advanced = packet.advance(dt, wind, self.atmosphere)?;
            pending.ledger.settling_dissipation_j += advanced.drag_heat_j;
            pending.collect_rain(advanced.packet, advanced.destination);
        }
        for cloud in &self.clouds {
            self.step_cloud(*cloud, dt, wind, &mut pending)?;
        }
        let step = pending.ledger;
        let mut ledger = self.ledger;
        ledger.add(step)?;
        self.clouds = pending.clouds;
        self.rain = pending.rain;
        self.ground_hits = pending.hits;
        self.ledger = ledger;
        Ok(step)
    }

    fn step_cloud(
        &self,
        cloud: CloudParcel,
        dt: f32,
        wind: &dyn MediumField,
        pending: &mut PendingStep,
    ) -> Result<(), WeatherError> {
        let (mut moved, work, exited) = cloud.advance(dt, self.atmosphere, wind)?;
        pending.ledger.pressure_work_j += work;
        if exited {
            pending.ledger.export_cloud(moved);
            return Ok(());
        }
        moved.parcel.equilibrate()?;
        warm_phase(moved.parcel)?;
        let (parcel, change) = self.microphysics.step(moved.parcel, dt)?;
        moved.parcel = parcel;
        pending.ledger.rain_formed_kg += change.formed * moved.dry_air_kg;
        pending.ledger.rain_evaporated_kg += change.evaporated * moved.dry_air_kg;
        if let Some(mut packet) = moved.shed_rain(dt, wind)? {
            let destination = if packet.position.y <= 0.0 {
                packet.position.y = 0.0;
                Destination::Ground
            } else {
                Destination::Airborne
            };
            pending.collect_rain(packet, destination);
            if pending.rain.len() > self.max_rain {
                return Err(WeatherError::CapacityExceeded);
            }
        }
        pending.clouds.push(moved);
        Ok(())
    }
}

/// 一步之内的待提交缓冲与账本；整步成功才写回域，任一步失败则整体丢弃。
struct PendingStep {
    clouds: Vec<CloudParcel>,
    rain: Vec<RainPacket>,
    hits: Vec<RainPacket>,
    ledger: WeatherLedger,
}

impl PendingStep {
    fn collect_rain(&mut self, packet: RainPacket, destination: Destination) {
        match destination {
            Destination::Airborne => self.rain.push(packet),
            Destination::Ground => {
                self.ledger.surface_water_kg += packet.mass_kg;
                self.ledger.surface_enthalpy_j += packet.enthalpy_j();
                self.hits.push(packet);
            }
            Destination::Outflow => {
                self.ledger.outflow_water_kg += packet.mass_kg;
                self.ledger.outflow_enthalpy_j += packet.enthalpy_j();
            }
        }
    }
}

pub(super) fn finite_vec(vector: Vec3) -> bool {
    vector.x.is_finite() && vector.y.is_finite() && vector.z.is_finite()
}

/// 本步竖向位移在 `[lower, upper]` 内的可用比例，以及是否触界；`displacement_y` 为 0 时不除。
fn exit_fraction(position_y: f32, lower: f32, upper: f32, displacement_y: f32) -> (f32, bool) {
    let proposed = position_y + displacement_y;
    if proposed < lower {
        ((position_y - lower) / -displacement_y, true)
    } else if proposed > upper {
        ((upper - position_y) / displacement_y, true)
    } else {
        (1.0, false)
    }
}

pub(super) fn wind_velocity(wind: &dyn MediumField, position: Vec3) -> Result<Vec3, WeatherError> {
    let velocity = wind.sample(position).velocity;
    if !finite_vec(velocity) {
        return Err(WeatherError::InvalidVelocity);
    }
    Ok(velocity)
}
