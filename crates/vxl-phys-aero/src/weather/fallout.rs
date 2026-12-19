use super::atmosphere::{Atmosphere, GRAVITY};
use super::dynamics::wind_velocity;
use super::WeatherError;
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

/// 一组共享终速谱的雨水；域外雨幡蒸发、热交换与独立液滴惯性尚不在本输运模型内。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RainPacket {
    pub(super) position: Vec3,
    pub(super) mass_kg: f32,
    pub(super) temperature_k: f32,
    pub(super) fall_speed_ref: f32,
    pub(super) velocity: Vec3,
}

impl RainPacket {
    pub fn position(&self) -> Vec3 {
        self.position
    }

    pub fn mass_kg(&self) -> f32 {
        self.mass_kg
    }

    pub fn temperature_k(&self) -> f32 {
        self.temperature_k
    }

    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }

    pub fn enthalpy_j(&self) -> f32 {
        self.mass_kg * 4186.0 * (self.temperature_k - 273.15)
    }

    pub(super) fn advance(
        self,
        dt: f32,
        wind: &dyn MediumField,
        atmosphere: Atmosphere,
    ) -> Result<RainAdvance, WeatherError> {
        let density = atmosphere.sample(self.position.y)?.sample().dry_air_density;
        let fall_speed = self.fall_speed_ref * (1.16 / density).sqrt();
        let velocity = wind_velocity(wind, self.position)? - Vec3::new(0.0, fall_speed, 0.0);
        let (elapsed, destination) = if velocity.y < 0.0 && self.position.y + velocity.y * dt <= 0.0
        {
            (self.position.y / -velocity.y, Destination::Ground)
        } else if velocity.y > 0.0 && self.position.y + velocity.y * dt >= atmosphere.ceiling_m() {
            (
                (atmosphere.ceiling_m() - self.position.y) / velocity.y,
                Destination::Outflow,
            )
        } else {
            (dt, Destination::Airborne)
        };
        let mut position = self.position + velocity * elapsed;
        match destination {
            Destination::Ground => position.y = 0.0,
            Destination::Outflow => position.y = atmosphere.ceiling_m(),
            Destination::Airborne => {}
        }
        let drag_heat_j = self.mass_kg * GRAVITY * fall_speed * elapsed;
        if !super::dynamics::finite_vec(position) || !drag_heat_j.is_finite() {
            return Err(WeatherError::UnstableStep);
        }
        Ok(RainAdvance {
            packet: Self {
                position,
                velocity,
                ..self
            },
            destination,
            drag_heat_j,
        })
    }
}

#[derive(Clone, Copy)]
pub(super) enum Destination {
    Airborne,
    Ground,
    Outflow,
}

pub(super) struct RainAdvance {
    pub packet: RainPacket,
    pub destination: Destination,
    pub drag_heat_j: f32,
}
