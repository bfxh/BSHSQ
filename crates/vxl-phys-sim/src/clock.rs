//! 固定步时钟：**唯一口径是 `tick`**。
//!
//! 不保存“每步 += dt”的累加器——那会和 `tick` 漂移。时间永远由
//! `tick as f32 * dt` 派生，和 BSHSQ `World::sim_time` 同口径。

/// 时钟构造错误。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockError {
    /// `dt` 必须是有限正数。
    InvalidDt,
}

impl std::fmt::Display for ClockError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidDt => f.write_str("dt must be a finite positive number"),
        }
    }
}

impl std::error::Error for ClockError {}

/// 固定步时钟。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedClock {
    tick: u64,
    dt: f32,
}

impl FixedClock {
    pub fn new(dt: f32) -> Result<Self, ClockError> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(ClockError::InvalidDt);
        }
        Ok(Self { tick: 0, dt })
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }

    pub fn dt(&self) -> f32 {
        self.dt
    }

    /// 当前仿真时刻（秒）。与 BSHSQ 一致，用 `tick · dt` 而不是累加。
    pub fn time_s(&self) -> f32 {
        self.tick as f32 * self.dt
    }

    /// 推进一个 tick，返回新 tick 号。
    pub fn advance(&mut self) -> u64 {
        self.tick = self.tick.saturating_add(1);
        self.tick
    }

    /// **把时钟拨回指定 tick**（状态回滚用）。
    ///
    /// 只该用在「世界也被一起回滚」的场合：单拨时钟会让 `time_s` 与体位置对不上。
    pub fn set_tick(&mut self, tick: u64) {
        self.tick = tick;
    }
}

#[cfg(test)]
mod tests {
    use super::{ClockError, FixedClock};

    #[test]
    fn rejects_invalid_dt() {
        assert_eq!(FixedClock::new(0.0), Err(ClockError::InvalidDt));
        assert_eq!(FixedClock::new(f32::NAN), Err(ClockError::InvalidDt));
        assert_eq!(FixedClock::new(-1.0), Err(ClockError::InvalidDt));
    }

    #[test]
    fn time_is_derived_from_tick() -> Result<(), Box<dyn std::error::Error>> {
        let mut clock = FixedClock::new(1.0 / 60.0)?;
        assert_eq!(clock.tick(), 0);
        assert_eq!(clock.time_s(), 0.0);
        clock.advance();
        assert_eq!(clock.tick(), 1);
        assert_eq!(clock.time_s(), 1.0 / 60.0);
        Ok(())
    }
}
