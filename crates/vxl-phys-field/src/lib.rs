//! # vxl-phys-field
//!
//! 力场注册表（§1 vxl-phys-field）：重力/风/爆炸/吸引/排斥/涡流/自定义。
//! 每帧把力写入 `BodySet::force / torque` 累加器，由积分器消费并清零。
//! 注册表顺序固定（插入序），保证确定性。

#![forbid(unsafe_code)]

use vxl_phys_core::{BodySet, Vec3};

pub trait ForceField: Send + Sync {
    /// 对全体动体累加力/力矩。实现必须按体索引有序遍历。
    fn apply(&self, bodies: &mut BodySet);

    /// 只对调用方给出的活跃体索引（升序、动态/运动学且清醒）累加力/力矩。
    /// 默认退回全量 [`Self::apply`]，旧自定义场无需改动。
    fn apply_active(&self, bodies: &mut BodySet, active: &[u32]) {
        let _ = active;
        self.apply(bodies);
    }
}

/// 均匀重力场。
#[derive(Clone, Copy, Debug)]
pub struct GravityField {
    pub g: Vec3,
}

impl ForceField for GravityField {
    fn apply(&self, bodies: &mut BodySet) {
        for i in 0..bodies.len() {
            if !bodies.is_dynamic(i) {
                continue;
            }
            let mass = 1.0 / bodies.inv_mass[i];
            bodies.force[i] += self.g * mass;
        }
    }

    fn apply_active(&self, bodies: &mut BodySet, active: &[u32]) {
        for &ii in active {
            let i = ii as usize;
            if i >= bodies.len() || !bodies.is_dynamic(i) {
                continue;
            }
            let mass = 1.0 / bodies.inv_mass[i];
            bodies.force[i] += self.g * mass;
        }
    }
}

/// 均匀风场（M0 演示用；面元气动力版在 vxl-phys-aero / 布料 §4.7）。
#[derive(Clone, Copy, Debug)]
pub struct WindField {
    pub velocity: Vec3,
    /// `F = k·|v_rel|·v_rel`（**二次**阻力；⚠️ 2026-09-27 更正：原写"线性化阻力"，与式不符）。
    pub k: f32,
}

impl ForceField for WindField {
    fn apply(&self, bodies: &mut BodySet) {
        for i in 0..bodies.len() {
            if !bodies.is_dynamic(i) {
                continue;
            }
            let v_rel = self.velocity - bodies.linvel[i];
            bodies.force[i] += v_rel * (self.k * v_rel.length());
        }
    }

    fn apply_active(&self, bodies: &mut BodySet, active: &[u32]) {
        for &ii in active {
            let i = ii as usize;
            if i >= bodies.len() || !bodies.is_dynamic(i) {
                continue;
            }
            let v_rel = self.velocity - bodies.linvel[i];
            bodies.force[i] += v_rel * (self.k * v_rel.length());
        }
    }
}

/// 球形吸引/排斥场（正=吸引）。
#[derive(Clone, Copy, Debug)]
pub struct AttractField {
    pub center: Vec3,
    pub strength: f32,
}

impl ForceField for AttractField {
    fn apply(&self, bodies: &mut BodySet) {
        for i in 0..bodies.len() {
            if !bodies.is_dynamic(i) {
                continue;
            }
            let d = self.center - bodies.position[i];
            let dist = d.length().max(0.5);
            bodies.force[i] += d.normalize() * (self.strength / (dist * dist));
        }
    }

    fn apply_active(&self, bodies: &mut BodySet, active: &[u32]) {
        for &ii in active {
            let i = ii as usize;
            if i >= bodies.len() || !bodies.is_dynamic(i) {
                continue;
            }
            let d = self.center - bodies.position[i];
            let dist = d.length().max(0.5);
            bodies.force[i] += d.normalize() * (self.strength / (dist * dist));
        }
    }
}

/// 力场注册表：按插入序依次生效。
#[derive(Default)]
pub struct FieldRegistry {
    fields: Vec<Box<dyn ForceField>>,
}

impl FieldRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add(&mut self, field: Box<dyn ForceField>) {
        self.fields.push(field);
    }

    pub fn apply(&self, bodies: &mut BodySet) {
        for f in &self.fields {
            f.apply(bodies);
        }
    }

    pub fn apply_active(&self, bodies: &mut BodySet, active: &[u32]) {
        for f in &self.fields {
            f.apply_active(bodies, active);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{AttractField, FieldRegistry, GravityField, WindField};
    use vxl_phys_core::{BodySet, Quat, Shape, Vec3};

    fn sample() -> BodySet {
        let mut b = BodySet::new();
        b.push_static(Shape::Sphere { radius: 1.0 }, Vec3::ZERO, Quat::IDENTITY);
        b.push_dynamic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(1.0, 2.0, 3.0),
            Quat::IDENTITY,
            1.0,
        );
        b.push_dynamic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(-2.0, 0.0, 1.0),
            Quat::IDENTITY,
            1.0,
        );
        b.push_kinematic(
            Shape::Sphere { radius: 0.5 },
            Vec3::new(3.0, 1.0, 0.0),
            Quat::IDENTITY,
        );
        b.awake[2] = false;
        b
    }

    #[test]
    fn active_fields_match_full_on_awake_and_skip_inactive() {
        let mut reg = FieldRegistry::new();
        reg.add(Box::new(GravityField {
            g: Vec3::new(0.0, -9.81, 0.0),
        }));
        reg.add(Box::new(WindField {
            velocity: Vec3::new(4.0, 0.0, -1.0),
            k: 0.5,
        }));
        reg.add(Box::new(AttractField {
            center: Vec3::new(0.0, 0.0, 0.0),
            strength: 2.0,
        }));
        let mut full = sample();
        let mut sparse = sample();
        let active: Vec<u32> = (0..full.len())
            .filter(|&i| full.is_dynamic_or_kinematic(i) && full.awake[i])
            .map(|i| i as u32)
            .collect();
        reg.apply(&mut full);
        reg.apply_active(&mut sparse, &active);
        for &ii in &active {
            let i = ii as usize;
            if full.is_dynamic(i) {
                assert_eq!(sparse.force[i], full.force[i], "active force[{i}]");
            }
        }
        assert_eq!(sparse.force[2], Vec3::ZERO, "sleeping dynamic not touched");
        assert_eq!(sparse.force[0], Vec3::ZERO, "static not touched");
        assert_eq!(sparse.force[3], Vec3::ZERO, "kinematic not touched");
    }
}
