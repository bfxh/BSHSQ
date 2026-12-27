//! 场景与体规格：模拟器上层的**唯一输入模型**。
//!
//! 这里只做数据校验，不创建 `World`、不分配体号。体号由 `Scene::push` 按插入序
//! 稠密分配（`0..n`），运行时可把 `SimId` 直接当映射表下标，避免每 tick 查哈希。

use vxl_phys_core::{Quat, Shape, Vec3};

/// 模拟器侧体号。与后端 `BodyId` 分离：场景可以换后端，体号不变。
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SimId(pub u32);

/// 体的驱动方式。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    /// 静态几何（地面、墙、关卡）。
    Static,
    /// 受重力/接触/冲量驱动的动态体。
    Dynamic,
    /// 宿主驱动、质量无限但速度进求解器的运动学体。
    Kinematic,
}

/// 一条体规格。`density` 只对 [`BodyKind::Dynamic`] 有意义。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodySpec {
    pub id: SimId,
    pub kind: BodyKind,
    pub shape: Shape,
    pub position: Vec3,
    pub rotation: Quat,
    pub density: f32,
}

/// 场景级错误：构建期拒绝，不把非法值带进运行时。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SceneError {
    /// 重力不是有限值。
    NonFiniteGravity,
    /// 体位姿含 NaN/Inf。
    NonFinitePose(SimId),
    /// 动态体密度不是有限正数。
    InvalidDensity(SimId),
}

impl std::fmt::Display for SceneError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NonFiniteGravity => f.write_str("gravity must be finite"),
            Self::NonFinitePose(id) => write!(f, "body {:?} pose must be finite", id),
            Self::InvalidDensity(id) => {
                write!(
                    f,
                    "dynamic body {:?} density must be finite and positive",
                    id
                )
            }
        }
    }
}

impl std::error::Error for SceneError {}

/// 后端无关的场景。
#[derive(Clone, Debug, PartialEq)]
pub struct Scene {
    gravity: Vec3,
    bodies: Vec<BodySpec>,
}

impl Scene {
    /// 新建空场景。重力必须是有限值；非法值在入口拒绝。
    pub fn new(gravity: Vec3) -> Result<Self, SceneError> {
        if !gravity.is_finite() {
            return Err(SceneError::NonFiniteGravity);
        }
        Ok(Self {
            gravity,
            bodies: Vec::new(),
        })
    }

    /// 追加一条体，返回按插入序分配的 [`SimId`]。
    pub fn push(
        &mut self,
        kind: BodyKind,
        shape: Shape,
        position: Vec3,
        rotation: Quat,
        density: f32,
    ) -> Result<SimId, SceneError> {
        let id = SimId(self.bodies.len() as u32);
        if !position.is_finite() || !quat_is_finite(rotation) {
            return Err(SceneError::NonFinitePose(id));
        }
        if kind == BodyKind::Dynamic && (!density.is_finite() || density <= 0.0) {
            return Err(SceneError::InvalidDensity(id));
        }
        self.bodies.push(BodySpec {
            id,
            kind,
            shape,
            position,
            rotation,
            density,
        });
        Ok(id)
    }

    pub fn gravity(&self) -> Vec3 {
        self.gravity
    }

    pub fn bodies(&self) -> &[BodySpec] {
        &self.bodies
    }

    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }
}

fn quat_is_finite(q: Quat) -> bool {
    q.x.is_finite() && q.y.is_finite() && q.z.is_finite() && q.w.is_finite()
}

#[cfg(test)]
mod tests {
    use super::{BodyKind, Quat, Scene, SceneError, Shape, SimId, Vec3};

    fn box_shape() -> Shape {
        Shape::Box {
            half: Vec3::splat(0.5),
        }
    }

    #[test]
    fn ids_are_dense_and_ordered() -> Result<(), Box<dyn std::error::Error>> {
        let mut scene = Scene::new(Vec3::new(0.0, -9.81, 0.0))?;
        for expected in 0..3 {
            let id = scene.push(
                BodyKind::Static,
                box_shape(),
                Vec3::ZERO,
                Quat::IDENTITY,
                0.0,
            )?;
            assert_eq!(id, SimId(expected));
        }
        assert_eq!(scene.len(), 3);
        assert!(scene
            .bodies()
            .iter()
            .enumerate()
            .all(|(i, b)| b.id.0 as usize == i));
        Ok(())
    }

    #[test]
    fn rejects_non_finite_gravity() {
        assert_eq!(
            Scene::new(Vec3::new(0.0, f32::NAN, 0.0)),
            Err(SceneError::NonFiniteGravity)
        );
    }

    #[test]
    fn rejects_bad_dynamic_density() -> Result<(), Box<dyn std::error::Error>> {
        let mut scene = Scene::new(Vec3::ZERO)?;
        let result = scene.push(
            BodyKind::Dynamic,
            box_shape(),
            Vec3::ZERO,
            Quat::IDENTITY,
            0.0,
        );
        assert_eq!(result, Err(SceneError::InvalidDensity(SimId(0))));
        Ok(())
    }
}
