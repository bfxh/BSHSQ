//! 场景快照/恢复与安全删体：保存/重建真实 `World` 的公开物理状态、材质与关节。
//!
//! 快照覆盖：体类型/形状/位姿/速度/质量与惯性/攒力/睡眠/材质绑定、材质表、
//! 关节参数与断裂状态/断裂力、重力、tick。恢复时在局部 `World` 中完整重建，
//! 任一校验失败都不替换当前世界；删除体同样先重建成功再原子切换。

use crate::game::{checked_body_id, GameSession};
use crate::json::Json;
use vxl_phys::{
    joint_break_force, set_joint_broken, BodyType, DiagExt, Joint, Material, PhysConfig, Quat,
    Shape, Vec3, World,
};

#[derive(Clone, Copy, Debug)]
pub(crate) struct BodySnap {
    pub(crate) kind: BodyType,
    pub(crate) shape: Shape,
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) linvel: Vec3,
    pub(crate) angvel: Vec3,
    pub(crate) inv_mass: f32,
    pub(crate) local_inv_inertia: Vec3,
    pub(crate) force: Vec3,
    pub(crate) torque: Vec3,
    pub(crate) awake: bool,
    pub(crate) sleep_timer: f32,
    pub(crate) material: u32,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct JointSnap {
    pub(crate) joint: Joint,
    pub(crate) break_force: f32,
    pub(crate) broken: bool,
}

#[derive(Clone, Debug)]
pub struct WorldSnapshot {
    pub(crate) bodies: Vec<BodySnap>,
    pub(crate) materials: Vec<Material>,
    pub(crate) joints: Vec<JointSnap>,
    pub(crate) gravity: Vec3,
    pub(crate) tick: u64,
    pub(crate) state_hash: u128,
}

struct RemovalMaps {
    body_map: Vec<(u64, u64)>,
    joint_map: Vec<(u64, u64)>,
    dropped_joints: Vec<u64>,
}

struct FilteredJoints {
    joints: Vec<JointSnap>,
    joint_map: Vec<(u64, u64)>,
    dropped_joints: Vec<u64>,
}

impl WorldSnapshot {
    pub(crate) fn capture(world: &mut World) -> Self {
        let bodies = capture_bodies(world);
        let joints = capture_joints(world);
        let materials = world.bodies.materials.to_vec();
        Self {
            bodies,
            materials,
            joints,
            gravity: world.config.gravity,
            tick: world.tick,
            state_hash: world.state_hash(),
        }
    }

    pub(crate) fn meta_json(&self, id: u64) -> Json {
        Json::object(vec![
            ("snapshot_id", Json::uint(id)),
            ("tick", Json::uint(self.tick)),
            (
                "state_hash",
                Json::text(format!("0x{:032x}", self.state_hash)),
            ),
            ("body_count", Json::uint(self.bodies.len() as u64)),
            ("material_count", Json::uint(self.materials.len() as u64)),
            ("joint_count", Json::uint(self.joints.len() as u64)),
        ])
    }

    pub(crate) fn rebuild(&self) -> Result<World, String> {
        if self.materials.is_empty() {
            return Err("snapshot has no material table".into());
        }
        let mut world = World::new(PhysConfig {
            gravity: self.gravity,
            ..PhysConfig::default()
        });
        world.tick = self.tick;
        world.bodies.materials.clear();
        for &material in &self.materials {
            world.bodies.materials.push(material);
        }
        for body in &self.bodies {
            let i = push_body(&mut world, body);
            restore_body(&mut world, i, body);
        }
        restore_joints(&mut world, &self.joints);
        Ok(world)
    }

    fn without_body(&self, removed: usize) -> Result<(Self, RemovalMaps), String> {
        if removed >= self.bodies.len() {
            return Err(format!(
                "unknown body id {removed} (body_count={})",
                self.bodies.len()
            ));
        }
        let mut new_bodies = Vec::with_capacity(self.bodies.len() - 1);
        let mut body_map = Vec::with_capacity(self.bodies.len() - 1);
        for (old, body) in self.bodies.iter().enumerate() {
            if old == removed {
                continue;
            }
            let new_id = new_bodies.len() as u64;
            new_bodies.push(*body);
            body_map.push((old as u64, new_id));
        }
        let filtered = filter_joints(&self.joints, removed, self.bodies.len())?;
        let snap = Self {
            bodies: new_bodies,
            materials: self.materials.to_vec(),
            joints: filtered.joints,
            gravity: self.gravity,
            tick: self.tick,
            state_hash: self.state_hash,
        };
        Ok((
            snap,
            RemovalMaps {
                body_map,
                joint_map: filtered.joint_map,
                dropped_joints: filtered.dropped_joints,
            },
        ))
    }
}

fn capture_bodies(world: &World) -> Vec<BodySnap> {
    let b = &world.bodies;
    let mut out = Vec::with_capacity(b.len());
    for i in 0..b.len() {
        out.push(BodySnap {
            kind: b.body_type[i],
            shape: b.shape[i],
            position: b.position[i],
            rotation: b.rot(i),
            linvel: b.linvel[i],
            angvel: b.angvel(i),
            inv_mass: b.inv_mass[i],
            local_inv_inertia: b.local_inv_inertia[i],
            force: b.force[i],
            torque: b.torque[i],
            awake: b.awake[i],
            sleep_timer: b.sleep_timer[i],
            material: b.material[i],
        });
    }
    out
}

fn capture_joints(world: &World) -> Vec<JointSnap> {
    let n = world.joints.joints.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        out.push(JointSnap {
            joint: world.joints.joints[i],
            break_force: joint_break_force(&world.joints, i as u32),
            broken: world.joints.is_broken(i as u32),
        });
    }
    out
}

fn push_body(world: &mut World, body: &BodySnap) -> usize {
    let id = match body.kind {
        BodyType::Static => world
            .bodies
            .push_static(body.shape, body.position, body.rotation),
        BodyType::Kinematic => {
            world
                .bodies
                .push_kinematic(body.shape, body.position, body.rotation)
        }
        BodyType::Dynamic => {
            world
                .bodies
                .push_dynamic(body.shape, body.position, body.rotation, 1.0)
        }
    };
    id as usize
}

fn restore_body(world: &mut World, i: usize, body: &BodySnap) {
    let b = &mut world.bodies;
    b.inv_mass[i] = body.inv_mass;
    b.local_inv_inertia[i] = body.local_inv_inertia;
    b.linvel[i] = body.linvel;
    b.set_angvel_raw(i, body.angvel);
    b.force[i] = body.force;
    b.torque[i] = body.torque;
    b.awake[i] = body.awake;
    b.sleep_timer[i] = body.sleep_timer;
    b.material[i] = body.material;
}

fn restore_joints(world: &mut World, joints: &[JointSnap]) {
    for snap in joints {
        let id = if snap.break_force > 0.0 {
            world.joints.add_breakable(snap.joint, snap.break_force)
        } else {
            world.joints.add(snap.joint)
        };
        if snap.broken {
            set_joint_broken(&mut world.joints, id, true);
        }
    }
}

fn remap_body(old: usize, removed: usize, total: usize) -> Result<u32, String> {
    if old >= total || old == removed {
        return Err(format!("joint references invalid body id {old}"));
    }
    Ok(if old < removed { old } else { old - 1 } as u32)
}

fn filter_joints(
    joints: &[JointSnap],
    removed: usize,
    total_bodies: usize,
) -> Result<FilteredJoints, String> {
    let mut new_joints = Vec::new();
    let mut joint_map = Vec::new();
    let mut dropped = Vec::new();
    for (old_id, snap) in joints.iter().enumerate() {
        let a = snap.joint.a as usize;
        let b = snap.joint.b as usize;
        if a == removed || b == removed {
            dropped.push(old_id as u64);
            continue;
        }
        let mut joint = snap.joint;
        joint.a = remap_body(a, removed, total_bodies)?;
        joint.b = remap_body(b, removed, total_bodies)?;
        let new_id = new_joints.len() as u64;
        new_joints.push(JointSnap {
            joint,
            break_force: snap.break_force,
            broken: snap.broken,
        });
        joint_map.push((old_id as u64, new_id));
    }
    Ok(FilteredJoints {
        joints: new_joints,
        joint_map,
        dropped_joints: dropped,
    })
}

fn pairs_json(pairs: &[(u64, u64)]) -> Json {
    let items: Vec<Json> = pairs
        .iter()
        .map(|(old, new)| Json::object(vec![("old", Json::uint(*old)), ("new", Json::uint(*new))]))
        .collect();
    Json::array(items)
}

impl GameSession {
    /// 保存当前真实世界快照，返回 snapshot_id 与元信息。
    pub fn take_snapshot(&mut self) -> Result<Json, String> {
        let snap = WorldSnapshot::capture(&mut self.world);
        let id = self.snapshots.len() as u64;
        let json = snap.meta_json(id);
        self.snapshots.push(snap);
        Ok(json)
    }

    /// 原子恢复指定快照；失败不替换当前世界。
    pub fn restore_snapshot(&mut self, id: u64) -> Result<Json, String> {
        if id > usize::MAX as u64 || id as usize >= self.snapshots.len() {
            return Err(format!(
                "unknown snapshot_id {id} (snapshot_count={})",
                self.snapshots.len()
            ));
        }
        let world = self.snapshots[id as usize].rebuild()?;
        self.world = world;
        self.summary()
    }

    /// 列出会话内全部快照元信息。
    pub fn list_snapshots(&self) -> Json {
        let items: Vec<Json> = self
            .snapshots
            .iter()
            .enumerate()
            .map(|(i, snap)| snap.meta_json(i as u64))
            .collect();
        Json::object(vec![
            ("snapshot_count", Json::uint(items.len() as u64)),
            ("snapshots", Json::array(items)),
        ])
    }

    /// 删除一个体：用快照重建引擎世界，保留其余体精确状态；返回 id 映射与结果摘要。
    pub fn remove_body(&mut self, id: u64) -> Result<Json, String> {
        let removed = checked_body_id(&self.world, id)?;
        let snap = WorldSnapshot::capture(&mut self.world);
        let (filtered, maps) = snap.without_body(removed)?;
        let world = filtered.rebuild()?;
        self.world = world;
        let hash = self.state_hash();
        let dropped: Vec<Json> = maps.dropped_joints.iter().map(|j| Json::uint(*j)).collect();
        Ok(Json::object(vec![
            ("removed_body", Json::uint(id)),
            ("body_count", Json::uint(self.world.bodies.len() as u64)),
            ("joint_count", Json::uint(self.world.joints.len() as u64)),
            ("dropped_joints", Json::array(dropped)),
            ("body_id_map", pairs_json(&maps.body_map)),
            ("joint_id_map", pairs_json(&maps.joint_map)),
            ("tick", Json::uint(self.world.tick)),
            ("state_hash", Json::text(hash)),
        ]))
    }
}
