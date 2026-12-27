//! 一个 MCP 会话操控的真实 BSHSQ `World`：场景创建、体编辑、步进与查询。
//!
//! 物理参数锁在引擎默认档（`PhysConfig::default()`），仅允许改重力：不开放低迭代/粗子步等
//! “简化模式”，确保 AI 通过工具验证到的行为就是游戏里真实物理。

use crate::json::Json;
use crate::snapshot::WorldSnapshot;
use vxl_phys::{
    BodyBuildExt, BodyId, BodyType, DiagExt, KinematicExt, PhysConfig, Quat, Shape, Vec3, World,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Static,
    Dynamic,
    Kinematic,
}

struct ParsedBody {
    kind: Kind,
    shape: Shape,
    position: Vec3,
    rotation: Quat,
    density: f32,
    linvel: Vec3,
    angvel: Vec3,
    material: Option<u64>,
}

/// 操控真实 `World` 的会话状态。
pub struct GameSession {
    pub(crate) world: World,
    pub(crate) snapshots: Vec<WorldSnapshot>,
}

impl Default for GameSession {
    fn default() -> Self {
        Self::new()
    }
}

impl GameSession {
    /// 以默认物理配置与空世界启动。
    pub fn new() -> Self {
        Self {
            world: World::new(PhysConfig::default()),
            snapshots: Vec::new(),
        }
    }

    /// 接管一个已存在的真实 `World`（游戏引擎嵌入场景用；不复制、不简化）。
    pub fn from_world(world: World) -> Self {
        Self {
            world,
            snapshots: Vec::new(),
        }
    }

    /// 只读访问内部 `World`（嵌入方检查/渲染用）。
    pub fn world(&self) -> &World {
        &self.world
    }

    /// 可变访问内部 `World`（嵌入方与自身运行时共享同一个 World）。
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// 新建/重置世界：只接受重力向量 + 一批体规格；全部校验通过才替换当前世界。
    pub fn create(&mut self, gravity: Vec3, specs: &[Json]) -> Result<(), String> {
        if !gravity.is_finite() {
            return Err("gravity must contain finite numbers".into());
        }
        let mut world = World::new(PhysConfig {
            gravity,
            ..PhysConfig::default()
        });
        for spec in specs {
            add_parsed(&mut world, parse_body_spec(spec)?)?;
        }
        self.world = world;
        Ok(())
    }

    /// 追加一具体；参数不合法或物理约束不满足时拒绝，原子失败不改世界。
    pub fn spawn(&mut self, spec: &Json) -> Result<u64, String> {
        let parsed = parse_body_spec(spec)?;
        add_parsed(&mut self.world, parsed)
    }

    /// 推进 `ticks` 个固定步（1 tick = 1/60 s，使用引擎真实管线）。
    pub fn step(&mut self, ticks: u64) -> Result<(), String> {
        if ticks == 0 || ticks > 1_000_000 {
            return Err("ticks must be in 1..=1000000".into());
        }
        for _ in 0..ticks {
            self.world.step();
        }
        Ok(())
    }

    /// 让“已有真实接触且速度近零”的动态体立刻进入引擎睡眠（加载期预沉降）。
    pub fn settle_initial(&mut self) -> usize {
        self.world.settle_initial()
    }

    /// 世界完整状态（含配置文件、健康度、哈希与可选体过滤）。
    pub fn state(&mut self, ids: Option<&[u64]>) -> Result<Json, String> {
        self.state_impl(ids, true)
    }

    /// 只含 tick/健康度/哈希摘要（不含体列表），用于 step/create 的轻量回执。
    pub fn summary(&mut self) -> Result<Json, String> {
        self.state_impl(None, false)
    }

    fn state_impl(&mut self, ids: Option<&[u64]>, include_bodies: bool) -> Result<Json, String> {
        let mut bodies = Vec::new();
        if include_bodies {
            if let Some(filter) = ids {
                for &id in filter {
                    let i = checked_body_id(&self.world, id)?;
                    bodies.push(body_json(&self.world, i));
                }
            } else {
                for i in 0..self.world.bodies.len() {
                    bodies.push(body_json(&self.world, i));
                }
            }
        }
        let hash = self.world.state_hash();
        let health = self.world.health();
        let cfg = &self.world.config;
        let mut items = vec![
            ("tick", Json::uint(self.world.tick)),
            ("time_s", Json::num(self.world.sim_time())),
            ("idle", Json::boolean(self.world.is_idle())),
            ("body_count", Json::uint(self.world.bodies.len() as u64)),
            ("state_hash", Json::text(format!("0x{hash:032x}"))),
            (
                "config",
                Json::object(vec![
                    ("gravity", vec3_json(cfg.gravity)),
                    ("dt", Json::num(cfg.dt)),
                    ("substeps", Json::uint(cfg.substeps as u64)),
                    (
                        "velocity_iterations",
                        Json::uint(cfg.velocity_iterations as u64),
                    ),
                ]),
            ),
            (
                "health",
                Json::object(vec![
                    ("awake_bodies", Json::uint(health.awake_bodies as u64)),
                    ("nan_bodies", Json::uint(health.nan_bodies as u64)),
                    ("contacts", Json::uint(health.contacts as u64)),
                    ("max_depth", Json::num(health.max_depth)),
                    (
                        "deep_penetrations",
                        Json::uint(health.deep_penetrations as u64),
                    ),
                ]),
            ),
        ];
        if include_bodies {
            items.push(("bodies", Json::array(bodies)));
        }
        items.push(("timings_us", Json::uint(self.world.timings().total_us())));
        Ok(Json::object(items))
    }

    /// 单具体当前状态。
    pub fn body(&self, id: u64) -> Result<Json, String> {
        let i = checked_body_id(&self.world, id)?;
        Ok(body_json(&self.world, i))
    }

    /// 当前世界规范状态哈希（xxh3-128 十六进制）。
    pub fn state_hash(&mut self) -> String {
        format!("0x{:032x}", self.world.state_hash())
    }

    /// 动态体直接设速度；运动学体走引擎的运动学驱动接口。
    pub fn set_velocity(
        &mut self,
        id: u64,
        lin: Option<Vec3>,
        ang: Option<Vec3>,
    ) -> Result<Json, String> {
        let i = checked_body_id(&self.world, id)?;
        if !self.world.bodies.is_dynamic_or_kinematic(i) {
            return Err(format!(
                "body {id} is static; static bodies cannot receive velocity"
            ));
        }
        if let Some(v) = lin {
            if !v.is_finite() {
                return Err("linvel must be finite".into());
            }
            self.world.bodies.set_linvel(i, v);
        }
        if let Some(w) = ang {
            if !w.is_finite() {
                return Err("angvel must be finite".into());
            }
            self.world.bodies.set_angvel(i, w);
        }
        Ok(body_json(&self.world, i))
    }

    /// 运动学速度驱动（只接受 Kinematic 体）。
    pub fn set_kinematic_velocity(
        &mut self,
        id: u64,
        lin: Vec3,
        ang: Vec3,
    ) -> Result<Json, String> {
        if !lin.is_finite() || !ang.is_finite() {
            return Err("velocity must be finite".into());
        }
        let i = checked_body_id(&self.world, id)?;
        if !self.world.bodies.is_kinematic(i) {
            return Err(format!("body {id} is not kinematic"));
        }
        self.world.set_kinematic_velocity(i as BodyId, lin, ang);
        Ok(body_json(&self.world, i))
    }

    /// 运动学位移驱动：按引擎固定 dt 反算本 tick 速度，使本 tick 末落到目标处。
    pub fn set_kinematic_target(&mut self, id: u64, target: Vec3) -> Result<Json, String> {
        if !target.is_finite() {
            return Err("target must be finite".into());
        }
        let i = checked_body_id(&self.world, id)?;
        if !self.world.bodies.is_kinematic(i) {
            return Err(format!("body {id} is not kinematic"));
        }
        self.world.set_kinematic_target(i as BodyId, target);
        Ok(body_json(&self.world, i))
    }

    /// 对动态体施加脉冲（世界系、作用于世界点；默认作用在质心）。
    pub fn apply_impulse(
        &mut self,
        id: u64,
        impulse: Vec3,
        point: Option<Vec3>,
    ) -> Result<Json, String> {
        if !impulse.is_finite() {
            return Err("impulse must be finite".into());
        }
        let i = checked_body_id(&self.world, id)?;
        if !self.world.bodies.is_dynamic(i) {
            return Err(format!(
                "body {id} is not dynamic; impulse requires a dynamic body"
            ));
        }
        let world_point = point.unwrap_or_else(|| self.world.bodies.position[i]);
        if !world_point.is_finite() {
            return Err("point must be finite".into());
        }
        self.world.bodies.apply_impulse(i, impulse, world_point);
        Ok(body_json(&self.world, i))
    }

    /// 给动态体累加外力/外力矩，下一次 step 由真实积分器消费并清零（睡眠中自动唤醒）。
    pub fn apply_force(&mut self, id: u64, force: Vec3, torque: Vec3) -> Result<Json, String> {
        if !force.is_finite() || !torque.is_finite() {
            return Err("force/torque must be finite".into());
        }
        let i = checked_body_id(&self.world, id)?;
        if !self.world.bodies.is_dynamic(i) {
            return Err(format!(
                "body {id} is not dynamic; force requires a dynamic body"
            ));
        }
        self.world.bodies.force[i] += force;
        self.world.bodies.torque[i] += torque;
        self.world.bodies.wake(i);
        let mut value = body_json(&self.world, i);
        if let Json::Obj(items) = &mut value {
            items.push((
                "pending_force".into(),
                vec3_json(self.world.bodies.force[i]),
            ));
            items.push((
                "pending_torque".into(),
                vec3_json(self.world.bodies.torque[i]),
            ));
        }
        Ok(value)
    }

    /// 只读 helper：当前体数（测试/文档用）。
    pub fn body_count(&self) -> usize {
        self.world.bodies.len()
    }
}

fn add_parsed(world: &mut World, body: ParsedBody) -> Result<u64, String> {
    if body.kind == Kind::Static
        && (body.linvel.length_squared() > 0.0 || body.angvel.length_squared() > 0.0)
    {
        return Err("static body cannot have initial velocity".into());
    }
    if let Some(mid) = body.material {
        if mid >= world.bodies.materials.len() as u64 {
            return Err(format!(
                "unknown material id {mid} (material_count={})",
                world.bodies.materials.len()
            ));
        }
    }
    let id = match body.kind {
        Kind::Static => world.add_static(body.shape, body.position, body.rotation),
        Kind::Dynamic => world.add_dynamic(body.shape, body.position, body.rotation, body.density),
        Kind::Kinematic => world.add_kinematic(body.shape, body.position, body.rotation),
    };
    let i = id as usize;
    if body.linvel != Vec3::ZERO {
        world.bodies.set_linvel(i, body.linvel);
    }
    if body.angvel != Vec3::ZERO {
        world.bodies.set_angvel(i, body.angvel);
    }
    if body.kind != Kind::Static {
        world.bodies.wake(i);
    }
    if let Some(mid) = body.material {
        world.bodies.set_material(i, mid as u32);
    }
    Ok(id as u64)
}

fn parse_material_id(spec: &Json) -> Result<Option<u64>, String> {
    match spec.get("material") {
        None | Some(Json::Null) => Ok(None),
        Some(v) => v
            .as_u64()
            .map(Some)
            .ok_or_else(|| "body.material must be a non-negative material id".to_string()),
    }
}

pub(crate) fn checked_body_id(world: &World, id: u64) -> Result<usize, String> {
    if id > usize::MAX as u64 {
        return Err("body id out of range".into());
    }
    let i = id as usize;
    if i >= world.bodies.len() {
        return Err(format!(
            "unknown body id {id} (body_count={})",
            world.bodies.len()
        ));
    }
    Ok(i)
}

fn parse_kind(spec: &Json) -> Result<Kind, String> {
    match spec.get("kind").and_then(Json::as_str) {
        Some("static") => Ok(Kind::Static),
        Some("dynamic") => Ok(Kind::Dynamic),
        Some("kinematic") => Ok(Kind::Kinematic),
        Some(other) => Err(format!(
            "unknown body kind `{other}` (static|dynamic|kinematic)"
        )),
        None => Err("body.kind is required (static|dynamic|kinematic)".into()),
    }
}

fn parse_rotation_spec(spec: &Json) -> Result<Quat, String> {
    match spec.get("rotation") {
        Some(v) => parse_rotation(v),
        None => Ok(Quat::IDENTITY),
    }
}

fn parse_density(spec: &Json) -> Result<f32, String> {
    match spec.get("density") {
        Some(v) => positive_f32(v, "density"),
        None => Ok(1000.0),
    }
}

fn parse_body_spec(spec: &Json) -> Result<ParsedBody, String> {
    if spec.as_object().is_none() {
        return Err("body spec must be an object".into());
    }
    let kind = parse_kind(spec)?;
    let shape_value = spec
        .get("shape")
        .ok_or_else(|| "body.shape is required".to_string())?;
    Ok(ParsedBody {
        kind,
        shape: parse_shape(shape_value)?,
        position: parse_optional_vec3(spec, "position", Vec3::ZERO)?,
        rotation: parse_rotation_spec(spec)?,
        density: parse_density(spec)?,
        linvel: parse_optional_vec3(spec, "linvel", Vec3::ZERO)?,
        angvel: parse_optional_vec3(spec, "angvel", Vec3::ZERO)?,
        material: parse_material_id(spec)?,
    })
}

fn parse_round(value: &Json) -> Result<(f32, f32), String> {
    Ok((
        required_positive(value, "half_height")?,
        required_positive(value, "radius")?,
    ))
}

pub(crate) fn parse_shape(value: &Json) -> Result<Shape, String> {
    let ty = value
        .get("type")
        .and_then(Json::as_str)
        .ok_or_else(|| "shape.type is required".to_string())?;
    match ty {
        "box" => parse_box(value),
        "sphere" => Ok(Shape::Sphere {
            radius: required_positive(value, "radius")?,
        }),
        "cylinder" => {
            let (half_height, radius) = parse_round(value)?;
            Ok(Shape::Cylinder {
                half_height,
                radius,
            })
        }
        "capsule" => {
            let (half_height, radius) = parse_round(value)?;
            Ok(Shape::Capsule {
                half_height,
                radius,
            })
        }
        "cone" => {
            let (half_height, radius) = parse_round(value)?;
            Ok(Shape::Cone {
                half_height,
                radius,
            })
        }
        other => Err(format!(
            "unsupported shape type `{other}` (box|sphere|cylinder|capsule|cone)"
        )),
    }
}

fn parse_box(value: &Json) -> Result<Shape, String> {
    let half = parse_vec3_field(value, "half")?;
    if half.x <= 0.0 || half.y <= 0.0 || half.z <= 0.0 {
        return Err("box.half components must be > 0".into());
    }
    Ok(Shape::Box { half })
}

fn parse_optional_vec3(obj: &Json, key: &str, default: Vec3) -> Result<Vec3, String> {
    match obj.get(key) {
        Some(Json::Null) => Ok(default),
        Some(_) => parse_vec3_field(obj, key),
        None => Ok(default),
    }
}

fn parse_vec3_field(obj: &Json, key: &str) -> Result<Vec3, String> {
    let v = obj.get(key).ok_or_else(|| format!("{key} is required"))?;
    parse_vec3_value(v, key)
}

pub(crate) fn parse_vec3_value(v: &Json, name: &str) -> Result<Vec3, String> {
    let items = v
        .as_array()
        .ok_or_else(|| format!("{name} must be [x, y, z]"))?;
    if items.len() != 3 {
        return Err(format!("{name} must have 3 components"));
    }
    let mut out = [0.0f32; 3];
    for (i, item) in items.iter().enumerate() {
        let f = item
            .as_f32()
            .ok_or_else(|| format!("{name}[{i}] must be a finite number"))?;
        out[i] = f;
    }
    Ok(Vec3::new(out[0], out[1], out[2]))
}

pub(crate) fn parse_rotation(v: &Json) -> Result<Quat, String> {
    let items = v
        .as_array()
        .ok_or_else(|| "rotation must be [x, y, z, w]".to_string())?;
    if items.len() != 4 {
        return Err("rotation must have 4 components".into());
    }
    let mut q = [0.0f32; 4];
    for (i, item) in items.iter().enumerate() {
        q[i] = item
            .as_f32()
            .ok_or_else(|| format!("rotation[{i}] must be finite"))?;
    }
    let norm_sq: f32 = q.iter().map(|c| c * c).sum();
    if !norm_sq.is_finite() || norm_sq <= 1e-12 {
        return Err("rotation quaternion must be non-zero finite".into());
    }
    let inv = 1.0 / norm_sq.sqrt();
    Ok(Quat::new(q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv))
}

fn positive_f32(v: &Json, name: &str) -> Result<f32, String> {
    let f = v
        .as_f32()
        .ok_or_else(|| format!("{name} must be a finite number"))?;
    if !f.is_finite() || f <= 0.0 {
        return Err(format!("{name} must be finite and > 0"));
    }
    Ok(f)
}

fn required_positive(obj: &Json, key: &str) -> Result<f32, String> {
    let v = obj.get(key).ok_or_else(|| format!("{key} is required"))?;
    positive_f32(v, key)
}

pub(crate) fn body_json(world: &World, i: usize) -> Json {
    let kind = match world.bodies.body_type[i] {
        BodyType::Static => "static",
        BodyType::Dynamic => "dynamic",
        BodyType::Kinematic => "kinematic",
    };
    let pos = world.bodies.position[i];
    let rot = world.bodies.rot(i);
    let lin = world.bodies.linvel[i];
    let ang = world.bodies.angvel(i);
    Json::object(vec![
        ("id", Json::uint(i as u64)),
        ("kind", Json::text(kind)),
        ("shape", Json::text(world.bodies.shape[i].kind_name())),
        ("position", vec3_json(pos)),
        ("rotation", quat_json(rot)),
        ("linvel", vec3_json(lin)),
        ("angvel", vec3_json(ang)),
        ("awake", Json::boolean(world.bodies.awake[i])),
        ("inv_mass", Json::num(world.bodies.inv_mass[i])),
        ("material", Json::uint(world.bodies.material[i] as u64)),
    ])
}

pub(crate) fn vec3_json(v: Vec3) -> Json {
    Json::array(vec![Json::num(v.x), Json::num(v.y), Json::num(v.z)])
}

pub(crate) fn quat_json(q: Quat) -> Json {
    Json::array(vec![
        Json::num(q.x),
        Json::num(q.y),
        Json::num(q.z),
        Json::num(q.w),
    ])
}
