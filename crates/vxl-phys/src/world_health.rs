//! world_health：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;

impl World {
    /// §3 稳定性指标采集。
    pub fn health(&self) -> HealthReport {
        let mut rep = HealthReport::default();
        // 耦合审计（`PLAN-COUPLING.md` §5 C0）：把"睡眠/静态体收不到的作用"变成账。
        crate::world_step::coupling::fill_health(&mut rep, self);
        for i in 0..self.bodies.len() {
            if !self.bodies.position[i].is_finite() || !self.bodies.linvel[i].is_finite() {
                rep.nan_bodies += 1;
            }
            // 活跃度只对"会动的"有意义（静态 marker 恒置 awake=true 但不参与休眠；运动学体算）。
            if self.bodies.is_dynamic_or_kinematic(i) && self.bodies.awake[i] {
                rep.awake_bodies += 1;
            }
        }
        let limit = self.config.contact_skin * 4.0;
        for m in &self.manifolds {
            rep.contacts += m.points.len() as u32;
            for p in &m.points {
                rep.max_depth = rep.max_depth.max(p.depth);
                if p.depth > limit {
                    rep.deep_penetrations += 1;
                }
            }
        }
        rep
    }

    /// **上一帧是否走了全睡早退**：`true` ⇒ 该帧没有任何状态变化（位置、速度、接触、
    /// 睡眠计时全没动，只有 `tick` 前进）。上层可以用它跳过整份状态拷贝（快照 / 回滚点）。
    ///
    /// ⚠️ 它只描述**上一次 `step`**，不覆盖 `step` 之外的直接写入（`bodies` 是公开可变的）。
    /// 调用方一旦通过任何别的口改过世界，就必须当成 `false`。
    pub fn is_idle(&self) -> bool {
        self.idle
    }

    /// **强制下一帧全量重建宽相**（AABB 全算 + 树重建）。
    ///
    /// 只为「状态回滚 / 读档恢复」存在：宽相 AABB 是增量维护的，睡眠体与静态体沿用
    /// 上帧值。恢复把体搬回旧位置后，这些体既「位置变了」又「仍是睡着」，
    /// 增量分支会漏掉它们 ⇒ 必须整份重算。正常运行时别调用（代价一次全量重建）。
    pub fn invalidate_broadphase(&mut self) {
        self.broad.invalidate();
        self.arenas.versions.topology = self.arenas.versions.topology.wrapping_add(1);
    }

    /// **清空求解器的 warm-start 接触历史**（回滚 / 读档 / 剧情检查点专用）。
    ///
    /// 与 [`Self::invalidate_broadphase`] 成对出现：宽相重算解决「体搬回旧位置」，
    /// warm 清空解决「旧冲量还停在未来」。少这一条，回滚后的重演会带着别的
    /// 时间线的冲量起步 —— 位置能对上，轨迹对不上（逐位）。
    pub fn invalidate_warm_start(&mut self) {
        self.solver.clear_warm_start();
    }

    /// **装载后预沉降**：把「有真实接触且速度近零」的动态体直接置睡，返回置睡个数。
    ///
    /// 用途：省掉逐 tick 攒 `sleep_time` 的那几十帧。十万体静态摆放场景实测要 31 tick
    /// 才全部入睡，而每帧都在同时解十条万条地面接触（100–500 ms/帧）—— 合计约 3 秒
    /// 的"加载期重帧"。调用方在 `step()` 之后（接触集已生成）调本函数，只需要**一帧**代价。
    ///
    /// 判据（三条都要）：
    /// - 该体是**动态**且**清醒**（运动学体永不入睡；已睡的不重复处理）；
    /// - 所在流形上有**真实接触**（某点 `depth >= 0`）—— 皮肤带内的预期接触（`depth < 0`）
    ///   不算支撑，否则悬空在皮肤距离内的体也会被误睡；
    /// - 线速度、角速度都在睡眠阈值内（与 `sleep_pass` 同一对阈值）。
    ///
    /// **默认不调用**：这是"场景一开始就已落定"的已知前提，不能对一般场景自动施加。
    pub fn settle_initial(&mut self) -> usize {
        let lin_max = self.config.sleep_linear;
        let ang_max = self.config.sleep_angular;
        let mut slept = 0usize;
        for m in &self.manifolds {
            if !m.points.iter().any(|p| p.depth >= 0.0) {
                continue;
            }
            for &bi in &[m.a, m.b] {
                let i = bi as usize;
                if !self.bodies.is_dynamic_or_kinematic(i)
                    || self.bodies.is_kinematic(i)
                    || !self.bodies.awake[i]
                {
                    continue;
                }
                if self.bodies.linvel[i].length() >= lin_max
                    || self.bodies.angvel(i).length() >= ang_max
                {
                    continue;
                }
                self.bodies.awake[i] = false;
                self.bodies.linvel[i] = Vec3::ZERO;
                self.bodies.set_angvel_raw(i, Vec3::ZERO);
                self.bodies.sleep_timer[i] = 0.0;
                slept += 1;
            }
        }
        slept
    }
}
