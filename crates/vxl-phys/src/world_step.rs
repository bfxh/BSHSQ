//! world_step：从 lib.rs 按域拆出（纯搬移，语义未改）。
use super::*;

mod added_mass;
mod aero;
pub(crate) mod conversion;
pub(crate) mod coupling;
pub(crate) mod destruction;
mod film;
pub(crate) mod fluid_stepper;
mod medium;
mod medium_sample;
pub(crate) mod nan_guard;
mod narrow_pass;
pub(crate) mod narrow_tier;
pub(crate) mod solve_tier;
mod splat_dynamics;
mod viscous;

pub mod contact_probe;
pub mod hail; // W4.3 冰雹冲击（调用方驱动；门面不调用 ⇒ 默认档零影响）
pub mod rain; // W2.1 雨滴粒子（调用方驱动；门面不调用 ⇒ 默认档零影响）
pub mod tornado; // W4.1 龙卷风场（调用方驱动；门面不调用 ⇒ 默认档零影响）

impl World {
    /// 推进一个固定 60Hz tick（内部按 config.substeps 细分，§4.2）。
    pub fn step(&mut self) {
        // **全睡早退**（2026-12-14）：没有任何「醒着且会动」的体，也没有需要逐 tick 推进的
        // 域（流体 / 软体 / 介质场 / 气动）⇒ 本帧不会改变任何状态（位置、速度、接触、睡眠计时全不变）。
        // 只推进 tick（固定步时钟契约），整段管线跳过。
        self.arenas.repaired.clear();
        self.arenas.changed.clear();
        let body_count = self.bodies.len();
        if body_count != self.arenas.body_count_seen {
            self.arenas.body_count_seen = body_count;
            self.arenas.versions.topology = self.arenas.versions.topology.wrapping_add(1);
        }
        // 上一 tick 活跃表换进 prev_active，原 prev_active 缓冲清空后给本 tick 用：
        // 避免每 tick 拷贝整个活跃列表；首子步收集后直接与 prev_active 比较版本变化。
        std::mem::swap(&mut self.arenas.prev_active, &mut self.arenas.active);
        self.arenas.active.clear();
        self.arenas.pose_changed.clear();
        let mut ext_pose = Vec::new();
        let mut ext_vel = Vec::new();
        self.bodies.drain_hot_changes(&mut ext_pose, &mut ext_vel);
        // 物理内部积分写热组不再逐个打位图；收尾统一重新打开。
        self.bodies.set_hot_tracking(false);
        ext_pose.sort_unstable();
        ext_pose.dedup();
        ext_pose.retain(|&id| (id as usize) < body_count);
        for &id in &ext_pose {
            self.arenas.changed.mark(id as usize);
        }
        for &id in &ext_vel {
            if (id as usize) < body_count {
                self.arenas.changed.mark(id as usize);
            }
        }
        let external_any = !self.arenas.changed.is_empty();
        let dense_external = body_count > 0 && self.arenas.changed.len() == body_count;
        if !ext_pose.is_empty() {
            // pending_pose 是**待宽相消费**集合：全睡早退帧不跑宽相，不能清掉；
            // pose_changed 是本 tick 对外报告的外部改姿体号（StepDelta）。
            self.arenas.pose_changed.extend_from_slice(&ext_pose);
            self.arenas.pending_pose.extend_from_slice(&ext_pose);
            self.arenas.pending_pose.sort_unstable();
            self.arenas.pending_pose.dedup();
        }
        // 实测（Windows 24 线程、10 万体全睡、预沉降后）：段和 1.56 ms → 只剩这次扫描（~0.1 ms）。
        // 恒活跃场景第一个分块即短路，代价可忽略；静态体恒 `awake`，所以判据不能只看 awake。
        // ⚠️ 气动（`aero`）必须排除：**静板受风也会有力**（`tests/aero_face_forces.rs` 抓到的正是这一条），
        //    气动域不在 `BodySet` 里，跟着世界一起冻结就是错的。
        // ⚠️ 待处理转换必须排除：转换是事件级、tick 末提交（`tests/conversion_window.rs` 抓到），
        //    体睡着也照样要转。
        let idle = !self.bodies.any_active()
            && self.fluids.is_empty()
            && self.soft.ropes.is_empty()
            && self.soft.cloths.is_empty()
            && !self.providers.has_medium()
            && self.aero.is_none()
            && !self.providers.has_pending_conversion(self.tick);
        if idle {
            // 热组被外部改过（含睡眠体）：全睡早退也必须完成 NaN 有限化，不能把脏体留给
            // “未来某次有醒体的 tick”。有精确体号时只查被写过的体；整表外部写才走全扫。
            if dense_external {
                let mut active = std::mem::take(&mut self.arenas.active);
                nan_guard::guard_collect(self, &mut active);
                self.arenas.active = active;
            } else if external_any {
                let ids = self.arenas.changed.ids().to_vec();
                nan_guard::guard_ids(self, &ids);
            }
            self.arenas.active.clear();
            self.bodies.clear_hot_touched();
            self.bodies.set_hot_tracking(true);
            if external_any {
                self.arenas.versions.pose = self.arenas.versions.pose.wrapping_add(1);
            }
            if self.arenas.prev_active.as_slice() != self.arenas.active.as_slice() {
                self.arenas.versions.sleep = self.arenas.versions.sleep.wrapping_add(1);
            }
            self.timings = PhaseTimings::default();
            // 外部热写可能已改状态、NaN 修复更会真改状态：只要走过热组收口，就不能再宣称“本帧零状态变化”（否则 runtime 快照复用会停在修复前/写入前的旧值）。
            self.impacts.begin_tick(self.tick); // 全睡帧无新冲击：并入日志并清掉本 tick 缓冲，别让消费端重放旧快照
            self.idle = !external_any;
            self.tick += 1;
            return;
        }
        self.idle = false;
        let substeps = self.config.substeps.max(1);
        let dt = self.config.dt / substeps as f32;
        let mut reuse = false;
        for k in 0..substeps {
            // **运动自适应**在首子步拿到活跃列表后计算（见 `substep`），后续子步沿用本 tick 结果。
            reuse = self.substep(dt, k == 0, reuse);
            contact_probe::on_substep(self, k);
        }
        // 首子步宽相已消费外部位姿变更（睡眠/静态叶刷完），清空待处理集合。
        self.arenas.pending_pose.clear();
        self.domain_pass();
        // **转换窗口（V2）**：tick 末、各域轮次之后（契约卡的时间戳），下一 tick 宽相之前。
        // 默认关 ⇒ 首行短路（零代际）；开档时本拍提取的影子在**本拍末**才提交切换。
        self.conversion_pass();
        // 本 tick 所有内部热组写均已结束：清掉内部写标记并恢复外部追踪。
        self.bodies.clear_hot_touched();
        self.bodies.set_hot_tracking(true);
        if !self.arenas.changed.is_empty() {
            self.arenas.versions.pose = self.arenas.versions.pose.wrapping_add(1);
        }
        self.tick += 1;
    }

    /// **液体域通道（切片1：单向耦合）**：体解算+积分完毕后，流体以自身
    /// `FluidConfig::substeps` 的固定子步数推进一个 tick（`config.dt`）。
    /// 边界碰撞走统一提供者通道（`Providers` 实现 `ProviderColliders`，
    /// 体素/网格/喷溅同 id 空间）；无流体时零成本短路。
    ///
    /// **2b**（`add_fluid_with_boundary_coupling` 注册的流体）：先按近域体重建
    /// 边界粒子集再步进 ⇒ 流体本 tick 就"看见"体的新位姿（体子步已完成）；
    /// 反作用由下一次 `medium_pass` 施加（与 2a 同口径：一 tick 滞后，值取最新状态）。
    pub(crate) fn fluid_pass(&mut self) {
        if self.fluids.is_empty() {
            return;
        }
        for fi in 0..self.fluids.len() {
            if self.fluid_boundary.is_two_b(fi) {
                self.refresh_fluid_boundary(fi);
            }
            let dt = self.config.dt;
            // **卡上步进档**（§13.7 选项 A）：把重建好的边界段交给后端，主机不推进自己的流体状态。
            if !self.fluid_stepper_pass(fi) {
                self.fluids[fi].0.step(dt, &self.providers);
            }
        }
        // **布 × 介质（湿布）**：流体推进后按**面心**把介质样本填给每张布（`cloth.medium`，
        // 随后 `cloth_medium::inject` 在 `predict` 里消费）。多流体介质的叠加口径待定 ⇒ 取第一个。
        if !self.soft.cloths.is_empty() {
            let f = &self.fluids[0].0;
            for cloth in &mut self.soft.cloths {
                fill_cloth_medium(cloth, f);
            }
        }
    }

    /// **2b 边界粒子重建**（每 tick 一次）：把近域体的表面两层粒子装进该流体系统，
    /// 并重建**覆盖集**（2a 让位判据）。
    ///
    /// - 近域判据 = 体包围球（+ 核半径）与流体粒子 AABB 相交 ⇒ **保守**（宁多造不漏）。
    /// - 形状不受支持（复合体/高度场/provider/凸壳）⇒ 跳过（该体继续走 2a 粗档）。
    /// - 静态体也生成（让静态几何对流体**可感**）；反作用只对清醒动态体施加（段③）。
    /// - 确定性：体按索引升序、`set_boundary_particles` 按参数序排布 ⇒ 求和序固定。
    pub(crate) fn refresh_fluid_boundary(&mut self, fi: usize) {
        self.fluid_boundary.scratch.clear();
        // 覆盖集**按流体**各一份（§2 C4）：只重写本流体那份，别的流体不动
        //（原先跨流体单数组 ⇒ 最后一个 2b 流体的 refresh 清掉前面所有流体的让位集）。
        let covered = {
            let per = &mut self.fluid_boundary.covered;
            while per.len() <= fi {
                per.push(Vec::new());
            }
            let c = &mut per[fi];
            c.clear();
            c.resize(self.bodies.len(), false);
            c
        };
        let bb = fluid_stepper::bounds_of(&self.fluids[fi])
            .or_else(|| particle_bounds(&self.fluids[fi].0));
        if let Some((lo, hi)) = bb {
            let pad = self.fluids[fi].0.config().smoothing_radius;
            // 覆盖集与体同长 ⇒ 用 `iter_mut` 配对遍历（`needless_range_loop` 的口径）。
            for (i, cov) in covered.iter_mut().enumerate() {
                let shape = self.bodies.shape[i];
                if !vxl_phys_fluid::boundary::supports(&shape) {
                    continue;
                }
                let c = self.bodies.position[i];
                let r = shape.bounding_sphere_radius() + pad;
                if c.x < lo.x - r
                    || c.x > hi.x + r
                    || c.y < lo.y - r
                    || c.y > hi.y + r
                    || c.z < lo.z - r
                    || c.z > hi.z + r
                {
                    continue;
                }
                self.fluid_boundary.scratch.push((
                    i as u32,
                    shape,
                    vxl_phys_fluid::BodyPose {
                        pos: c,
                        rot: self.bodies.rot(i),
                        linvel: self.bodies.linvel[i],
                        angvel: self.bodies.angvel(i),
                    },
                ));
                *cov = true;
            }
        }
        // `set_boundary_particles` 要 `&scratch` 而 `self.fluids` 要 `&mut`：借出后归还
        // （`Vec::take` 是 O(1)），避免两个 `self` 字段的可变/共享借用冲突。
        let scratch = std::mem::take(&mut self.fluid_boundary.scratch);
        let _ = self.fluids[fi].0.set_boundary_particles(&scratch);
        self.fluid_boundary.scratch = scratch;
    }

    /// **介质通道**：把「介质状提供者」的状态作用到刚体上（单侧：介质 → 体）。
    ///
    /// **两段，物理分量不同（别混）**：
    /// ① **喷溅场作介质**（实现见 `world_step/medium.rs`，含 D3 切片 1 双向、默认关）：
    ///    只累加二次阻力 `F = −½·ρ·Cd·A·|v_rel|·v_rel`；密度 0 的场直接跳过；
    ///    **本段是冻结行为**（PhysArena/喷溅场景的哈希以它为基准）⇒ 施加式不动。
    /// ② **流体作介质**（2a，2026-09-22，`ROUTE.md` §4「刚体↔液体」格）：**浮力 + 阻力**——
    ///    浮力按阿基米德 `F = −g·ρ_med·V·frac_sub`（`frac_sub` = 采样点占用率均值，
    ///    即"浸没体积分数"的代理），阻力同 ①。采样点 = **体心 + 4 个水平表面点**
    ///    （单点采样在水线处是阶跃 ⇒ 盒子会抖；四点平均把水线过渡抹平）。
    ///    ⇒ 比水轻的盒浮起、比水重的盒下沉（物理量纲齐备，不看质量以外的旋钮）。
    ///    ③ **物理黏度档**（2026-10-14 加）：流体给了 `FluidConfig::dynamic_viscosity`（Pa·s，默认 0）
    ///    时，阻力改由**介质（远场）** 的 Stokes 线性项接管（`world_step/viscous.rs`：
    ///    `F = −6πμ·r_eq·v_rel/(1 + dt/τ)` + 转动阻力矩），**且不被 2b 覆盖挡掉**
    ///    （2b 是近场边界反作用，与介质阻力不是同一项）；μ = 0 ⇒ 逐位回到上面那套旧的二次阻力。
    ///
    /// 确定性：场/流体按注册序、体按索引序、采样点固定序 ⇒ 全索引序可复现；
    /// `v_rel` 取体心速度减介质流速。**力矩**：旧的二次阻力档不施加（与 ① 一致），
    /// **物理黏度档施加** Stokes 转动阻力矩（见 ③）。
    /// **零成本短路**：无流体 / 无介质密度 / 体不在介质包围盒内 ⇒ 不采样。
    pub(crate) fn medium_pass(&mut self, dt: f32) {
        self.splat_medium_pass(dt);

        // ── ② 流体作介质（2a，见上方文档）：浮力（阿基米德）+ 阻力 ──
        // （2b 覆盖的体在此**让位**：其浮力/阻力由 Akinci 反作用接管，见段③）
        if self.fluids.is_empty() {
            return;
        }
        let g = self.config.gravity;
        for (fi, (sys, _, st)) in self.fluids.iter().enumerate() {
            // **卡上步进的流体不参与 2a 介质采样**：主机那份状态不再推进 ⇒ 采样是陈的
            // （§13.7 的契约）⇒ 整体让位（该流体的 2b 覆盖判据同样不适用）。
            if st.is_some() {
                continue;
            }
            let pos = sys.positions();
            if pos.is_empty() {
                continue;
            }
            let two_b = self.fluid_boundary.is_two_b(fi);
            // 粒子包围盒（每 tick 一次 O(n)；体先过包围盒，避免全库逐体采样）。
            let (lo, hi) = match particle_bounds(sys) {
                Some(b) => b,
                None => continue,
            };
            let pad = sys.config().smoothing_radius; // 核半径余量：表面外仍有介质影响
            let mu_cfg = sys.config().dynamic_viscosity; // Pa·s（0 = 无数理黏度 ⇒ 旧口径）
            let am_c = self.config.added_mass_coeff; // 附加质量系数 C_m（0 = 关）
            for i in 0..self.bodies.len() {
                if !coupling::is_receptor(&self.bodies, i) {
                    continue; // 受体门（统一后与 2b/喷溅同一条判据；语义 = 睡眠/静态体不生效）
                }
                // 让位集**按流体**查（§2 C4）：本流体的覆盖集，不是"最后一个 2b 流体"的。
                let covered_2b = two_b
                    && self
                        .fluid_boundary
                        .covered
                        .get(fi)
                        .is_some_and(|c| c.get(i).copied().unwrap_or(false));
                // ⚠️ 让位只挡**浮力与二次阻力**；μ > 0 时仍要取样（物理黏性阻力是**介质/远场**效应，
                // 与 2b 的**近场边界反作用**不是同一项，见 `world_step/viscous.rs` 头注）。
                // μ = 0（默认）⇒ 与旧行为逐位一致，且覆盖体**不进采样**（零额外成本）。
                if covered_2b && mu_cfg <= 0.0 {
                    continue;
                }
                let c = self.bodies.position[i];
                if c.x < lo.x - pad
                    || c.x > hi.x + pad
                    || c.y < lo.y - pad
                    || c.y > hi.y + pad
                    || c.z < lo.z - pad
                    || c.z > hi.z + pad
                {
                    continue;
                }
                let vol = shape_volume(&self.bodies.shape[i]);
                if vol <= 0.0 {
                    continue;
                }
                let r = body_half_extent(&self.bodies.shape[i]);
                // 浸没体积分数 / 密度 / 介质流速 / 动力黏度：同一把采样尺（`medium_sample.rs`）。
                let (frac_sub, rho, vmed, mu) = medium_sample::sample_around(sys, c, r);
                let frac_sub = frac_sub.clamp(0.0, 1.0);
                if frac_sub <= 0.0 {
                    continue;
                }
                let v_rel = self.bodies.linvel[i] - vmed;
                // 浮力 + 阻力（μ 档 = Stokes / 旧口径二次）+ 附加质量 ⇒ 统一施加器（`viscous.rs`）
                let area = cross_section_area(&self.bodies.shape[i]);
                viscous::apply_medium(
                    &mut self.bodies,
                    i,
                    &viscous::MediumArgs {
                        g,
                        rho,
                        vol,
                        frac_sub,
                        mu,
                        v_rel,
                        dt,
                        c_m: am_c,
                        area,
                        add_buoy_drag: !covered_2b,
                    },
                );
            }
        }
    }

    /// **2b 反作用回流**：把各 2b 流体的边界粒子反作用（力 + 绕体原点的力矩）加到体上。
    /// 量纲 = **力**、值 = **tick 平均**（C2：dt_sub 时间加权，见 `boundary_reactions`）；
    /// 每个体子步施加一次 ⇒ 一个 tick 的冲量 = `F̄·dt`。睡眠体不吃外力（与 2a 同口径）。
    pub(crate) fn fluid_reaction_pass(&mut self) {
        for fi in 0..self.fluids.len() {
            if !self.fluid_boundary.is_two_b(fi) {
                continue;
            }
            // 经**统一施加器**（C3 片 2）：产出侧 = 段表序 × 段内序，施加器逐条按序施加
            // （Force 通道内含受体门：越界/静态/睡眠/零质量一个字都不写）。被挡下的那部分
            // **有账**：`coupling::fluid_reaction_ledger` 量它。
            let reacts = fluid_stepper::reactions_of(&self.fluids[fi]);
            coupling::apply_round(
                &mut self.bodies,
                reacts
                    .iter()
                    .map(|&(body, f, tau)| coupling::Reaction::force(body, f, tau)),
            );
        }
    }

    pub(crate) fn substep(&mut self, dt: f32, first: bool, reuse_prev: bool) -> bool {
        let mut active = std::mem::take(&mut self.arenas.active);
        if first {
            // 0) 运行期 NaN 隔离（审计 F-08 第 3 点）：每 tick 首子步检查一次。
            //    - 热组被外部写标记过：只查精确写过的体号（含睡眠/静态体），不再全表扫；
            //      整表体都被外部写过（初次建世界）才走合并全扫。
            //    - 未被写标记：睡眠体不会变脏；只需扫清醒标志并检查活跃体。
            if !self.bodies.is_empty() && self.arenas.changed.len() == self.bodies.len() {
                nan_guard::guard_collect(self, &mut active);
            } else {
                if !self.arenas.changed.is_empty() {
                    let ids = self.arenas.changed.ids().to_vec();
                    nan_guard::guard_ids(self, &ids);
                }
                nan_guard::collect_active(self, &mut active);
            }
            for &ii in &active {
                self.arenas.changed.mark(ii as usize);
            }
            // 外部直接改 awake 位（或本 tick 首轮收集）导致的睡眠集合变化，要在首子步
            // 宽相之前推进版本，宽相才能按版本整体失效旧查询缓存。
            if active.as_slice() != self.arenas.prev_active.as_slice() {
                self.arenas.versions.sleep = self.arenas.versions.sleep.wrapping_add(1);
            }
        } else {
            // 非首子步：睡眠/静态体不会在子步之间变脏；只查活跃体并剔除被冻结的。
            nan_guard::guard_active(self, &mut active);
        }
        // **运动自适应**（见 `detect_once_per_tick` 注）：只有准静态时才敢复用流形表。
        // 判据：本 tick 的最大位移 `max|v|·dt` ≤ 半个 skin ⇒ 接触集在一 tick 内不会
        // 实质变化（运动中冻结检测会漏掉"逼近中的接触"，把平滑接触变成硬碰撞——
        // 塔沉降期实测 KE ×300）。只遍历首子步的活跃列表（旧实现每 tick 全表扫 linvel）。
        let reuse_manifolds = if first {
            detect_once_per_tick() && {
                let mut v2 = 0.0f32;
                for &ii in &active {
                    v2 = v2.max(self.bodies.linvel[ii as usize].length_squared());
                }
                v2.sqrt() * self.config.dt <= 0.5 * self.config.contact_skin
            }
        } else {
            reuse_prev
        };
        // 1) 力场（重力在 World::new 注入注册表）+ 介质耦合（喷溅场作介质）。
        // 计时走跨目标探针：wasm32-unknown-unknown 无时钟（`Instant::now()` 会 panic），该目标下退化为 0。
        let t0 = vxl_phys_core::probe::start();
        self.fields.apply_active(&mut self.bodies, &active);
        self.medium_pass(dt);
        // 面元气动（T4）与"高斯粒子域"（②物理代理）：都只在显式开档时跑、同段位 = 逐子步。
        self.aero_pass(dt, self.sim_time());
        splat_dynamics::pass(self, dt);
        // 2b（Akinci 边界粒子）反作用：与 2a 同段位（体子步开始处、积分之前）；只对 2b 注册的流体生效 ⇒ 未开的场景零成本、逐位不变。
        self.fluid_reaction_pass();
        self.timings.fields_us += vxl_phys_core::probe::us(t0);
        // 2) 速度积分。
        integrate_velocity_pass(self, dt, &active, first);
        // 3) 宽相（先注入步长：速度自适应 fat 边距用）。
        //    **检测每步一次**（实验开关 `detect_once_per_tick` + 准静态判据）：
        //    非首子步且准静态时跳过宽相 + 窄相，复用本 tick 首子步的流形表。
        let detect = first || !reuse_manifolds;
        let t0 = vxl_phys_core::probe::start();
        if detect {
            self.broad.set_step(dt);
            // **复用 `self.pairs` 的容量**（2026-12-14）：原来这里 `.to_vec()` 每 tick 新建一个
            // 十万对量级的 Vec（≈0.8 MB），分配器在 Windows 上偶发把整个宽相段拉到 30–270 ms，
            // 而宽相内部四段（aabb/tree/query/sort）只有约 1 ms —— 尖峰根本不在算法里。
            // `mem::take` 拿走旧缓冲（容量保留）、`self.pairs` 置空，借用不冲突；内容与顺序
            // 与 `.to_vec()` 逐项相同（同一份 `compute_pairs` 输出）。
            let mut pairs = std::mem::take(&mut self.pairs);
            pairs.clear();
            let pose_changed: &[u32] = if first {
                &self.arenas.pending_pose
            } else {
                &[]
            };
            pairs.extend_from_slice(self.broad.compute_pairs_query(BroadPhaseQuery {
                bodies: &self.bodies,
                hf_bounds: &self.hf_bounds,
                provider_bounds: &self.provider_bounds,
                active: &active,
                pose_changed,
                versions: self.arenas.versions,
                jobs: self.jobs.as_ref(),
            }));
            self.timings.broadphase_us += vxl_phys_core::probe::us(t0);
            // 4) 窄相。
            let t0 = vxl_phys_core::probe::start();
            // 速度充气视野（见 `narrow::DefaultNarrowPhase::set_predict_dt`）：
            // 预测时长 = **距下一次检测的间隔**（复用流形 ⇒ 整个 tick；否则不预测）。
            // 关闭检测复用时恒传 0 ⇒ 现行行为逐位不变。
            let predict_dt = if reuse_manifolds { self.config.dt } else { 0.0 };
            self.narrow.set_predict_dt(predict_dt);
            // 卡上窄相档（§17.9）：未注册 / 跑不通 / `predict_dt > 0` ⇒ 整趟回退 CPU（不半途混用）。
            if !self.narrow_tier_pass(&pairs, predict_dt) {
                narrow_pass::run(self, &pairs, first);
            }
            self.timings.narrowphase_us += vxl_phys_core::probe::us(t0);
            self.pairs = pairs;
        }
        // 4.5) 冲击快照（**解算前**）：provider 对的接近速度与接触点写给破坏管线。放在这里而不是让
        //      管线读末态速度——子步/迭代会把法向速度解掉，管线读末态就会漏掉"这一瞬间撞上了"。
        //      **按 tick 合并**（`first` 清空、其余子步取峰值）：只留末子步的快照会让快撞消失。
        self.record_impacts(first);
        // 5) 求解 + 岛级休眠（唤醒语义在岛内：外部唤醒/新接触自动传播全岛）。
        //    抽成自由函数 `solve_pass`（那里带"卡上求解档"的分支；同 `integrate_velocity_pass` 先例）。
        solve_pass(self, dt, &mut active);
        // 5.5) **油膜（切向黏性）**：解算之后按黏性收切向残余速度（`film_drag > 0` 才进）。
        film::pass(self, dt);
        // 6) 位置积分。
        let t0 = vxl_phys_core::probe::start();
        // 活跃体索引（升序）：无关节时从旧 active 增量维护——剔除被休眠通道睡掉的体，
        // 并入本次被唤醒的体（`solver.woken()`），不再每子步扫 100k 全表。有关节时
        // `joints.solve` 也可能唤醒体，保守回退一次全表扫描。
        if self.joints.is_empty() {
            let before = active.len();
            active.retain(|&ii| {
                let i = ii as usize;
                self.bodies.is_dynamic_or_kinematic(i) && self.bodies.awake[i]
            });
            let slept = active.len() != before;
            let had_woken = !self.solver.woken().is_empty();
            let mut added = false;
            for &ii in self.solver.woken() {
                let i = ii as usize;
                self.arenas.changed.mark(i);
                if self.bodies.is_dynamic_or_kinematic(i) && self.bodies.awake[i] {
                    active.push(ii);
                    added = true;
                }
            }
            self.solver.clear_woken();
            if added {
                active.sort_unstable();
                active.dedup();
            }
            if slept || had_woken {
                self.arenas.versions.sleep = self.arenas.versions.sleep.wrapping_add(1);
            }
        } else {
            let mut rebuilt = std::mem::take(&mut self.arenas.rebuild_active);
            rebuilt.clear();
            for i in 0..self.bodies.len() {
                if self.bodies.is_dynamic_or_kinematic(i) && self.bodies.awake[i] {
                    rebuilt.push(i as u32);
                }
            }
            if rebuilt.as_slice() != active.as_slice() {
                self.arenas.versions.sleep = self.arenas.versions.sleep.wrapping_add(1);
            }
            for &ii in self.solver.woken() {
                self.arenas.changed.mark(ii as usize);
            }
            self.solver.clear_woken();
            std::mem::swap(&mut active, &mut rebuilt);
            self.arenas.rebuild_active = rebuilt;
        }
        // 6.0) CCD 预算收口：**位置积分之前**限速（否则回扫窗口不等于真实位移，见 sweep.rs）。
        crate::world_ccd::sweep::clamp_flagged(self, dt, &active);
        // S2（默认开）：快转运动学体的姿态按子步推进，积分时不转，积分后分 N 份补转并逐份推离。
        let (spins, pre) = crate::world_ccd::spin_prepass_active(self, dt, &active);
        Integrator::integrate_positions_active(&mut self.bodies, &active, dt);
        let mut spin_woken = Vec::new();
        crate::world_ccd::spin_advance(self, dt, &spins, &pre, &mut spin_woken);
        self.timings.integrate_pos_us += vxl_phys_core::probe::us(t0);
        stabilization_pass(self, dt);
        // 7) 选择性 CCD（§4.12）：对高速体回扫本子步位移，命中即钳位 + 清法向速度。
        let t0 = vxl_phys_core::probe::start();
        let flagged = self.ccd_pass(dt, &active);
        // P17：CCD 的位置钳位不看关节约束 ⇒ 钳完把相关关节的锚点位置级拉回（`flagged` 空 ⇒ 零成本）。
        self.joints.project_after_ccd(&mut self.bodies, &flagged);
        self.timings.ccd_us += vxl_phys_core::probe::us(t0);
        if !spin_woken.is_empty() {
            for &ii in &spin_woken {
                self.arenas.changed.mark(ii as usize);
            }
            // spin 的推出在子步末唤醒了睡眠体：旧实现在下一子步开头全表重扫会包含它，
            // 增量活跃列表在子步收尾并入（排序保持升序契约），供下一子步消费。
            active.extend_from_slice(&spin_woken);
            active.sort_unstable();
            active.dedup();
            self.arenas.versions.sleep = self.arenas.versions.sleep.wrapping_add(1);
        }
        self.arenas.active = active;
        reuse_manifolds
    }
}

/// 求解（接触 + 关节）= 子步的第 5) 段。从 `substep` 抽出，为的是把"卡上求解档"的分支放在**这里**而不是
/// 塞进 `substep`（那里是全文件最长函数）；⚠️ **自由函数而不是方法**（`World` 方法数顶在棘轮上）。
///
/// 关节的唤醒传播必须**赶在接触解算之前**（否则关节链在"已判沉睡"的岛上晚一步醒），
/// 关节冲量本身在接触解算之后施加。
fn solve_pass(w: &mut World, dt: f32, active: &mut Vec<u32>) {
    let t0 = vxl_phys_core::probe::start();
    // 关节：唤醒传播必须赶在接触解算之前（否则关节链在"已判沉睡"的岛上晚一步醒）。
    w.joints.wake(&mut w.bodies);
    // 有关节时 wake 可能新唤醒体：重建活跃索引，保持与主路径相同的升序契约。
    if !w.joints.is_empty() {
        let mut rebuilt = std::mem::take(&mut w.arenas.rebuild_active);
        rebuilt.clear();
        for i in 0..w.bodies.len() {
            if w.bodies.is_dynamic_or_kinematic(i) && w.bodies.awake[i] {
                rebuilt.push(i as u32);
            }
        }
        if rebuilt.as_slice() != active.as_slice() {
            w.arenas.versions.sleep = w.arenas.versions.sleep.wrapping_add(1);
        }
        for &ii in &rebuilt {
            w.arenas.changed.mark(ii as usize);
        }
        std::mem::swap(active, &mut rebuilt);
        w.arenas.rebuild_active = rebuilt;
    }
    // 卡上求解档（`PLAN-gpu.md` §30 B 片）：未注册 / 超容量 / 后端报错 ⇒ **整趟**回退 CPU。
    if !w.solve_tier_pass(dt, false) {
        w.solver.solve_active(
            &mut w.bodies,
            &w.manifolds,
            &w.config,
            dt,
            w.jobs.as_ref(),
            active,
        );
    }
    w.joints.solve(&mut w.bodies, &w.config, dt);
    w.timings.solve_us += vxl_phys_core::probe::us(t0);
}

/// 2) 速度积分（含计时累加）。从 `substep` 抽出（那里是全文件最长函数）；⚠️ **自由函数而不是方法**——`World` 的方法数顶在 god 门类型账（76，只准减）。
fn stabilization_pass(w: &mut World, dt: f32) {
    // **无偏置趟**（Rapier TGS-Soft 语义：带偏置趟 → 位置积分 → 无偏置趟）：去穿透已由位置推进
    // 兑现，这里把「修正速度」（erp 去穿透偏置 + 切向漂移回拉）从**最终速度**里移除——它们此前
    // 会作为真实动能留在体上。关节不重复求解（本件只动接触通道；关节另有 joint_iterations 预算）。
    // 从 `substep` 抽出（腾出 CCD 预算收口那一行；同 `integrate_velocity_pass` 的先例）。
    if w.config.stabilization_iterations > 0 {
        let t0 = vxl_phys_core::probe::start();
        // 同一张档：卡上档把 `cleanup` 折进参数（`bias = 0`），不注册时逐字走原来的 CPU 调用。
        if !w.solve_tier_pass(dt, true) {
            w.solver
                .solve_unbiased(&mut w.bodies, &w.manifolds, &w.config, dt, w.jobs.as_ref());
        }
        w.timings.solve_us += vxl_phys_core::probe::us(t0);
    }
}

fn integrate_velocity_pass(w: &mut World, dt: f32, active: &[u32], clear_all: bool) {
    let t0 = vxl_phys_core::probe::start();
    let maxl = w.config.max_linear_velocity;
    let maxa = w.config.max_angular_velocity;
    Integrator::integrate_velocities_active_substep(
        &mut w.bodies,
        active,
        Vec3::ZERO,
        dt,
        (maxl, maxa),
        clear_all,
    );
    w.timings.integrate_vel_us += vxl_phys_core::probe::us(t0);
}

/// **按面心逐三角采样介质**，填进布片的 scratch（`cloth_medium::inject` 在 `predict` 里消费它）。
/// 只在"有流体 + 有布"时调用 ⇒ 默认档一行不走（`cloth.medium` 保持空 = 关）。
fn fill_cloth_medium(
    cloth: &mut vxl_phys_soft::ClothSheet,
    medium: &dyn vxl_phys_core::interop::MediumField,
) {
    cloth.medium.clear();
    for tri in &cloth.tris {
        let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let center = (cloth.pos[a] + cloth.pos[b] + cloth.pos[c]) * (1.0 / 3.0);
        cloth.medium.samples.push(medium.sample(center));
    }
}
