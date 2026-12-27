# 类目（CATALOG）—— crate / 模块 / 库 分类编目

> 一句话：**按「层 → 域 → 工具」分类，按「状态」和「热路径」标注**。
> **本文件是文档级分类**：它不改任何代码结构、不引入运行时开销（无动态分发、
> 无替身层、无包装类型）——「分类」只发生在文档与 crate 边界上。
> 相关：`ROUTE.md`（三轴标准）、`SPEC.md` §1（DAG）、`INDEX.md`（文档地图）。

## 0. 库清单（依赖事实）

- 工作区共 **23 个 crate**（**2026-10-18 核实**：`Cargo.toml` 的 `members` 实为 23 项。
  上一轮 2026-10-11 的同一天连加三个，本条却只记到第一个 ⇒ 由 20 变 21 之后没跟上：
  `2bc6ee9` 加 `vxl-phys-sense`（20 → 21）、`3ba6d49` 加 `vxl-phys-cli`（21 → 22）、
  `6390250` 加 `vxl-phys-acoustics`（22 → 23）。再上一轮更正 2026-09-27：当时的
  `members` 实为 20 项，差额来自后加的
  `vxl-phys-gpu` / `vxl-phys-memfind` / `vxl-phys-ffi` / `vxl-phys-splat` 等）。
- **外部依赖面**（⚠️ **2026-09-27 更正**：此前写"零外部依赖"——自 GPU 档起不再成立）：
  运行期 **2 件**——`xxhash-rust`（仅 `vxl-phys-replay`，xxh3-128 状态哈希）与 `wgpu`
  （仅 `vxl-phys-gpu`，GPU 档后端，传递依赖 101 个 crate）；另有 `loom` 为 `cfg(loom)`
  门控的 dev-dep。基线登记与理由见 `scripts/deps-baseline.json`，选型审计见
  `LIBRARY-AUDIT.md`，依赖红线由 `scripts/deps_lock.py` 守（只准减、新增须登记理由）。
- 唯一例外：`gold-sample/`（**独立包，不进 workspace**）依赖 `rapier3d`——仅用于
  **金样对拍**（T5），不参与引擎构建。
- 依赖方向（DAG，禁止环；`Cargo.toml` 头注与 SPEC §1 一致）：
  `core ← {broad, narrow, integrate, solver, field, replay}`；`narrow ← terrain ← 门面`。
- 静态审计：`deny.toml`（cargo-deny）；CI 含三编译器矩阵 + 词汇禁令扫描。

## 1. 分类维度

| 维度 | 取值 | 说明 |
|---|---|---|
| **层** | 柱石 / 管线 / 互操作 / 域 / 桥接 / 门面 | 决定依赖方向：**只能向下依赖**（域 → 接口/柱石，不得域间互依） |
| **状态** | ✅ 落地 / 🔄 在研 / 🦴 骨架（参数级）/ ⬜ 未建 | 与 `ROUTE.md` 里程碑表一致 |
| **热路径** | 🔥 每 tick × 每体/每接触 / 🌤 每 tick 一次 / ❄️ 事件级 | 决定允许的写法（见 §4） |

## 2. 分层编目（20 crate）

### 柱石层（base layer）

| crate | 职责 | 关键类型/接口 | 依赖 | 状态 | 热路径 | 规模 |
|---|---|---|---|---|---|---|
| `vxl-phys-core` | 数学(严格 f32)/配置/材质/SoA 体数据/调度抽象/**互操作四接口** | `Vec3/Quat/Mat3/Aabb`、`BodySet`（`any_active` = 有醒着的动/运动学体，供全睡早退判据；`PoseArray`/`VelArray` 热组写标记 `take_hot_touched` 供 NaN 保护走稀疏路径）、`PhysConfig`、`interop::{CollisionProvider, ProviderColliders, MediumField, StateBridge, ConstraintElement}` | —（零依赖） | ✅ | 🔥（数学/体数据被每帧读） | 2.2k / 24 测 |

### 管线层（rigid pipeline，每 tick 依次跑）

| crate | 职责 | 关键类型/接口 | 依赖 | 状态 | 热路径 | 规模 |
|---|---|---|---|---|---|---|
| `vxl-phys-broad` | 宽相：二叉 AoS 增量 BVH（生产）+ 网格哈希（对照）+ 两个**未接线**宽树研究模块；活跃索引增量路径（睡眠代理留树、按活跃体更新/查询） | `BroadPhase::{compute_pairs, compute_pairs_active, query_aabb, invalidate, cand_total}`、`DynamicBvh` | core | ✅ | 🔥 每 tick 全量 | 3.9k / 32 测 |
| `vxl-phys-narrow` | 窄相：盒 SAT + 裁剪流形 / 球解析 / 高度场特化 / **provider 通道** | `NarrowPhase::collide`、`Manifold`、`CollisionProvider` 实现（高度场） | core | ✅ | 🔥 每 tick 每对 | 2.5k / 22 测 |
| `vxl-phys-solver` | 求解：顺序冲量 + 软接触 + 摩擦锥 + 并查集分岛 + 岛级休眠 + warm 槽位表；每组件本地统计 `SolveAcc`、约束内复用 `InvInertiaFrame`、按流形量分组、`solve_active` 消费升序活跃索引（稀疏并查集 / `local_of` 原位复位）、`woken()` 供 World 增量维护活跃列表 | `ImpulseSolver::solve` / `solve_active`、`SolverParams` | core, narrow | ✅ | 🔥 每 tick × 迭代 | 1.4k / 1 测 |
| `vxl-phys-integrate` | 半隐式欧拉 + 固定步/子步；活跃体增量积分路径 | `Integrator::{integrate_velocities, integrate_velocities_active, integrate_positions, integrate_positions_active}` | core | ✅ | 🔥 每 tick | 140 / 9 测 |
| `vxl-phys-field` | 力场注册表（重力/风/爆炸/吸引/排斥/涡流）；活跃体增量应用 | `ForceField` trait、`FieldRegistry` | core | ✅ | 🌤 每 tick 一次 | 150 / 1 测 |

### 互操作层（兼容轴的唯一通道）

| 位置 | 职责 | 关键接口 | 状态 |
|---|---|---|---|
| `core::interop` | 跨域四接口 + 规范类型（`InteropContact`/`SurfaceHit`/`MediumSample`/`BridgeKind`/`ElementKind`） | — | ✅（ADR 0008/0009） |
| `broad::shape_aabb` + `BroadPhase` | 外部提供者体的宽相 AABB（`provider_bounds` 供给） | — | ✅ |
| `narrow` provider 分支 | 盒/球 × provider 的接触生成（接触带按速度自适应） | `ProviderColliders` | ✅ |

### 域层（domain plugins；一域一 crate，只向下依赖）

> ⚠️ **2026-10-05 状态列复核**（「规模/测数」列是更早的快照，别当现状读）：
> 本轮改了三行**与代码不符**的状态 —— `vxl-phys-destruction` / `vxl-phys-soft` / `vxl-phys-aero`；
> 同时把 `wheeled` / `marine` / `mech` 三个 crate 的**头注**从 "M2 落地" 更正为"参数骨架、无消费方"
> （CATALOG 这三行本来就是 🦴，是 crate 头注写错了）。
> ✅ **2026-10-06 结案一条**：`vxl-phys-destruction` 按本档写的"待决：接线或合并"选了**接线**（见下表那行）。

| crate | 域 | 现有关键件 | 依赖 | 状态 | 热路径 |
|---|---|---|---|---|---|
| `vxl-phys-terrain` | 体素/地形 | `TerrainSet`（高度场账本）+ **`voxel::VoxelVolume`**（占据位图 + 局域 SDF + `CollisionProvider`）+ 贪心提取/球域切割 + **Voronoi 划分只有一处实现**（`voxel/voxel_voronoi.rs`：一遍归属图 + 每种子的**保守 AABB** + **种子 ≥64 时启用候选网格** ⇒ `O(格数×种子数)`；实测 128/512 种子档 8.1×/46.1×，2026-10-09）+ **`mesh::TriMesh`**（任意三角网薄壳提供者 + 均匀网格加速）+ **`contacts_point_voxel_solid`**（流体边界终版口径：占据门 + 开放面推进） | core, narrow, broad | ✅（M3 第一块） | 🌤 每 tick（体素/网格查询在外层调用时进 🔥） |
| `vxl-phys-destruction` | 断裂/碎块形状 | **策略件已在**（264 行）：`DestructionConfig`/`FragmentBudget`/`FractureDepth` + `impact_tiers`；机制侧（Voronoi 预断裂、`extract_boxes`/`spawn_box_debris`/`apply_impact_destruction`）在窄相与门面。✅ **已接线（2026-10-06）**：门面按本档处置把它接成 **opt-in 分级碎裂路径** `DestructionExt::apply_impact_destruction_tiered`（`src/world_step/destruction.rs`：冲量 `J = m·approach` → `impulse_level` 档级 → `sites_within_budget` 受 `FragmentBudget` 封顶 → `fracture_voronoi` 分块）；判据 `tests/destruction_tiered.rs`；✅ **`FractureDepth::Two/Three` 多轮细分已实现（2026-10-07）**：层级 Voronoi（每轮把上一轮的块回填成体素再分），每轮 site 数按 `FragmentBudget` 摊（取最大 `k`、`r` 使 `k^r ≤ cap`；实测 small_curve/B1K：**One=93 → Two=520** 碎块）；**默认档（定半径球弹坑）与 `depth = One` 逐位不变** | —（被 `vxl-phys` 消费） | ✅ **已接线**（2026-10-06；原写 ⚠️"未接线"／🦴"骨架"） | ❄️（opt-in，默认档不走） |
| `vxl-phys-soft` | 软体/布（XPBD） | 布/绳 XPBD（距离/结构/弯曲 + 薄壳质量 + 接触/反作用）、点-点/点-边自碰撞、自摩擦库仑锥（含 **点-边对**，`cloth_edge_friction.rs`，2026-10-07）、撕裂、塑性、**体积/气压（`cloth/volume.rs`，2026-10-07：Müller 2007 气压 + XPBD 投影，默认 `k ≤ 0` 关）**、气动（含升力）、粒子↔刚体耦合、**`StateBridge` 导出/导入**（`cloth_access.rs`，2026-10-06；与流体侧同口径，导入连 `prev` 一起对齐）；判据 = crate 内测试 + `tests/cloth_volume.rs` + `tests/cloth_self_edge_friction.rs` + `tests/cloth_stiffness_table.rs`（**刚度档表**：拉伸主导的钉边方膜，五档严格单调、相对跨度 18.6%）+ `tests/cloth_state_bridge.rs` + **端到端金样 `crates/vxl-phys/examples/m4_cantilever.rs` / `m4_flag.rs`**（2026-10-07） | core, aero | ✅（2026-10-05 复核；原写 🦴"参数骨架"） | 🔥 |
| `vxl-phys-fluid` | 液体（SPH/PBF/FLIP） | **WCSPH 求解器**：poly6 密度（含自身项）/ spiky 对称压力梯度 / Tait γ=7 / Monaghan 人工黏度 + XSPH / 镜像鬼影边界密度；确定性均匀网格 27 邻域；SoA + 半隐式欧拉 4 子步（`FluidSystem`）；**PBF 档**（2026-10-16，`FluidFamily::CpuPbf`：Müller 2013 密度约束投影 + Jacobi 两遍回填，迭代 3/4；张力抑制 = 一边倒约束 `λ ≤ 0`，`s_corr` 默认关；判据 `tests/pbf_incompressibility_probe.rs` / `pbf_boundary_reaction.rs`）；**FLIP 档**（2026-10-16，`FluidFamily::CpuFlip`：P2G 三线性散射 → 交错面压力 Poisson（默认 **CG** 共轭梯度 + 对角预处理 `flip_pressure_cg`、迭代上限 `flip_pressure_iterations` 默认 80；A/B 档 Jacobi）→ 面投影 → G2P `u = θ·u_FLIP + (1−θ)·u_PIC`（`flip_ratio` 默认 0.95，θ=0 即纯 PIC）、**APIC 仿射传输 A/B 档**（`flip/affine.rs`；`flip_apic` 默认开（默认 `flip_ratio = 0.95` 落 θ 门控关段）：`C` 每子步从**粒子场**现算 ⇒ 实测买到旋转红利（角动量保持率 PIC 0.145 → APIC 0.981），**2026-10-21 起受 θ 门控**（`flip/affine.rs::apic_allowed` = `flip_apic && flip_ratio ≤ 0.5` ⇒ 高 `θ` 段整段关掉；原 +18% `ke` / +15% 近壁过密 `over` 只属 `θ ≥ 0.8` 段，门内 `θ = 0.5` 档 `ke` 反而 −13%），见 P23），网格层在 `flip/grid.rs`、求解器在 `flip/solve.rs`；判据 `tests/flip_incompressibility_probe.rs`：静水柱高度保持 Jacobi ×20 0.48→×80 0.85→×160 0.93 单调、**CG 20 次即 1.037 并停手**（40/80/160/320 逐位相同；压力场 **tick 内热启动**，cap=10 静水保持 0.894→0.979、收敛档/耗时中性）、净沉降 < 自由落体 5%、低耗散默认档 ke 17.2 ≫ PIC 0.85、逐位可复现；⚠️ ρ 对本族是被动读数）；**`MediumField` 实现**（2a 采样侧，2026-09-22）：`sample`＝27 邻域 poly6 插值出 密度/流速/占用率（**只读、不改流场**）；`deposit`＝**点式反作用沉积**（2026-10-05 落地：同一 poly6 权重分摊、`Σ m·Δv` 严格守恒；刚体仍走 2b，本通道供软体/布）；判据 = crate 内测试 + `tests/fluid_coupling.rs`（浮/沉方向）+ **端到端金样 `crates/vxl-phys/examples/m5_dam_break.rs`**（2026-10-07：粒子数 / 末态质心 / 末态最大 x 的 `f32` 位模式逐位）+ **`m5_float_box.rs`**（2026-10-08：粒子数 / 末态盒心 y / v_y 位模式逐位） | core | ✅（0.3 切片 1，CPU 档） | 🔥 每 tick（4 子步 × 27 邻域） |
| `vxl-phys-wheeled` | 车辆（射线悬挂/轮胎） | 参数骨架 | — | 🦴 | 🌤 |
| `vxl-phys-aero` | 风/气动（面元） | **T4 落地**（2026-09-28/29）：`face_force_tri` + `face_force_with_lift`（Bridson 线化阻力 + 线性升力）；消费方 = 门面 `aero_pass` 与 `vxl-phys-soft::cloth_aero` | core | ✅（2026-10-05 复核；原写 🦴"参数骨架"） | 🌤 |
| `vxl-phys-marine` | 海洋/浮力 | 参数骨架 | — | 🦴 | 🌤 |
| `vxl-phys-mech` | 机械/关节族 | 参数骨架 | — | 🦴 | 🔥（关节求解） |
| `vxl-phys-gpu` | GPU 档（§8 / M4，**显式档**） | **wgpu 计算管线**：常驻 `Packet`（网格重建 → 密度 → EOS → 力 → 积分，含壁面镜像鬼影 + 投影、卡上反作用聚合、刚体积分腿）+ `NarrowTier`（窄相固定槽 + 主机回填）+ 宽相/BVH-bbox 探针；**13 个 WGSL**（12 在 `src/`、1 在 `examples/`） | wgpu（唯一外部运行期依赖之一） | ✅（口径 B；默认路径一行不走 ⇒ 三哈希/金样不受影响） | 🌤 每 tick（卡上相位） |

> **⚠️ 2026-10-05 补正（液体行的 `deposit` 那句会误导）**：液体的**双向（2b）已经落地**，
> 走的是**边界粒子**路线 —— `FluidSystem::boundary_reactions()` → 门面 `world_step::fluid_reaction_pass()`
> （带时间加权账 `coupling::fluid_reaction_ledger`；判据 `vxl-phys-fluid/src/tests/boundary.rs` 的 2b 组 +
> 门面 `tests/fluid_boundary.rs` / `fluid_reaction_torque.rs`）。**刚体**的反作用走那条路线，
> **不**经 `MediumField::deposit` —— 后者 2026-10-05 起是**软体/布**的点式沉积口
> （`world_soft_reaction::cloth_medium_reaction`）。⇒ 两条通道各管一类受体，别混着读。

### 桥接层（对外/对工具）

| crate | 职责 | 关键件 | 状态 |
|---|---|---|---|
| `vxl-phys-replay` | 状态哈希（xxh3-128 规范化）+ 录制/回放 | `state_hash`、`Recorder` | ✅ |
| `vxl-phys-ffi` | C ABI 门面（版本化投递） | 骨架 + 2 测 | 🦴/✅ 混合 |
| `vxl-phys-memfind` | 内存子串工具（SPEC §10，独立于引擎） | 2 测 | ✅ |

### 门面层

| crate | 职责 | 关键件 | 状态 |
|---|---|---|---|
| `vxl-phys` | `World` 组装（默认管线，**顶部全睡早退**：无醒着的动/运动学体且无流体/软体/介质时整帧跳过，只推 tick）+ **破坏/体素 API**（`add_voxel`/`carve_sphere`/`spawn_box_debris`/`apply_impact_destruction`）+ **流体 API**（`add_fluid`/`fluids`/`fluid_pass`）+ **介质通道 `medium_pass`**（喷溅场**只阻力**＝冻结行为；**流体＝浮力+阻力**，2a 施力侧 2026-09-22，见 `tests/fluid_coupling.rs`）+ CCD | `World::{step, add_*, providers, health, settle_initial, is_idle, state_hash}` | ✅ | 

### 感官输出层（输出侧；不改物理）

| crate | 职责 | 关键件 | 状态 |
|---|---|---|---|
| `vxl-phys-sense` | **声音 / 震动（S1）**：冲击 → 感官 cue 的**只读**归约 + 预算/优先级 + cue 流 dump | `SenseExt`（`impl SenseExt for World`，`World` 零新方法）、`SenseConfig`、`SenseStats`、`Cue`、`write_jsonl`、bin `sense_dump` | 🟡 S1 落地（S2–S4 未做，见 `ROUTE.md` §3.2 分期表） |

## 3. 热 crate 的内部模块分类

| crate | 模块 | 分类 | 热路径要点 |
|---|---|---|---|
| `broad` | `bvh.rs` | 生产树 | `move_proxy_scaled`（就地生长 + 提前退出 refit `fix_upwards_grow`，见 M1-PLAN §9） |
| `broad` | `lib.rs` | 缓存/查询 | 查询缓存（fat 盒）＋ 候选过滤；边距 `fat_box_for`（**各轴独立**，K=6，M1-PLAN §10 / issue #4） |
| `broad` | `wide.rs` / `bvh8.rs` | **研究资产**（未接线，ADR 0001） | 保留 B 树插入/全叶同深/三树形对拍 |
| `narrow` | `lib.rs` 分派 | 形状对路由 | 盒对 SAT 快路径 → 通用凸体路径 → 高度场特化 → **provider 分支** |
| `narrow` | `heightfield.rs` | 高度场原语 + provider 实现 | 双线性采样 + 解析法线 |
| `narrow` | `simd.rs` | SSE2 四轴 SAT（ADR 0002） | 逐位透明（标量孪生 + 位级测试守门） |
| `solver` | 分岛/分组 | 每 tick 一次 | 并查集 + 岛组并行（`solve_island_group`） |
| `solver` | 约束构建/gather/scatter | 每 tick | `build_constraint`（暖匹配 + 质量项 + 软目标） |
| `solver` | 迭代环 | 🔥 最热（解算 95%，M1-PLAN §12） | `solve_constraint`（内层扫掠 + 2×2 切向联立） |
| `solver` | warm 槽位表 | 每 tick | 稠密槽位 + 原位写 + 单遍剪枝（M1-PLAN §16-§18） |
| `solver` | 休眠/CCD | 每 tick / 事件级 | `sleep`（岛级原子）＋ `ccd.rs`（命中判据：沿法向接近） |
| `terrain` | `voxel.rs` | 域表示 | 占据位图 + 局域 SDF（自适应查询范围）+ 贪心提取/球域切割 |
| `terrain` | `mesh.rs` | 域表示（三角网） | 接触语义：`depth = −sd`（`sd = (p − q)·n` 带符号面距离，正 = 里侧；两条语义均**无内外判定**）、法线 = 面法线；**逐网标记** `MeshSemantics{Solid(默认),Shell}`（`Shell` 把法线折向查询侧 ⇒ 单页薄壳；只作用于**球查询族**，点/盒在采样层折，见 `OPEN-PROBLEMS.md` P19）；Ericson 最近点闭式解；均匀网格（格边 = 平均边长、下限 0.5，三角形 AABB 登记覆盖格，3×3×3 邻域查询）；`build_grid()` 建表（`GRID_MAX_BINS` 封顶），不建表回退全扫；精度前提 `skin < 格边/2` |

## 4. 性能纪律（分类不得影响性能——用户令）

1. **分类是文档级**：本次编目**零代码改动**（只加本文件与索引链接）。
2. **热路径禁止**（本仓已实测背书的教训，见 `EXPERIMENTS.md`）：
   - 动态分发（`dyn`）**只在跨域边界**（provider 通道，温/冷路径 ✓）；热路径一律静态泛型/枚举分派；
   - 热路径不分配（warm 通道的分配 churn 实测 ≈11.4ms/tick，M1-PLAN §18）；
   - 热路径不随机访问哈希桶（warm 表从 `HashMap` 换稠密槽位：−34.8ms/tick，§16）；
   - 每点每迭代的数据布局改动必须**先量再改**（点布局/体侧缓存/扁平化/预取/快速哈希
     五路全否，见 §15/§7-6/W8/S21）。
3. **新增域的形状**：只允许加「crate + 四接口实现」，不得改热路径代码（ADR 0008/0009）；
   若必须进热路径，先给**量化上界**（ADR 0002 的 ≥5% 收益律）。
4. **分类落地方式**（未来若要把「层」写进代码）：用 **模块边界/可见性**（`pub(crate)`
   与 crate 边界）而非包装类型——零运行时开销；跨 crate 的边界已经由 DAG 保证 ✓。

## 2026-09-14 新增

- **vxl-phys-splat**（域模块·新）：高斯喷溅隐式场 `GaussianSplatField`——
  密度 `σ(p)=Σw·exp(−½α(p))`（各向异性二次型）、距离 `(τ−σ)/|∇σ|`、法线 `−∇σ/|∇σ|`；
  实现 `ProviderColliders`（点/盒/球三查）。**物理参数 = 渲染参数**（无第二套表示），
  渲染桥 `export_splats` 零拷贝导出。热路径 O(#核) 且 4σ 截断；均匀网格**已落地**
  （2026-10-09：bin = √cut·中位核半径 + 逐核各向异性登记；收益取决于局部性，见 `KNOWLEDGE.md` §I）。
- **vxl-phys-narrow/gjk.rs**（窄相·热路径）：`ConvexHull` 支撑 + GJK（单纯形 Voronoi
  分类，距离收敛判据）+ EPA（地平线重建；退化 → 6 轴 SAT）+ `clip_halfspace` +
  `fracture_voronoi_hull`。**当前每对重建支撑体（O(n) 拷贝）**——外壳数量上量后
  应加按 (hull, pose) 的支撑缓存。
- **vxl-phys-terrain**：新增 `contacts_point_voxel`（点查询：`depth = skin − sdf`）与
  `VoxelVolume::dims/origin/step` 访问器。
- **interop**：`ProviderColliders::contacts_point`（默认 false = 不支持）。

## 2026-09-14 追加（二）

- **vxl-phys-splat（介质层）**：实现 `MediumField`（`sample` 密度/流速/黏性/占用率；
  `deposit` = 单向耦合占位）。`medium_density = 0` ⇒ 短路（不作介质的场零成本）。
- **vxl-phys 门面**：`medium_pass`（力场 → 介质阻力 → 速度积分），二次阻力
  `F = −½ρCdA|v_rel|v_rel`；`cross_section_area` 形状迎风面积估计。

## 2026-09-15 新增

- **vxl-phys-fluid（域模块·从骨架落地）**：CPU WCSPH 求解器（PLAN-0.3）——
  密度 poly6（含自身项）、压力 spiky 对称梯度（中心不减益 ⇒ 抑制张力不稳定）、
  Tait γ=7（声速定刚度）、Monaghan 人工黏度 + XSPH、镜像鬼影边界密度；邻居 =
  均匀网格（格边 = h，27 邻域，格内按索引序 ⇒ 求和序是位置的确定函数）；半隐式
  欧拉 4 子步、单子步行程钳制。`FluidSystem` SoA（pos/vel/dens/press + 网格）。
  测试 7/7（PLAN-0.3 §3；#2 静水压按实测口径诚实重写）。
- **vxl-phys-terrain**：`contacts_point_voxel_solid`——流体边界**终版口径**：
  占据位图判内外（不用 sdf 符号，截断 SDF 近壳内侧会误报）+ 内点恒推最近
  **开放面** + 壳面/截断 SDF 双回退；旧 `contacts_point_voxel` 保留（外部
  provider 兼容委托）。试错史（零厚度 typo / SDF 门误报棘轮）见 PLAN-0.3 §4.1。
- **interop**：`ProviderColliders::contacts_point_boundary` 默认 trait 方法
  （流体边界专用通道；默认逐位委托 `contacts_point`）。
- **vxl-phys 门面**：`add_fluid(sys, boundaries)` / `fluids()` / `fluid_pass`
  （体解算后按子步推进；切片 1 **单向耦合**——流体受几何约束，不反作用刚体）。
- **转储格式 VXLD v3**：头部追加流体系统数；帧尾追加流体粒子节（每系统：
  粒子数 + 位置 3f32）。`examples/showcase` 升六域同场（石盆铸装水块 320 粒）；
  新 `examples/dam_break`（塌坝 504 粒）；`render_demo.py` 支持 v1–v3 解析 +
  蓝色软团渲染 + `--src/--dst/--dist/--ty/--label`。

## 2026-12-13 新增：模拟器上层（实验）

工作区从 23 个 crate 增至 **25 个**（本文件 §0/§2 的 23 项是 2026-10-18 快照，保留不改）。
新增两个实验 crate，不接入默认物理管线：

| crate | 层 | 职责 | 依赖 | 状态 |
|---|---|---|---|---|
| `vxl-phys-sim` | 模拟器场景层 | `Scene` / `BodySpec` / `FixedClock` / `Snapshot`；构建期校验 | `vxl-phys-core` | ✅ 带测试 |
| `vxl-phys-sim-runtime` | 模拟器运行时层 | `Scene -> vxl_phys::World`、`RuntimeConfig` 配置面、固定步、快照读回（全睡帧复用）、运动学驱动、叙事放行闸（`attach_story`，终态/歪档冻结玩家驱动）、`step_gated`（游戏口径 tick：叙事破损一帧都不推进）、**世界不变量闸**（`guard_beat`/`WorldReq`：节点可挂「体在盒内 / 限速 / 高度下限」三种谓词；进节点先验目标、不成立拒绝推进 `WorldRejected`，每拍验当前、不成立 `WorldBroken` 一帧不推进，`step_recovering` 连世界破损一起退回健康检查点；体号越界算破损、未知不放行；规则本身不进存档，但 v4 起把每个挂规则节点的指纹清单写进档尾，读档漏登记或规则改过即拒绝）、**运行中自愈**（`step_recovering`：破损就退回最近的健康检查点、剧情与物理一起退，退到审计全绿再推进这一帧，返回 `Tick{rewound,at}`；退不动就报错原地冻结，不假装修好）、装载后预沉降（`presettle`，把冷启 31 帧压到 1 帧）、**快照复用与增量更新**（全睡帧只刷 tick/time，1M 体 10.9 → 0 ms；活跃帧只重写当前清醒/上一帧清醒刚睡下的行，10 万体 1% 活跃 1.32 → 0.08 ms；`world_mut`/回滚等出口标脏走全量重建）、`reset_diagnostics`、**叙事×物理配对回滚**（`rewind`/`rewind_to`：每次被接受的叙事推进留一份 `SavePoint`，回滚时世界与时钟一起退；恢复强制宽相全量重建并清空 warm-start（懒惰代际失效：epoch +1，旧槽等价冷启动，40 万槽表保留原位回写；检查点=冷接触边界，回滚重演才逐位一致））、**整份运行时存档**（`encode_save`/`decode_save`，`VXLR` v5：剧情段 VXLS + 全体现状 57B/体 + XXH3-64 内容校验和，覆盖除校验和字段外的整个头与载荷（含历史段）；v2–v4 旧档仍按 FNV-1a 64 读取；`SavePoint` 体表零拷贝共享、批量记录读写；**回滚历史一起落盘**：尾部按旧→新带最多 `SAVE_HISTORY`(3) 份存档点 `[epoch|tick|beat|body_count|bodies]`，读档后仍能连退三格，与当前 epoch 同份不重复写、补演过的档不带历史；`encode_save_with(depth)`/`save_to_with(dir,depth)` 可按世界规模调历史深浅，depth=0 即只有基点；先校验后落笔；v2 档视为历史为空、v1 走 `upgrade_save_v1`（升到 v5 口径）；**规则清单一起落盘**：档尾 `guard_count u32 + [beat|digest]`，`install` 落笔前核对，缺 ⇒ `GuardMissing(beat)`、变 ⇒ `GuardChanged(beat)`，世界与叙事不动；多登记的规则不拦，但落笔前用当前规则审当前节点存档态，新规则不成立 ⇒ `WorldBroken` 拒载、历史里不成立的帧不进栈；`seal_save` 供有意改档后重新封口，不封口按篡改拒）、**歪世界不写档**（`save_to`/`push_autosave` 写前审当前节点，不成立 ⇒ `WorldBroken`，不落盘/不占环；`encode_save` 不做检查，留给诊断与造现场）、**自动存档节流**（`Autosave`：每 N 帧试一次、歪帧跳过且不消耗间隔、只有成功才记账；`tick` 只写环、`tick_disk` 同节拍同时写环与 `SaveDir`（崩溃后还在；盘写失败也保住环里这一帧，节拍照走）、`tick_disk_with` 可调历史深度、`adaptive(千分比)` 按实测耗时自动拉长节拍、`defer_first(tick)` 把首次写档放到加载后、`light_first()` 首份盘档只写当前帧；`frame` 固定自愈步进→poll→tick 的帧序并返回 `FrameReport`（含 `rewound/at`）、`tick_disk_async` 把编码 + 落盘交给常驻后台 worker（按需懒启动、跨拍复用线程；主线程只冻结零拷贝共享的 `SaveImage`）、`poll_disk` 每帧领结果、`flush_disk` 退出前等完、`busy()` 时可查在飞并跳过到期拍不排队；捕获后回滚（epoch 变小、同 epoch 剧情指纹变，或捕获时的回滚序号落后）⇒ `DiskDone::Stale`，不进环并隔离盘上所有未来代次（epoch 更大或同 epoch 状态不同）；无在飞档的外部回滚也按 `Runtime::rollback_seq` 识破（回滚后重走回同一 epoch 同样重置节拍并立刻补写）；CLI `story` 已改走后台路径并演示“重启后 `load_newest` 回到最后一帧”）、**存档环**（`push_autosave`/`restore_newest_healthy`，3 槽环形覆盖，读档从新往旧试、只跳坏档、退到最近的好档；**歪世界也算坏档**：字节与剧情都过但当前节点世界不变量不成立 ⇒ `WorldBroken` 继续往旧试，全歪报错并把世界放回调用前那一帧；`LoadReport{slot,skipped}` 让上层如实告知玩家）、**读档自愈**（`decode_save_repairing`：缺前置型歪档先补演到审计全绿再落笔，返回 `LoadOutcome::Repaired{beats}`；补不动则拒绝且世界不动；只补叙事账本、不推进世界）、**落盘**（`SaveDir`：代次写在文件名里、`tmp`→`sync_all`→`rename` 原子写、`*.tmp` 不参与读取、剪枝只删更旧的、`rollback.bar` 回滚屏障（VXLB v2：epoch+max_gen+seq+FNV；`Runtime::rewind*` 动状态前同步落，写失败返回 `RollbackBarrier` 并拒绝回滚；`load_newest`/`load` 跳过 gen≤max_gen 且 epoch>目标的未来档；`SaveDir` 克隆、独立 opener 与别的进程共用一把门（本地互斥量 + `commit.lock` 文件锁）串行化提交与落屏障：max_gen 就是屏障时刻盘上最大代次（不预留），屏障后新档必得更大代次；后台 worker 走 `commit_seq`（同门内核屏障，捕获 seq 落后 ⇒ `RolledBack` 不写盘），重启从屏障恢复 seq；屏障坏掉报 `BarrierCorrupt`、拒绝读档也拒绝提交（`commit`/`commit_seq` fail-closed），不当成没有屏障；`SaveDir::quarantine_barrier` 是显式恢复入口（坏屏障改名 `rollback.bar.bad[.n]` 留证），`Runtime::bind_save_dir` 返回 `Result` 且 `save_dir_health()` 可查 `SaveDirHealth`（Unbound/Ready/BarrierCorrupt/Unreadable），坏屏障不再静默跳过 seq 恢复）、`load_newest` 从新到旧并就地补演（世界不成立的那一代跳过但不隔离）；`FileLoad{gen,skipped,quarantined,outcome}`）、按代次读指定档（`load_from`，不降级；坏字节这一份就地隔离；**世界不变量不成立同样拒绝** `WorldBroken`，但歪世界不隔离、世界放回调用前那一帧）、**坏档隔离**（`SaveDir::quarantine`：字节被拒的档挪成 `*.vxlr.bad`，不占剪枝槽位、也不挤掉好档；现场最多留 `slots` 份；跨场景档、旧版本档与规则清单不符的档不隔离；代次取盘上最大+1、不回收）、**单写者锁**（`SaveDir::lock` → `DirLock`：内核文件锁，第二个写入者报 `StoreError::Locked`，drop 即放、崩了由内核放）、`sim_bench` 基准、`save_cost` 存档成本基准（1k/10k/100k × 深度 0/3 的字节数与编解码 p50）、`story_scene` 关卡示例（接闸→拦捷径→冻结→回滚→读档门） | `vxl-phys`, `vxl-phys-sim`, `vxl-story` | ✅ 带球落盒 / 配置接线 / 叙事闸测试 + 基准 |

分层理由、性能边界与 Lean 模型见 [`SIM-LAYER.md`](SIM-LAYER.md)。物理仍由现有
`vxl-phys` 管线执行；这两个 crate 不复制宽相/窄相/求解/积分。

## 2026-12-14 新增：叙事不变量层（实验）

工作区从 25 个 crate 增至 **26 个**。`vxl-story` 不进物理依赖链，零依赖、可单独裁剪：

| crate | 层 | 职责 | 依赖 | 状态 |
|---|---|---|---|---|
| `vxl-story` | 叙事不变量层 | `StoryGraph` 构建期校验、三值门禁 `Tri`/`Guard`、`StoryState::advance`、`load` 读档门（重建即审计，歪档拿不到运行时）、`StoryRunner` 日志/检查点/补演、`audit` 闭包审计、`save::encode/decode` 存档字节格式（`VXLS` v2，图 + 状态 + 检查点栈一起落盘，解码末步强制审计）；`StoryGraph::reachable` 与 `needs_rollback` 共用一份结构可达判定；`StoryRunner::damage_done`（调试/测试专用：抹掉一个节点的记账，让伤害可复现）；Lean 证明同构模型（12 模块零 `sorry`，28 jobs） | 无 | ✅ 8 单测 + 21 集成测试 + Lean 零警告 |

设计口径与定理对照见 [`STORY-GUARD.md`](STORY-GUARD.md)。
它只回答“这一步能不能走、走错了怎么办、歪档能不能跑起来”，不接渲染与对话；
存档只收已解析的部件，字节格式由上层定。
