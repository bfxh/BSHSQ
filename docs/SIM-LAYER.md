# 模拟器分层：`sim` / `sim-runtime`

> 状态：实验层（2026-12-13 起）。它不改物理管线，只把“场景模型”和“后端运行时”
> 分开；物理仍全部由 BSHSQ 的 `vxl-phys` 门面执行。

## 1. 为什么分两层

之前所有消费方都直接拿 `vxl_phys::World`：建体、步进、读体状态混在调用方。
这有三个问题：

1. 场景描述和求解器绑定，换后端就要改场景代码；
2. 每个调用方自己维护体号映射和快照缓冲，容易在热路径上分配；
3. 固定步时钟容易出现“每步累加 dt”的第二个真源，和 `tick` 漂移。

现在拆成两层，依赖方向固定：

```
vxl-phys-core
   ↑
vxl-phys-sim            （场景 / 时钟 / 快照；不依赖门面）
   ↑
vxl-phys-sim-runtime    （Scene -> World；依赖 vxl-phys）
   ↑
vxl-phys                （BSHSQ 门面：宽相/窄相/求解/积分）
```

`vxl-phys-sim` 不依赖 `vxl-phys`，所以场景模型可以被别的后端复用；
`vxl-phys-sim-runtime` 只做适配，不复制任何碰撞或求解公式。

## 2. 两层各做什么

| 层 | crate | 职责 | 不做什么 |
|---|---|---|---|
| 场景层 | `vxl-phys-sim` | `Scene` / `BodySpec` / `BodyKind`、`FixedClock`、`Snapshot`；构建期校验 | 不建 `World`、不跑求解器、不分配后端体号 |
| 运行时层 | `vxl-phys-sim-runtime` | 把 `Scene` 一次性映射到 `World`；每 tick `World::step`；按场景序读回快照；运动学体驱动入口 | 不实现窄相/求解/积分，不另存物理状态 |

### 场景层

- `SimId(u32)` 与后端 `BodyId` 分离；`Scene::push` 按插入序分配 `0..n`，运行时可直接拿它当映射表下标。
- `BodyKind::{Static, Dynamic, Kinematic}` 对应 BSHSQ 的三种体；动态体密度在入口校验。
- `FixedClock` 只存 `tick` 和 `dt`，`time_s = tick as f32 * dt`，和 `World::sim_time` 同口径。
- `Snapshot` 的 `Vec` 可复用；正常路径每 tick 只 `clear` + `push`，不重新分配。

### 运行时层

- `Runtime::new(scene)` 使用默认 `PhysConfig`（**串行、2 子步 × 3 次速度迭代**），逐条调用
  `add_static` / `add_dynamic` / `add_kinematic`；要并行或换真实度预设，用
  `Runtime::with_config(scene, RuntimeConfig)`。
- `Runtime::step()` 只调用 `World::step()` 并推进时钟；`debug_assert` 钉住两边 tick 一致。
- `Runtime::presettle()` 是装载后的可选一步：跑一帧拿接触集，再把已落定的体置睡
  （见 §3「预沉降」）。默认不调用，它改变的是“初始落定”语义，不是每帧行为。
- `Runtime::snapshot()` 从 `BodySet` 的 SoA 直接读位置/旋转/线速度/角速度，按场景插入序输出。
- `set_kinematic_velocity` / `set_kinematic_target` 只接受 `BodyKind::Kinematic`，非运动学体明确拒绝。

### 叙事接入

`Runtime::attach_story(runner)` 把 `vxl_story::StoryRunner` 挂到运行时上，之后：

- 每次 `set_kinematic_velocity` / `set_kinematic_target` 先过叙事闸：
  **审计为空**（不是歪档）且**当前节点不是终态**（结局后冻结）才放行，否则返回
  `RuntimeError::StoryDamaged(breaks)` / `RuntimeError::StoryFrozen(beat)`。
- 自由体不受影响：`step()` 照常推进，物理不会因为剧情停下 ——
  被卡住的是“人能推的东西”，不是求解器。
- `advance_story(edge)` 转发叙事推进；被拒时叙事层已写日志，运行时只返回
  `RuntimeError::StoryRejected(violation)`，状态不动。
- 放行结果缓存在 `live` 上，只有 `attach_story` / `story_mut` / `advance_story`
  之后重算一次审计 —— 正常路径每帧零成本，不引入每帧分配。
- `detach_story()` 摘掉叙事层，闸恢复恒放行；`story()` / `story_mut()` 提供只读与受控写入口。

一条完整链路可以直接跑：

```bash
cargo run -p vxl-phys-sim-runtime --example story_scene
```

依次是：接闸 → 捷径 0→结局被前置拦住（仍在起点）→ 上路后驱动放行 →
走到结局驱动被冻结 → 冻结期间物理照常（球继续落）→ 回滚到结局前驱动恢复 →
读档门把跳关档判成 1 处破损、补演清单 `[BeatId(1)]`。

### 运行时配置

```rust
use vxl_phys::Preset;
use vxl_phys_sim_runtime::{Runtime, RuntimeConfig};

let cfg = RuntimeConfig::from_preset(Preset::Balanced)
    .with_threads(8)
    .with_substeps(2)
    .with_velocity_iterations(8);
let runtime = Runtime::with_config(scene, cfg)?;
```

- `RuntimeConfig` 包装 BSHSQ 的 `PhysConfig`；`phys` 字段公开，未封装的旋钮可直接改。
- **重力只认场景**：`config.phys.gravity` 会被 `scene.gravity()` 覆盖，避免两个真源。
- 入口收口仍由 `World::new` 做（非法步长、迭代上限、线程上限）；构造后读
  `runtime.world().config` 看实际生效值。
- `Runtime::new` 保持串行默认，是为了不改变既有确定性回归的基线；并行必须显式开。

## 3. 性能边界

- **不复制物理**：宽相、窄相、顺序冲量、岛、休眠、CCD 全部在 BSHSQ 现有管线里；本层没有第二套求解器。
- **热路径不分配**：`Snapshot` 构造期按体数预分配；`snapshot()` 只复用缓冲。
- **体号 O(1)**：`SimId` 稠密，`bodies: Vec<BodyId>` 直接下标；不做每 tick 哈希查找。
- **单位在边界转换**：本层内部用 BSHSQ 的米制 `f32`；整数毫米宿主在进入 `Scene` 前转换。
  Lean 侧先证明有理数下的往返恒等，`f32` 舍入由运行时数值测试负责。

### 基准

`examples/sim_bench.rs` 提供 1k / 10k / 100k 体的可复现基准：

```bash
cargo run --release -p vxl-phys-sim-runtime --example sim_bench -- \
  --bodies 1000,10000,100000 --ticks 120 --threads 8
```

场景是“静态地板 + 0.8 m 动态盒、3 m 间距”，测构造、`step`、`snapshot` 的
p50/p99/max；它是宽相 + 地面接触的吞吐基准，不是密堆求解基准。当前只做人工基准，
尚未把阈值挂进 CI（机器噪声与参考硬件口径未定）。

**分位只在稳态上取**（`settle` 列 = 自适应窗口：第一次连续 5 个 tick 低于 3× 中位的位置）。
10 万体冷启要 31 tick 才全部入睡，那 31 帧每帧要同时解 10 万条地面接触 —— 混进 p99
会把稳态读数整个盖掉，所以它单列成 `cold_max`。

`--phases` 打开逐 tick 分相（`World::reset_timings` / `timings` + `island_diag` +
`breakdown_us`），输出每段的 p50/p99/max、最慢 6 tick 的分段、求解内部
（islands/manifolds/fill/scope/scatter）与宽相内部（aabb/tree/query/sort/树高）。
`--substeps 1` 让每 tick 只检测一次，宽相内部细分才不会被第二个子步覆盖掉。

读数（24 线程、2 子步、300 tick、各档独立进程）：

| 体数 | settle | cold_max | step_p50 | step_p99 | 稳态分相主项 |
|---|---|---|---|---|---|
| 1k | 31 | 2.9 ms | 0.019 ms | 0.022 ms | broad 40% |
| 10k | 31 | 300 ms | 0.19 ms | 0.24 ms | broad 24% |
| 100k | 31 | 150–520 ms | 1.87 ms | 2.41 ms | pos 29%、broad 23%、ccd 20%、vel 14% |

100k 的 `段和` p99（1.89 ms）与墙上 p99（2.41 ms）只差 0.5 ms，尖峰 tick = 0 ——
稳态里没有等待、没有抖动。

**100k 的 p99 原来不是算法，是两处「每 tick 一次的系统调用」**：

1. `compute_pairs(...).to_vec()` —— 每 tick 新建一个十万对量级的 `Vec`（≈0.8 MB）。
   宽相整段能到 240 ms 而内部四段（aabb/tree/query/sort）只有 1.2 ms，时间全在那次分配上。
   已改成复用 `self.pairs` 的容量（`world_step.rs`）。
2. `update_aabbs` 的并行 —— `for_each_chunk_mut` 走 `thread::scope` **现建线程**（不是线程池），
   10 万体配 24 线程就是每 tick 23 次 `CreateThread`。Windows 上偶发把 AABB 段（本就 ~3 ms 的量）
   拉到 **135 ms**。已改成「一个 spawn 至少摊 `min_parallel` 个元素」（`schedule.rs` 的块下限）、
   并把 AABB 的并行门槛提到 13 万（`bvh_phase.rs`）——10 万体走主线程串行，反而更快。

两处修完：p99 从 106 ms → **2.4 ms**，p50 从 3.98 ms → 1.87 ms。

剩下的唯一重帧是**冷启沉降**：10 万体要 31 tick 才入睡，这 31 帧每帧同时解 10 万条地面接触
（100–520 ms/帧，合计约 3 秒），属于「场景初始化」，不在稳态口径里。

### 预沉降（`--presettle`）

`Runtime::presettle()` 先 `step()` 一帧拿到接触集，再调 `World::settle_initial()` 把
「有真实接触 + 线/角速度在睡眠阈值内」的体直接置睡，返回置睡个数。
判据里「所在流形 `depth >= 0`」这一条是为了排除皮肤带内的预期接触，不误睡悬空体。

```bash
cargo run --release -p vxl-phys-sim-runtime --example sim_bench -- \
  --bodies 100000 --ticks 300 --presettle
```

| 体数 | 置睡 | 耗时 | settle（预沉降前→后） | cold_max 前→后 |
|---|---|---|---|---|
| 1k | 1000 | 2.8 ms | 31 → **0** | 2.9 → 0 ms |
| 10k | 10000 | 16.7 ms | 31 → **0** | 300 → 0 ms |
| 100k | 100000 | 149–155 ms | 31 → **0** | 150–520 → 0 ms |

即加载期的 ~3 秒重帧压到**一帧 150 ms**，之后 p50/p99 与自然入睡后的稳态一致（1.87 / 2.3 ms）。
它是 **opt-in**：只适用于“场景初始已落定”的摆放型场景；落了 `drop` 高度或有初速的场景不能自动调，
所以没放进 `with_config` 默认路径。

### 全睡早退（无域、全睡时整帧跳过）

预沉降把冷启压平之后，稳态还剩 **1.56 ms/tick 的纯遍历**：10 万体全部睡着、
`islands = 0`、`manifolds = 0`，但 `fields / broad / ccd / ivel / ipos` 仍各扫一遍。

`World::step()` 顶部现在有一条早退：**没有任何「醒着且会动」的体、也没有需要逐 tick
推进的域**时，整段管线跳过，只推进 `tick`（固定步时钟契约不破）。

判据（全部满足才早退）：

- `BodySet::any_active()` = 存在 `awake && is_dynamic_or_kinematic` 的体。**不能只看 `awake`** ——
  静态体恒 `awake = true`（建体时写死），地板会一直"醒着"。
- 无流体（`fluids`）、无软体（`soft.ropes` / `soft.cloths`）、无介质场（`Providers::has_medium()`）、
  无气动（`aero.is_none()`）、无**待处理转换**（`has_pending_conversion(tick)`）。
  这几类都不在 `BodySet` 里，各自推进，跟着世界一起冻结就是错的 ——
  气动那条是全量测试抓出来的：**静板受风也会有力**（`tests/aero_face_forces.rs`）；
  转换那条也是：转换是事件级、tick 末提交，体睡着也照样要转（`tests/conversion_window.rs`）。
- 早退命中时把 `timings` 归零（`PhaseTimings::default()`），否则基准会读到上一帧残值。

| 体数（24 线程、预沉降后） | step_p50 早退前 → 后 | step_p99 早退前 → 后 |
|---|---|---|
| 1k | 0.019 → 0.000 ms | 0.022 → 0.000 ms |
| 10k | 0.19 → 0.002 ms | 0.24 → 0.002 ms |
| 100k | 1.87 → **0.019 ms**（98×） | 2.41 → **0.025 ms**（96×） |

早退后 100k 的 `段和` 全为 0.000，墙上剩的 0.019 ms 就是那次 O(n) 扫描本身。
基准表里的 `snap_p50`（0.394 ms @100k）是 `sim_bench` **自己每帧调一次 `runtime.snapshot()`
克隆 10 万体**测出来的，不是引擎每帧开销；`tick = step + snap`，所以 `tick_p50` 会被它拉高 ——
读数时看 `step_*`，别把快照成本算进物理帧。

**100 万体**（预沉降 1923 ms、120 tick）：`step_p50` 0.227 / `step_p99` 0.353 ms，段和全 0 ——
早退的全部成本就是那次扫描本身（≈0.23 ns/体，内存带宽级，随规模线性）。
再往下压只能靠增量活跃计数（O(1)），但要覆盖 `wake` / 睡眠 / `settle_initial` / `nan_guard`
所有 `awake` 写入点，一处漏了就是"该醒不醒"的静默错，风险换不来这点收益；
1M 体 0.23 ms 只占 60Hz 预算的 1.4%，到此为止。

### 快照复用（全睡帧不重填）

`Snapshot` 是全体状态的 AoS 转置：100 万体要拷 ≈136 MB，实测 **10.9 ms**。
但全睡帧的世界**零状态变化**（早退保证），体状态与上一帧逐位相同 ⇒ 这份拷贝是纯浪费。

`World` 现在带 `is_idle()`（上一次 `step` 是否走了早退），`Runtime` 带 `snapshot_dirty`：

- `snapshot()` 在 `!dirty` 且体数一致时只刷 `tick` / `time_s`，跳过重填（**0 ms**）；
- 标脏的出口：非 idle 的 `step`、`presettle`、`world_mut`（逃逸口）、运动学驱动；
- 诊断计数器走 `Runtime::reset_diagnostics()`（只清统计、不标脏）—— 基准每帧调它，
  不再绕 `world_mut`，否则快照会被无谓地判脏（第一版就是这么被打回 10.7 ms 的）。

| 体数（预沉降后、稳态） | snap_p50 前 → 后 | tick_p50 前 → 后 |
|---|---|---|
| 100k | 0.399 → **0.000 ms** | 0.419 → **0.019 ms** |
| 1M | 10.726 → **0.000 ms** | 10.995 → **0.198 ms** |

回归门 `tests/idle_snapshot.rs`：全睡连续 30 帧 `bodies` 逐位相同 + 缓冲指针不变 +
`tick` 照常前进；唤醒后立刻反映新位置；`world_mut` 之后必须重填。

活跃帧也不再全表转置：`snapshot_dirty` 只做**增量更新**（写当前清醒/运动学行 + 上一帧清醒
刚睡下的行，后者保证终态被覆盖）；`world_mut` / `presettle` / 回滚 / 读档等逃逸口把
`snapshot_full` 置真走全量重建。10 万体、1% 活跃实测单次 snapshot **1.32 → 0.08 ms**
（增量与全量逐位一致的回归门在同一测试文件 `incremental_snapshot_matches_full_rebuild`）。

### 稀疏活跃帧：warm 剪枝邻接链与活跃体索引

100k 体 ~1% 活跃（`sim_bench --presettle --awake-frac 0.01`）此前每子步仍被几处 O(N) 表扫拖住：

- **warm 剪枝**：原 `commit_warm_slots` 每子步扫 10 万条槽（约 0.8 ms/子步）。现在每条槽按
  `key.0/key.1` 挂进两体各自的邻接双向链，只沿清醒的动态/运动学体的链剪枝（O(活跃度)），
  命中集合与旧稠密扫相同（回归门 `warm_prune_follows_awake_adjacency`）；实测 0.85 → **0.05 ms/子步**；
- **岛桶构建**：不再全表扫两遍 + 对 10 万睡眠体做 HashMap 查找；只扫一遍收集清醒体，
  根→岛槽用代际戳数组，睡眠侧只从流形端点收集后升序去重（保持岛内体序逐位不变）。
  实测算上 gather 0.55 → **0.07 ms/子步**；
- **位置积分 / 旋转运动学补转 / CCD 限速与扫掠**：`World::substep` 在解算之后构建一次升序
  活跃索引（`FrameArenas::active`，跨子步复用容量），这些相位只遍历活跃体；
  `sim_bench` 100k 1% 活跃：`step_p50` **5.79 → 3.49 ms**、`tick_p50` 7.26 → 4.80 ms，
  其中 `integrate_pos` 0.46 → 0.10 ms、`ccd` 0.31 → ≈0、`solve` 1.58 → 1.14 ms。
  全睡早退与全醒路径语义不变（活跃体索引只含动态/运动学且清醒的体，升序 = 旧遍历序）。

**活跃索引继续前移（2026-12-16）**：同一个升序活跃索引现在从子步开头就开始构建，并贯通
力场、速度积分、宽相；位置积分前再按求解后的唤醒状态重填一份（两份都升序，逐位语义不变）：

- **力场**：`ForceField::apply_active`（内置重力/风/吸引场覆写；旧自定义场默认退回 `apply`）只
  遍历活跃动态体；`sim_bench` `fields` **0.21 → 0.001 ms**；
- **速度积分**：`Integrator::integrate_velocities_active` 只对活跃动态体积分，末段用整段
  `fill` 清零 force/torque（睡眠/静态体残留外力仍被丢弃，结果与旧函数逐位一致）；
  `integrate_vel` **0.26 → 0.11 ms**；
- **宽相**：`BroadPhase::compute_pairs_active` 直吃活跃索引，`BvhBroadPhase` 的翻转检测改为
  有序活跃索引比对，AABB/代理更新只走活跃体；睡眠翻转用每体 `cache_stamp` 代际失效，
  不再整表 `fill` 10 万条 `cache_fat`；`broadphase` **0.82 → 0.23 ms**。
  实测 100k 1% 活跃：`step_p50` **3.49 → 2.05 ms**，分相段和 **2.77 → 1.57 ms**。
  回归门：`bvh_pairs_match_brute_force_across_frames` / `empty_active_path_matches_full_and_wakes_correctly`
  / `active_velocities_match_full_table` / `active_fields_match_full_on_awake_and_skip_inactive`。

**求解器热路径与跨子步活跃列表（2026-12-16）**：100k 1% 活跃下求解相位仍是最大头，做了一轮
去竞争 / 去重复扫描的收口：

- **每组件本地统计**：`soft_contact` 每个接触点 4 个全局原子 `fetch_add`、`warm_match` 每个匹配点
  若干 `WARM_*`/`WN_*`/`WB_*` 原子，在 4–8 组并行时争用同一缓存行；改为组内栈上 `SolveAcc`
  累加，组末 `flush` 一次并入全局计数（统计语义不变）。
- **逆惯量帧复用**：`InvInertiaFrame` 预存本约束两侧的 `rot` 与对角逆惯量，`contact_mass` 不再
  每次经 `apply_world_inv_inertia` 重算 `Mat3::from_quat`；保持原运算顺序 ⇒ 逐位不变。
- **按工作量分组**：组数改为 `ceil(manifolds / 256)`（1000 流形 → 4 组），并发岛解算摊掉线程
  启动成本；`solve_active` 直接消费 `World` 的升序活跃索引预填 `island_awake`，岛桶跳过清醒
  体全表扫描。
- **稀疏并查集 / `local_of` 复用**：活跃路径只把活跃体与流形端点写回 `parent`（不再每子步
  `extend(0..n)` 10 万项）；`local_of` 只按当前体数 `truncate`/补哨兵，`scatter` 后按岛体原位
  复位 `u32::MAX`（只触碰活跃体），不再每子步整表 `fill`。
- **跨子步活跃列表 + 热组写标记**：首子步用 `guard_collect` 一趟完成检查与收集；后续子步直接
  复用上一子步的活跃列表，只对活跃体做 NaN 检查，并从 `solver.woken()` 增量并入被休眠通道
  唤醒的体（睡眠剔除由 `retain` 完成；有关节时保守回退全表扫描）。`PoseArray`/`VelArray` 增加
  `touched` 标记，`World::step` 末尾清零：正常稳态帧不再每 tick 读 6.4MB 全表（NaN 全表扫只在
  外部直接改热组或引擎 API 写热组后的那一帧发生），同时外部直接改 `awake` 仍会被清醒扫描捕获。
  合并扫描后 NaN 全表扫本身也按位判指数、按原始 32B 记录读（0.60 → 0.27 ms）。
- 实测 100k / 1% 活跃（`sim_bench --phases`，同一机器）：`step_p50` **2.05 → ≈1.19–1.27 ms**、
  `solve` **0.937 → ≈0.60–0.64 ms**；`solve` 内部 `fill ≈0.02 / scope ≈0.35–0.45 / scatter ≈0.09 ms`。
  新增/保留回归：`nan_guard.rs::sleeping_dirty_body_is_found_by_hot_touch_scan`、既有
  `sleep_wake_contract` / `idle_early_exit` / 求解器与全物理测试全绿。

恒活跃场景（任何一帧都有体在动）在第一块就短路，代价是几次判空，不进误差。
回归门 `tests/idle_early_exit.rs`：全睡帧零耗时 + 位置一根不动 + `tick` 照常推进；
唤醒后下一帧立刻恢复；有运动学体 / 有气动域时不早退。

### 全醒最坏帧（`--awake`）

早退和快照复用都只对"世界不动"生效。真实游戏每秒都在动，所以要有一条**所有体同时醒着**
的基线：`--awake` 每 tick 把全体置醒（零冲量、位置不动），管线整段按实跑。

| 体数（24 线程、200 tick） | step_p50 | step_p99 | solve 占比 |
|---|---|---|---|
| 1k | 1.06 ms | 1.99 ms | 70% |
| 10k | 5.68 ms | 15.4 ms | 55% |
| 100k | **51.9 ms** | **116 ms** | **74%** |

100k 分相 p50：`fields 0.23 / ivel 0.93 / broad 7.45 / narrow 3.63 / solve 37.45 /
ipos 0.46 / ccd 0.31`；`islands = manifolds = 100000`（每个盒子只和自己的那块地板接触）。

**solve 的并行效率只有 4.5×，但它不是线程创建的锅** —— 那是第一版的推测，被线程数扫描证伪：

| threads | 4 | 8 | 12 | 16 | 24 |
|---|---|---|---|---|---|
| step_p50（100k 全醒） | 78.8 ms | 62.2 ms | 59.4 ms | 55.2 ms | 56.9 ms |

1 线程 179.8 ms → 8 线程 62.2 ms（2.9×）之后就基本平台化，24 线程 56.9 ms（3.2×）。
若瓶颈是 `CreateThread`（`solve_groups_parallel` 走裸 `std::thread::scope`，2 子步 × 23 = 46 次/帧），
按 Windows 实测量级只有 1–2 ms/帧，解释不了 24 ms 的差距；而且 4→24 线程只快了 1.4×，
这个形状是带宽饱和，不是调度开销。

真因是**内存带宽**：10 万体 × 每体约 120 B 热状态 ≈ 12 MB，已超出 L3；每帧 2 子步 ×
（gather + 解算 + scatter）× 4 迭代 ⇒ 每帧流约 1 GB，56.9 ms 对应 **~17 GB/s**，
贴着桌面内存的上限。`gather_groups` 的注释（"该段与解算同属访存带宽受限，并行化反而更慢"）
说的就是这件事。

所以 100k 全醒的 ~50 ms 是**硬件界，不是实现 bug**。要再快只能减数据流：把 gather 的字段压到
最少（`iw` 每体一个 `Mat3` 就占 36 B），或者降迭代/子步（那是改物理语义，不是优化）。

**但 100k 全醒不是你该验收的那一档。** `--awake` 每 tick 强制唤醒全体、速度为零，物理上不存在：
预沉降后绝大多数体在睡，玩家只持续扰动一小片。所以真正该看的是**部分活跃曲线**
（`--awake-frac <f>`：预沉降到全睡，之后每 tick 只把 f 比例的体置醒，**固定同一片**——
玩家站在同一区域，warm start 跨帧命中。10 万体 / 24 线程 / 2 子步 / 150 tick）：

| 活跃比例 | 活跃体 | `step_p50` | `step_p99` | p50 帧率 | 占 60Hz 预算 |
|---|---|---|---|---|---|
| 1% | 1,000 | **4.22** | 9.38 | 237 fps | 25% |
| 5% | 5,000 | **7.32** | 14.17 | 137 fps | 44% |
| 10% | 10,000 | **9.12** | 21.06 | 110 fps | 55% |
| 25% | 25,000 | **16.56** | 38.72 | 60 fps | 100% |
| 50% | 50,000 | 28.82 | 62.01 | 35 fps | 173% |
| 100% | 100,000 | 55.13 | 127.5 | 18 fps | 331% |

1–10% 区间是线性的（约 0.55 ms / 千活跃体），60 Hz 的真实上限落在 **25% 活跃 = 2.5 万体同时动**；
玩家只扰动一小片（1%）时 4.2 ms，是 60 Hz 预算的四分之一。

- **warm start 值 2.8–3.5 ms 的 solve**：`--awake-rotate`（每帧换一片 = 全冷启动）在 1/5/10% 档是
  6.98 / 10.35 / 12.59 ms，固定同一片是 4.22 / 7.32 / 9.12 —— 那 40% 的差就是每帧重解约束缓存的成本。
  轮转不是真实行为，只用来证明这件事。
- 100k 全醒的 55 ms 仍是访存带宽界（见上），但它只在你人为把整个世界同时弄醒时才成立。

## 4. Lean 模型


目录：`crates/vxl-phys-sim/lean/`。本地 Lean 4.37.1，零外部库，直接：

```bash
export PATH="$HOME/.elan/bin:$PATH"
cd crates/vxl-phys-sim/lean
lake build
```

已验证：

- `Clock.time_advance`：`(advance c).time = c.time + c.dt`；
- `Clock.tick_lt_advance`：推进后 tick 严格增大；
- `step_vel` / `step_pos`：固定步半隐式欧拉的一步递推；
- `step_deterministic`：同样输入给同样输出；
- `umToMm_mmToUm`：整数微米/毫米往返恒等。

未验证：完整 3D 旋转、接触流形、摩擦锥、CCD、跨平台浮点误差。这些仍由
BSHSQ 的 Rust 契约测试与金样负责；Lean 模型只锚定离散时钟、一步积分和单位桥。

## 5. 当前边界

- 场景目前只覆盖静态/动态/运动学体；关节、流体、软体、体素提供者尚未进 `Scene`。
- 运行时只支持“构造时一次性映射”；构造后新增体请直接走 `Runtime::world_mut()`。
- 没有把 `vxl-phys-sim` 接进 `vxl-phys-cli`；目前只有 runtime 内的 `sim_bench`
  基准示例，尚无正式关卡演示。
- 叙事接入目前是“闸”不是“时钟”：`step()` 不会自动 `advance_story`，
  剧情节点由上层（玩家选择/触发器）推进；`vxl-story` 也没有存档字节格式。
