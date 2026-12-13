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

- `Runtime::new(scene)` 用 `PhysConfig { gravity, ..Default }` 建 `World`，逐条调用
  `add_static` / `add_dynamic` / `add_kinematic`。
- `Runtime::step()` 只调用 `World::step()` 并推进时钟；`debug_assert` 钉住两边 tick 一致。
- `Runtime::snapshot()` 从 `BodySet` 的 SoA 直接读位置/旋转/线速度/角速度，按场景插入序输出。
- `set_kinematic_velocity` / `set_kinematic_target` 只接受 `BodyKind::Kinematic`，非运动学体明确拒绝。

## 3. 性能边界

- **不复制物理**：宽相、窄相、顺序冲量、岛、休眠、CCD 全部在 BSHSQ 现有管线里；本层没有第二套求解器。
- **热路径不分配**：`Snapshot` 构造期按体数预分配；`snapshot()` 只复用缓冲。
- **体号 O(1)**：`SimId` 稠密，`bodies: Vec<BodyId>` 直接下标；不做每 tick 哈希查找。
- **单位在边界转换**：本层内部用 BSHSQ 的米制 `f32`；整数毫米宿主在进入 `Scene` 前转换。
  Lean 侧先证明有理数下的往返恒等，`f32` 舍入由运行时数值测试负责。

## 4. Lean 模型

目录：`crates/vxl-phys-sim/lean/`。本地 Lean 4.36，零外部库，直接：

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
- 没有把 `vxl-phys-sim` 接进 `vxl-phys-cli` 或任何现有示例；它是独立实验层。
