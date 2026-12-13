# 叙事不变量层：`vxl-story`

> 状态：实验层（2026-12-14 起）。零依赖、无 unsafe、入口不 panic；
> 不进物理 DAG 的依赖链，可以单独裁剪。Lean 工程在 `crates/vxl-story/lean/`。

## 1. 它解决的是什么问题

故事线出问题通常只有三种路径，且都不在“剧情写得好不好”的层面：

1. **跳步**：某条捷径/传送/存档把玩家带到 beat B，但 B 的前置 A 没做过，
   后面所有依赖 A 的对话、任务、结局判定全部错位；
2. **条件没算出来就放行**：门禁读到“未知”时被当成“通过”，等于默认跳关；
3. **状态被改坏后无法收拾**：读档、脚本、调试命令把 `completed` 写乱，
   游戏只能崩或者从头再来。

本层的回答是：**把“能不能走这一步”变成可判定的三值问题，把“走错了怎么办”
变成有日志、有检查点、有补演清单的流程**。不是加一层 if，而是把约束前置到
图构建期与状态机入口。

## 2. 四层结构

```
StoryGraph        声明式图：节点 / 边 / 前置。结构缺陷在构建期拒绝。
   ↓
StoryState        状态机：只能沿声明边、只能进前置全完成的节点、门禁只认 pass。
   ↓
StoryRunner       运行时门面：拒绝写日志（不 panic）、检查点回滚、补演清单。
   ↓
Lean (VxlStory)   同一模型的定理：闭包保持 / 单调 / 不跳步 / 终态吸收 / 确定性。
```

Rust 与 Lean 是**同一套语义的两份实现**：Rust 负责跑，Lean 负责证。
证明锚定的是抽象模型，不是 Rust 代码本身；实现与模型的偏差由 `tests/`
与本文 §5 的对照表兜底（这条口径与 `PHYSICS-INVARIANTS.md` 一致）。

## 3. 构建期就拒绝的十类结构缺陷

`StoryGraph::new` 返回 `GraphError`，任何一条命中都不进入运行时：

| 错误码 | 含义 | 为什么必须拦 |
|---|---|---|
| `Empty` | 没有节点 | 空图无法定义起点 |
| `RootCount` | 起点不是恰好一个 | 多起点 = 多套进度，存档无法对齐 |
| `RootRequires` | 起点带前置 | 起点永远不可达 |
| `RequireOutOfRange` | 前置指向不存在的节点 | 悬空引用 |
| `SelfRequire` | 自己是自己的前置 | 永远不可满足 |
| `RequireCycle` | 前置成环 | 闭包永远补不齐 |
| `EdgeOutOfRange` | 边端点越界 | 悬空边 |
| `SelfLoop` | 边自环 | 原地打转 |
| `OrphanBeat` | 非起点没有入边 | 永远到不了，等于死内容 |
| `TerminalExit` | 终态还有出边 | 终态不吸收，结局可被改写 |

## 4. 三值门禁：未知 ≠ 放行

`Tri` 与 `trit` 主库的 K3 语义同构（`crates/vxl-story/src/tri.rs`）：

| 运算 | 规则 | 叙事含义 |
|---|---|---|
| `not` | `pass → deny`，`deny → pass`，`pending → pending` | 未知取反仍未知 |
| `and` | 任一 `deny` 即 `deny`；否则任一 `pending` 即 `pending` | 有一个条件为假就不放行 |
| `or` | 任一 `pass` 即 `pass`；否则任一 `pending` 即 `pending` | 有一条路成立就成立 |
| `is_open` | **只有 `pass` 为真** | `pending`/`deny` 都不放行 |

门禁结构是两层的：`Guard { all: [Prim], any: [[Prim]] }`。
`all` 是合取组，`any` 是析取组；`any` 为空表示“不施加分支约束”。
`Prim` 支持 `flag` / `flagBlocked` / `done` / `notDone`，覆盖合取、析取与否定的常用组合。

关键性质（Lean `guard_eval_pass`）：整体为 `pass` 时，`all` 每一项都 `pass`，
且 `any` 要么为空、要么有一组全 `pass`。因此不存在“某个子条件未知但整体放行”的路径。

与 `trit` 的关系：本层**不把 trit 作为 Cargo 依赖**（跨仓 git 依赖会破坏 workspace
与 `deps_lock`），而是按 K3 真值表对齐语义，并在 `tri.rs` 的单元测试里固定表值。
两侧真值表一旦漂移，测试先红。

## 5. 定理 ↔ Rust 入口对照

Lean 文件：`Tri.lean` / `Guard.lean` / `Story.lean` / `Repair.lean`，`lake build` 零警告。

| Lean 定理 | 内容 | Rust 对应 |
|---|---|---|
| `isOpen_eq_true_iff` | 只有 `pass` 判为放行 | `Tri::is_open` |
| `and_eq_pass_iff` / `or_eq_pass_iff` | 合取/析取为真的分解 | `Tri::and` / `Tri::or` |
| `allTri_pass_mem` | 合取组整体真 ⇒ 每项真 | `guard::concat` |
| `anyTri_pass_or_empty` | 析取组整体真 ⇒ 空或无组全真 | `Guard::eval` 的 `any` 分支 |
| `guard_eval_pass` | 门禁放行的完整分解 | `Guard::eval` |
| `accepted_requires` | 推进前目标前置已满足 | `StoryState::advance` 的 `first_missing` |
| `accepted_monotone` | 已完成集合只增不减 | `done` 只置 `true` |
| `accepted_no_skip` | 推进后目标前置全在状态里 | 同上（**不跳步**） |
| `accepted_preserves_closed` | 闭包保持 | `audit` 的空结果 |
| `initial_closed` | 起点无前置时初始状态闭 | `StoryState::new` |
| `accepted_deterministic` | 同一输入唯一后继 | `advance` 无隐藏分支 |
| `accepted_epoch` | epoch 严格 +1 | `StoryState::epoch` |
| `terminal_no_step` | 终态无出边则无推进 | `Violation::TerminalNoExit` |
| `allDone_iff` / `repair_enables` / `repair_detects` | 补演判定无假阴/假阳 | `first_missing` / `repair::plan` |

## 6. 纠错机制（引擎侧，不是剧情侧）

- **拒绝而非崩溃**：`advance` 返回 `Violation`，状态与 epoch 不变；`StoryRunner`
  把拒绝写入 `LogEntry::Rejected`，长局日志上限 4096 条，溢出计数在 `dropped()`。
- **挂起而非放行**：门禁 `pending` 返回 `GuardPending`，这一帧不推进；
  调用方可以选择等观测、或把 `pending` 收敛成 `pass`/`deny`。
- **补演清单**：`repair::plan(graph, state, target)` 按拓扑序返回“还差哪些节点”，
  由上层按自己的演出方式补，不替玩家通关。
- **检查点回滚**：`StoryRunner::checkpoint` / `rollback` 保存与恢复
  `cur`、`done`、`flags`、`epoch`；最多 16 个，超出丢最旧。回滚也写日志。
- **读档审计**：`StoryState::from_parts` 只校验形状；`audit` 判定闭包破损，
  返回 `Break::MissingRequires` 等具体项。破损时先回滚，回滚不了再按 `plan` 补演。
- **事实不可撤销**：`set_flag` 允许 `deny/pending → pass`，但 `pass` 之后不能改回，
  防止“已经发生的事被重写”。

## 7. 边界（没有证明的部分）

- Lean 证的是抽象模型：`Accepted` 关系、三值求值与补演判定；**不证** Rust 的内存布局、
  序列化、并发。Rust 侧由行为测试兜底。
- `repair::plan` 的递归闭包没有在 Lean 里逐步建模；Lean 只证“直接前置判定”的
  完备性（`allDone_iff`），闭包展开由 Rust 的 `walk` 负责并有测试。
- 没有接渲染、输入、对话系统，也没有做存档格式；本层只定义“能不能走”和“走错怎么办”。
- 不是物理引擎的一部分：不依赖 `vxl-phys`，也不被 `vxl-phys` 依赖。

## 8. 命令

```bash
cargo test -p vxl-story
cargo run -p vxl-story --example story_demo

export PATH="$HOME/.elan/bin:$PATH"
cd crates/vxl-story/lean && lake build
```
