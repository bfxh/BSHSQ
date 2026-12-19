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

## 2. 分层结构

```
StoryGraph        声明式图：节点 / 边 / 前置。结构缺陷在构建期拒绝。
   ↓
StoryState        状态机：只能沿声明边、只能进前置全完成的节点、门禁只认 pass。
   ↓
load              读档门：重建 → 强制审计 → 放行。歪档拿不到 StoryRunner。
   ↓
StoryRunner       运行时门面：拒绝写日志（不 panic）、检查点回滚、补演清单。
   ↓
Lean (VxlStory)   同一模型的定理：闭包保持 / 单调 / 不跳步 / 终态吸收 / 读档门。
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

Lean 文件：`Tri.lean` / `Guard.lean` / `Story.lean` / `Repair.lean` / `Reach.lean` / `Audit.lean` /
`Runtime.lean` / `Rewind.lean` / `Recover.lean` / `Heal.lean` / `WorldGate.lean`，`lake build` 零警告、
**零 `sorry`**（26 jobs）。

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
| `closed_iff_all_done` | 闭包 ⇔ 每个已完成节点前置齐 | `audit` 的 `MissingRequires` |
| `accepted_cur_done` | 推进后当前节点必已完成 | `StoryState::advance` 置 `done[to]` |
| `accepted_keeps_breaks` | 审计通过后推进仍通过 | `load` 放行后的 `advance` |
| `chain_keeps_breaks` | 任意长度推进链仍通过 | 同上（多帧连跑） |
| `initial_breaks` | 起点无前置时初始档过审 | `StoryRunner::new` |
| `gated_keeps_breaks` | 过了闸的 tick 不让世界变脏 | `Runtime::step_gated` 的健康分支 |
| `gated_from_damaged_stays` | 审计破损时闸只能原地不动 | `step_gated` 返回 `StoryDamaged`、不调 `step` |
| `gated_chain_from_damaged_stays` | 破损之后任意长链都停在原地 | 歪档连一帧都跑不起来 |
| `checkpointed_sound` | 自动留底的每一份都过审 | `StoryRunner::advance` 前自动 `checkpoint` |
| `restore_keeps_breaks` | 回滚到健康快照后仍健康 | `StoryRunner::rollback` |
| `rewind_syncs_frame` | 成功回滚后世界帧号 = 配对里记的那一帧 | `Runtime::rewind` 写回 `world.tick` + `clock.set_tick` |
| `rewind_shrinks` | 回滚一次账本恰好少一份 | `Runtime::rewind` 同步收窄 `saves` |
| `rewind_some_of_nonempty` | 有配对就一定退得动 | `rewind` 先查配对再动状态 |
| `rewind_none_of_empty` | 没配对就只能返回空（两边都不动） | `RuntimeError::NoSavePoint` 先查后动 |
| `base_rewind_uses_loaded_frame` | **v2 档**读档后能退一步，退的正是读档那一帧 | `decode_save` 遇无历史段 |
| `base_rewind_then_empty` | v2 档退一步就空，再退只能拒绝 | 同上（v2 无历史段） |
| `restored_rewind_of_nonempty` | **v3 档**只要历史段非空就退得动 | `install` 把 `hist` 重放成 `saves` |
| `chain_reach` | 被接受的推进链只能落在可达节点上 | `StoryGraph::reachable` 与 `advance` 同图 |
| `reach_take_edge` | 可达且非原地 ⇒ 第一条边走得到 | `route` 交回的路径非空 |
| `reach_trans` | 可达可传递，补演能分段接力 | `salvage` 每轮重算 `route` |
| `unreachable_blocks_chain` | 不可达 ⇒ 任何长度的补演都到不了 | `needs_rollback` 的 BFS 判据 |
| `needs_rollback_rules_out_salvage` | 判“要回滚”时目标里必有一个补不到 | `needs_rollback` 为真 ⇒ `salvage` 必返 `Err`（非保守，是必要） |
| `firstHealthy_spec` | 胜出的是“健康且前面全坏”的那一格 | `restore_newest_healthy` 的挑槽顺序 |
| `firstHealthy_none` | 交不出格时每个槽都坏 | 全坏 ⇒ 返回错误且世界不动 |
| `all_false_none` | 全坏就一定交不出格（不随便给一格） | 同上（反方向） |
| `rolls_healthy` | 回滚的落点必然过审 | `rewind` 只落到检查点上 |
| `heal_healthy` | 自愈交出的状态必然过审 | `step_recovering` 的循环条件（破损就继续退） |
| `heal_stuck_without_roll` | 没得退就只能原地不动 | 无检查点/无配对 ⇒ 报错且世界不动 |
| `gated_closed_stays` / `gated_never_moves_when_closed` | 世界条件不成立时这一步交不出新帧（时间一格不走） | `step_gated` 返回 `WorldBroken`、不调 `step` |
| `gated_open_advances` | 条件成立才正常推进一帧 | `step_gated` 的健康分支 |
| `recover_sound` | 自愈只会在条件成立时吐出帧 | `step_recovering` 的循环条件含世界审计 |
| `recover_zero_broken` | 燃料为 0 且当前就坏 ⇒ 交不出结果 | 退无可退 ⇒ 报错、世界与时钟不动 |

## 6. 纠错机制（引擎侧，不是剧情侧）

- **拒绝而非崩溃**：`advance` 返回 `Violation`，状态与 epoch 不变；`StoryRunner`
  把拒绝写入 `LogEntry::Rejected`，长局日志上限 4096 条，溢出计数在 `dropped()`。
- **挂起而非放行**：门禁 `pending` 返回 `GuardPending`，这一帧不推进；
  调用方可以选择等观测、或把 `pending` 收敛成 `pass`/`deny`。
- **补演清单**：`repair::plan(graph, state, target)` 按拓扑序返回“还差哪些节点”，
  由上层按自己的演出方式补，不替玩家通关。
- **检查点回滚（自动留底）**：`advance` **每次被接受就自动存一份**（`cur`/`done`/`flags`/`epoch`），
  最多 16 份、超出丢最旧；被拒绝的推进状态没变、不占坑。所以“误选、跳拍、发现剧情不对”
  随时能 `rollback()` 回上一个剧情节点 —— 试错机制不靠调用方记得打点。`checkpoint()`
  保留给“非剧情变更前手动留底”。回滚也写日志（`LogEntry::Rolled`）。
- **读档强制审计**：读档只走 `load`，它在交出运行时之前审计一次；`from_parts` 仍公开，
  但只校验形状，且 `StoryRunner::with_state` 已收成 crate 内 —— 外面拼不出“带病运行时”。详见 §7。
- **运行中自愈**：`Runtime::step_recovering` —— 叙事被判破损时，先退回最近的**健康**检查点
  （剧情与物理一起退，`rewind` 的配对规矩照旧），退到审计全绿再推进这一帧，
  返回 `Tick { rewound, at }` 让上层如实提示“退回了哪一段”。退不动就按原地冻结报错，
  世界与时钟一格不动 —— 宁可冻住，也不假装修好。`step_gated` 仍是“不自动退”的严格口径，
  两条路并存：要绝对确定性（回放、基准）走 `step_gated`，要玩家不卡死走 `step_recovering`。
- **事实不可撤销**：`set_flag` 允许 `deny/pending → pass`，但 `pass` 之后不能改回，
  防止“已经发生的事被重写”。
- **闸的成本（实测，`examples/gate_cost.rs`）**：`step_gated` 每帧全量审计、故意不缓存，
  链式图 16 / 256 / 4096 拍各 2000 次（release）：0.008 / 0.134 / 0.959 µs 一次，
  4096 拍也只占 60 Hz 一帧的 0.0058%。所以“为了性能加缓存”没有收益，
  反而会引入“缓存的健康”这种可能过期的判断 —— 这一项按天花板定死：**不缓存**。

### 6.1 世界不变量闸：故事不许跳过物理

叙事层只看得见 DAG，看不见物理世界；两边脱钩就会出现「剧情到终章、玩家还在墙外」
的跳档。引擎侧的第三个连接点（第一是 `bind_beat_body`，第二是回滚检查点）是
**节点 → 世界谓词**：`WorldGuardExt::guard_beat(beat, reqs)`（`Runtime` 实现，
用扩展 trait 收口：`Runtime` 的方法数已到紧界，再加就成上帝对象债务）。

谓词只有三种，全部只读世界、不改世界：

| 谓词 | 含义 | 典型用途 |
|---|---|---|
| `WorldReq::InBox { body, min, max }` | 体心在轴对齐盒内（含边界） | 「人必须走进这间屋子」 |
| `WorldReq::SpeedBelow { body, max }` | 线速度模长不超过上限 | 「到这儿得停下来」 |
| `WorldReq::AboveY { body, min }` | 体心高度不低于下限 | 「不许掉下去」 |

三条判定口径：

1. **进节点先验目标**：`advance_story(edge)` 在叙事层动手**之前**查目标节点的条件，
   不成立返回 `RuntimeError::WorldRejected(WorldBreak)` —— 剧情日志、epoch、时钟、
   存档点一个都不动；修好物理条件后可以原样重试同一条边。
2. **每拍验当前**：`step_gated` 在 `step()` 之前查当前节点，有一条不成立就返回
   `WorldBroken(n)`，一帧不推进（与叙事破损同一条「不烧时间」的口径）。
3. **自愈一起退**：`step_recovering` 的循环条件是「叙事破损 **或** 世界破损」，
   退到上一个健康检查点再继续演；退无可退就报错、世界与时钟原地不动。

**未知 ≠ 放行**：体号越界（场景里没有这个体）判破损，不是“没条件”。
规则是**规则不是状态**：不进存档、不随回滚变化；因为进节点时验过，退回的那一格
必然仍然满足 —— 这条闭环让 `step_recovering` 不会退进另一个坏格。

回归门 `tests/world_guard.rs` 4 条：进节点被拒且三者不动（修好后可重试）、
被破坏后 `step_gated` 不烧时间、`step_recovering` 退回上一节点并继续演、
三种谓词都真的在判且越界体号算破损。探针：把 `WorldReq::holds` 改成恒 `true`
⇒ 4 条全红；恢复后全绿。

## 7. 读档门：歪档连一帧都跑不起来

读档只有一个入口：

```rust
vxl_story::load(graph, cur, done, flags, epoch) -> Result<StoryRunner, LoadError>
```

执行顺序是固定的，调用方没有“跳过审计”的开关：

1. **形状**：`done.len()` 必须等于图的节点数，否则 `LoadError::Shape(StateShape)`，
   连审计都不做（长度对不上意味着存档来自另一张图或已被截断）。
2. **重建**：`StoryState::from_parts` 只做形状校验，不判闭包。
3. **审计**：`audit` 查“起点没完成 / 当前节点没记账 / 已完成节点缺前置”。
4. **放行**：审计为空才产出 `StoryRunner`；非空则返回 `LoadError::Damaged(Damaged)`。

`Damaged` **没有** `advance`、没有 `set_flag`，只有一个只读状态和破损清单 ——
这是用类型堵掉“带病继续跑”，不是靠调用方自觉。

补演 `Damaged::salvage()` 的规矩：

- 按 `plan()` 的拓扑序（`repair::plan_targets` 合并多目标、去重）挑目标；
- 用忽略门禁的最短边路（BFS）回答“走不走得到”，**走不走得通由 `advance` 判**——
  门禁 `pending`/`deny` 照样拒，补演不替玩家通关；
- 每轮必须让 `done_count` 变大，否则收手（`fuel = beat_count + 1` 兜底）；
- 补不动就 `rollback` 回读入快照并原样返回 `Damaged`，**状态一个字节不改**；
- 补到审计全绿才经同一个 `finish` 出口交出运行时 —— 放行点只有一处。

`Damaged::needs_rollback()` 判的是**能不能补，不是破损叫什么名字**：`RootNotDone` /
`CurrentNotDone` 属于“记错了”，直接判回滚；全是 `MissingRequires` 时还要用 BFS 确认
**从当前节点真能走到每个补演目标** —— 抹掉一个已在 `cur` 之前的节点就是“清单非空但路不存在”，
同样判回滚。`plan()` 只用来展示“缺什么”，不代表“补得回来”。

这条判据在 Lean 里锚成 `VxlStory/Reach.lean`：`Reach` 是“沿声明边可达”的归纳关系，
`chain_reach` 说任何被接受的推进链只能落在可达节点上，`unreachable_blocks_chain` 说
不可达的目标**任何长度**的补演都到不了。所以 BFS 判“要回滚”不是保守估计，是必要的 ——
反过来说，`needs_rollback()` 多认一条边就等于让补演在到不了的目标上原地打转，
少认一条边就等于把好档误判成歪档。这两侧都由 `StoryGraph::reachable` 单独承担，
它在 `tests/load_gate.rs` 里被一份独立的栈式搜索在 256 张随机图（含环）上逐对证伪过。

### 7.1 字节格式：`save::encode` / `save::decode`

落盘不再由上层自己定。`save` 给了一个定长小端格式（`MAGIC "VXLS"`、`VERSION 1`），
图与状态一起写、一起读；**`decode` 的最后一步永远是 `load_gate::load`** —— “读档必审计”
在字节这一层同样成立：形状坏给 `SaveError::Load(Shape)`，审出破损给
`SaveError::Load(Damaged)`，后者照样拿不到 `StoryRunner`。

- 头部：`magic 4 | version u16（=2） | flags_len u32 | beat_count u32 | edge_count u32 | root u32 | cur u32 | epoch u64 | cps_len u32`（38 字节，`done` 位图从第 38 字节起）；
- 状态：`done` 位图 `ceil(beat_count/8)` + 每标志一字节（`0 Blocked / 1 Pending / 2 Open`）；
- **检查点栈**：`cps_len ≤ MAX_CHECKPOINTS(16)`，每份 `cur u32 | epoch u64 | done 位图 | 标志字节` —— **读档后回滚深度不归零**，`rollback()`/`rollback_to()` 照常可用；
- 图：逐节点 `name u16+utf8 | kind u8 | requires u16+u32×n`；逐边 `from/to u32 | all u16+prim×n | any u16+(group u16+prim×n)×n`；`prim` = `tag u8 + (flag u16 | beat u32)`；
- 头部里的 `root` 与重建出的图比对，不一致按 `Corrupt` 拒（防“图换了、档还对”）。

回归门 `tests/save_bytes.rs`：干净档逐位还原且**读回后还能继续推进**；**读档后回滚深度仍在**
（退一格、再退一格回到起点）；截断 → `Short`、改魔数 → `Magic`、改版本 → `Version`；
**抹掉起点 done 位 → 产不出运行时**（`Damaged` + `needs_rollback`）；抹掉已过节点的位 →
补演无路，`salvage` 必须原样退回、状态一个字节不改。

### 7.2 叙事 × 物理配对回滚：`Runtime::rewind` / `rewind_to`

**只退剧情不退物理，是比不让退更糟的状态**：剧情说“门还没开”，门内的体却已经被推到门后了。
所以运行时给每次**被接受的** `advance_story` 配一份物理存档点（`SavePoint`：全体的
`position/rotation/linvel/angvel/awake/sleep_timer` + `world.tick` + 剧情 `epoch/cur`）：
推进前留底、被拒丢弃，栈深与检查点同为 16。`attach_story` 先留一份基点，保证“退到第一格”也退得动。

- `rewind()` 退一格、`rewind_to(beat)` 一步退回指定节点，**剧情与物理一起退**；
- 恢复语义是**配对存档点**：世界回到“剧情仍停在该节点”的那一帧，不是“退 N 帧”（后者要每帧存全量，
  10 万体约 12 MB/帧）；
- 先查配对再动状态：找不到配对的存档点返回 `NoSavePoint`，剧情**一个字节都没退**（两边绝不单边动）；
- 写回是“位置 + 姿态 + 双速度 + 睡眠标志 + 睡眠计时”，角速度走 `set_angvel_raw`（**不唤醒**）——
  回滚要把“睡着”也一起恢复，不能借道会 `wake` 的 `set_angvel`；顺带清 `force/torque`，避免旧冲量跨帧。

**第二个坑在 warm-start**：求解器的接触冲量表是跨帧保留的。回滚只把体搬回旧位置、不清这张表，
下一帧就会拿**未来那条时间线**的冲量去推现在的世界 —— 位置对得上，轨迹对不上（`tests/replay_determinism.rs`
的“回滚后重演”用例就是在这里红的：第 14 个字开始分叉）。修法是把检查点定成**冷接触边界**：
`World::invalidate_warm_start()` 使 warm 表**懒惰代际失效**（求解器 epoch +1，旧槽等价冷启动；
40 万条槽表/索引保留供下一拍原位回写，不再重建），`advance_story` 成功推进后调用一次（原时间线从冷态继续），
`apply_parts`（回滚/读档）也调用一次（重演也从冷态开始）—— 两边起点相同，重演才逐位落回同一点。
代价是推进节点那一帧少一次 warm 命中，剧情推进是低频操作，可忽略。

**最大的坑在宽相**：`BvhBroadPhase` 的 AABB 是增量维护的（睡眠体与静态体沿用上帧值，注释里明写
“绝不 clear”），`detect_sleep_flip` 只清 `cache_fat`。恢复把体搬回旧位置后，睡着的体在增量分支里
被 `continue` 跳过 ⇒ 树里的叶子停在旧位置 ⇒ **贴地的盒子在树里查不到**，后续任何窄相都拿不到它。
所以 `BroadPhase` 新增默认空方法 `invalidate()`，`BvhBroadPhase` 实现为清 `leaves`（下次
`leaves.len() != n` ⇒ `full = true` ⇒ AABB 全算 + 树重建），由 `World::invalidate_broadphase()`
暴露给运行时，恢复路径必调。代价是一次全量重建（10 万体 ≈16 ms），回滚是低频操作，可以接受。

回归门 `tests/story_rewind.rs`（6 条）：回滚后**位置与双速度逐位相等、世界与时钟同 tick**；
`rewind_to` 回到指定节点那一帧；空检查点栈回滚被拒且状态不动；接入即有 1 个基点、被拒推进不占坑；
跨世界恢复判 `SaveShape`；以及**宽相重建**——把睡着的盒子搬到 20 m 高空（叶子跟着上去）再恢复回贴地，
`query_aabb` 必须在贴地处查到它（去掉 `invalidate` 这条门立刻红，实测命中只剩地面 `[0]`）。

### 7.3 整份运行时存档：`VXLR`（`Runtime::encode_save` / `decode_save`）

`VXLS` 只写剧情，读回来「剧情能退、物理退不动」。`VXLR` 在它外面套一层，把**当前世界**也写进去：

```text
magic "VXLR" 4 | version u16 (=5) | world_tick u64 | body_count u32 | story_len u32 | sum u64
story  story_len × u8            （内含 VXLS v2，解码末步强制审计）
bodies body_count × 57           （pos 12 | rot 16 | linvel 12 | angvel 12 | awake 1 | sleep 4）
hist   history_count u32         （v3 起；v2 视为 0）
       × [ epoch 8 | tick 8 | beat 4 | body_count 4 | bodies 57×n ]
guard  guard_count u32           （v4 起；v2/v3 视为 0）
       × [ beat 4 | digest 8 ]   （digest = 规则规范编码的 FNV-1a 64）
```

- **歪世界不写档**：`save_to` / `save_to_with` / `push_autosave` 在编码之前先审当前节点，
  不成立 ⇒ `WorldBroken(n)`，不落盘、不占代次、环一个字节不动。写一份注定被读档门跳过的档
  不是无害的：它会占掉槽位，把最老的好档挤掉，连续歪几帧就能让玩家一个能读的档都不剩。
  要诊断/造现场请用 `encode_save`（纯函数，不做这道检查）或 `ring_mut().push(...)`。
- **读档必审计**：`story` 段走 `vxl_story::decode`，破损档拿不到运行时，世界一个字节不动；
- **先校验后落笔**：校验和、长度账、解码、体数比对全在写世界之前做完 —— 坏字节不留半个状态；
- **内容校验和**（v2 新增；v5 换 XXH3-64）：`sum` 覆盖**除它自己以外的整个头部 + 全部载荷**。
  v2–v4 旧档按 FNV-1a 64 校验，v5 起用 XXH3-64（多 MB 载荷宽并行哈希）。
  只做结构校验是不够的 —— 位翻转只要不破坏结构（比如某个 `pos.x` 的最低位、帧号）就会静默通过，
  世界从错误状态开始跑，这正是「歪档跑起来」。它防的是意外位翻转、半截写入与拼接，不是密码学对手。
  历史段也在载荷里，所以历史被改一样被抓。
- 有意改档必须重新封口（`seal_save`）；不封口的改动一律按篡改拒（`Checksum`）；
- 写回与回滚共用 `rewind::apply_parts`：睡眠标志、`_raw` 角速度、清力、宽相重建的口径只有一份；
- **回滚历史一起落盘**（v3 新增）：尾部按「旧 → 新」带最多 `SAVE_HISTORY`（3）份存档点
  （epoch + 帧号 + 全体状态）。读档后 `saves` = 这 3 份 + 当前帧基点 ⇒ `rewind()` 照常能连退三格，
  每一格的剧情与世界都对得上。与当前 epoch 相同的那份不写（它就是当前状态本身）。
  代价是每份整份世界（10 万体约 5.5 MB），所以默认只带 3 份、不压缩 —— 要更深的回退是
  容量取舍，不是正确性取舍。大世界可以用 `encode_save_with(depth)` / `save_to_with(dir, depth)`
  把深度调到 0～`MAX_SAVES`：0 就是老 v2 口径（只有基点、退不动），读档侧不需要知道写了多深，
  档里几份就恢复几份。补演过的档不带历史：补演改写了叙事账本，旧的物理配对与
  新 epoch 对不上，硬接回去只会让 `rewind` 退到“剧情与物理错位”的状态。
- v2 档没有历史段：读回来只有一份基点，`rewind()` 明确拒绝（`NoSavePoint`），不会只退剧情。
- **规则清单一起落盘**（v4 新增）：`guard` 段记下写档时挂了规则的每个节点及其规则指纹
  （`digest` 覆盖 beat、条数与每条 tag/体号/6 个 f32 的位模式，按 beat 升序、字节序固定）。
  读档时 `install` 在落笔**之前**核对：档里某节点当前没登记 → `GuardMissing(beat)`；
  登记了但指纹不同 → `GuardChanged(beat)`。世界与叙事一个字节不动。
  这堵的是静默失效 —— 读档方忘了重新登记，闸等于没挂，歪世界会被放进来。
  反向不拦：**多登记**规则不算错；档里没记录的节点没有“当时那份规则”可比。
  但“不拦登记”不等于“不验世界”：落笔前还会用**当前**规则审一遍当前节点的存档体状态，
  新加的规则在旧档里不成立 ⇒ `WorldBroken(n)`，读档直接拒绝，世界与叙事都不动。
  否则会出现更隐蔽的死角：读档成功、下一帧 `step_gated` 立刻判 `WorldBroken`，
  玩家读得进、动不了，而且此时已经退不回更旧的档。
  回滚历史同理：新规则比旧帧更严时，那几帧退回去也只会冻结，装载时不进栈（只减深度，不影响读档）。
  规则本身仍不进存档（它描述这张图要求什么物理状态），进档的只是“当时挂的是哪一套”的指纹。

**存档成本（实测）** `examples/save_cost.rs`，release，24 次取 p50（本机 100 万体基准同机）：

| 体数 | 深度 0 字节 | 编码 | 解码 | 深度 3 字节 | 编码 | 解码 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1k | 57.5 KB | 0.05 ms | 0.06 ms | 229 KB | 0.24 ms | 0.23 ms |
| 10k | 570 KB | 0.45 ms | 0.64 ms | 2.28 MB | 2.4 ms | 2.7 ms |
| 100k | 5.7 MB | 5.9 ms | 10.0 ms | 22.8 MB | 25–28 ms | 27–35 ms |

（100k/深度 3 这一档抖动明显，同一份二进制连跑三次能差 8 ms 以上 —— 22.8 MB 的工作集已经压到
内存带宽上，报数请按区间看，别按单次。）

结论口径：**1 万体以内可以每帧同线程存**（2.4 ms，60 Hz 的 14%）；10 万体要挪出帧循环
（25 ms 以上会掉一两帧）。这里没有偷偷降深度 —— 想省就显式 `encode_save_with(0..)`，
读档侧照样自解释。编码侧做过一次实测优化：每条体记录先拼 57 字节数组再整段追加
（原先是 15 次 `extend`，10 万体折 600 万次容量检查），100k/深度 3 从 37 ms 降到 25 ms；
解码侧的游标读取也改成一次取 57 字节（少 600 万次边界检查），但收益被校验和与拷贝盖住，
读数基本不变 —— 如实记在这里，不把“改了”算成“快了”。

回归门 `tests/runtime_save.rs`（10 条）+ `tests/save_history.rs`（4 条）：往返后位置/速度逐位相等
+ 帧号/时钟/节点/epoch 全对齐、`saves` 带回历史（3 份配对）；魔数/版本/截断三种拒法且世界不动；
抹掉 `VXLS` 起点位再封口 → `Story(_)` 且世界不动；跨场景体数不符 → `Shape` 且世界不动；
没接叙事层 → `NoStory`；读档后 v3 能退一格、v2（切掉历史段重封口）被拒；
**穷举单比特翻转**（每个字节每一位各翻一次）无一被接受；未封口的改动拒、封口后放行；
读档后连退三格剧情与世界逐格对齐、历史封顶在 3 份后仍能退 3 格、
`depth=0` 只带基点（退即拒、状态不动）、`depth=1` 正好退一格。

### 7.4 存档环：坏档不等于进度全丢

一份档坏了不该逼玩家从头来。`SaveRing`（`push_autosave` / `restore_newest_healthy`）留 3 个槽，
写入按环形推进（最旧的被覆盖），读档**从新往旧**试，第一个通过校验、审计与**世界条件**的胜出：

- **只读不写**：挑槽阶段不碰世界；全坏就返回最后一次错误，世界停在读档前那一帧
  （试读可能已经改过世界，所以函数开头先留一份原始字节，全坏时解回来）；
- **只跳坏档**：被跳过的槽一定解不开（校验/结构/审计之一），不是“随机挑一个能开的”；
- **歪世界不写档**：`push_autosave` 写之前先审当前节点，不成立就拒写（`WorldBroken`），
  环份数不变；否则坏档会顶掉好档，读的时候再跳过它，等于用坏档换好档；
- **歪世界也算坏档**：字节与剧情都过、但读回来当前节点的世界不变量不成立
  （`WorldBroken`，含“新加的规则在旧档里不成立”）⇒ 继续往旧试。否则会捡回一份“看起来好”的档，下一帧就被
  `step_gated` 拒跑，玩家卡死在里面；
- **退到最近的好档**：宁可退一格，也不退十格 —— 除非那几格真的都坏了；
- **节流（`Autosave`）**：每帧调一次，距上次写档（**环写成功即算**）满 `every` 帧才试。
  到期但世界歪 ⇒ 跳过且不记账（`Ok(None)`），同一帧修好后立刻补写，不用再等一个间隔；
  只有环写成功才推进 `last`。两个入口：`tick` 只写内存环；`tick_disk(&mut rt, &dir)`
  **同一节拍同时写环与盘**（一份字节：先原子 `commit`，无论成败都把这一帧推进环）。
  盘写失败**不丢帧**：环照常前进、节拍照常记账，错误以 `FileError::Store` 上抛，
  调用方可降级继续，下一个节拍再试盘；成功后环与盘逐位相同。
  真实一局用 `tick_disk` —— 环是回退深度，盘才是进程退出后还在的那份。
  历史深度可配：`tick_disk_with(rt, dir, depth)`，`depth = 0` 只写当前帧（读回来退不动、
  进度还在），十万体每多一份历史约 +5.5 MB / 25 ms，按帧预算取舍。
  节拍可自适应：`Autosave::adaptive(50)` 按**实测写档耗时**拉长间隔，目标是写档均值
  不超过每帧预算的千分之 `per_mille`（`50` = 5%），上限 600 帧；耗时涨立即涨，
  降每次只减 1 帧，避免一次快盘就打回每帧写。`last_cost()` 给出最近一次实测耗时，
  从捕获前起算（含主线程体表拷贝）到编码 + 落盘完成 —— 漏掉捕获会把帧预算低估。
  首次写档是一次完整编码 + 落盘，没法摊到多帧（十万体约 25 ms）：大世界用
  `defer_first(tick)` 把它放到加载界面之后，默认 0（立即）。推迟期内 `due()` 恒假。
  首份盘档还可用 `light_first()` 只写当前帧（`depth = 0`）：十万体从 ≈22.8 MB / 25 ms
  降到 ≈5.7 MB / 6 ms；代价是这份首档读回来退不动，下一份盘档恢复完整历史。
  它只在**空目录且本进程还没成功写过盘**时生效：已有档的目录（重启/读档后）不写浅档，
  回滚清 `last` 后的补写也仍带完整历史。
  CLI `story` 已按这条口径跑：每 2 帧环 + 盘，跑完丢开运行时、用新运行时 `load_newest`
  读回最新一代，输出“重启恢复：gen / tick / 节点 / y”。
  后台写档（`tick_disk_async`）：主线程只把当前状态冻结成 `SaveImage`（体表一次分配，
  十万体 ≈5.7 MB 拷贝），编码与 `commit` 在 worker 线程里做；`poll_disk` 每帧领结果，
  `flush_disk` 在退出前等完最后一份。同一时间只允许一份在飞 —— 上一份没完成又到期，
  本拍直接跳过（`busy()` 可查），不排队堆积、不让帧循环等磁盘。
  盘失败同样由 `poll_disk` 以 `FileError::Store` 返回，字节仍进环、节拍照走。
  捕获后剧情回滚（当前 epoch 变小、重走到同一 epoch 但剧情指纹变了，或捕获时记下的
  回滚序号已落后）⇒ 这份档作废：字节不进环、返回 `DiskDone::Stale`；同时扫一遍盘上代次，
  把剧情 epoch 大于当前、或同 epoch 但指纹不同的档（回滚点之后的全部“未来”）就地
  `quarantine`；同时把 `last`/`last_epoch`/`last_seq` 清空 —— 回滚后 tick 会变小，
  留着旧 `last` 会把补写压到旧 tick 追上来，这期间盘上可能一份都没有；清空后下一拍
  立刻补写回滚后的当前状态，否则重启会把玩家退回回滚前。
  没有在飞档的外部回滚（`Runtime::rewind`、剧情分支）由 `tick*` 入口兜住：记住上一份
  成功档的剧情 epoch 与 `Runtime::rollback_seq`，当前 epoch 更小**或序号前进**就同样清
  `last` 并清扫未来代次 —— 回滚后又在下一拍之前重走回同一 epoch 时 epoch 相同，
  只有序号能证明回滚发生过（Lean：`replay_same_epoch_still_rewound` /
  `not_rewound_iff`，与 `invalidate_if_rewound` 两条判据一一对应）。
  回滚时若还有在飞档，先 `flush_disk` 把它收回来（丢弃/隔离）再清扫；否则清理完
  worker 又 commit 一份回滚前的档，盘上会重新出现未来代次。
  **回滚屏障（崩溃窗口）**：`Runtime::rewind*` 在**动状态之前**、如果已由自动存档入口
  绑定目录，会同步写 `rollback.bar`：`VXLB | version(2) | epoch | max_gen | seq | FNV-1a`
  （38B，原子 rename）。`max_gen` 是回滚发生时盘上出现过的最大代次；`seq` 是回滚序号。
  `SaveDir` 的克隆共享本地互斥量，独立 opener / 另一个进程则在门内再拿目录里
  `commit.lock` 的 OS 独占文件锁（句柄关闭即释放，崩了由内核放）：`mark_rollback` 与提交
  （`commit`/`commit_seq`）串行执行 —— 屏障之后的第一次提交必然拿到 `max_gen + 1`
  或更大的代次（Lean：`serial_commit_gen_lt` / `serial_commits_distinct`：同门串行的
  提交代次严格递增、不会撞号），
  不再用“预留一代”去赌在飞窗口（预留会让回滚后推进到更高 epoch 的第一份新档
  被当成未来档跳过）。后台 worker 提交走 `commit_seq(字节, 捕获时的 seq)`：
  “核屏障 + 发号 + rename”在同一把门内，捕获之后发生过回滚（屏障 `seq` 更大）⇒
  `StoreError::RolledBack`，一个字节不写，`finish` 按 `Stale` 收尾并清扫未来代次；
  否则拿到的新代次必然越过 `max_gen`。`load_newest`/`load(gen)` 遇到
  `gen <= max_gen && epoch > 屏障 epoch` 的档直接按 `FutureEpoch` 跳过：它是回滚前
  写下的“未来”。回滚后新写的档不论落在哪个 epoch（回滚后又推进了一格也一样）
  代次都大于 `max_gen`，照常接受。重启后 `bind_save_dir` 从屏障恢复 `seq`，
  新会话不会被误判为落后。这样即使进程在下一帧补写之前崩掉，重启也不会
  把回滚前的档读回来。屏障写失败**不是 best-effort**：`rewind*` 返回
  `RuntimeError::RollbackBarrier`，剧情与物理存档点一个字节不动，宁可这次回滚失败，
  也不留下“崩后会读回未来档”的窗口。屏障文件存在但长度、魔数、版本或 FNV 不完整时
  返回 `StoreError::BarrierCorrupt`；`load*` 直接拒绝，`commit`/`commit_seq` 也在门内
  先核屏障、fail-closed 拒绝提交（一个字节不写），后台 worker 不 commit。坏屏障
  绝不当作“没有屏障”——那等于把未来档重新放回候选集。恢复是显式的：
  `SaveDir::quarantine_barrier()` 把解不开的 `rollback.bar` 改名成 `rollback.bar.bad[.n]`
  留证并返回是否真的隔离（无屏障/好屏障返回 `Ok(false)`，I/O 错照常上抛）；之后目录回到
  “没有屏障”，读档按普通规则挑最新健康档 —— 原屏障挡住的未来档可能重新入选，这是显式
  恢复要接受的代价，所以它不自动发生在读档路径里。绑定侧不再静默：
  `Runtime::bind_save_dir` 返回 `Result<(), StoreError>`，并把
  `Runtime::save_dir_health()` 记为 `SaveDirHealth`（`Unbound` / `Ready` /
  `BarrierCorrupt` / `Unreadable`）；`tick_disk_with`/`tick_disk_async` 把坏屏障作为
  `FileError::Store` 上抛，`frame` 照常推进世界并把同一个错误挂进 `FrameReport::queue_error`。
  隔离后不必手动重绑：下一次自动存档入口（或绑定）发现健康状态不是 `Ready` 会重读屏障
  并恢复 `Ready`；已 `Ready` 的同目录绑定走零 I/O 快路径。
  清扫后的不变量在 Lean 里锚成 `VxlStory/Autosave.lean`：
  `purged_not_future`（剩下的都不晚于回滚点）与 `future_not_mem_purge`
  （未来的一定被清掉），另有 `purge_subset` 保证不会凭空造档。
  游戏帧用 `Autosave::frame(&mut rt, &dir)`：顺序钉死为 `step_recovering → poll_disk →
  tick_disk_async`，返回 `FrameReport{tick,rewound,at,polled,skipped,queued,queue_error}`；
  世界/叙事破损先在帧内退回健康检查点（`rewound` 记退了几格），**再裁决在飞档**：
  回退发生在捕获之后时，那份档属于未来代次，直接作废并清扫，不能认成最新；
  最后按回退后的状态排档。调用方不可能把 poll 排到 tick 后面，也不会漏 poll。
  环、写档闸、节流三者合起来才是“跑得动、坏帧不写、坏档可退、崩了还在”的闭环；
- 返回 `LoadReport { slot, skipped }`：上层能据此提示“最近那份坏了，已回到上一格”，
  而不是悄悄换一份档继续跑。

挑档的规格在 Lean 里锚成 `VxlStory/Recover.lean`：`HealthyAt` 把“这一格健康 + 前面全坏”
压成一条谓词（“健康”= 能解 + 审计空 + 世界成立，三种否因在 Rust 侧合成同一个布尔），
`firstHealthy_spec` 说胜出格一定满足它，`firstHealthy_none` / `all_false_none` 说全坏才交不出格。

回归门 `tests/save_ring.rs`（9 条）：空环报 `Short`；没坏档退最新且 `skipped == 0`；
最新坏 → 正好跳 1 份并退到上一格；两头坏、中间好 → 退到中间那份（少跳一格都不行）；
全坏 → 报错且世界与剧情一个字节不动；环满覆盖最旧且 `len` 不超容量；
**两份世界歪档被跳过、退到世界仍成立的那格**；**全歪报 `WorldBroken` 且世界不动**。
探针：把环里的世界检查改成恒通过 ⇒ 后两条立刻红（“应跳过 2 份世界歪档，实际 0”）。

**盘上同一口径**：`load_newest` 从新到旧挑档时也查世界条件（跳过但不隔离 ——
字节与剧情都是好的，挪走只会让以后的迁移/诊断也找不到这份现场）；
`load_from` 指定代次不降级，世界歪了就报 `WorldBroken` 并把世界放回调用前那一帧。
两条路都在试读前留一份原始字节，所以“一份都不行 ⇒ 世界一个字节不动”的承诺没变。

### 7.5 读档自愈：缺前置型歪档先补演，补不动才拒

`decode_save` 遇到歪档只会整体失败——这等于“读档失败 = 进度全丢”。可补演能力在剧情层是有的，
只是没接到读档路径上。`decode_save_repairing` 把它接上：

- 读进来是 `MissingRequires` 型歪档 ⇒ 先 `salvage()` 沿声明边补到审计全绿，补成了才落笔，
  返回 `LoadOutcome::Repaired { repaired }`，其中 `repaired` 是**真正补齐的节点**（按图序，
不是计数）—— 上层据此能提示到具体节点（“补上了：钥匙”），而不是一句“已修复”；
- 补不动（目标在 `cur` 之前、门禁不放行、破损是回退型）⇒ 原样拒绝，世界与剧情一个字节不动；
- 补演**只补叙事账本，不推进世界**：世界仍是存档那一帧；它停在“审计转绿”那一刻，
  不会替玩家把剩下的节点演完。

这条路的正确性不靠新定理，靠已有的两条：`chain_reach`（每步都在图上走边）与
`needs_rollback_rules_out_salvage`（不可达就补不回来）—— 也就是说，能补成的档一定真的补到了，
补不成的档不会被假装补成。

回归门 `tests/runtime_save.rs` 增两条：缺前置且路通 → `Repaired`、审计归零、帧号对齐、
`cur` 停在补齐处（不是被推到结局）；目标在 `cur` 之前 → 拒绝且 tick/位置/节点全不变。

### 7.6 落盘：原子写 + 按代次从新到旧

内存环只能防“档内容坏了”，防不了“写到一半断电”。落盘这一层（`SaveDir`）把同一条规矩补到磁盘：

- **代次在文件名里**：`save-<16 位十进制>.vxlr`。新旧不靠 mtime，时钟乱跳、时区变化、
  文件被复制都不会把“最新”排错；`*.tmp` 与陌生名字不参与 `entries()`，读取永远看不见半截档。
- **原子写**：写 `save-<gen>.tmp` → `sync_all` → `rename`。`rename` 在同一文件系统内是原子的，
  所以正式档**要么是旧的、要么是完整的新档**；崩在中间只留下 `*.tmp`，而它不参与读取。
- **剪枝只删更旧的**：提交后只保留最新 `slots` 份；刚提交的永远在保留集合里。
- **坏档隔离，不占坑**：读的时候把**字节被拒**的档改名成 `*.vxlr.bad`。剪枝只数正式档，
  坏档留着就会挤掉好档（最新那份坏了再存一次，最老的好档就被删了）；挪出去之后槽位只装能读的档，
  现场还留在盘上。隔离档最多留 `slots` 份，同代次再隔离加 `.1`/`.2` 后缀，绝不覆盖上一次的现场。
  体数不符（别的场景的档）**不隔离** —— 它本身是好的，挪走会让那个场景也读不到。
  世界不变量不成立（歪世界）也**不隔离** —— 字节与剧情都好，只是不满足当前规则。
- **旧版本档不当坏档**：版本号不认识（`SaveIoError::Version`）只跳过、不隔离 ——
  旧档是上一版引擎写的，不是坏档；把它挪进 `*.vxlr.bad` 等于把玩家的老进度藏起来。
  文件原样留在正式槽位，留给迁移工具。
- **旧档升级 `upgrade_save_v1`**：v1 与 v2 只差头长度（22 → 30）与校验和，体记录
  57 B/体、字段顺序一致，所以升级是**字节搬运**：抄头 → 版本号写 4 → 插 8 字节校验和
  → 接上载荷 → 追 `0u32` 历史 + `0u32` 规则清单 → 封口（v4 口径）。
  长度账不平就拒，不产出半个档。测试用“先降级再升级，结果与原档
  **逐位相同**”钉住，并验证升级后的字节能被全新运行时读回（帧号、位置对齐）。
- **单写者**：`SaveDir::lock()` 拿 `<dir>/lock` 的操作系统文件锁，拿不到就是 `StoreError::Locked`，
  不排队、不硬写。两个实例同开一个目录会互相踩 —— 各自按“最新代次 + 1”发号，谁后写谁赢，
  另一份被静默覆盖，剪枝还会互相删对方刚写的档。锁用内核文件锁而不是 pid 文件：
  进程崩了由内核在句柄关闭时释放，不会留下“上次忘了删”的死锁；drop 即放。
- **代次不回收**：`commit` 取「盘上出现过的最大代次 + 1」，隔离档与残留 `*.tmp` 都算进去。
  否则刚被隔离的号会被下一次提交复用，两份不同的档共用一个编号，剪枝和对账全乱。
- **读档降级**：`load_newest` 从新到旧试，跳过读不出/校验不符/补不动的，缺前置型就地补演（§7.5），
  返回 `FileLoad { gen, skipped, outcome }`；一份都不行就报错，世界不动。
- **按代次读**：`load_from(dir, gen)` 要哪份读哪份，不做降级 —— 指定了旧档却悄悄换成新档，
  比读失败更坏（回放、诊断、手动档都要“所见即所读”）。

边界：`rename` 的原子性、`sync_all` 的持久性都是操作系统语义，Lean 只能重述 POSIX ——
与校验和同理，这里改用行为口径：写到一半的残留不被读取、坏档被跳过、刚提交的档不被剪掉。
目录锁同理：内核文件锁的“谁先拿谁赢”不在 Lean 里，行为口径是 `tests/save_lock.rs`
——第二个写入者被拒（`Locked`）、drop 即放、崩了由内核放、持锁照常提交与读回。

回归门 `tests/save_file.rs`（18 条）：提交后读回逐位一致且代次递增；伪造 `*.tmp` 后
`entries`/`newest_gen`/`load_newest` 全都不受影响；容量 2 连提 4 份 → 只剩最新两份且旧档真的不在盘上；
最新那份截断 → 跳 1 份退到上一份；最新那份缺前置 → `Repaired` 且审计归零、帧号对齐；
空目录 → `Empty`；`load_from` 按代次读旧档/新档都不串；**`load_from` 读到坏字节也隔离**
（报 `Save`、世界不动、正式槽位腾空、现场留 `.bad`）；同一目录混进**别的场景**的档（体数不同，
换关卡后老档还留在原地）→ `load_newest` 跳过它退到自己的档，点名 `load_from` 按体数报 `Shape`
且世界一个字节不动；坏档被读到时挪成 `*.vxlr.bad` 且**不再占槽**（再存一份，正式档全是能读的，
隔离掉的号也不会被复用）；隔离现场最多 `slots` 份、同名再隔离加后缀不覆盖；旧版本号档
（`VXLR` v1 桩）只被跳过、留在正式槽位里、不进隔离。另两条：坏屏障对普通 `commit` /
`commit_seq` 同样 fail-closed（不落盘），`quarantine_barrier` 隔离后恢复可写；
4 个独立 `SaveDir::open`（不是共享门的 clone）并发各提交 16 份，代次必须正好是
`1..=64` 且每份内容不被覆盖 —— 文件锁同时覆盖跨进程。

**崩溃恢复的端到端验收** `tests/crash_recovery.rs`：会话 ① 存三份档并记下第二份的现场；
会话 ② 把最新那份截成半截、再留一个 `*.tmp`，用**全新运行时**从目录恢复 —— 必须落在第二份上
（`skipped == 1`），帧号/位置/节点/epoch 与存档那一刻逐位一致，`step_gated` 能继续跑，
`rewind` 明确拒绝（历史只有一份基点，不假装能退）。

**随机走查** `tests/property_walk.rs`：6 拍图（含一条声明过的 1→3 捷径），
确定性 xorshift 走 240 步 × 3 个种子，操作是「物理步 / 推进 / 回滚 / 定点回滚 / 存档读档」的随机混合。
每一步只认三条硬约束：成功之后审计必须为空；**被拒的操作必须原子**
（帧号、节点、存档点数、高度一格不动）；存档读进全新运行时后节点/帧号/高度/审计全对齐。
测试自带覆盖下限（推进、拒绝、回滚、读档各至少 3 次），防止随机序列退化成空跑还全绿。

**重放一致性** `tests/replay_determinism.rs`：2000 体落盒、90 帧，逐位比较位置/速度/角速度/朝向/睡眠位。
三条口径：
- 同配置跑两遍**逐位相同** —— 这是“回滚之后重演同一段”的地基，不是“看着差不多”；
- **1 线程与 4 线程也逐位相同**（并行归约顺序没有进物理）。这条在 CI 上要求并行度真的生效，
  被钳成串行会直接报错，而不是悄悄放过；
- **回滚后重演**：跑 30 帧 → 推进 → 跑 10 帧记下逐位指纹 → 回滚 → 再走同一条边 → 再跑 10 帧，
  指纹必须逐位相同。这条一开始是红的（warm-start 表带着“未来”的冲量），修法见 §7.2；
- **读档即冷启动**：同一份档读进“读档前已跑 50 帧、warm 表养厚”的运行时，与读进全新运行时，
  之后各跑 20 帧必须逐位相同。把 `apply_parts` 里那行 `invalidate_warm_start()` 临时删掉，
  这条会红在第 14 个字 —— 门是真的，不是摆设；
- **存档也是冷接触边界**：`save_to` 提交成功后清一次 warm（原时间线），读档侧由 `apply_parts` 清；
  于是“存了继续跑”与“读档后继续跑”逐位相同。把 `save_to_with` 里那行删掉同样红在第 14 个字。
  `push_autosave` 走同一条口径；`encode_save` 是纯函数（不碰求解器），读档侧仍是冷启动。
- **存档环同样**：`push_autosave` 之后继续 vs `restore_newest_healthy` 之后继续逐位相同；
  删掉 `push_autosave` 里那行会红在第 14 个字（帧号相同、轨迹不同）。

边界照旧：证的是**同一台机器、同一份二进制**；换 CPU、换编译目标（`fma`/fast-math）不承诺逐位一致，
那要靠固定构建与固定硬件池。warm 冲量不进存档，所以两侧都必须从冷态起步：`save_to` / `push_autosave`
提交成功即清 warm，`apply_parts` 读档/回滚即清 —— 于是“存档继续”与“读档继续”逐位相同（已测）。
直接把 `encode_save()` 的字节发给别的进程、却没走 `save_to` 的路径，那一侧仍是热的，不在承诺内。

## 8. 边界（没有证明的部分）

- Lean 证的是抽象模型：`Accepted` 关系、三值求值与补演判定；**不证** Rust 的内存布局、
  序列化、并发。Rust 侧由行为测试兜底。
- `repair::plan` 的递归闭包没有在 Lean 里逐步建模；Lean 只证“直接前置判定”的
  完备性（`allDone_iff`），闭包展开由 Rust 的 `walk` 负责并有测试。
- 没有接渲染、输入、对话系统。字节格式见 §7.1（`save`），但那只是编解码，
  Lean 不证序列化往返，往返由 `tests/save_bytes.rs` 行为兜底。
- **校验和不在 Lean 里**：`VXLR` 的校验和（v5 起 XXH3-64，v2–v4 为 FNV-1a 64）是字节层的事，证它等于重述算法本身；
  这里改用更强的行为口径 —— `tests/runtime_save.rs` 把存档的每个字节每一位各翻一次，
  要求全部被拒。**单比特**之外的多比特碰撞没有穷举（不是密码学哈希），
  要抗恶意篡改得换成带密钥的校验，那属于存档加密范畴，不在本层。
  v1 升级（`upgrade_save_v1`）同理：它只保证**升级之后**的档可校验；v1 本身没有校验和，
  升级无法证明“当时没坏”—— 那由长度账、`VXLS` 解码与剧情审计三道拦着。
- 与运行时的接法是**两条路**：`attach_story` 在终态/歪档时冻结运动学驱动（`step()` 本身不推剧情；
  剧情节点由上层推进）；`Runtime::step_gated()` 是游戏口径的 tick —— 每帧先审计，叙事破损就
  **一帧都不推进**，世界停在原地等补齐。纯物理口径（基准、回放、无故事模拟）走 `step()`。
- **叙事 ↔ 体号的连接点**：`Runtime::bind_beat_body(beat, sim)` 把场景体绑到剧情节点；
  一旦建了绑定表，`set_kinematic_*` 只放行**当前节点**绑定的体（`NotBoundToBeat`），
  剧情没走到那一段，玩家就推不动那个对象。不建绑定表 = 不限制（默认、向后兼容）。
- **试错有三档深度**：`advance` 自动留底 → `rollback()` 退一格 → `rollback_to(beat)` 一次
  退回指定节点（栈深 16）。找不到目标时状态一个字节不改。物理侧同深：`rewind()` / `rewind_to()`。
- **自愈只在历史范围内退**：`step_recovering` 能退多远，等于“还有几份检查点 + 配对存档点”
  （上限 16）。历史用完仍破损就报错冻结 —— 它修的是**账本错位**（跳拍、少记一拍），
  修不了“图本身坏了 / 存档缺前置”，后两条走补演（`salvage`）与读档门（§7.5）。
- **写档只认健全世界，`encode_save` 例外**：正常写档路径（`save_to` / `push_autosave`）先审当前节点，
  不成立就拒写；`encode_save` 是纯函数，不做检查，留给诊断、测试与“造坏档现场”。
- **世界不变量是规则，规则本身不进存档，指纹进**：`guard_beat` 挂的谓词由上层在装载时
  重新登记（它描述的是“这张图要求什么样的物理状态”，与存档内容无关）。v4 起档尾带一份
  规则清单（节点 + 指纹），读档时核对“这些节点还挂着写档时那份规则”，漏登记或改过就拒绝；
  它保证不了“规则本身写对了”（指纹只证同一套，不证这套合不合理），也拦不住多登记。
  谓词只读三个量
  （位置 / 线速度 / 高度），不覆盖形状、朝向、接触流形。
- **配对存档点不进 `VXLS`，进 `VXLR`**：`save::encode` 写的是剧情（含检查点栈），不写物理存档点。
  要连世界一起存，用运行时的 `VXLR`（§7.3）：v3 起尾部带最多 3 份回滚历史，所以读档后
  仍能连退三格；更深的回退要靠调大 `SAVE_HISTORY`，代价是每份整份世界（10 万体约 5.5 MB）。
- 不是物理引擎的一部分：不依赖 `vxl-phys`，也不被 `vxl-phys` 依赖；只有
  `vxl-phys-sim-runtime` 单向依赖本层。

## 9. 命令

```bash
cargo test -p vxl-story
cargo test -p vxl-phys-sim-runtime
cargo run -p vxl-story --example story_demo
cargo run -p vxl-phys-cli -- story 3

export PATH="$HOME/.elan/bin:$PATH"
cd crates/vxl-story/lean && lake build
```
