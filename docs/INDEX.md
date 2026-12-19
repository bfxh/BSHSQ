# 文档地图（docs/INDEX.md）

> 一句话：**查决策 → `adr/`；查「试过没用的」→ `EXPERIMENTS.md`；查「还没解决的」→ `OPEN-PROBLEMS.md`；
> 查「怎么想、怎么量」→ `KNOWLEDGE.md`；查「怎么跑」→ `RECIPES.md`；查时间线叙事 → `M1-PLAN.md`。**

整理法（2026-09-14 采用）：决策记录用 Michael Nygard 五段式
（Title / Status / Context / Decision / Consequences，见
[cognitect 博客原文](https://cognitect.com/blog/2011/11/15/documenting-architecture-decisions.html)、
[adr.github.io](https://adr.github.io/)）；实验按「假设/方法/结果/裁决」记否证日志；
决策只增不改，被推翻的新开一条并标注取代（superseded）。

## 按问题找文档

| 你想知道…… | 去哪 |
|---|---|
| **要什么、三轴标准（兼容/性能/真实化）、域矩阵、怎么搞** | **`ROUTE.md`（路线顶层口径）** |
| **crate/模块/库怎么分类、哪些是热路径** | **`CATALOG.md`（类目编目，新）** |
| **模拟器怎么分层（场景层 / 运行时层、Lean 模型、性能边界）** | **`SIM-LAYER.md`（2026-12-13）** |
| **故事线怎么保证不被跳过（三值门禁、闭包、回滚、补演、Lean 定理）** | **`STORY-GUARD.md`（2026-12-14）** |
| **某个能力"在不在范围内 / 做到什么程度"** | **`CAPABILITIES.yaml`（能力/范围登记表，单一事实源；SURVEY/ROUTE 的状态从这里派生）** |
| **我要把它接进自己的程序（外部调用者视角：依赖哪个 crate、最小可跑、CLI、契约）** | **`QUICKSTART.md`（新）** |
| **让 AI 操控游戏/物理世界（MCP 服务器、工具清单、stdio/HTTP/WebSocket/TCP 传输、客户端接法）** | **`MCP.md`（2026-12-16）** |
| **声学传播（射线追踪音频 / 孔隙传声 / 介质体积）怎么落地、抄哪家、判据是什么** | **`SURVEY-ACOUSTIC-RAYTRACING.md`（新，2026-10-11）** |
| **惯性续项 / 运动学体（电梯·传送带·移动地形）/ 黏性 / 摩擦 / 体积碰撞 / 穿墙怎么体检、缺在哪、抄哪家** | **`SURVEY-RIGID-HARD-CASES.md`（新，2026-10-12；含"把静态体当电梯用"的三条断链）** |
| **极端工况（巨量堆叠 × 运动支撑 / 睡眠 / 岛与并行度）+ 弹力 / 空气密度 + 从 LSSMJ 能借什么** | **`SURVEY-EXTREMES-AND-BORROW.md`（新，2026-10-12；含 ⑥⑦ 实测与 LSSMJ 九腿/C22 判据）** |
| **体积云"看起来是真的"：颜色/明暗从哪来、要求 R1–R9、判据 V1–V8、论文依据与待核** | **`SPEC-CLOUD-REALISM.md`（新，2026-12-08；上游 `SURVEY-WEATHER-EXTREME.md §3` 与 `PLAN-WEATHER-CEILING.md §5.1`）** |
| **运动学体（电梯/传送带/移动地形）：立项首步（选型 A/B/C + 分片 K0–K6 + 判据 + 触点）—— K1/K2/K3/K5 已落地（A 档并岛；各向异性方向 + 传送带 `belt`；K3 的唤醒风暴判据 2026-10-19 立，并修掉慢速支撑穿过睡熟载荷 P24），K4 开关未做** | **`PLAN-kinematic.md`（2026-10-12；判据 `kinematic_contracts.rs` C1–C8、`kinematic_wake.rs` W1/W2、`friction_anisotropy_contracts.rs` A1–A4）** |
| 系统要什么（需求/档位/验收） | `SPEC.md`（V1.3，真源；**§3 性能、§4 真实度档、§6 并发**） |
| 系统怎么搭（crate DAG、步进管线、验收映射） | `ARCHITECTURE-M0.md` |
| M0 交付与门槛实测 | `M0-GATES.md` |
| 某条路线为什么选/不选 | `adr/0001`–`0007` |
| 某个优化为什么没做/被回退 | `EXPERIMENTS.md`（每条有 commit） |
| 当前还开着的问题、下一步入口、验收判据 | `OPEN-PROBLEMS.md`（P3 = 口径 + 重做入口） |
| **布尔/CSG 的立项首步（范围/选型/判据，待裁）** | `PLAN-boolean.md`（2026-09-23） |
| **GPU 档（§8/M4）的立项首步（档位/路线/确定性/CI/依赖账，两处待裁）** | `PLAN-gpu.md`（2026-09-23） |
| **绳↔刚体耦合的转动感知（2c）：判据/代码触点/分步回退 —— 重启用角反作用的前置** | `PLAN-rope-rotation-aware.md`（2026-09-28） |
| **三角形作为一等几何（软体线的硬缺口）：判据/触点/分步/外部对标/优先级重排** | `PLAN-triangle-first-class.md`（2026-09-28） |
| **跨域耦合的统一口径（力/冲量/位置三条通道 + 受体门 + 效应键 + 域轮次；四条路径取证 + 分片迁移 + 外部对标）—— 三处待裁** | `PLAN-COUPLING.md`（2026-09-30） |
| **体素↔多边形转换的物理四件（转换 / 途中物理 / 交接策略三档 / 预算与降级）：判据先行 + 四片迁移 + 外部对标 —— 拍板 P1–P5 已回执（2026-10-02），V1 离线提取已落地** | `PLAN-CONVERSION.md`（2026-10-01） |
| **形状支持矩阵（`Shape` 逐臂 × 逐域普查 + T1a/T1b 切片 + god 门预算）** | `SURVEY-SHAPE-SUPPORT-MATRIX.md`（2026-09-28） |
| **求解器结构性重做怎么做（staged/聚类/SoA-SIMD/染色）** | `DESIGN-staged-solver.md` |
| **自旋体/动目标的 CCD 转动缺口（P18/P21）怎么收：证据、S1–S3、判据、分片** | `DESIGN-ccd-rotation.md`（2026-10-21；**2026-10-28 收口后补：M2 软接触已在 M1，CCD 侧四条路线全否证**） |
| **角点法线定义（P18 的窄相路线）：C1/C2/C3 三候选、预注册判据与止损、K1–K4 分片** | `PLAN-corner-normal.md`（2026-10-28） |
| **法向冲量限幅/耗散（P18 最后一条杠杆）：D1/D2/D3 三候选、预注册判据与止损、K1–K5 分片** | `PLAN-impulse-cap.md`（2026-10-28） |
| **外围技术盘点：本仓缺口 ↔ 外部项目/论文，以及「外部这么做但本仓已否证」的护栏** | **`TECH-SURVEY.md`** |
| **方法论（能量审计、判定实验、读数陷阱）与量化模型** | `KNOWLEDGE.md` |
| **什么算物理 bug、每类怎么判、改代码时必须遵守什么、哪些前瞻方向不做** | **`PHYSICS-INVARIANTS.md`（物理不变量宪法，2026-10-17；把散落的防线汇总成判据表 + 硬规矩）** |
| **对外介绍这个引擎（可核对的数字 + 可直接发的推文串）** | **`INTRO.md`（对外发布用，2026-10-17；含"没做到的部分"与发之前的注意事项）** |
| **统一求解器（软体与刚体共用一个求解系统）该不该做** | **`UNIFIED-SOLVER-REVIEW.md`（设计评审，2026-10-17；五项证据齐，结论建议不立项，决议待定）** |
| 所有基准/复现的命令行 | `RECIPES.md` |
| 某天到底发生了什么（叙事/排障过程） | `M1-PLAN.md` 各段 + `SESSION-*.md`（**最近：`SESSION-2026-09-28-TRIANGLE-CLOTH.md`**——三角形一等几何 + 布料线 13 片连落、剩余计划入口、维护侧决策队列、本日方法论） |
| 一条命令跑完全部验证 | `bash scripts/gate_all.sh`（含金样门；见 `RECIPES.md` §门禁链） |

## 文档角色定义（写新文档前先看这里）

- **SPEC.md** —— 需求真源。改它须走裁决链（63/64/65 → V2）。其余文档不得与它冲突。
- **ARCHITECTURE-M0.md** —— 结构事实：模块怎么连、每 tick 跑什么。与代码同步改。
- **adr/NNNN-*.md** —— **决策**（做过选择的地方，含代价与后果）。一份一决策，1–2 页，
  只增不改；被取代时置 superseded 并指向新编号。
- **EXPERIMENTS.md** —— **否证日志**：测过且无收益/负收益的路线。每条 = 假设 / 方法 /
  结果 / 裁决 / commit，一行为主，细节链回 M1-PLAN 对应段。作用：**下一轮勿重做**。
- **OPEN-PROBLEMS.md** —— **未解问题台账**：当前缺口、已排除清单、候选入口、
  验收判据（三边并列）。解决即移入 M1-PLAN 落地段或 adr。
- **KNOWLEDGE.md** —— **可迁移知识**：方法论（怎么设计实验、怎么避免读数陷阱）与
  量化模型（成本结构式子），加文献锚点（Catto GDC 系列、Rapier 文档）。
  这里的东西换一个引擎/里程碑仍然成立。
- **TECH-SURVEY.md** —— **外围技术盘点**（2026-09-18 新增）：把本仓**有实测数字的缺口**
  映射到外部项目/论文（不只物理引擎：求解器形态、体素加速结构、并行与确定性、
  数据布局、验证方法学），每条标**证据分级**（源码/文档/本仓/推断），并给出
  「缺口 → 外部件 → 可验证下一步」的排序表 + **已否证护栏**（外部项目在用、
  但本仓实测不成立的路线）。作用：**决定下一轮做什么、以及不因为光环重走老路**。
- **M1-PLAN.md / SESSION-*.md** —— **时间线档案**（append-only 叙事）。新的净收益落地
  仍先写这里，再由 INDEX/OPEN-PROBLEMS/adr 摘引。它越来越长是设计使然，不要往里塞
  结构化索引。

## 当前里程碑状态速览（2026-09-14 第五段：口径落定后，详见 OPEN-PROBLEMS.md）

- M0 ✅（门禁 PASS，哈希门禁在档）。
- **M1 真实缺口（口径已落定）**：SPEC §3 最低通过 = **10 万动态+10 万静态、简单碰撞、
  30 FPS（整 tick ≤33.3ms）**；实测 8B 密堆总均 **330ms ⇒ 差 9.9×**（解算 = 87ms 固定
  + 12.75ms/迭代，降迭代已关闭）。**这不是调参能关的缺口**——要结构性重做
  （staged 语义 + 接触聚类 + SoA/SIMD + 约束图染色）或核「简单碰撞」场景口径
  （V2 原文不在本机，需用户提供）。
- 已达标/已落地：T3（SIMD SAT + 体轴缓存）、T4（5.45× 逐位一致）、T6（p95 0.166ms）、
  T1 两处匹配侧修复（ADR 0003/0007：125 体 dE 峰值 148.9→18.2、pile5 入睡 1195→1700、
  tower 更好；睡眠侧匹配线已关闭——全拒也不睡）、T2 边距速度项 K=6（broad 均 −12%、
  树均 −33%、逐位中性）。
- 决策记录 `adr/0001`–`0007`；**M2 不得启动**。

- **演示视频**：`docs/demo/showcase_full.gif`（四域同场 + vs Rapier 对照卡）
  —— 复现：`cargo run --release -p vxl-phys --example showcase` 后
  `python scripts/render_demo.py`；对照：`cd gold-sample && cargo run --release -- pile5 200`。
- **ADR 0010**：凸体外壳与高斯喷溅的接入方式（HullStore/点查询/隐式场/预断裂）。
- **同屏对照**：`docs/demo/compare_full.gif`（左 vxl-phys / 右 rapier，同场景同相机）
  —— 复现：`cd gold-sample && cargo run --release -- col45 240 16 0.01 4 3.0 30 1 "../out/compare.bin"`
  然后 `python scripts/render_compare.py`。
