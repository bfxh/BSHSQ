# 天气线 · 压倒极限（突破天花板版）

> 状态：**规格留档（2026-12-08），不排期、不改代码。**
>
> 三份文档分工：`WEATHER-ROADMAP.md` = 做什么（W1–W4 任务单，状态 ⏸ 暂缓）；
> `SURVEY-WEATHER-EXTREME.md` = 抄谁、代价多少、牺牲什么（调研留档）；
> **本文 = 怎么把它推到天花板，以及现在哪几块底子不够、必须先补什么**——是交给实现方照着做的规格。
> 三者判据互不覆盖；本文不改另两份的状态，也不重复它们的条目。
>
> 用户口径（2026-12-08，要点）：要的是**突破天花板**级别；三进制 / 多进制**随便用**；
> 声音是一条**从 0 到 100** 的质量轴；"如果现在的基础不行、没有到达专业的地步，那就写一个文档给它做"。
>
> 证据分级沿用 `SURVEY-WEATHER-EXTREME.md`：**【一手】** 本轮逐字读过原文或源码；
> **【二手】** 转述未核对；**【估】** 我们自己算的（公式与输入在正文）。

## 0. 硬约束（继承 + 本文新增）

继承 `WEATHER-ROADMAP.md §0` 四条（纯 Rust / 每条新特性默认关 / 不碰热路径默认档 / 判据先于实现）
与 `SURVEY-WEATHER-EXTREME.md §0` 的 5–7（物理在 BSHSQ、像真的必须有可复算读数、外部数字带口径）。
本文再加五条：

| # | 新增约束 | 为什么 |
|---|---|---|
| 8 | **声音不许凭空造**：一切声音事件必须来自物理事件流，音频 / 渲染侧不得自造事件；cue 归约继续**只读** | `vxl-phys-sense` 的三条契约（零干扰 / 确定性 / 预算）已经这么立，先例在 `crates/vxl-phys-sense/src/lib.rs:10-24` |
| 9 | **三进制 / 多进制只用在能证明比二值好的地方**，且默认档**不引入**引擎依赖 | 先例：`bench/sleep-fsm` 是独立 workspace，依赖外部 `trit-core = "0.11"` 用 Kleene K3 做睡眠 / 唤醒**审计**，不进引擎依赖图 |
| 10 | **"压倒极限"不等于绕门**：极限档同样默认关、默认档逐位不变、判据可复算、每条带反证变异 | 否则"极限"只是把门关掉 |
| 11 | **跨仓只走 Rust 依赖**：`vxl-phys-ffi` 全是桩，`vxl_engine_create` 恒 `NotReady`（`crates/vxl-phys-ffi/src/lib.rs:40-50`）⇒ **没有 C ABI** | 任何"接进渲染侧"的方案都要写明是 Rust crate 依赖，不许假设有 ABI |
| 12 | **不重录冻结哈希**：新档位不得改动 determinism / 金样 / m0 压力哈希；改基线是拍板题 | 沿用既有门禁纪律 |

## 1. 现状体检（2026-12-08，读码取证）

### 1.1 四条腿评级

| 腿 | 现在到哪 | 一句话 |
|---|---|---|
| **云** | **L0（无）** | 引擎里没有任何云 / 体积介质状态；`MediumSample` 连相态字段都没有 |
| **冰雹** | **L0（无）** | 无冰材料、无碎裂标度；可复用的只有刚体 Voronoi 预断裂与冲击分级 |
| **声音** | **L2.5** | 事件侧（S1–S4）+ 传播侧（A1–A10）+ **能出真波形**（A6 / A7）都在；缺桥接、合成、HRTF / 多普勒、独立门 |
| **三进制栅格** | **L0（无）** | crates 内 0 命中；只有 `bench/sleep-fsm` 消费外部 `trit-core` 做 K3 审计 |

**最缺的两块是公共前置**（云、雨、结冰、音频触发全都要它们）：
① **统一持久事件流**；② **介质状态扩展**（湿度 / 相态 / 含水量）。【一手 + 推断】

### 1.2 已经有、可以直接复用的

**事件侧 `vxl-phys-sense`**（不改物理，只归约求解已经产生的事件）

- `Cue { tick, body, material, gain∈[0,1], pos, approach, priority }` —— **数值事件，不是波形**（`crates/vxl-phys-sense/src/lib.rs:44-59`）。
- `SenseConfig`：每 tick cue 上界、`min_approach` / `full_approach` 归一化、`heavy_gain` / `light_gain` 分档，
  超预算按 gain 降序丢最弱的（`lib.rs:63-80`）。
- S2 `SlideCue`（持续接触，`src/slide.rs:29-44`）；S3 `SoundTable` 材质槽 → `BankId(u32)`
  （**资产侧不透明编号，本域只搬运**；缺项**显式拒绝**、不回落默认音，`src/table.rs:31-53,97-118`）；
  S4 `HapticFrame`（设备帧，强度上钳 `[0,1]`，`src/haptic.rs:69-76`）。
- 三条契约：零干扰（开 / 关末态 `state_hash` 逐位不变）、确定性（同输入逐字相同的 cue 序列）、预算（硬上界 + 显式丢弃规则）。

**传播侧 `vxl-phys-acoustics`**（A1–A10 全落，`src/lib.rs:1-37`）

- A1 直达 + 一次镜面反射 + 遮挡；A2 portal 穿孔 + 透射泄漏；A3 介质体积场 + 三频带；
  A4 绕射（Fermat 点）+ 散射；A5 动态源 / 听者 + 按能量截断 + `AcousticTier`（**确定性工作量上界**，不是墙钟预算）；
  A8 二阶镜像；A9a / A9b 真 Fresnel / 楔角 UTD；A10 体素空洞自动认房间与开口。
- **A6 离线渲染**：`render(paths, dry, cfg) -> Clip`、`impulse_response`、`place_into`（`src/audio.rs:194,204,214`），
  逐带分频 + 按 `delay` 直叠（幅度 = √能量）+ WAV 读写；**单声道、不做 HRTF**（`audio.rs:18-22`）。
- **A7 统计混响**：`mix_reverb_tail`（`audio.rs:244`）—— Sabine 逐带 `RT60 = 0.161·V/(S·ᾱ_b)`，
  尾巴 = 干信号 ⊛ 稀疏衰减核。
  ⚠ 源码自己记着教训（`audio.rs:238-243`）：上一版"包络 × 白噪"把干信号**内容**换成了噪声 ⇒ 听起来是**气声**不是混响；
  真卷积的代价是 `O(干信号长度 × 核脉冲数)`（约 1 ms 间距、每条带几百脉冲）⇒ **秒级**，
  所以约定"宿主把整条干轨摊好、只调一次"（卷积线性，与逐事件调用等价）。

**天气侧 `vxl-phys-aero`**

- `AeroConfig`（ρ=1.225 / Cd=1.0 / lift_slope=5.0 / wind=0 / air_mass=0 = 运动学背景）、
  `face_force` / `face_force_with_lift` / `face_force_tri`、`WindGust`（`OFF` / `sine` / `pink`，**只调幅值不改风向**）、
  `WakeSource`、`AeroState::{wind_at, steady_wind_at, wind_at_time, set_sim_time, set_gust, gust_delta}`。
- 默认档：不调 `set_aero` ⇒ `aero_pass` **首行短路**（`crates/vxl-phys/src/world_step/aero.rs:21`）；阵风默认 `OFF`。
- `MediumField` 三实现：`AeroState`（均匀、与 x 无关）、`FluidSystem`、`GaussianSplatField`。
- ⚠ `MediumSample` 只有 `density / velocity / viscosity / temperature / occupied`
  （`crates/vxl-phys-core/src/interop.rs:57-66`）——**没有湿度、相态、含水量**。

**冰雹可复用的两块**：Voronoi 预断裂（`crates/vxl-phys/src/world_body/voronoi_fracture.rs`）、
冲击分级（`crates/vxl-phys-destruction/src/impact_tiers.rs`）。

### 1.3 缺口（这些就是"底子不够"的地方）

1. **没有持久事件流**：`World::impacts()` 每 tick 首子步清空、其余子步取峰值，且**只覆盖 `Shape::Provider` 接触**
   （`crates/vxl-phys/src/world_struct/ext/impact.rs:19-27`、`world_body.rs:14-27`）⇒ **漏读一 tick 就永久丢**。
   这是"声音从 0 到 100"的**第一道墙**：音频侧拿不到连续、可回放、带优先级的事件流。
2. **cue → path 桥接缺**：`vxl-phys-sense` 的 cue（带预算与优先级）与 `vxl-phys-acoustics` 的声源输入还没接成一条流水线。
3. **音色合成薄**：只有 `knock`；没有按材质的模态合成；单声道、无 HRTF、无多普勒（`audio.rs:18-22`）。
4. **A6 / A7 没有独立金样门**：`scripts/gate_gold.sh` 里只有 `a1_acoustic_gold` ⇒ 能出波形，但"波形对不对"没有阻断门。
5. **雨 / 湿度 / 冰雹 / 云 / 雪 / 冰 / 雷：crates 内 0 命中**；`vxl-phys-marine` 只有参数骨架、**无消费方**；
   布 × 风默认 `enabled=false`（`crates/vxl-phys-soft/src/cloth_aero.rs:29`）。
6. **三进制：crates 内 0 命中**（唯一的 `from_str_radix` 是 CLI 解析十六进制哈希，与本线无关）。

### 1.4 对外接口面（渲染 / 音频侧能依赖什么）

- **能依赖**：`vxl-phys-aero` 全部导出类型；门面 `AeroExt`（`set_aero / set_aero_gust / aero_force / aero_torque`）、
  `AeroWakeExt`、`ImpactExt`、`SenseExt`、`AcousticsExt`（`crates/vxl-phys-acoustics/src/lib.rs:125-163`）。
- **不能依赖**：`vxl-phys-ffi`（全是桩）；acoustics 的 GPU **设备内核未做**（`acoustics/src/lib.rs:64-73`）；
  `AeroState::gust_delta` 私有；`AeroConfig` 字段在 god 基线上**只准减**（`aero/src/gust.rs:12-14`）。

## 2. 什么叫"突破天花板"：把天花板拆成四类

"压倒极限"如果只是个形容词，就没法验收。本文把它拆成四类**各自可判定**的天花板：

| 天花板 | 现在卡在哪 | 突破后要到哪 | 判据（可复算） |
|---|---|---|---|
| **保真**（物理） | 云 L0、冰雹 L0；冰雹若按实心冰球算会**系统性高估**（`SURVEY-WEATHER-EXTREME.md §4.3` 的三个陷阱） | 云到 L2 / L3；冰雹参数来自实测拟合（`m = 0.37·D^2.69` 等）而非球体假设 | SURVEY §3.5 的 C1–C6、§4.7 的 H1–H7 全部成立 |
| **实时**（性能） | W1.1b 实测：阵风每子步一个标量 **+20%**，塞进面元循环是 **15×**；A7 混响卷积**秒级** | 每条新链路的开 / 关 ms 读数分开报；贵的东西（卷积）分层、按档位可关 | 每项给开 / 关 ms；放进热循环 ⇒ 判红 |
| **感官**（声音 0→100） | 见 §4 | 见 §4 的 0→100 分档表 | 每档一条可复算判据 + 反证 |
| **可复算**（确定性） | A6 / A7 无独立门；事件流不持久 ⇒ 音频不可回放 | 默认档逐位不变；新档位同输入逐位一致；A6 / A7 进金样阻断 | 四冻结哈希 + 15 条金样逐位不变；新增金样进 `scripts/gate_gold.sh` |

> **边界声明**：本文的"极限档"是**在实时预算内把 L2 / L3 做到专业级，并把感官轴推到 100**；
> 它**不等于** `SURVEY-WEATHER-EXTREME.md §5` 的 L4 完全模拟（云解析 + 微物理 + 化学 + 同化）——
> 那一档仍按原文判为**超级后期**，不排期。

## 3. 三进制 / 多进制：能用在哪、不能用在哪

### 3.1 事实基线（`trit` 今天到底是什么）

- 核心语义是 **K3 三值逻辑** `Ternary = False / Unknown / True`（`crates/trit-core/src/value.rs:19`），
  **不是** −1/0/+1 平衡三进制；README 明写稳定面**没有**平衡三进制整数类型。
- 已有：`TriState`(0/1/Z)、`TriBit`（u64 双导轨）、`TriVec`（**1D** 位切片向量，`bulk.rs:101-367`）、
  `pack`（5 trits/byte 线格式契约）、K3 / Ł3 / B3 逻辑 + SAT / BDD / 网表、serde 序列化。
- radix-n：`trit-mv`（有限 Ł 链）、`trit-mdd::radix()` —— 稳定但**未发布**。
- **三值栅格 / 多维场接口：不存在**（全仓 grep 0 命中，路线图里也没有这一项；
  唯一的 `struct Grid` 是 `trit-parts` 实验层的二值 `u8` 占用栅格）。
- 发布状态：crates.io 只到 **0.11.0**；工作区 0.12.0 未上架；
  `trit-simd / bench / mmap / mv / mdd / schedule / learn / ir / num / count` 等约 20 个**从未发布**；
  生态内其它仓（trit-vcs / trit-immune / trit-parts）按 **git rev / branch pin** 消费，不走 crates.io 版本。
- 性能说法：README 记 124.4 GMAC/s = 15.2× f32、GPU 2.9×；但 `trit-simd` 只是 popcount 位运算派发，
  **没有 SoA、没有 SIMD 栅格核**可借。
- 与本仓的现状：`bench/sleep-fsm` 是唯一消费者（`bench/sleep-fsm/Cargo.toml:12` `trit-core = "0.11"`，
  独立 workspace、不进引擎 `Cargo.lock`）；**引擎 `crates/` 零引用**。
- `trit` 自己的路线图把物理定位成「vxl-phys 三值裁决面……物理内核留 BSHSQ」
  （`docs/positioning/ROADMAP.md:14`）⇒ 与"物理必须落在物理引擎"的既定口径一致。

### 3.2 先说不能（这条最要紧）

- **不能**把 `trit` 当三值栅格依赖用。`WEATHER-ROADMAP.md` 的 W2.2 写着「等 `trit` 的栅格接口稳定后再做」，
  等的是一个**今天不存在、路线图里也没有**的东西 ⇒ 那条等待永远不会结束，**必须改成"在 BSHSQ 里自己定义栅格"**。
- **部分能**：`trit-core` 的 `Ternary` / `TriVec` / `pack`（0.11 已发布）可当"三值标量语义 + 1D 位切片向量"用。
- **多数场景根本不需要 trit**：Rust 里 `enum Phase { Dry, Wet, Flooded }` 就是三值。
  引外部三值库只在一个条件成立时划算——**同一批数据要反复做三值逻辑运算（K3 / Ł3），
  且要用 5 trits/byte 线格式或 SAT / BDD 做审计**。否则是纯成本（多一个 MSRV 1.89 的依赖、版本没上架、生态按 git pin）。

### 3.3 真正值得用三值 / 多值的四类

每类给"为什么比二值好" + 判据 + 止损。

**A. 相态 / 湿度的三值栅格**（W2.2 的原意，但栅格自己写）

- 干 / 湿 / 积水：二值要么两遍扫描、要么两个位图；"未判定 / 未观测"天然是第三值。
- **为什么三值比二值好**：三态同格互斥且**转移可判**——雨强积分 = 状态迁移总量，可逐格对账到误差 0；
  二值要么丢掉"未判定"，要么用哨兵值污染物理量。
- 判据：逐格守恒误差 0；关档逐位不变；栅格内存口径写清（格数 × 2 bit，或 5 trits/byte 打包）。
- 止损：若三值栅格**只在湿度这一处**用，就别引 trit，用 `u8` 三值枚举 + 位打包；
  只有当 **≥ 2 个域**共用同一套三值栅格抽象时才抽公共件。

**B. 三值裁决 / 审计（K3）**——先例已经在仓里：`bench/sleep-fsm` 用 Kleene K3 审睡眠 / 唤醒。

- 用在：门禁判据的"通过 / 失败 / **未判定**"（本仓已有 `exit 8 = 未判定` 的口径，三值逻辑正好把它变成一等公民）；
  天气档位切换的"可切 / 不可切 / 证据不足"。
- **为什么三值比二值好**：二值门禁会把"没跑成"压成"失败"或"通过"，本仓已经吃过这个亏（`exit 8` 曾被误当绿 / 红）。
- 判据：K3 真值表逐条钉住（`Unknown ∧ True = Unknown` 等）；**未判定不许静默变绿**。
- 止损：只在**审计面**用，不进引擎热路径（沿用 sleep-fsm 的独立 workspace 口径）。

**C. 多值降级档位**（radix-n 语义）

- 用在：云的光线步进档位（步数 / 光样本数 / 分辨率档）、声音的分层（§4）、冰雹的"逐颗 ↔ 统计"切换。
- **为什么多值比二值好**：实测代价是**阶梯**（Nubis 2017：22 → 8.1 → 3.34 → 1.81 → 1.2 ms），
  二值开关只能开 / 关，多值档位让"省多少"变成可调参数而不是一次性赌注。
- 判据：每档读数单独登记；切档只改一个整数；档位表进金样。
- 止损：档位**不许超过 5 个**（超过就是没想清楚）；不要为了"多值"本身去引 `trit-mv` / `trit-mdd`（未发布）。

**D. 离散掩码层的三值打包**（谨慎）

- 覆盖掩码 / 相态掩码这类**本来就离散**的层，按 5 trits/byte 打包能省带宽；
  但渲染侧要的是**连续密度场**，三值化会引入量化台阶。
- 判据：压缩前后**行为**逐位一致（不是文件大小一致）；量化台阶**不得**进入密度场。
- 止损：一旦出现"为了让三值好看而把连续量三值化"的冲动，就停。

### 3.4 明确**不要**用三值的地方（防硬套）

- **连续物理量**（密度、速度、含水量、终末速度、动能）——三值化就是把物理变成贴图。
- **确定性哈希与冻结读数**——三值编码会改字节布局，碰到冻结哈希就停（约束 12）。
- **求解器热路径**——多一次三值查表就是多一次分支，而 `trit-simd` 没有 SIMD 栅格核可借。
- 任何"因为用户说可以用三进制"的地方——本文只认"能证明比二值好"。

### 3.5 一句话结论

**三进制在天气线里的正当位置是"离散语义 + 审计面"，不是"物理量表示"**：
湿度 / 相态栅格、三值裁决门、多值降级档位这三处值得做，且第一处要**在 BSHSQ 自己写栅格**
（`trit` 没有、也不打算有）；其余地方用三值只会更慢、更难判。

## 4. 声音：从 0 到 100

### 4.1 事实基线（先把"声音库"这件事说清）

- 扫了 `bfxh` 全部 40 个仓的递归文件树（`truncated=false`），音频扩展名
  （wav / ogg / flac / mp3 / opus / aac / m4a / aiff / mid / sf2 / bank）**0 命中**；
  Releases 资产与 Gist 也是 0；crates.io 上 `bfxh` 的 crate 全是 trit / sansheng 系。
  ⇒ **没有独立的音频资产仓**。
- 仓里真正存在的"声音库"是**代码侧**两件：`vxl-phys-sense`（事件 → cue）与 `vxl-phys-acoustics`（cue → 路径 → 波形）。
- `crates/vxl-phys-sense/assets/sound_table.txt` 里唯一的 `0 -> 100` 是**示例映射**（材质槽 0 → 音色组 id 100），
  **不是 0–100 的刻度**；注释里的例子是 `1 -> 110 # wood`、`2 -> 120 # metal`、`3 -> 130 # stone`
  ⇒ `BankId` 是**资产侧不透明 u32**，引擎只搬运。
- 现有能力边界：写盘 **16-bit PCM 单声道 WAV、默认 48 kHz**（`crates/vxl-phys-acoustics/src/audio.rs:48-55,345-375`）；
  只认 WAV（mp3 / m4a 不解码，`crates/vxl-phys-cli/src/cmd/audio.rs:22`）；
  **无播放**（无 rodio / cpal / kira）；**不做 HRTF / 双耳**（`audio.rs:20-22`，
  设计文档明确"双耳 / HOA 渲染交给宿主音频引擎，我们不做"）；
  档位 `AcousticTier::{Offline, Realtime, Minimal}`（`src/types.rs:111-146`）；
  GPU 声学内核已有 M1–M6 但 **CI 不跑**（`crates/vxl-phys-gpu/src/acoustic.rs`）。
- 分类体系只有**逐面** absorption / transmission / scattering 三张表 × 3 频带（低 / 中 / 高，不给绝对 Hz，
  `src/types.rs:14-32`）——**没有**材质名 / 事件 / 强度标签表；BSHSQ 的 `crates/` 与 `docs/` 里
  hail / thunder / rain **0 命中**。
- 渲染侧 **LSSMJ 零音频代码**（自有源码 grep 0 命中）⇒ 75 档以上需要宿主音频引擎，这是**新增**能力，不是接线。

### 4.2 所以 0→100 由我们定义：感官保真阶梯

既然没有资产刻度，0→100 就定义成**能力阶梯**，五个档（0 / 25 / 50 / 75 / 100）。
原则：每档**听得出差别**、**可复算**（判据 + 反证）、**默认档 = 0**；**不许把响度当质量**。

| 档 | 能力 | 判据（可复算） | 代价 | 牺牲什么 |
|---|---|---|---|---|
| **0** | 关（默认档） | 四冻结哈希 + 15 条金样**逐位不变** | 0 | 无声 |
| **25** | **事件可听**：cue → 路径 → 波形（A6 / A7 已有）；材质槽 → `BankId` → 干信号；单声道 48 kHz WAV 离线出 | 同一场景两次渲染 WAV **逐字节相同**；缺材质槽**显式拒绝**（不回落默认音） | 离线；A7 卷积**秒级** | 单声道、无空间化、无天气语义 |
| **50** | **物理参数驱动音色**：冰雹的 D / V_t / KE 驱动音高、亮度、增益（**不实时解模态**）；风由 `WindGust` 调制；雨由雨强驱动 | 同一 D 两次渲染的频谱质心差在容差内；**KE↑ ⇒ 增益单调↑**；关档逐位不变 | 每事件一次查表 + 参数映射 | 音色是"参数化激励"，不是真断裂声 |
| **75** | **空间化 + 实时档**：`AcousticTier::Realtime` 上界内出音；双耳 / HRTF 与多普勒（**宿主侧**）；并发上限 + 抢占规则 | 实时档每 tick 工作量 ≤ `AcousticTier` 的**确定性上界**；超预算按能量截断且可复算 | 需宿主音频引擎（本仓只给路径与参数） | 仍无"逐颗冰雹碎裂"的真模态 |
| **100** | **天气语义完整**：冰雹撞击（模态模型从录音反解 / 预烘焙变体）+ 雷声（**信号化、物理启发**的实时合成）+ 狂风（分层循环 + 阵风调制）+ 暴雨（雨强驱动分层）；事件全部来自物理事件流 | 四类各至少一条金样（波形 + 频谱读数）；反证：关掉该层 ⇒ 读数必变 | 资产 + 合成两套都要 | 仍不是 L4（不接微物理 / 化学） |

### 4.3 三条外部结论（直接抄，不要重走）

1. **分层循环 + 强度驱动音量 / 滤波 + 并发上限与抢占规则**：UE 5.9 Sound Concurrency
   （Max Count、Resolution Rule 停最远 / 最轻 / 最低优先级、Volume Scaling、Retrigger Time、Voice Steal Release Time）
   与 Wwise 虚拟语音（低于音量阈值停处理、只留位置与优先级计算）是**现成机制、零物理成本**。
   ⚠ 官方文档**只给机制不给数字** ⇒ 判据里**不许**写"CPU 占用 X%"，只能写**确定性工作量上界**
   （这正好与 `AcousticTier` 的口径一致）。
2. **雷声走信号化、物理启发，不做几何物理模拟**：九种模型对比显示物理模型"计算复杂度会拖累实时延迟"，
   听感反不如信号模型（arXiv:2204.08026）；几何法（只对通道拐点算飞行时间再叠加 + 大气折射）可行但更贵。
   Few 1969 的功率谱口径可作参数依据（峰值频率 ∝ 1/√(单位长度通道能量)）。
3. **冰雹声用"录音反解模态 / 预烘焙变体 + 事件触发"**：模态合成（固有频率 + 阻尼 + 接触点增益）是标准答案，
   Hertz 接触理论给接触时间与峰值力。两个坑：**冰的声发射实测在 150–600 kHz、> 1 m 强烈衰减**，
   那是材料内信号、**不是可听撞击声**；"冰雹落地动能 → 声压 / 频谱"**查不到可靠来源**
   ⇒ 判据里**不许**写这个映射，只能写"KE 驱动增益 / 亮度"的单调性。

### 4.4 声音侧的"不许"

- 不许自造事件（约束 8）；不许在渲染 / 音频侧合成物理量。
- 不许把响度当质量：0→100 是能力阶梯，不是音量旋钮。
- 不许写没有口径的预算数字（外部文档只给机制不给数字）。
- **A6 / A7 必须补独立金样门**（现在 `scripts/gate_gold.sh` 里只有 `a1_acoustic_gold`）。
- 事件流**必须先持久化**（§1.3 缺口 1），否则 25 档以上都不可回放。

### 4.5 如果你确实有一份资产库（这次没扫到）

要接进来需要补四个事实：**格式与采样率 / 位深**、**id 空间**（是不是 0–100）、**分类维度**（材质 / 事件 / 强度）、**许可证**。
接入点已经现成：`SoundTable`（材质槽 → `BankId(u32)`，缺项显式拒绝）
+ CLI `vxl-phys audio <场景> [ticks] <出.wav> [干信号.wav]`。

## 5. 云与冰雹：极限档怎么定义

### 5.1 云：把 L2 做成"可调档 + 状态真源"

`SURVEY-WEATHER-EXTREME.md §3.2` 已经给了八级降本阶梯（Nubis 2017 实测 **22 → 8.1 → 3.34 → 1.81 → 1.2 ms**）。
"极限档"不是再砍一刀，而是把两件事做实：

1. **八级降本收敛成一个整数档位**（§3.3 的 C 类多值档位）：步数 / 光样本数 / 分辨率档 / 时间上采样帧数
   各自是档位表里的一格，切档只改一个整数。
2. **接上物理状态真源**：覆盖 / 类型 / 含水量 / 降水来自 BSHSQ 的**介质状态扩展**（§1.1 的公共前置 ②）。
   没有它，云永远只是噪声贴图（L1），做不出"风暴在长、在消、在下雹"。

- **预算按最坏情况定**（地平线 + 大面积云），不按平均：Nubis3 自述地面视角最坏仍要 **10 ms**，
  并明说那还达不到 triple-A 实时水平（SURVEY §3.1）。
- 判据：沿用 SURVEY §3.5 的 C1–C6，另加两条——
  - **C7**：同一 `(覆盖, 类型, 种子, 相机, 帧, 档位)` 出图**逐位一致**；切档只改一个整数。
  - **C8**：档位表进金样，五个档位各一条读数（不许只测最好那档）。

### 5.2 冰雹：把"参数必须来自实测"写成硬规矩

实现方必须先接受 `SURVEY-WEATHER-EXTREME.md §4.3` 的三个陷阱，否则数字会系统性错：

1. **真实冰雹不是实心冰球**：`m = 0.37·D^2.69`，而球体是 `0.4765·D³`；D = 1 / 2 / 5 / 10 cm 时两者比值
   0.78 / 0.63 / 0.47 / 0.38。
2. **教科书球体受力平衡会高估**：终末速度高估 **1.26–2.10×**，动能高估 **1.60–4.39×**。
3. **分位数拟合不可复合**：D = 2 cm 时 `½·m_p50·V_p50²` = 0.112 J，而 KE_p50 拟合给 0.284 J（**2.54×**）；
   已发表的 KE 拟合系数跨 0.0064–0.0511、指数跨 3.33–4.02 ⇒ 同一直径下至少 **8×** 分歧。

极限档 = **逐颗冰雹**，三条通道都要接上：

- **生成**：按 SURVEY §4.5 用随机重采样数据集喂参数（Brennan 等 2025，doi 10.3929/ethz-b-000745185，约 0.7 GB；
  原文自述 "well-suited for a stochastic resampling approach"）。
- **落地**：接 `vxl-phys-destruction` 的冲击分级与 Voronoi 预断裂（§1.2），**不另造一套分级**。
- **声音**：动能 → cue（§4），声音事件的唯一来源仍是物理事件流（约束 8）。

判据：沿用 SURVEY §4.7 的 H1–H7，另加三条——

- **H8**：同一数据集 + 同种子 ⇒ 同一批冰雹的 D / V_t / KE 序列**逐位一致**。
- **H9**：撞击能量分级与 `impact_tiers` 的档位**对得上**（复用，不新造）。
- **H10**：每 tick 开销给 ms 读数，且冰雹数上界写死；超预算走**统计档**降级，**不静默丢**。

### 5.3 明确不做（免得"极限"变成放卫星）

- 不解云流体、不做 bin 微物理、不接化学、不做数据同化 —— 全部属 SURVEY §5 的 **L4，超级后期**。
- 不做逐颗冰雹的**相变**（融化 / 冻结）：那是 `WEATHER-ROADMAP.md` 的 W3.2，本文不排。
- 不重录任何冻结哈希（约束 12）。

## 6. 分工与依赖（四方，各管一段）

| 方 | 负责 | 不负责 | 接口 |
|---|---|---|---|
| **BSHSQ（物理仓）** | 持久事件流、介质状态扩展（湿度 / 相态 / 含水量）、冰雹生成与落地参数、声学传播与波形、cue 归约 | 云的渲染合成、音频播放与空间化、资产 | 公开 Rust API：`AeroExt` / `ImpactExt` / `SenseExt` / `AcousticsExt`（§1.4）；**无 C ABI**（约束 11） |
| **LSSMJ（渲染仓）** | 体积云光线步进与合成、降分辨率 / 时间上采样、音频播放与空间化（HRTF / 多普勒） | 物理状态、事件产生、声学传播 | Rust 依赖接入；先例 `WindGust::wind_at` |
| **trit** | 只提供三值标量语义 / 1D 向量 / K3 审计（**可选**） | 三值栅格（不存在）、物理内核 | `trit-core` 0.11（crates.io）；**不引 0.12 与未发布件** |
| **声音库（资产）** | 音色组资产、循环层、撞击变体 | 事件、传播、合成逻辑 | `SoundTable`：材质槽 → `BankId(u32)`，缺项**显式拒绝**（`crates/vxl-phys-sense/src/table.rs:31-53`） |

**两条不可越界的线**：
① 声音事件的**唯一来源**是物理事件流（约束 8）——资产侧只回答"发什么音"，不回答"何时发声"；
② 物理状态与事件**必须留在 BSHSQ**，渲染 / 音频侧只消费公开 API（既定口径）。

## 7. 判据与金样（本文新增；SURVEY 的 C1–C8 / H1–H10 不重复）

每条都要带**反证变异**（沿用 `WEATHER-ROADMAP.md §5.2`：门只证明它跑到的那一支）。

| 编号 | 判据 | 反证（关掉必红） | 归属 |
|---|---|---|---|
| **S1** | 持久事件流：同一场景两遍，事件序列逐字相同；漏读一 tick 后再读能补回 | 关掉持久化 ⇒ 补读为空 | BSHSQ |
| **S2** | cue → path 桥接：cue 数与路径数对得上，或按能量截断有确定性说明 | 去掉桥接 ⇒ 路径数为 0 | BSHSQ |
| **S3** | A6 / A7 各一条金样（波形长度、能量、峰值位置） | 改 `SPLIT_HZ` ⇒ 红 | BSHSQ |
| **S4** | 25 档：两次渲染 WAV **逐字节相同** | 关掉确定性种子 ⇒ 红 | BSHSQ |
| **S5** | 50 档：KE↑ ⇒ 增益单调↑；同一 D 两次频谱质心差在容差内 | 把 KE 映射换成常数 ⇒ 单调性红 | BSHSQ |
| **S6** | 75 档：实时档每 tick 工作量 ≤ `AcousticTier` 上界（**确定性计数**，不是墙钟） | 放开上界 ⇒ 计数红 | BSHSQ + 宿主 |
| **S7** | 100 档：冰雹 / 雷 / 风 / 雨四类各一条金样（波形 + 频谱读数） | 关掉任一层 ⇒ 读数必变 | BSHSQ + 宿主 |
| **S8** | 默认档零影响：四冻结哈希 + 15 条金样逐位不变 | 开任一档却改了默认档 ⇒ 红 | BSHSQ |
| **T1** | 三值栅格守恒：雨强积分 = 状态迁移总量，逐格误差 0 | 关掉迁移 ⇒ 守恒红 | BSHSQ |
| **T2** | K3 审计：未判定**不许**变绿（真值表逐条钉住） | 把 `Unknown` 当 `True` ⇒ 红 | 审计面 |
| **T3** | 多值档位：切档只改一个整数；五个档位各一条读数 | 档位写死成常数 ⇒ 五档读数相同 ⇒ 红 | BSHSQ |
| **G1** | 公共前置不得破坏棘轮：`World` 成员数、`AeroConfig` 字段数**只准减**；确需新增走登记例外（先例：`World::sim_time()` 是固有方法） | 加字段不加登记 ⇒ god 门红 | BSHSQ |

## 8. 顺序与止损

**第 0 步是公共前置，不做后面全白做**：① 持久事件流；② 介质状态扩展（湿度 / 相态 / 含水量）。

| 步 | 做什么 | 完成标志 |
|---|---|---|
| 0 | 持久事件流 + 介质状态扩展 | S1、G1 绿 |
| 1 | 声音 25 档（事件可听 + A6 / A7 金样门） | S2、S3、S4 绿 |
| 2 | 声音 50 档（物理参数驱动音色） | S5 绿 |
| 3 | 冰雹生成 + 落地，与 50 档合流 | H8–H10 + S5 绿 |
| 4 | 云 L2 + 多值档位 | C7、C8、T3 绿 |
| 5 | 声音 75 档（空间化 + 实时档，需宿主） | S6 绿 |
| 6 | 声音 100 档（雷 / 风 / 雨 / 冰雹四类语义） | S7 绿 |

**进展（2026-12-08）**：第 0 步的 **前置 ① 已落**（② 介质状态扩展未开）。落法是
`World.impacts` 换类型（`Vec<ImpactRecord>` → `ImpactStream`）+ 六个新方法挂在已导出的
`ImpactExt` 上 ⇒ **`World` 字段数 23 不变、方法数不变**（G1 走的是扩展 trait 那条已登记的口径）。
判据读数：S1 七条（`crates/vxl-phys/tests/impact_journal_s1.rs`）与 `god` / `god_selftest` 全绿；
默认档 `cap = 0` ⇒ S8 的四冻结哈希与 15 条金样**逐位未变**（`gate_all.sh` 全量复算）。

**止损规则**：任一步判据不成立或代价超预算 ⇒ **降档**，**不许放宽判据**；
三进制只在 §3.3 的三处引入，别处不引；L4 不排期。

## 9. 待核清单（查不到 ≠ 没问题）

1. **用户说的"声音库"没扫到**：40 个仓 0 个音频文件，Releases / Gist 也为 0。需确认是否在别处（私有仓 / 本机 / 别的账号）。
2. 冰雹"落地动能 → 声压 / 频谱"**无可靠来源** ⇒ 只能写单调性判据，不许写映射公式。
3. 外部引擎的音频预算数字**查不到**（只有机制）⇒ 判据只能写确定性上界。
4. 冰的声发射（150–600 kHz）与**可听**撞击声之间的关系，未核到一手可听模型。
5. `trit` 的三值栅格**不存在且不在路线图**，0.12 未上架；将来若真出了栅格，§3 需重评。
6. A7 卷积的**秒级**代价在实时档是否已被 `AcousticTier` 排除——未核。
7. GPU 声学内核 M1–M6 未进 CI，与 CPU 路径的等价性未判。
8. `sound_table.txt` 只有示例一条（槽 0 → 100），真实材质槽 ↔ 音色组的对应表**尚未存在**。

## 10. 参考

外部（声音 / 多值）

- [UE 5.9 Sound Concurrency Reference Guide](https://dev.epicgames.com/documentation/unreal-engine/sound-concurrency-reference-guide)
- [Wwise：Understanding virtual voices](https://www.audiokinetic.com/library/2025.1.11_9262/?source=SDK&id=concept_virtualvoices.html)
- [Physically-based Sound Effects for Interactive Simulation and Animation（模态合成）](https://www.cs.mcgill.ca/~kry/pubs/foleyautomatic/foleyautomatic.pdf)
- [Sound Synthesis for Impact Sounds in Video Games](http://www.nikunjr.com/Projects/Crackdown/crackdown.pdf)
- [A Survey on World Models Grounded in Acoustic Physical Information（arXiv:2506.13833）](https://arxiv.org/html/2506.13833v1)
- [冰的声发射与电磁辐射（JMSE 2025）](https://www.mdpi.com/2077-1312/13/12/2352)
- [Hail as a damage vector for renewable energy（动能谱口径）](https://pmc.ncbi.nlm.nih.gov/articles/PMC12811466/)
- [Few 1969，Power spectrum of thunder（JGR）](https://doi.org/10.1029/JC074i28p06926)
- [Glassner，The Digital Ceraunoscope（雷声几何法）](https://glassner.com/computer-graphics/graphics-research/lightning-and-thunder/)
- [Advances in Thunder Sound Synthesis（arXiv:2204.08026，九模型对比）](https://arxiv.org/html/2204.08026v1)
- [Efficient Decompression of Binary Encoded Balanced Ternary Sequences](https://www.researchgate.net/publication/332669253)
- [Discrete Cartesian Coordinate Transformations（Appl. Sci. 2025, 15(3), 1464）](https://www.mdpi.com/2076-3417/15/3/1464)

内部

- `docs/SURVEY-ACOUSTIC-RAYTRACING.md`（声学分期 A1–A10 的设计与调研）
- `docs/SURVEY-WEATHER-EXTREME.md`（体积云与冰雹的代价、判据 C1–C8 / H1–H10、L4 门槛）
- `docs/WEATHER-ROADMAP.md`（W1–W4 任务单，状态 ⏸ 暂缓）
- `crates/vxl-phys-sense/`（S1–S4 事件归约）、`crates/vxl-phys-acoustics/`（A1–A10 传播与 A6 / A7 渲染）
