# 极端天气真实模拟调研：体积云与冰雹（分级 · 代价 · 落点）

> 状态：**调研留档（2026-12-08），不排期、不改代码。**
>
> 与 `docs/WEATHER-ROADMAP.md` 的分工：那份是**任务单**（W1–W4 各项 + 判据，状态 ⏸ 暂缓）；
> 本文回答的是"真要做得像现实时，抄谁、代价多少、牺牲什么"，并把"完全模拟"单独划成另一档。
> 本文**不改**那份文件的状态，也**不重复**它的条目；两边判据互不覆盖。
>
> 证据分级（沿用 `TECH-SURVEY.md` 的口径）：**【一手】**= 本轮逐字读过原文（PDF/官方页）；
> **【二手】**= 转述，未逐字核对；**【估】**= 我们自己算的，公式与输入在正文给出。

## 0. 硬约束（继承 + 本文新增）

继承 `WEATHER-ROADMAP.md §0` 四条：纯 Rust / 每条新特性默认关 / 不碰热路径默认档 / 判据先于实现。
本文再加三条：

| # | 新增约束 | 为什么 |
|---|---|---|
| 5 | **物理在 BSHSQ，渲染在 LSSMJ** | 云的**状态**（覆盖/类型/含水量/降水）与冰雹的**生成与落地参数**属物理仓；光线步进、合成、降分辨率属渲染仓。跨仓只走公开 API（先例 `WindGust::wind_at`） |
| 6 | **"像真的"必须有可复算读数** | 没有读数的效果只是美术参数，不进这条线 |
| 7 | **外部数字必须带口径与证据级** | 性能数字要写清机器/分辨率/版本；没有口径的数字不许进判据 |

## 1. 三条事实基线

### 1.1 游戏侧：本次核对的方案主要依赖预计算（不代表已穷尽所有实现）

- **Nubis（Decima）**：形状来自预计算噪声 + 天气图调制，运行时只采样；Nubis3 的体素云由**离线**流体求解烘焙，
  特性表里 Evolution 只有 vertical profile 是 `Yes`，envelope 与 voxel 都是 `Pseudomotion Only`。【一手】
- **真解流体的先例在动画侧**：2011 年 Blue Sky 的《Rio》云来自流体模拟，在 CGI Studio 里
  一帧 1920×1080 要 **10 分钟–4 小时（单核）**。【一手】
- **真跑流体的是风，而且体量很小**：God of War 的风模拟体 32 m×32 m×16 m、1 m 分辨率，
  作者自述目标是 "believable more than realistic"。【二手】
- **真吃现实数据的是 MSFS**：meteoblue 供数（地表约 2.5 亿格 + 其上 60 层，含由云微物理推出的 3D 结冰风险），
  即"数值预报下发 + 游戏内渲染"，不是游戏内模拟。【二手】
- **冰雹**：未查到任何游戏做逐颗冰雹的碰撞/破坏；最接近的是 Cities: Skylines 2 开发日志 #8
  （冰雹对建筑造成物理损伤但不摧毁，风暴后需修复）——作者化损伤状态。【二手】

### 1.2 现实侧：完全模拟是另一个量级

- **ECMWF 全球 1 km**（Summit，960 节点 / 5760 MPI 任务 × 28 线程）：**5.4 s / 模型时间步**，
  约 **1 模拟周 / 墙钟日**；INCITE20 授 **50 万节点小时**；4 个月 3 小时一次的 1 km 输出约 **450 TB**
  （同口径 9 km 约 10 TB）。【一手】
- **COSMO 5.0**（Piz Daint 整机 4888 GPU）：930 m → **0.043 SYPD、596 MWh/模拟年**；
  1.9 km → **0.23 SYPD、97.8 MWh/模拟年**。【一手】
- **分辨率标度**：50 km → 2 km 计算量至少 **×25³ = 15000**；浮点运算比数据搬运便宜约 100×（时间）/1000×（能量）。【一手】
- **分辨率阶梯**：全球气候模式普遍 50–200 km（对流全参数化）→ 业务全球预报约 9 km（ECMWF TCo1279）
  → 显式深对流需 O(1 km) → 浅积云层需要比 km 更细。【一手】

### 1.3 所以必须分级

不要用"模拟天气"一个词盖住五件不同的事。**L0–L4** 分级见 §2；本文只把 **L1–L3** 当作本线范围，
**L4 明确划到"超级后期"**（§5）。

## 2. 分级表 L0–L4

| 档 | 内容 | 判据（可复算） | 代价 | 牺牲什么 |
|---|---|---|---|---|
| **L0** | 关（默认档） | 既有四冻结哈希 + 15 条金样**逐位不变** | 0 | —— |
| **L1** | 噪声云（作者化） | 同一 `(覆盖, 类型, 种子, 相机, 帧)` 出图逐位一致；关档逐位不变 | 渲染侧，噪声纹理内存 | 云不随物理演化 |
| **L2** | 体积云光线步进 | 步进数/光照采样数/分辨率档位**写死**；同输入逐位一致；合成边界判据见 §3.5 | 约 1–4 ms 量级（§3.1） | 多次散射是近似；时间重投影有拖影 |
| **L3** | 物理驱动的云状态 + 冰雹参数 | §3.5 与 §4.7 | 物理侧 ms/tick + 天气图数据体积 | 不解流体；状态来自参数化 |
| **L4** | 完全模拟（云解析 + 微物理 + 化学 + 同化） | 先满足 §5.6 门槛清单 | §5.1 量级（**超级后期**） | 不在本线内 |

## 3. 体积云

### 3.1 别人的做法与实测代价

| 实现 | 形状来源 | 步进 / 光照 | 降本手段 | 实测代价 | 证据 |
|---|---|---|---|---|---|
| Nubis 2015（HZD，PS4） | 128³ 四通道 + 32³ 三通道细节 + 128² curl 噪声 | 64–128 步；每步 6 个锥形光样本 | 1/16 像素重投影；半分辨率上采样；光采样降级；高层改 2D 贴图 | 约 20 ms → 目标约 **2 ms**；纹理约 **20 MB** | 【一手】 |
| Nubis 2017（Decima） | 天气图 R/G = 覆盖（覆盖约 100 km²）+ 低频噪声调制 | 54–96 步 | 逐级降本（见 §3.2） | **22 → 8.1 → 3.34 → 1.81 → 1.2 ms** | 【一手】 |
| Nubis3 2023（PS5） | **体素云**（离线流体烘焙，运行时 `Pseudomotion Only`） | 垂直剖面 + cone step | 按深度两档分辨率；16 帧时间上采样 | 960×540 = **4 ms** → 拆两档 **2.1 ms**；最坏 **10 ms** | 【一手】 |
| Frostbite 2016（Xbox One） | 噪声 + 高度梯度 | 每趟 16 采样；多散射 N=2 | 主视图半分辨率；反射 1/4 分辨率；LUT 摊帧 | 720p **0.91 ms**；1080p **1.60 ms** | 【一手】 |
| Hillaire EGSR 2020（GTX 1080） | 大气 LUT（非云） | 四张 LUT | LUT + 时间切片 | 天空 + 大气透视上屏 **0.14 ms**；1280×720 总计 **0.31 ms**；iPhone 6s 整片天空约 1 ms | 【一手】 |
| Ghost of Tsushima（PS4） | 云画进 768×768 抛物面贴图 + 60 帧时间切片 | **不是**逐像素 march | 烘焙 | 体积雾 froxel 128×64×64 异步约 0.5 ms | 【二手】 |
| Sea of Thieves | 网格云 + 每顶点离线烘焙遮挡瓣（方向 3 float + 密度 1 float） | 像素着色器只插值 | 烘焙 | 未查到 | 【二手】 |

表外细节（同属【一手】，表格放不下）：

- **Nubis 2015**：128³ 四通道 = Perlin-Worley + 三级 Worley；1/4 分辨率缓冲每帧只更新 4×4 块里 1/16 像素；
  alpha ≥ 0.3 后换便宜光采样器；4000 m 以上高层云改滚动 2D 贴图。
- **Nubis3**：cone step 4.2 → **1.3 ms**；vertical profile 0.5–2.2 ms；20 ms 的离线代价摊成 **2 ms**。
- **Frostbite**：反射 0.14 / 0.20 ms；天空（720p）0.42 ms；LUT 单帧 3.50 ms 摊 19 帧 = **0.22 ms/帧**。

> 表里最该记住的一条：**Nubis3 自己在地面视角最坏情况仍要 10 ms，并明说这还达不到 triple-A 游戏的实时水平。**
> 预算要按最坏情况（地平线 + 大面积云）定，不要按平均值。

### 3.2 降本阶梯（可复用，逐档可切）

1. **半分辨率 + 滤波上采样**（Nubis 2015：约 10×）。
2. **1/16 像素时间重投影**（Nubis 2015；Nubis 2017：22 → 8.1 ms）。
3. **光照降级**：alpha ≥ 0.3 后换便宜采样器（Nubis 2015：再 2×）；只在云内取光（Nubis 2017：8.1 → 3.34 ms）。
4. **跳过被遮挡段 / 只在可见天空起 march**（Nubis 2017：3.34 → 1.81 → 1.2 ms）。
5. **步长自适应**：cone step mapping + 距离步进（Nubis3：4.2 → 1.3 ms）。
6. **按深度分两档分辨率**：<200 m 用 480×270、>200 m 用 960×540（Nubis3：4 → 2.1 ms，省约 50%）。
7. **16 帧时间上采样**（Nubis3：20 ms → 2 ms）——**只对远处云有效，近处不行**（原文自述）。
8. **高层云改滚动 2D 贴图**（Nubis 2015：4000 m 以上）。

每档都要能单独开关并出 ms/帧读数（同机同场景），并说明是省带宽还是省指令（`WEATHER-ROADMAP.md §5.4` 同款要求）。

### 3.3 多次散射：能近似的与不能近似的

- **事实**：云由大量小水滴组成，反照率接近 1，多次散射不能忽略。【一手】
- **三种近似口径**：Beer-Powder（Schneider 2015）；多阶单散射叠加（Wrenninge 2013 / Hillaire 2016，
  UE 侧上限 2 阶）；物理正确的积分器 + 边缘降反照率（Hillaire 2020 的 Option 2）。【一手】
- **积分式比采样数更值钱**：Frostbite 的改进散射积分把"512 采样才收敛"降到"**21 采样可接受**"。【一手】
- **LUT 路线**：多重散射 LUT 让路径追踪 50 阶从 7.9 ms 降到 0.6 ms（5 阶：0.74 → 0.29 ms）。【一手】
- **边界**：Hillaire 自承在强各向异性相函数与稠密大气下会 "drift from ground truth"，要提精度得走光谱渲染。【一手】

### 3.4 我们的落点

**BSHSQ 侧（物理）**

- 云的**状态真源**：2D 天气图（覆盖 / 降水 / 类型，Nubis 的 R/G/B 口径）+ 垂直剖面（高度信号）+ 时间演化。
- 衔接现有线：W1.1/W1.1b 的 `WindGust` 已经是"云往哪飘"的唯一风源；W2.2 的三值湿度栅格是"地面湿不湿"的真源。
  **云的覆盖演化应当消费这两条，不另起炉灶。**

**LSSMJ 侧（渲染）**——现状已核（只读，未改）：

- 天气今天只做三件事：雾密度按雨强放大（`crates/vf-raster/src/scene.rs:10` 的 `RAIN_FOG_GAIN = 1.6`、
  `:444` 的 `fog_density_now`）、地面湿度（`:482`）、雨丝条数与斜率
  （`crates/vf-raster/src/post.rs:129` 的 `STREAKS_AT_FULL_RAIN = 160`、`:139` 的 `rain_layer`、
  `:35` 的"只影响雨痕斜率"）。
- 计划侧只有 `WeatherSpec` 的 `rain / wetness / wind`（`crates/vf-gfx/src/plan.rs:109–115`、`:131` 的 `sample`、`:237`）。
- ⇒ **体积云必须是一个新 pass**（与体素深度合成），不能塞进现有雾项。
- 直接相关的先例正是 **Nubis3**：它本身就是**体素云**，与我们的体素光栅化同源；
  其"离线烘焙 + 运行时采样"的分工是我们该抄的那一条。

### 3.5 判据（先写死，再动手）

| # | 判据 | 反证（关掉/改掉必红） |
|---|---|---|
| C1 | 不开体积云 ⇒ 现有出图与四冻结哈希**逐位不变** | 先例已有：`calm_atmos_produces_the_identical_plan`、`calm_wind_reproduces_the_pre_weather_streak_layer` |
| C2 | 步进数、光照采样数、分辨率档位、噪声纹理版本全是**常量或显式档位**，不许"自动质量" | 把任一项改成自适应 ⇒ 判红 |
| C3 | 同一 `(天气图, 相机, 帧号)` 出图**逐位一致**（跨平台位级一致只在无接触驱动的情形要求，与 `WEATHER-ROADMAP.md §0.2` 同口径） | 同一输入两次出图不等 ⇒ 判红 |
| C4 | 云与体素深度交界处不漏光/不穿透 | **判据待定**（见 §7 第 2 条） |
| C5 | LSSMJ **不许**自带云的演化逻辑，只许采样 `RenderPlan.weather` 的派生量 | 在渲染仓里加演化 ⇒ 判红 |
| C6 | §3.2 每一档可单独开关并出读数 | 绑死成一套 ⇒ 判红 |

**颜色的真实感不在上表里**（C1–C6 只管确定性与档位）：明暗与颜色必须由物理量导出（消光 / 单散射反照率 / 相函数
由含水量、有效半径、相态导出，多通道 + 多光源 + 多次散射），要求 R1–R9 与判据 V1–V8 见 `SPEC-CLOUD-REALISM.md`。

### 3.6 性能预算与降级阶梯

- 预算口径参照：Nubis 2015 目标约 2 ms（PS4）；Nubis3 在 PS5 上 960×540 = 4 ms 且自述仍不够；
  Frostbite 在 Xbox One 上 720p 主视图 0.91 ms。**按最坏情况定预算。**
- 阶梯（便宜 → 贵）：关 → 高层 2D 滚动贴图 → 半分辨率 + 上采样 → 1/16 像素时间重投影 →
  光照降级 → 只在可见天空 march → cone step → 按深度分两档分辨率。

### 3.7 护栏（不做什么）

- **当前阶段不实现完整三维云动力学**；局部凝结/蒸发与潜热反馈可以先做，不等于全域流体求解。
  上述 CG 单核出图耗时包含渲染，不能当作局部天气物理的耗时下界。
- **不把云的演化放进渲染仓**（C5）。
- **不引入"自动质量/自适应采样"**这种不可复算的旋钮（C2）。
- **不照抄 Nubis3 的体素内存表**：4096×4096×512 未压缩 17.178 GB / BC4 4.294 GB
  （2048×2048×256 = 2.146 GB / 536.870 MB；1024×1024×128 = 268.434 MB / 67.108 MB；
  512×512×64 = 33.554 MB / 8.388 MB）——那是**离线资产**的账，不是运行时预算。

## 4. 冰雹

### 4.1 从哪来：增长与胚胎

- **四要素**（Browning & Foote 1976）：过冷水、足够强的上升气流、胚胎来源、有利轨迹。【二手】
- **HAILCAST 谱系**：Brimelow 等 2002 提出（1D 稳态云模式 + 时变冰雹增长；冰雹方程沿用 Musil 1970 /
  Dennis & Musil 1973 / Rasmussen & Heymsfield 1987A；由质量与热量收支决定干/湿增长，湿增长时表面融水脱落）
  → Adams-Selin & Ziegler 2016 接入 WRF → Adams-Selin 等 2019 在 2014–16 NOAA HWT 春季预报实验里比了四个版本：
  2016 版 "equivalent to or exceeded the skill of the tested storm surrogates"，且
  "HAILCAST was found not to require such tuning"。【二手 + 一手（2019 摘要）】
- **已知局限（原文口径）**：上升气流假设稳态、假设在上升气流核内生长、部分参数化已过时；
  CAM-HAILCAST "the horizontal advection of hailstones is neglected"；
  "HAILCAST predominantly estimates the maximum hail size and does not resolve the full size spectrum"；
  插入的是 **10 mm 胚胎**。【一手（Brennan 等 2025）】
- **融化**：融化效应限于 ≤ 11 mm / < 15 mm。【一手】
- **上升气流被低估**：复合最大垂直风 18.8 → 18.3 m/s 而 CAPE 1587 → 1741 J/kg（w ∝ √(2·CAPE) 没对上）；
  成因是粗分辨率夹卷、核心热对比不足、上升气流被平滑。【一手】

### 4.2 多大、多快：可复算参数表

来源：Heymsfield 等 2018（JAS），表 2 与表 3。单位：m（g）、D（cm）、V_t（m/s）、KE（J）、MF（g cm/s）。
**该研究覆盖约 0.5–7 cm**（3D 打印扫描 60 颗 2.5–6.7 cm；另 > 2800 颗测了质量与截面积），
所以 **D = 10 cm 一列是外推**。

| 关系 | 拟合 | 出处 |
|---|---|---|
| 质量–直径（hail 中位） | `m = 0.37·D^2.69` | 2018 表 2/式 14 |
| 终末速度（合成） | `V_t = 6.1·D^0.72` | 2018 式 15 |
| 终末速度（hail p10 / p50 / p90） | `3.74·D^0.83` / `6.16·D^0.65` / `9.59·D^0.44` | 2018 表 2 |
| 终末速度（Heymsfield & Wright 2014） | `V_t = 12.3·D^0.57`（D > 0.13 cm） | 2018 表 3 |
| 终末速度（Laurie 1960 拟合） | `V_t = 13.95·D^0.51` | 2018 表 3 |
| 动能（合成） | `KE = 0.0243·D^3.55` | 2018 式 16 |
| 动能（hail p10 / p50 / p90） | `0.0064·D^3.75` / `0.0244·D^3.54` / `0.0511·D^3.80` | 2018 表 2 |
| 动能（Laurie/Waldvogel 1978） | `KE = 0.0406·D^4.02` | 2018 表 3 |
| 动能（H14） | `KE = 0.038·D^3.33` | 2018 表 3 |
| 质量通量（合成） | `MF = 188·D^3.35` | 2018 表 3 |
| Best–Reynolds（hail） | `Re = 1.164·X^0.49`；`Re = V_t·D/ν` | 2018 表 3 / 式 2 |

**本文复算**（把上表逐条代入；【估】= 我们的算术，输入与公式都在表里）：

| 量 | D = 1 cm | D = 2 cm | D = 5 cm | D = 10 cm（外推） |
|---|---|---|---|---|
| V_t Laurie 1960（m/s） | 13.95 | 19.87 | 31.70 | 45.14 |
| V_t H&W 2014（m/s） | 12.30 | 18.26 | 30.78 | 45.70 |
| V_t 2018 合成（m/s） | 6.10 | 10.05 | 19.44 | 32.01 |
| V_t 2018 hail p10 / p90（m/s） | 3.74 / 9.59 | 6.65 / 13.01 | 14.22 / 19.47 | 25.29 / 26.41 |
| V_t 球形力平衡（C_d = 0.6，m/s） | 12.79 | 18.08 | 28.59 | 40.44 |
| KE Laurie/Waldvogel（J） | 0.041 | 0.659 | 26.21 | 425.1 |
| KE H14（J） | 0.038 | 0.382 | 8.08 | 81.2 |
| KE 2018 合成（J） | 0.024 | 0.285 | 7.36 | 86.2 |
| KE 2018 hail p10 / p90（J） | 0.006 / 0.051 | 0.086 / 0.712 | 2.68 / 23.15 | 36.0 / 322.4 |
| m 2018 hail 中位（g） | 0.370 | 2.388 | 28.08 | 181.2 |
| m 实心冰球 0.4765·D³（g） | 0.476 | 3.812 | 59.56 | 476.5 |
| 比值 真实/实心冰球 | 0.78 | 0.63 | 0.47 | 0.38（外推） |

球形力平衡口径：`V_t = √(4·g·D·ρ_i / (3·ρ_a·C_d))`，取 ρ_i = 900 kg/m³、ρ_a = 1.2 kg/m³、C_d = 0.6、
g = 9.81 m/s²、D 换算成米。

### 4.3 四条硬结论（含三个坑）

1. **真实冰雹不是实心冰球。** `m = 0.37·D^2.69`（2018 hail 中位）而实心冰球是 `0.4765·D³`：
   同一直径下真实冰雹只有实心冰球质量的 0.78（1 cm）/ 0.63（2 cm）/ 0.47（5 cm）/ 0.38（10 cm，外推）倍。
   ⇒ 按"实心冰球"算质量与动能的模型会高估，且**越大的雹错得越多**。
2. **教科书球形力平衡公式高估终末速度。** 上表球形公式比 2018 合成拟合高 1.26–2.10 倍
   （1 cm 2.10×、2 cm 1.80×、5 cm 1.47×、10 cm 1.26×）⇒ **动能高 1.6–4.4 倍**。
   论文原话：自然冰雹 "fall much more slowly than those of solid ice spheres"。
3. **分位数拟合不可复合（坑）。** D = 2 cm 用中位质量与中位终末速度算 `½·m·V²` = **0.112 J**，
   而中位动能拟合给 **0.284 J**（差 **2.54 倍**）。原因：分位数是在**直径分档内**各自取的
   （论文写明每档 20–30 颗，取 10/25/50/75/90 百分位），所以 `p50(m)·p50(V)² ≠ p50(KE)`。
   ⇒ 判据里**不许**把两条分位数曲线拼成一条。
4. **已发表拟合之间差一个量级（坑）。** 动能系数从 0.0064（2018 hail p10）到 0.0511（p90），
   指数 3.33–4.02；同一直径下撞击动能可差 **8 倍以上**（5 cm：2.68 J vs 23.15 J；10 cm：36.0 J vs 322.4 J）。
   ⇒ 破坏模型必须吃"带"，并写明用的是哪一条；不许只给一个数。

### 4.4 形状与结构

- 多为扁球/三轴椭球，< 2 cm 常为锥形；Barge & Isaac 1973 约 2000 颗：50% 椭球、仅 10% 球，
  轴比众数 0.75–0.79；Knight 1986 轴比从最小 ≈ 0.9 降到最大 0.6–0.7；
  Matson & Huggins 1980 的 600 颗：84% 球状体、轴比均值 0.77、平均翻滚率 40 Hz。【二手】
- 体密度一般随尺寸增大（Knight & Knupp 1986）；抗压强度接近纯冰且最大冰雹并不最硬（Giammanco 2015/2017）。【二手】
- **海绵冰有争议**：List 1963 提出，Knight & Knight 1968/1973 沿用，Phillips 等 2014 认为限于湿生长区；
  且天然大冰雹罕见海绵冰（可能因翻滚甩水）。【二手】

### 4.5 现实判据与可复用数据

- **业务警报判据**：NWS 严重（1 英寸）冰雹 = **50 dBZ 回波顶高于融化层**（Cavanaugh & Schultz 2012）；
  WDTD 决策表用 −20 °C 层以上 50 dBZ、CC 0.7–0.9、ZDR ≈ 0 dB。【二手】
- **SHiP**（SPC 官方，verbatim）：
  `[(MUCAPE J/kg)·(MU 气块混合比 g/kg)·(700–500mb 递减率 C/km)·(−500mb 温度 C)·(0–6km 切变 m/s)] / 44,000,000`；
  > 1 有利于 ≥ 2 英寸冰雹，> 4 很高；原文明确 **"SHIP is NOT a forecast hail size"**。【一手】
- **可复用数据集（本条最值钱）**：Brennan 等 2025（NHESS 25, 3693）用 COSMO v6 在 **2.2 km** 网格上跑十年、
  ERA5 驱动、在线 HAILCAST、5 分钟冰雹输出，追踪约 4 万个冰雹风暴（39,594 条当前 / 37,746 条未来条带），
  数据集约 0.7 GB，作者明说 "well-suited for a stochastic resampling approach and application as a hazard
  in a hail damage model"。⇒ **这是最便宜的 L3 路线：不跑 NWP，直接对已发布条带做随机重采样。**【一手】
- 同一研究的口径提醒：2.2 km 是 "convection-permitting but not convection-resolving"（灰区）；
  时间分辨率不足会造成 "fishbone effect"（Lukach 等 2017）从而**低估**受影响面积；
  双矩微物理 "computationally intensive and are currently impractical for long-term climate simulations"；
  完整 3D 冰雹轨迹分析 "computationally intensive"。【一手】

### 4.6 砸下来之后：与 W4.3 的分工

- 本文管**从哪来、多大、多快**（胚胎与增长区间、直径分布、终末速度、动能带、形状轴比）。
- `WEATHER-ROADMAP.md` W4.3 管**砸下来之后**（撞击深度 vs 速度满足 `d ∝ v^{2/3}` ±10%）。
- **接口**：§4.3 第 4 条的动能带必须能喂进 W4.3 的能量标度；W4.3 **不许**自己另定一套终末速度。
- 撞击侧现实口径：传统建筑材料抗冰雹测试用 Laurie 1960（基于 Bilham & Relf 1937）；
  风可让撞击动能增大到 **5 倍**（Morgan & Towery 1975）；现行测试标准 UL 2218 用**钢球**、
  ANSI/FM 4473 用**冰球**（两者不可互换）。【二手】
- **未查到**"冰雹 → 体素破坏"的公开力学模型（最接近的是金属屋面板的塑性变形/断裂：Mobasher 等 2022、
  Uz 等 2022）。⇒ 这条要自己立判据，别指望抄。

### 4.7 我们的落点与判据

**落点**：BSHSQ 出 `HailSpec`（直径分布 + 每档的终末速度与动能带 + 形状轴比）；LSSMJ 只做视觉
（粒子/痕迹）；破坏接 W4.3。

| # | 判据 | 反证 |
|---|---|---|
| H1 | 质量–直径与 `m = 0.37·D^2.69` 在 0.5–7 cm 内偏差 ≤ ±10%；并登记"实心冰球"对照档**必须更差** | 换成实心冰球 ⇒ 判红 |
| H2 | 终末速度落在**已发表带**内（2018 hail p10–p90 与 H&W 2014 之间），并写明取哪一条；**不许**用球形力平衡当默认 | 用球形公式 ⇒ 判红 |
| H3 | 动能与所选拟合偏差 ≤ ±5%；同时输出"换另一条拟合会差多少"的对照读数 | 只输出一个数、无对照 ⇒ 判红 |
| H4 | 无风时给定高度的下落时间与解析一致 ±5% | —— |
| H5 | 水平风只改落点不改终末速度（与 W1.x 同源）；"风让动能增至 5 倍"作为**上限档**登记，不作默认 | —— |
| H6 | 默认档零影响 + 反证：关掉冰雹 ⇒ 逐位不变 | 关掉后读数变化 ⇒ 判红 |
| H7 | 每 tick 开销给 ms 读数，且**不许进面元循环**（W1.1b 的教训：每子步一个标量 +20%，塞进面元循环 15×） | 放进面元循环 ⇒ 判红 |

## 5. 完全模拟（L4）：另一个层次，超级后期

### 5.1 代价量级（可核）

| 口径 | 数字 | 证据 |
|---|---|---|
| ECMWF 全球 1 km（Summit 960 节点 / 5760 MPI × 28 线程） | 5.4 s/时间步；约 1 模拟周/墙钟日；50 万节点小时；4 个月 3 小时一次输出约 450 TB（9 km 约 10 TB） | 【一手】 |
| COSMO 5.0（Piz Daint 4888 GPU） | 930 m：0.043 SYPD、596 MWh/SY；1.9 km：0.23 SYPD、97.8 MWh/SY | 【一手】 |
| 分辨率标度 | 50 km → 2 km 至少 ×25³ = 15000；浮点比数据搬运便宜约 100×（时间）/1000×（能量） | 【一手】 |
| 业务/研究阶梯 | 气候模式 50–200 km → 业务全球约 9 km → 显式深对流 O(1 km) → 浅积云层更细 | 【一手】 |
| 游戏尺度粗算 | 10 km 见方、100 m 格距、175 层 ≈ 1.8×10⁸ 格 → 约 0.1–0.2 s/步（**量级估计**，未含通信与 I/O） | 【估】 |

### 5.2 微物理：bulk / bin / 超粒子

- Morrison 2021 讲义（verbatim）：微物理 "can be 50% or more of the total cost in run time"；
  "Bin schemes about 10-100 times slower than bulk"；多矩比单矩 "~10-30% greater run time"；
  WRF 里每多一个预报量 "adds ~2% total run time"；深对流必须能表示 dense rimed ice（graupel or hail）。【一手】
- bin 显式分档（典型几十档、相邻档质量按倍数递增）；欧拉 bin 有数值扩散 → 分布人为展宽、
  加速小→大滴增长；拉格朗日超粒子能表达随机碰并与"幸运滴"，经验规则是每格点数百个超粒子。【二手】
- **超粒子法**（Shima 等 2009，QJRMS 135, 1307）："the computational cost of SDM becomes lower than
  the spectral (bin) method when the number of attributes ... becomes larger than some critical value,
  which we estimate to be in the range 2~4"。【一手】
- 在 LES 里微物理**不是**主要成本（DALES：微物理 6.3%、Poisson 28.1%、辐射 12.1%）。【二手】
- **未查到**每格点每步的绝对微秒/FLOP 数——公开文献只有相对倍数。⇒ 判据里不许写"每格点 X 微秒"。

### 5.3 化学耦合（与那个化学仓的关系）

- 气溶胶作为 CCN/INP 决定云滴数浓度、冰核化与降水/冰雹效率，是云微物理的**输入**而非可选项；
  WRF-Chem + MOSAIC 已把谱 bin 微物理与气溶胶化学耦合（Gao 等 2016）。【二手】
- 成本：DALES 把化学列为可选模块，考虑化学物种时标量数从 2 增到几十个 → 内存与带宽按倍数上涨。【二手】
- ECMWF 1 km 那篇也把 "coupling to ocean, waves and atmospheric chemistry" 列为未来工作。【一手】
- 结论：**化学不是这条线的可选项，而是把它推到 L4 的原因之一。** 本文不设计化学仓的接口（用户口径：先不用管）。

### 5.4 AI 气象是预报，不是模拟

- GraphCast（Lam 等，arXiv:2212.12794）："predicts hundreds of weather variables, over 10 days at
  0.25 degree resolution globally, in under one minute"；"significantly outperforms the most accurate
  operational deterministic systems on 90% of 1380 verification targets"；"trained directly from reanalysis data"；
  "Traditional numerical weather prediction uses increased compute resources to improve forecast accuracy,
  but cannot directly use historical weather data"。【一手】
- 结论：AI 气象是**数据驱动预报**，产出格点气象要素，**不产出体积云或冰雹物理**，不能当"完全模拟"；
  但它可以作为**初始场/边界条件**的来源（这正是 MSFS 的做法）。

### 5.5 初始场与边界条件

- 没有真实初始场与侧边界，就只是"看起来像"的天气；数据同化（METAR/TAF/雷达/卫星）是另一条成本线。
- MSFS 的做法（数值预报下发 + 游戏内渲染）是 L4 之外**最现实的"看起来像现实"的路**，
  但它依赖外部数据源与网络。

### 5.6 L4 门槛清单（要开这一档必须先有）

1. 能跑云解析的流体核（非静力；可压缩或低马赫数解耦），格距 ≤ 1 km、时间步秒级。
2. 一套微物理（bulk 起步，bin/超粒子作研究档），且质量与能量守恒可判。
3. 辐射与陆面/海洋耦合（否则云只是装饰）。
4. 气溶胶/化学输入（CCN/INP）。
5. 初始场与侧边界的数据同化或再分析接入。
6. **可复算性口径事先说清**：WRF 官方要求在不同进程数下做位级可复算检查并固定编译优化；
   WRF-JAX 与 WRF 的比对口径是**全场 RMSE**（不是位级一致）——两者不可混用。
7. 成本与能耗预算（SYPD 与 MWh/SY 口径）+ "我们买得起哪一档"的拍板。

## 6. 顺序建议

- **不改** `WEATHER-ROADMAP.md §6` 的顺序（风 → 雨 → 雪 → 极端事件）。
- 本文只加两条：
  1. 体积云属渲染侧，最早只能在 **L1/L2** 落地（不需要物理仓先做完）；
     **L3** 的云状态与冰雹参数要等 W1.x / W2.x 的状态真源稳定。
  2. **L4 不排期。**
- 若只想先要"看起来像极端天气"：L1（噪声云 + 天气图）→ L2（光线步进）→
  冰雹用 §4.5 的随机重采样数据集喂参数，是**不碰物理仓热路径**的最短路径。

## 7. 待核清单（查不到 ≠ 没问题）

1. 二手来源称 H14（Heymsfield, Giammanco & Wright 2014，GRL 41, 8666）实测 10 cm 冰雹终末速度可 > 50 m/s，
   与 2018 拟合外推的 25–32 m/s 相差近一倍——**两者不能同时成立**，判据里不许混用；该条**未逐字核对**原文。
2. 云与体素深度合成的可复算边界判据（§3.5 的 C4）未定。
3. bulk vs bin 的**绝对**成本（每格点每步微秒/FLOP）无公开可核数据，只有相对倍数。
4. Gao 等 2016 的 bin 档数（33 档、相邻档质量翻倍）未逐字核对。
5. Ghost of Tsushima / Sea of Thieves / God of War / MSFS / Cities: Skylines 2 的数字均为二手转述。
6. HAILCAST 自身的算力开销与其在 WRF 中的分辨率要求未查到具体数字（只知"要 convection-allowing"）。
7. UL 2218 与 ANSI/FM 4473 的具体冲击能量档位未逐字核对（只核到"钢球 vs 冰球"这一条口径差）。

## 8. 参考（Sources）

体积云 / 渲染

- [Nubis 2015 ARTR（Schneider & Vos，Horizon Zero Dawn）](https://advances.realtimerendering.com/s2015/The%20Real-time%20Volumetric%20Cloudscapes%20of%20Horizon%20-%20Zero%20Dawn%20-%20ARTR.pdf)
- [Nubis 2017 ARTR（Decima）](https://advances.realtimerendering.com/s2017/Nubis%20-%20Authoring%20Realtime%20Volumetric%20Cloudscapes%20with%20the%20Decima%20Engine%20-%20Final%20.pdf)
- [Nubis Cubed 2023 ARTR（Schneider）](https://d3d3g8mu99pzk9.cloudfront.net/AndrewSchneider/Nubis%20Cubed.pdf)
- [Frostbite 2016 课程（Hillaire，天空/大气/云）](https://media.contentapi.ea.com/content/dam/eacom/frostbite/files/s2016-pbs-frostbite-sky-clouds-new.pdf)
- [Hillaire EGSR 2020（CGF 39(4)，DOI 10.1111/cgf.14050）](https://doi.org/10.1111/cgf.14050)
- [Hillaire SIGGRAPH 2020 着色课程讲义](https://blog.selfshadow.com/publications/s2020-shading-course/hillaire/s2020_pbs_hillaire_slides.pdf)
- [Ghost of Tsushima ARTR 2021（Patry）](https://advances.realtimerendering.com/s2021/jpatry_advances2021.pdf)
- [Sea of Thieves 云（Ang & Catling，SIGGRAPH 2018）](https://doi.org/10.1145/3214745.3214820)
- [God of War 交互风 ARTR 2019（Feeley）](https://advances.realtimerendering.com/s2019/Feeley-Advances_in_RTR-Interactive_Wind_in_God_of_War-web.pptx)
- [MSFS × meteoblue 供数](https://business.meteoblue.com/articles/microsoft-flight-simulator-partnership-meteoblue)
- [Cities: Skylines 2 开发日志 #8（Climate & Seasons）](https://forum.paradoxplaza.com/forum/developer-diary/development-diary-8-climate-seasons.1593180/)
- [Tatarchuk & Isidoro 2006 实时雨渲染](https://advances.realtimerendering.com/s2006/Tatarchuk-Rain.pdf)

冰雹

- [Heymsfield 等 2018，JAS（graupel/hail 终末速度·质量通量·动能）](https://opensky.ucar.edu/system/files/2024-08/articles_22069.pdf)
- [Brennan 等 2025，NHESS 25, 3693（DOI 10.5194/nhess-25-3693-2025）](https://doi.org/10.5194/nhess-25-3693-2025)
- [Brennan 等 2025 冰雹条带数据集（DOI 10.3929/ethz-b-000745185）](https://doi.org/10.3929/ethz-b-000745185)
- [Adams-Selin 等 2019，WAF 34(1)（DOI 10.1175/WAF-D-18-0024.1）](https://doi.org/10.1175/WAF-D-18-0024.1)
- [SPC SHiP 说明页](https://www.spc.noaa.gov/exper/soundings/help/ship.html)
- [Allen 等 2020，Rev. Geophys.（Understanding Hail in the Earth System）](https://doi.org/10.1029/2019RG000665)
- [Giammanco 等 2015，JTech（冰雹硬度，DOI 10.1175/JTECH-D-15-0081.1）](https://doi.org/10.1175/JTECH-D-15-0081.1)
- [Waldvogel 等 1978，J. Appl. Meteor. 17, 1680（冰雹动能）](https://ui.adsabs.harvard.edu/abs/1978JApMe..17.1680W/abstract)
- [Mobasher 等 2022，Eng. Fract. Mech.（冰雹撞击金属屋面）](https://doi.org/10.1016/j.engfracmech.2022.108688)
- [FM Approvals 4473（冰球冲击测试标准）](https://www.fmapprovals.com/-/media/Feature/Approval-Standards/4473-pdf.pdf)

真实模拟 / 微物理 / AI

- [Wedi 2020，ECMWF Science Blog（全球 1 km 基线）](https://www.ecmwf.int/en/about/media-centre/science-blog/2020/baseline-global-weather-and-climate-simulations-1-km)
- [Fuhrer 等 2018，GMD 11, 1665（COSMO 4888 GPU，DOI 10.5194/gmd-11-1665-2018）](https://doi.org/10.5194/gmd-11-1665-2018)
- [Morrison 2021，NCAR WRF Users Workshop（微物理成本）](https://www2.mmm.ucar.edu/wrf/users/workshops/WS2021/presentation_pdfs/morrison.pdf)
- [Shima 等 2009，QJRMS 135, 1307（超粒子法，arXiv physics/0701103）](https://arxiv.org/abs/physics/0701103)
- [Khain 等 2015，Rev. Geophys. 53, 247（bin vs bulk 综述）](https://doi.org/10.1002/2014RG000468)
- [Gao 等 2016，JAMES（谱 bin 微物理 + MOSAIC，DOI 10.1002/2016MS000676）](https://doi.org/10.1002/2016MS000676)
- [GraphCast（Lam 等，arXiv:2212.12794）](https://arxiv.org/abs/2212.12794)
- [WRF-JAX（arXiv:2610.35095）](https://arxiv.org/abs/2610.35095)
- [Bitwise Reproducibility as an Incomplete Correctness Signal（EarthArXiv 2026）](https://eartharxiv.org/repository/object/13757/download/24319/)
