# 复现配方汇编（RECIPES.md）

> 全部基准/复现的命令行，Windows Git Bash + `CARGO_TARGET_DIR=C:/vxl-wl-target`。
> 所有配方都要求 release；确定性判定用同机双跑四哈希（ADR 0004）。
> **路径口径（2026-09-30）**：仓库与 `physarena` 已从 `D:\开发\` 迁到 `D:\KF\`，本文件内
> 全部命令行按新路径改写；`C:/vxl-wl-target*` 三个 target 目录未动（历史日志里的旧路径
> 按原文保留，不再逐条追改）。引用前先 `Test-Path`。

## 门禁链（每次源码改动落地前，ADR 0005）

**一条命令版（推荐）**：`bash scripts/gate_all.sh` —— 主仓静态门（fmt / clippy / **doc** /
test / vocab / discipline / god / deps_lock / ci_shape / typos）+ 行为门 + 金样门全跑，
逐项贴退出码、任一失败先打日志尾部再非零退出（`SKIP_GOLD=1` 可跳过金样门）。
⚠️ 跑它时**别编辑源码**、**别并发其它 cargo 构建**（两条都踩过，见文末）。
下面展开的是它内部逐步跑的东西：

> ⚠️ **先读 `KNOWLEDGE.md` §1.9「门是量具，不是目标」（2026-10-06 定调）**：门禁/棘轮/台账是
> **测量**工具，不是目标。一个改动要么**改设计**、要么有**实测收益/缺陷修复**；两者都不是就别做。
> 为了让门变绿去改测试断言 / 放宽阈值 / 挪方法凑数字，都算**把门拆了**。PR 模板第一问就是这条。

```bash
cd "/d/KF/BSHSQ"
export CARGO_TARGET_DIR=C:/vxl-wl-target
cargo fmt --all
cargo test --release > /tmp/test.log 2>&1; echo "test=$?"
cargo clippy --workspace --all-targets -- -D warnings > /tmp/clippy.log 2>&1; echo "clippy=$?"
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --workspace > /tmp/doc.log 2>&1; echo "doc=$?"
bash scripts/vocab_scan.sh . > /tmp/vocab.log 2>&1; echo "vocab=$?"
/c/vxl-wl-tools/typos.exe . > /tmp/typos.log 2>&1; echo "typos=$?"
```

**2026-09-29 补 `doc` 一步**：CI 的「静态 (文档/强化 lint)」跑的是
`RUSTDOCFLAGS=-D warnings cargo doc`，而本地门链此前**没有同款** ⇒ 出现了一次
「本机全绿、CI 红」——把**私有**模块 / 私有方法写成文档链接（`` [`…`] ``）时只有 rustdoc
看得见（clippy 不管）。口径与 CI 逐字相同（`--no-deps` + 同一份 `RUSTDOCFLAGS`）。

注意：**输出重定向 + 显式 `$?`**（管道会吞退出码，fb51911 事故）；日志文件先看尾部。
**2026-09-15 更正**：clippy 这一项此前若干轮是**红的**（`solve_constraint` 8 参数漏挂
`#[allow(clippy::too_many_arguments)]`，`normal_inner` 落地时引入、非本轮）——已按仓库
同风格补挂，门禁链现在真的五项全绿。凡是"门禁全绿"的结论都必须**逐项贴退出码**，
不能只看 test。

## 等 CI（推送之后；**别用 Start-Sleep 盲等**，2026-10-04 立此条）

**实测口径**（run 37207498589，合 main 那次全量）：整轮 wall-clock **26 分 14 秒**，其中
关键路径是 matrix 的 `Test（工作区）` **一步的编译** —— cargo 自报 `Finished release in
23m 05s`（MSVC 行；GCC 9m 33s / Clang 11m 58s），而 384 个用例的**执行是秒级**；其余 18 个
job 全在 7 分钟内收口。⇒ 等 CI 的正确姿势是**事件驱动**，不是按分钟切片睡觉：
`Start-Sleep 720` 一跳 12 分钟，CI 早就收口了人还在睡，26 分钟能等到 40 分钟。

**2026-10-08 复测（run 37746191756，main push 全量；逐 job 时长）**：整轮 28.6 min，
**门在 21.4 min 就出结果了**（`汇总（提交门）` 08:14:20 完成，只等最慢的承重 job），
之后的 7 分钟是**报告层尾巴**。关键路径 = **MSVC release 编译 20.6 min**；覆盖率 job 自己跑
**28.6 min**（全 workspace + llvm-cov）。其余：Clang 10.3 / GCC 9.9 / debug 档 7.5 /
确定性四档 ≤2.3 / 静态层 ≤1.2 / ASan·TSan·loom·miri ≤1。
⇒ **结论：不要为这 7 分钟去动 CI**（覆盖率不进任何门，`continue-on-error`；砍它只省尾巴，
不缩短判定）。真要缩短判定，得动 **MSVC 那条 release 编译**（20.6 min）—— 那是"门要覆盖哪几个
编译器"的设计取舍，不是配置调参。数据留档，等有明确收益诉求再动。

```bash
cd "/d/KF/BSHSQ"
gh pr checks <PR号> --watch                 # 收口即返回（默认 10s 刷新；-i 可调）
gh run watch <run-id> --exit-status         # 无 PR 时（workflow_dispatch / main 推送）
gh run list --limit 5                       # 分不清"排队"还是"在跑"时先看 status
```

- **只等 PR 那一条 run**：分支推送已不再触发全量（`on.push` 收窄到 main，理由见 ci.yml
  成本注释 ⑤），同一 commit 双份 20 个 job 的时代结束了。
- 非 watch 的 `gh pr checks` 在仍有 pending 时**退出码 8**（不是失败）——写进脚本时要按
  8/0/其它三档判，别把 8 当红。
- 卡住先看是排队还是执行：`queued` 久 = 并发额度被占（本仓一轮要占 20 个 job），
  不是代码问题；`in_progress` 久 = 大概率就是 MSVC 那 23 分钟编译。
- **别拿"等 CI"当免跑本地的理由**：本地一条命令 `bash scripts/gate_all.sh`（热态 3–4 分钟）
  永远先跑；CI 是复核，不是第一道。⚠️ 2026-10-06 更正：`.git/hooks` 里**并没有**装 pre-push
  钩子（`git config core.hooksPath` 也空）⇒ 这一步**靠自觉**，不会自动发生。
- **`GPU_TESTS=1` 才跑 GPU 用例**（2026-10-06 加）：`vxl-phys-gpu` 的**适配器初始化在本机偶发
  "自旋不返回"**（实测 14 个测试二进制跑到第 14 个卡死、CPU 100%、零断言失败；`timeout` 掐掉后
  再单跑同一个仍会卡），**CI 侧无适配器本来就跳过** ⇒ 默认跳过（口径与 CI 对齐），要跑就
  `GPU_TESTS=1 bash scripts/gate_all.sh`（带 `timeout 300` + 重试 ≤3）。详见 issue #30。
- **"静态 (文档/强化 lint)" 偶发红 = bin 与 lib 抢同一份 doc 目录**（2026-10-12 定根）：报错形如
  `error: ".../target/doc/vxl_phys/struct.X.html": No such file or directory` +
  `couldn't generate documentation: I/O error`，且它前面**一定有**
  `warning: output filename collision at .../doc/vxl_phys/index.html`。根因：`vxl-phys-cli` 的
  **bin** 名 `vxl-phys` 与 `vxl-phys` 的 **lib** 目标落点同名 ⇒ 两个 rustdoc 同时写同一个
  `target/doc/vxl_phys/`，谁先删谁先写看调度（本机同样的 warning，只是竞争没输）。已用
  `crates/vxl-phys-cli/Cargo.toml` 的 `[[bin]] doc = false` 根治；再看见这个报错，先查那行还在不在。

## 规模档门（2026-09-22 新增；**10 万+10 万档的唯一自动门**；2026-10-06 起**在 CI 里**）

```bash
bash scripts/gate_scale.sh              # 判据见下；已接线进 gate_all.sh 的 `step scale`
SCALE_STRICT=1 bash scripts/gate_scale.sh   # 计时按 >10% 严判（须**安静机**）
SCALE_FREEZE=1 bash scripts/gate_scale.sh   # 换代：打印可直接粘贴的冻结值块
SCALE_TIME_REPORT=1 bash scripts/gate_scale.sh  # **非参考硬件**（CI runner/旁证机）：计时只报不判
```

> ✅ **2026-10-06：搬进 CI**（`ci.yml` 的 `scale` job，与 `m1_islands` 的串并行哈希一致判据同 job）
> —— 它判的确定性量**跨机可比**，本就该自动；此前只在本地跑，等于每轮靠人记得手敲。
> ⚠️ CI 那一步带 `SCALE_TIME_REPORT=1`：runner 只有 4 vCPU（冻结值取自本机 8 线程）⇒ 计时实测
> **2.53×** 冻结值，按 `SPEC` §5 那台机器**不该判计时**。**确定性量照旧精确判**——首次上场它们
> **全部命中**，顺带证明 10 万档场景**跨平台逐位可复现**。

**判据分两类**（这是它的设计要点）：① **确定性量逐项精确断言**——NaN / 深穿透 / 峰值流形 /
warm 槽 / 峰值接触点 / 峰值候选 / 活跃 tick / 末态 awake（实测跨次**逐位一致**）；
② **计时量只报不硬判**——默认 >2× 红、>1.5× 黄（本机按协议**测不出 10% 级**，
要按 SPEC 的">10% 阻断"严判须 `SCALE_STRICT=1` + 安静机，或改用 `scripts/ab_perf.sh` 交错 A/B）。
**为什么有它**：`M1-EXIT.md` §2.3 登记过——规模档此前**没有冻结基线**，那条"劣化 >10% 阻断"
在规模档上是**空的**（会跑的自动门只有金样三场景与默认档 6×6×6）。

## 金样门（2026-09-21 新增；**保真/睡眠轴的唯一自动门**）

```bash
bash scripts/gate_gold.sh          # 一条命令；逐项打印退出码，失败即打诊断并非零退出
```

脚本做的就是下面四步（内部 `CARGO_TARGET_DIR` 默认 `C:/vxl-wl-target-gold`，可用
`CARGO_TARGET_DIR_GOLD` 覆盖；日志落 `/tmp/g_*.log`，可用 `GOLD_LOG_DIR` 覆盖）：

**CI 侧入口（2026-10-16 起两处，配方单一来源就是本脚本）**：`determinism` 档（三编译器
跑 m3/m4/m5 等冻结自检）+ **`gold-sample` job**（真化后**直接调 `scripts/gate_gold.sh`**、
push 与 PR 都跑、去掉 `continue-on-error`、并接进 `gates-summary.needs`）—— 此前的 CI 内联
配方（`… 0.01 4 …`）已删，不再与本地脚本漂移。

```bash
cd "/d/KF/BSHSQ/gold-sample"
export CARGO_TARGET_DIR=C:/vxl-wl-target-gold
cargo fmt --all -- --check                              ; echo "gold_fmt=$?"
cargo clippy --release -q -- -D warnings                 ; echo "gold_clippy=$?"
cargo run --release -q -- col45  600 16 0.01 4 3.0 30 4  ; echo "gold_col45=$?"
cargo run --release -q -- pile5  600 16 0.01 4 3.0 30 4  ; echo "gold_pile5=$?"
cargo run --release -q -- tower25 2400 16 0.01 1 3.0 30 16; echo "gold_tower=$?"
```

**为什么加它**：金样读数此前**只写在 `OPEN-PROBLEMS.md` 的 T5 行里、没有任何门看着**
⇒ 那行曾陈旧到与实际差一倍（入睡写 35/45，实测 45/45）都没人发现。
现在 harness **自带冻结基线自检**：与基线同配方时逐项比对，不符即打印 `❌ … ≠ 基线 …`
并 **`exit(1)`**（失败路径已验：把 col45 基线临时改成 46 ⇒ FAIL + exit 1）；
换任一旋钮（配方不符）则打印"跳过基线判定"并**照常退出 0** ⇒ 实验用法不受影响。
⚠️ 但**门里出现"跳过"即失败**（`exit 3`）：否则配方写错会静默全绿——
本脚本第一版就踩了（把场景名 `shift` 掉只当日志名用 ⇒ harness 收到的 argv 从 `600` 开始、
三个场景全跑错，而退出码全是 0）。

**冻结基线（2026-09-21 复测；全部为确定性读数——塔的 Δpos 已在 600/1200/2400/4800 tick
四点同值核过）**：

| 场景 | 配方 | 入睡 | 超阈（线/角/双） | 横向 `max|Δxz|` | 末态穿透（深 / 超 slop 点） | 历史 Δpos max / mean |
|---|---|---|---|---|---|---|
| col45 | `600 16 0.01 4 3.0 30 4` | 45/45 | 0 / 0 / 0 | 0.0016 m | 0.0000 m / 0 | 0.0034 / 0.0016 m |
| pile5 | `600 16 0.01 4 3.0 30 4` | 2000/2000 | 0 / 0 / 0 | 0.0032 m | 0.0000 m / 0 | 0.0041 / 0.0020 m |
| tower25 | `2400 16 0.01 1 3.0 30 16` | 2396/2500 | 0 / 1 / 0 | 0.0422 m | **0.0063 m / 383** ⚠️ | 0.0950 / 0.0572 m |

**换代规则（同 ADR-0004）**：有意改引擎而动了这些数 ⇒ 在 `OPEN-PROBLEMS.md` T5 记录
旧值/新值/理由，并同步改 `gold-sample/src/main.rs` 的 `frozen_baseline`（一处常量；
`Δpos` 用 1e-4 容差，入睡与超阈逐计数比对）。
**判据拆轴（2026-10-16）**：旧口径只有一条 `max|Δpos| ≤ min(0.1, 1%×场景高)`，而它的两项量的不是一件事——
竖向项量的是「**和参照一样软不软**」（Rapier 自己每层沉 ~7 mm、最深穿透 25 mm），横向项才是真·位置保真。
故 harness 现在**分三轴报告**：① **横向** `max|Δxz| ≤ tol`（保真，判据同上）；② **竖向** 末态最深穿透 ≤
`PhysConfig::linear_slop`（5 mm，**引擎自身契约**；穿透 > slop ⇒ 去穿透偏置恒不为 0 ⇒ 体永不入睡 = P20）；
③ **历史** `max|Δpos|`（只做漂移追踪，不再作判据）。`Frozen` 相应新增 `max_dxz` / `deep` / `n_over` 三个字段。
⚠️ **tower25 的竖向轴在当前口径下未达契约**（0.0063 m、383 个接触点超 slop）⇒ 判据行照打「⚠️ 超（已知 P20 债务）」、
**基线如实记录该读数**：本门管的是**漂移**（读数变了就红），不是阈值（P20 未修前不假装达标）。
⚠️ **2026-10-16 换代（回退）**：选点对称化变体 B/C 试过并**回退**（理由与全矩阵见 `EXPERIMENTS.md`「静置叠体」节末），
表格读数即回退后的原口径值（与 2026-09-21 那版逐位相同，仅新增拆轴列）；选点口径未变 ⇒ **三哈希不动**。
⚠️ 塔的 `Δpos` 口径＝**与 rapier 的位姿分歧**（只覆盖 n=16 参照体），且**与 tick 无关**
（四点同值）⇒ 是稳定的冻结基线，不是"越大越糟"的信号。
⚠️ 跑金样时**别同时跑其它构建**：Windows 会锁 `gold-sample.exe`，`cargo run` 报
`failed to remove file … os error 5`（本会话踩过一次）。

## 交错 A/B 性能对拍（`scripts/ab_perf.sh`；**唯一可信口径的可执行版**）

```bash
bash scripts/ab_perf.sh <旧ref> <轮数> <grep 模式> <命令…>
# 例：A/B 一次求解热路径改动（抓窗口均值的 ns/点）
bash scripts/ab_perf.sh HEAD~1 5 'ns/点' \
    cargo run --release -q -p vxl-phys --example m1_islands -- 12000 60 8
```

**为什么是它**：本机单跑同码漂移可达 ±5%，并发开发时**同一场景墙钟方差实测 ±25%**、
连"归一化的 ns/点"跨会话都能从 **31 跳到 188**（6×）⇒ "改前跑一次、改后跑一次"分辨不出
5–10% 的改动（C4/C7 两条候选就是这么被噪声吃掉的）。协议＝旧 ref 放只读 worktree +
独立 target、两臂**交替**跑 N 轮、**成对**比较（负载漂移在交替中抵消）。
脚本把它固定下来：自动建/删 worktree（**只删链接工作树**，护栏见脚本注），
每臂先编一次预热，打印逐轮读数 + 两臂均值/极差 + 比值，并**自动判 `inconclusive`**
（均值之差 ≤ 两臂极差 ⇒ 明说"测不出"，不许报假收益）。

**判读纪律**：① 只有差异**明显大于两臂极差**才算结论；② 结论要**与行为门同批**核对
（`m0_gates`/`determinism`/金样门）；③ 性能结论**必须附机器与并发状态**（本仓有并发开发者）。

## 行为门（三命令四哈希）

| 场景 | 命令 | 基线（2026-09-15 立；两条哈希值 2026-10-06 随 **#6** 换代刷新 —— `#107` 的各轴独立 fat 盒是**逐位中性**，只动了 `gate_scale` 的峰值候选，见下方换代链） |
|---|---|---|
| 门槛 + 压力 | `cargo run --release -p vxl-phys --example m0_gates` | 门槛（只判 PASS + 双跑一致，**哈希未进门链**）现值 `0x05f06bcbd50dcf74873c136f76b6b177`、末态活跃 12；压力 `0xbc8a7d25bbedbcee4abf8ec398ae930c`（report-only，`gate_all.sh` grep 的就是它） |
| 确定性 | `cargo run --release -p vxl-phys --example determinism` | `FINAL_HASH=0x8c5c8fc941281fd6563ad7fdc7cf8b6c`（10 轮逐位一致；**2026-10-14 换代**：陀螺项，旧值 `0x655cdbf4…`，见换代链） |
| T4 碎片雨 | `cargo run --release -p vxl-phys --example m1_islands` | 解算扩展 ≥3×（实测 4.39×）+ 串行/并行末态哈希逐位一致。**别加 `--` 参数**：会被当成第一个位置参数（clusters），4000 会跑到 ticks 上 |
| **默认档长跑稳定性**（新增 2026-09-20） | `cargo test --release -p vxl-phys --test default_tier_stability` | 两个测试：① 冻结读数 `top_y 2.7285 / Σv² 1.8124 / awake 216 / manifolds 919`（6×6×6、3000 步、默认档，两次连跑逐位一致；**2026-09-21 换代**，旧世代 `2.7223 / 2.1488 / 216 / 835`）；② **金丝雀**——降到 4 扫掠必须明显不同（实测流形 919→455、Σv²→2.2089、清醒→188、top_y→2.7347），否则场景不灵敏、门无效。**为什么要它**：金样配方自带 `16` 迭代 ⇒ 默认档（6 扫掠）的改动**金样门看不见**（`EXPERIMENTS` 记过的覆盖缺口）。改动默认档时更新那四个冻结值并按 ADR 0004 记换代理由；`--nocapture` 可读实际读数 |

**状态继承判据（2026-10-08 立；四文件九条，纯 CPU、秒级）**：位置桥 → 状态桥
（位置 + 速度 + 逐点质量）的验收，不需要 GPU 也不需要金样门：

```bash
cargo test -p vxl-phys-core  --test bridge_state_ledger      # 账：M·u / I·ω / 空段 = 未登记
cargo test -p vxl-phys-fluid --test state_inheritance        # 流体：解析对拍 + handoff 逐位 + 金丝雀
cargo test -p vxl-phys-soft  --test cloth_state_inheritance  # 布片：速度一 tick 生效 + 钉住位不被解锁
cargo test -p vxl-phys-splat --test splat_state_bridge       # 喷溅：核中心搬运 + 速度槽口径
```

⚠️ 三条读法（对应实测踩过的坑）：① **求和量**（总质量/动量）只能给相对容差 ——
逐点累加与 `n·m` 差 1 ulp；② 对称场景的**横向角动量**是 f32 抵消残差（~1e-9）⇒ 给绝对容差，
别拿合成向量算相对误差；③ "位置桥清速度 ⇒ 动量为 0"是**金丝雀**（它必须与状态桥可分辨，
否则动量判据恒真）。细节见 `KNOWLEDGE.md` 的 2026-10-08 段。

**风 × 液（表面驱动）判据（2026-10-08 立；三文件五条，秒级）**：气动域当介质场 + 液面表面驱动：

```bash
cargo test -p vxl-phys-aero  --test medium_field    # 空气 `MediumField`：均匀/关档/运动学 + 动量槽
cargo test -p vxl-phys-fluid --test wind_surface    # 单粒解析对拍 + 内部逐位不动 + 双向账
cargo test -p vxl-phys        --test wind_liquid    # 门面 A/B：顺风档 vs 零风档 + 表面领先内部
cargo test -p vxl-phys-splat --test splat_mass      # 核质量 = 场的积分质量（144³ 中点法对拍）
cargo test -p vxl-phys-splat --test splat_particles # 粒子域运动步：自由落体闭式 + 贴面静置 + 穿地金丝雀
cargo test -p vxl-phys-splat --test splat_pressure  # 自场压力：互斥/动量守恒/关档 + 扫距 + **内聚**（平衡点对拍）
cargo test -p vxl-phys-splat --test splat_viscosity # 自场黏性：等速度逐位不动 + 只耗散 + 动量守恒
cargo test -p vxl-phys-splat --test splat_grid_parity # 候选网格 vs 全扫逐位一致（含混合尺度对抗 + 动力学档；稠密/局部两场景扫描只报数）
cargo test -p vxl-phys --lib splat_dynamics          # 门面接线：真体素地板静置 + 关档逐位不动 + 确定性
cargo test -p vxl-phys-terrain --test voronoi_parity # 快速销毁：归属图 vs 朴素逐位一致 + 成本扫描（只报数）
cargo test -p vxl-phys --test determinism_flag_inert # §4.14 契约：strict_determinism=false 不改变行为
```

**真实性基准（R1–R7，2026-10-09 落地；机器无关 ⇒ 进 CI 判据）**：

```bash
bash scripts/gate_bench.sh .            # 15 项不变量判据（CI 同款；首次编译后每次约 2 s）
bash scripts/gate_bench.sh . --strict   # 与 bench/baselines/realism.jsonl 逐字对拍（跨机复现验证）
python3 bench/sweep_scale.py target/release/examples/m1_scale 1 600 16 20 \
        10 50 100 500 1000 2500 5000    # 体数扫描 10→5000（E-REF 报告项，不判红）
```

⚠️ 基线换代必须成对改 `bench/baselines/realism.jsonl`，并在 PR 里写清"旧值 → 新值 + 原因"
（这七个量是**真实性回归门**，基线静默漂移等于门失效）。

⚠️ 阈值口径（`SurfaceDrag::surface_ratio = 0.9`）是**实测标定**的：内部残差亏 ≤1e-4·ρ0、
表面亏 ≥0.4·ρ0；严格 `ρ < ρ0` 会把整块当表面（实测退化成整体拖拽 0.108 m/60 tick）。
**双向那一半**（`AeroConfig::air_mass > 0`）的判据是两条账：`ΣΔp_水 + M·Δv_大气 = 0`
（动量闭合）与 **总动能不增**（阻力只耗散、不造能）—— 后者是"继承半速被否"那类能量源的通用判据。
细节见 `KNOWLEDGE.md` 的 2026-10-08 §D。

**2026-09-15 参与式降点换代**（`vxl_phys_solver::point_reduce_after = 3`）：
`0x6219d186…` / `0x63e5eb35…` / `0xd8601988…`（当前）←
`0x4dcf5d46…` / `0x1e855f89…` / `0x3a8c778e…`（旧世代；把 `point_reduce_after`
改回 0 可逐位复现，A/B 对照用）。**旧世代回退法**：常函数改 0 → 重建 → 三哈希应逐位复现。

**关节族落地（2026-09-15，M2 首切片）三个门哈希未变**（关节不参与这些场景，
`PhysConfig` 新增 `joint_iterations` 字段对它们零影响）——哈希**不变**与换代一样要记录。

**2026-09-15 哈希换代链**（同日多轮标定，全部可回溯；新→旧）：
6 扫掠档（当前，`0x4dcf5d46…` / `0x1e855f89…` / `0x3a8c778e…`）→
世界逆惯量预积（`0x7d5f3723…` / `0x8984a075…` / `0x6120a78c…`）→
2 子步 × 5（`0xa53dc9d4…` / `0x8c680bca…` / `0x56e3f638…`）→
12×2 + 早退（`0x4efce595…` / `0x4426912b…` / `0xc5f12732…`）→
12×2（`0xa2b4a080…` / `0x72c6e73b…` / `0x98d32c4a…`）→
16×4（`0xbdf0cee6…` / `0x2cc8c488…` / `0x8142fe05…`）→
`0x443778a6…` / `0x067ed531…` / `0x7684f708…`。

**2026-09-21 换代：切向漂移回拉「只对粘着接触生效」**（`vxl_phys_solver` 的
`DRIFT_STICK_RATIO = 0.99`——滑动接触的锚点分离**就是**真实材料滑移，回拉会**抹掉真实滑动**
并因力臂 ∝ μ 地注入转矩，是角向残差的主项）：
门槛 `0x6219d186…` → **`0x6a932b44…`** · 压力 `0x63e5eb35…` → **`0x417be20a…`** ·
确定性 `0xd8601988…` → **`0x7acbdfac…`** · 默认档冻结 `2.7223/2.1488/216/835` →
**`2.7285/1.8124/216/919`**。
**换来的质量（同口径对照）**：金样三场景——塔超阈总数 483→**247**（其中角向 261→**122**，
tower 2000 tick 角向 202→**93**）、col45 Δpos 0.0118→**0.0048**、
pile5 **满睡 2000/2000**（基线 1980）且 Δpos 0.0157→**0.0059**；
默认档 `arena_bench pyramid --steps 3000` 最大穿透**不变**（−0.0199 m）、
Σv² 1.4718→**1.0517（−29%）**；`m0_gates` 末态活跃 51→**4**；arena 自检 **19/0/0**
（逐探针与基线相同）。
**代价**：塔 ms/活跃tick **+3.6%**（135.6→140.5）；`m0_gates` **瞬态**最大深度
0.2561→**0.6587**（末态深穿透仍 0）。
**注**：上表旧基线写的"末态活跃 0"是**陈旧读数**（同哈希下实测基线为 51），本次照实记为 4。
存档：`OPEN-PROBLEMS.md` P1（含可复现改动全文、四种变体 Pareto 对照、位置级路线为何关闭）。

**2026-09-21 第二次换代：子块睡眠（逐体入睡）**（`vxl_phys_solver` 的 `SUBISLAND_SLEEP`——
逐体计时 + 逐体入睡 + 带滞回的"实质相互作用"唤醒 + 求解期睡眠体按静态处理）：
门槛 `0x6a932b44…` → **`0x6536fa72…`** · 确定性 `0x7acbdfac…` → **`0x711be572…`** ·
**压力 `0x417be20a…` 与 T4 `0xb27cd6ff…` 未变**（那两个场景不入睡 ⇒ 睡眠规则无影响）·
**默认档四个冻结值未变**（`default_tier_stability` 三项精确断言仍通过 ⇒ 6×6×6 场景不受影响）。
**换来的质量**：塔 2400 tick、参考配方 `16/1/16` —— **超阈 483 → 1**、**入睡 0 → 2396/2500（96%）**、
**KE ~99 J → 1.2 J**；col45/pile5 仍满睡（位置相当）；`m0_gates` 末态活跃 4 → 5（同量级）；
arena 自检 **19/0/0**；长跑 2400 tick 稳定（y 带完整、最深 0.006）。
**代价**：塔 `max|Δpos|` 0.0849 → **0.0950**、`mean|Δpos|` 0.0504 → **0.0572**（约 +12%）。
存档：`OPEN-PROBLEMS.md` P1 与 `PLAN-solver-limits.md`「A」段（含 2.21% 的前提读数与三条实现要求）。

**默认档长跑场景复核（2026-09-21 补做——落地时漏掉的一环）**：按本仓协议，默认档的稳定性
由 `arena_bench <scene> --steps 3000` 守（不是金样）。A 落地后补跑，并**对可疑场景做了 A/B**：

| 场景（默认档 3000 步） | A 关 | **A 开** | 判定 |
|---|---|---|---|
| pyramid 最大穿透 / Σv² / 清醒 | −0.0199 / 1.4718 / 210 | **−0.0200 / 1.0550 / 197** | 穿透不变、Σv² **−28%**、**13 体入睡** |
| wall Σv² / 清醒 | 215.8091 / 198 | **215.8091 / 198** | **逐位相同**（A 对该场景无影响） |
| ballpit | — | 穿透 +0.0058、清醒 400/400 | 正常（球堆弹跳，本就不睡） |
| trimesh Σv² | **120 067** | **100 065** | ⚠️ 该场景能量本**极高**（**A 关时更高**）⇒ **非 A 所致**，A 反而 −17% |

⇒ **A 在默认档长跑上不劣反优**；trimesh 的高能量是**既有**现象（值得单独立项，与本改动无关）。

哈希按行为变化更新是**预期流程**（ADR 0004）：落地记录里必须显式写出新旧值与原因。

**2026-10-06 换代：高度场改用「速度自适应接触带」**（`#6` / `#106`；原题"把高度场整体搬进
provider 通道"这条形状已被 `#105` 否证 —— `World::terrain` 是**公开字段**、`dig` 在**原地**改它，
挪进 `Providers` 会让**挖洞对窄相不可见**）：
门槛 `0x6536fa72…` **未变**（反证：`m0_gates` 另一档 `gate_scene` **不含高度场**，一字未动）·
确定性 `0x711be572…` → **`0x655cdbf4…`** · 压力 `0x417be20a…` → **`0xc23b8190…`**
（verdict 仍 PASS、双跑一致）。实现 = 模块级 `phase::velocity_band`；`heightfield_pair` 每对算带
写进 `ws.inflate`，`hf.rs` 三处采样与 `mesh_pair::heightfield` 统一读 `skin + inflate`；
对拍 `hf_provider_dispatch_parity.rs` 三档两条路逐位一致。全文见 `OPEN-PROBLEMS.md` #6。

**2026-10-06 逐位中性（不是换代）：宽相 fat 盒各轴独立**（`#107`，issue #4）：
三哈希**一字未动**、金样三场景数值逐项相同；只改了 `gate_scale.sh` 的确定性冻结值 ——
**峰值候选 `1040623` → `401415`（−61.4%）**。记账口径：哈希不变也要记录，但必须写清"**这是
中性改动**"，别混进哈希换代链（本仓 2026-09-15 关节族落地同款先例）。

**2026-10-13 换代：CCD 旋转扫掠（检出 + 采样 + 姿态钳位；转动响应有意留白）**：
`determinism` `0x655cdbf4…` **未变** · 压力 `0xc23b8190…` → **`0x8e53107f…`**（健康读数一字未动）
· 门槛档 `0xe5e3bcbe…` → **`0x7f97f4af…`**（末态活跃 13 → 19、深穿透 tick 80 → 97、最大深穿透
0.659 → **0.409**；⚠️ 门槛档哈希**从来不在门链 grep 里**，所以它此前的文档值 `0x6536fa72…`
（2026-09-21，「末态活跃 = 5」）**早已过期**，本次按实测刷新）· 5 个 vxl 金样 + 3 个 Rapier
金样（col45/pile5/tower25）**读数相同** · `bench/realism-probe` 只动 R6 `sep_max`
`0.01368 → 0.01222`（`sep_p99`/`>5cm` 未变）。动因与实测全文见 `OPEN-PROBLEMS.md` P18；
`scripts/gate_all.sh` 两处 grep 已重钉。

**2026-10-13 换代（同日第二笔）：CCD 薄壳 TOI（扫掠 AABB 覆盖体体积 + 命中后二分细化**贴合时刻**）**：
`determinism` `0x655cdbf4…` **未变** · 压力 `0x8e53107f…` → **`0xbc8a7d25…`**（健康读数一字未动）
· 门槛档 `0x7f97f4af…` → **`0x05f06bcb…`**（与更早基线比：末态活跃 19 → **12**、深穿透 tick
97 → 85、最大深穿透 0.409 → 0.501、**唤醒翻转 9 → 7**）· 5 个 vxl 金样 + 3 个 Rapier 金样
（col45/pile5/tower25）**读数相同** · `bench/realism-probe` **两处**：R6（`sep_p50`
0.00331→0.00334、`sep_p99` 0.00984→**0.01057**（门 ≤0.012 仍过）、`sep_max` 0.01368→**0.01307**、
`>1cm` 0.750→1.900%、**`>5cm` 仍 0**）与 R9（触发 tick 5→**4**，仍在探针 ±1 容差内；碎块
108→**100**，且 **1 子步与 2 子步逐字相同**）。动因见 `OPEN-PROBLEMS.md` P18/P19；
`scripts/gate_all.sh` 的 grep 已重钉。
⚠️ **同日中间版的教训留档**：把停位收在**皮肤带边缘**（而不是贴合面）会让体骑在"窄相生成接触"
的阈值上 ⇒ 睡-醒抖动 `max_wake_flips` 9 → **13**（速率 0.9 → 1.3 **越线**，CI 三档确定性 + ASan 判红）
⇒ 改成二分到"表面真的贴上"（`depth ≥ 0`）后回到 **7**。**别再把 CCD 的停位放在接触带的边界上。**

**2026-10-14 换代：自由旋转的陀螺项 `ω × (Iω)`**（`crates/vxl-phys-integrate/src/gyro.rs`：
陀螺项 + **隐式中点** + 三条早退 —— 各向同性惯量 / 退化惯量 / **自由进动率快过 `dt` 能分辨的尺度**）：
`determinism` `0x655cdbf4…` → **`0x8c5c8fc9…`** · 门槛档 `0x05f06bcb…`、压力 `0xbc8a7d25…`、
`m3_collapse` `0x22ca32fb…` **三档一字未动**，门槛/压力**健康读数也一字未动**（末态活跃 12、
唤醒翻转 7、最大深穿透 0.50137）；门槛档 p50 0.548 ms、压力报告档 95.3 ms（都在前值噪声内）。
⚠️ **换代面为什么这么小**：早退①"**各向同性惯量**（球/立方体）⇒ `ω × (Iω) ≡ 0` ⇒ 与旧式逐位相同"
正好覆盖那几档场景里的体（都是立方体）⇒ 它们一字未动。
**读数**（`examples/free_rotation_probe.rs` + `tests/free_rotation.rs`，1200 步自由旋转）：
不对称盒 `max|ΔL|/|L|` **0.622 → 0.0232**（KE 漂 5e-6）、对称陀螺进动率 **0.000 → 3.600 rad/s**
（解析 `ω₃(I₃−I₁)/I₁` = 3.6 ✓）。
⚠️ **两条实测教训**：① **动能读数抓不到这个缺口**（`ω` 恒定 ⇒ KE 恒定）⇒ 判据必须看 **L 矢量**
（首版探针只量 `|L|` 模长，读数全 0）；② **显式格式被否证**（不对称盒动能 +323% 发散）⇒ 必须隐式中点；
③ **已知缺口**：极各向异性（细杆/薄板）+ 自旋偏离主轴时进动率 ≫ `1/dt`，两种格式都解不动 ⇒
按可分辨性**退回旧式**（`tests/ccd_energy.rs` ③ 的自旋细杆顶墙读数因此**保持 ×1.092 不变**，
不引入回归；`tests/free_rotation.rs` ④ 把它钉成缺口金丝雀）。全文见
`SURVEY-RIGID-HARD-CASES §1.2/§1.5`；`scripts/gate_all.sh` 的 determinism grep 已重钉。

**2026-10-07 补标准出口（非换代；不动任何哈希）**：`scripts/gate_scale.sh` 的分相位块加
**稳态尾窗**读数（口径 #1 说的"性能门窗口"此前没有出口）；新增 `scripts/gate_sparse.sh` =
`SPEC` §3「简单碰撞」档的标准入口（默认只报不判，`SPARSE_STRICT=1` 在**参考硬件**上判）。

金样（另用独立 target 目录，避免污染主缓存）：
`CARGO_TARGET_DIR=C:/vxl-wl-target-gold cargo run --release -p gold-sample -- <scene> 600 16 0.01 4 3.0 30 4`
——**第 4 个位置参数（substeps）必须是 4**，这是塔能站住的配方，勿改。
三场景：`col45` / `pile5` / `tower25`。

**M3 坍塌金样（vxl-only；2026-10-07 加）**：`cargo run --release -q -p vxl-phys --example m3_collapse -- 1200 64`
—— 悬空体素块（4×4×4 m / 0.5 格）预断裂成 **32 个多格碎块**、自由下落 **全睡**：
碎块 32 / 动态 32 / 清醒 0 / max_depth 0 / `hash 0x22ca32fb3d285c1f2d6a9979a3bc6577`。
**为什么不是「打塔」**：体素域是**静态地形** —— 打掉几格只会挖洞 + 生成碎块，剩下的格子仍是静态的
（实测：2×2×10 的塔被 8 m/s 炮弹打掉 8 格，塔纹丝不动）；要让「坍塌」成立必须让**碎块**成为主体。
入口两处：本机 `bash scripts/gate_gold.sh`（四场景 + fmt/clippy）、CI 的 **determinism 档**（顺带覆盖三编译器哈希一致）；
`gold-sample` 那条是 Rapier 对照、装不了体素破坏。

**M4 悬臂金样（vxl-only；2026-10-07 加）**：`cargo run --release -q -p vxl-phys --example m4_cantilever -- 600`
—— `0.4 m × 0.08 m`、8 段的布带**一端钉住**、重力下垂到稳态（结构固定 `Hard`、档位只调弯曲）：
**自由端 `(0.242911533, −0.312876701, 0.006574715)` / 垂度 `0.312876701` / 最大应变 `0.004290715`**，
判据是这三样的 **`f32` 位模式逐位相等**（基线存 `0x3e78bdcd / 0xbea03160 / 0x3bd770b6`、
垂度 `0x3ea03160`、应变 `0x3b8c9920`）—— 十进制往返对 7 位有效数字会失真，本轮踩过。
⚠️ **两个实测边界（别当 bug 重查）**：① 悬臂**不能太长**：1 m 的超软布会垂到根部之后
（自由端 `x` 跑到 −0.665），"自由端垂度"就不再单调可读；② **五档 α 在本场景几乎不敏感**
（垂度跨度 `0.3107–0.3158`，相对差 1.6% ⇒ 只作读数、不做判据）—— 布几乎完全下垂、重力主导；
要做出单调的"刚度档表"得换对 α 敏感的场景（更硬的弯曲档 / 拉紧的膜），属后续片。
入口两处：本机 `bash scripts/gate_gold.sh`（八项 + fmt/clippy）、CI 的 **determinism 档**。

**M4 旗飘金样（vxl-only；2026-10-07 加）**：`cargo run --release -q -p vxl-phys --example m4_flag -- 600`
—— `0.3 m × 0.2 m` 的旗面（xy 平面、6×4 格）**左列钉在旗杆上**，恒定风沿 **`+z` 垂直吹向旗面**
（Bridson 线化面元气动 + 升力）：**上角 `(0.009726089, 0.138242438, 0.288095951)` / 中点
`(0.081515007, 0.069782525, 0.275202096)` / 最大应变 `0.023623183`**；判据同悬臂（`f32` 位模式逐位：
`0x3c1f5a2d / 0x3e0d8f6d / 0x3e938150`、`0x3da6f157 / 0x3d8eea24 / 0x3e8ce74a`、`0x3cc18568`）。
⚠️ **旗是"动"的**（飘动不收敛到静止）：末态读数只对**同配方**逐位可复现，**不能当稳态解引用** ——
要稳态得改取时间平均（另一片）；两次连跑已确认逐位一致。
入口两处：本机 `bash scripts/gate_gold.sh`（八项）、CI 的 **determinism 档**。

**刚度档表（判据、不是金样；2026-10-07 加）**：`cargo test -p vxl-phys-soft --test cloth_stiffness_table -- --nocapture`
—— **四边钉住的方膜**（`0.2 m` 见方、6×6 格、**弯曲显式关**）+ 均匀重力 ⇒ **最大下垂**随结构 α
单调。实测（240 tick）：`0.010552 / 0.010559 / 0.010624 / 0.011255 / 0.012513`
（α = `1e-7 / 1e-6 / 1e-5 / 1e-4 / 3e-4`）—— **严格单调、相对跨度 18.6%**；
判据 = 非降 + **相对**跨度 > 10%（阈值为实测量级的一半）。
⚠️ **为什么不用悬臂做档表**：那里五档跨度只有 1.6% 且非单调（弯曲被重力完全压过，见上面 M4
悬臂段）⇒ 档表必须换**拉伸主导**的场景。绝对下垂只有 ~1 cm（布几乎不可拉伸）⇒ 判据看相对跨度。
入口：`cargo test --workspace --exclude vxl-phys-gpu`（CI 的 matrix job）自动覆盖，**不新增金样/门**。

**M5 溃坝金样（vxl-only；2026-10-07 加）**：`cargo run --release -q -p vxl-phys --example m5_dam_break -- 400`
—— 体素盆（地板 2 层 + 围堰 1 层、内域 `1.5×1.5 m`）+ **自由水柱** `0.25×0.25×0.65 m`（`6×6×14 = 504` 粒、
间距 `0.05`）贴 `−x` 围堰 ⇒ 失支撑坍塌、波前沿向 `+x` 推进。**判据（`f32` 位模式逐位）**：
粒子数 `504`、末态质心 `(0.204385415, 1.009601831, −0.181295320)`
（位模式 `0x3e514a69 / 0x3f813aa2 / 0xbe39a57b`）、末态最大 `x` `0.749411523`（`0x3f3fd96f`）。
两次连跑已确认逐位一致。
⚠️ **不是"驻留瞬态"断言**：自由柱坍塌本就该飞溅（`dam_break.rs` 头注写的分工），本档只钉
"同配方下流动形状可复现"。几何与演示 `examples/dam_break.rs` **逐字相同**（方便两处对照）。
入口两处：本机 `bash scripts/gate_gold.sh`（十项）、CI 的 **determinism 档**。

**M5 浮箱金样（vxl-only；2026-10-08 加）**：`cargo run --release -q -p vxl-phys --example m5_float_box -- 720`
—— 体素水槽（中心腔 `0.5×0.5 m`）+ **铸装水块** `[8,8,8]@0.05` + **轻盒**（`0.12 m` 立方、
密度 `300`）从**深潜位** `y = 1.10` 靠浮力上浮。**判据（`f32` 位模式逐位）**：粒子数 `512`、
末态盒心 `y = 1.213774323`（`0x3f9b5cf5`）、末态 `v_y = 0`（`0x00000000`）。
⚠️ **配方取 `720` 是实测选的窗**：180 tick 时盒子还在动（`v_y = −0.191`）、360 仍在动（`+0.057`）、
**720 起完全入睡**（`v_y` 精确 `0`），且 720 与 1200 的 `y` **逐位相同** ⇒ 取 720 才钉的是
"浮到平衡"而不是某一瞬间的相位。与 `tests/fluid_coupling.rs` 的分工：那里判**方向**
（浮/沉/干区对照），本档钉**数值**（同配方末态逐位可复现）。
入口两处：本机 `bash scripts/gate_gold.sh`（十项）、CI 的 **determinism 档**。

## 基准场景集（`arena_bench` 注册表：PhysArena 复刻 **67** + 本仓域 **9**；2026-10-08）

```bash
# 目录（按组；⚠️ = 与 arena 有差异注记 —— 运行时会把注记本身打出来）
cargo run --release -q -p vxl-phys --example arena_bench -- --list
# 单个场景：id 与 PhysArena 同名同参（同体数/同尺寸/同出生位姿/同材质；seed 20260915 的
# RNG 已按 mulberry32 逐位复刻），协议与 arena 基准窗同口径（60 Hz 固定步长、30 预热 + 180 测量）
cargo run --release -q -p vxl-phys --example arena_bench -- sphere-pyramid
# 全量（67 arena + 9 本仓域；含 32k 粒 SPH 档，总时长数分钟——建议逐场景套循环隔离日志）
cargo run --release -q -p vxl-phys --example arena_bench -- --all-arena
```

- **arena 复刻批（67）**：堆叠与结构 9 / 经典动力学 13 / 极端工况 12 / 碰撞形状 8 /
  约束与关节 12 / 破坏与流体 13（`havoc.ts` 的"假水"按 arena 原样 = 低摩擦球堆，
  **不是**本仓 WCSPH）。**与 arena 的偏差只有三类**，逐条在 `--list` 注记与运行时打印：
  ① 本仓无逐体阻尼 / 无逐体 ccd 开关（炮击类场景按**全局阈值 20 m/s** 打开 CCD）；
  ② 无 kinematic 体（`rotating-platform` 用「静态锚 + 转动马达 1.2 rad/s」等效，体数 +1）；
  ③ 无 sensor（`sensor-field` 的触发面板**已省略**，该场景不与 arena 对表）。
- **本仓域批（9，`dom-` 前缀）**：软体（布×风、绳×三角网）/ 流体（溃坝 504、浮箱 512、
  SPH 32³ 规模）/ 喷溅（σ=0.5 平场上的盒球）/ 破坏（Voronoi 预断裂、冲击挖洞）/
  耦合（刚-液-风三域溅水）。配方来源逐条写在注记里（对应仓内测试/示例，可直接对照）。
  `dom-carve-impact` 走**专用计时窗**（每步都调 `apply_impact_destruction`；
  通用 `bench()` 只调 `step()`，测不到破坏域）；弹速 12 m/s（源默认 8 压在阈值 8 上、
  实测窗口只挖 1 块）。
- 复刻口径两处**易错换算**已核对并在源码注释钉住：arena 的四元数分量写的是**半角**
  （`[0, sin(half), 0, cos(half)]` 的实际转角 = 2×half —— `stack-arch`/`domino-circle`/
  `stack-mixed-pile`/`destruct-fracture`），以及 `[sin(π/4), 0, 0, cos(π/4)]` 是**转角 π/2**
  （`piston-bank`/`gear-train` 的车轮/曲柄）。

## 求解成本定位（每点开销）

```bash
# 1) 固定/每扫掠两半分离：扫掠 = 2×iters（金字塔 phase 读数做线性拟合）
for k in 1 2 3 6; do cargo run --release -q -p vxl-phys --example arena_bench pyramid --iters $k; done
#    参考：2 扫掠 1010.6 µs / 4 → 1382.6 / 6 → 1664.9 / 12 → 2253.4 ⇒ 每扫掠 ≈124 µs、固定 ≈762 µs
# 2) 固定部分落在哪：读 `求解细分/步` 行（ImpulseSolver::last_detail_us = 建岛/约束构建/热启动/扫掠）
cargo run --release -q -p vxl-phys --example arena_bench pyramid
```

**改动级证据只用同进程交错 A/B**（跨时间点的绝对值差会被会话降频污染——本轮实测
同一份代码 40 分钟内从"构建 392 µs"漂到"490 µs"）：

```bash
cd /d/KF/physarena
npm run build:vxl && cp public/vendor/vxl/vxl_phys_wasm.wasm out/new.wasm   # 新构建
cd "/d/KF/BSHSQ" && git stash push -- crates/vxl-phys-solver/src/lib.rs crates/vxl-phys/examples/arena_bench/main.rs
cd /d/KF/physarena && npm run build:vxl && cp public/vendor/vxl/vxl_phys_wasm.wasm out/old.wasm  # 旧构建
cd "/d/KF/BSHSQ" && git stash pop
cd /d/KF/physarena && node scripts/vxl-simd-ab.mjs out/old.wasm out/new.wasm   # 3 轮交替 + 位指纹
```

要点：**别用 `git stash push -- <源码文件>` 做 A/B**——Mimosa hook 会按"Bash 直接写
源码"拒绝（stash 会改写工作区源码）。改用**只读 worktree** 检出旧提交，各自独立
target 目录：

```bash
cd "/d/KF/BSHSQ"
git worktree add "D:/KF/BSHSQ-old" <旧提交>
cd "D:/KF/BSHSQ-old" && CARGO_TARGET_DIR=C:/vxl-wl-target-old \
  cargo build --release -q -p vxl-phys --example arena_bench
# 交替跑两个二进制（3 轮），同温窗才有可比性：
OLD=C:/vxl-wl-target-old/release/examples/arena_bench.exe
NEW=C:/vxl-wl-target/release/examples/arena_bench.exe
for r in 1 2 3; do for s in pyramid ballpit; do
  echo "$s 旧 $($OLD $s | grep -o 'p50 [0-9.]*')  新 $($NEW $s | grep -o 'p50 [0-9.]*')"
done; done
git worktree remove "D:/KF/BSHSQ-old" --force   # 收尾
```

A/B 跑完必须 `npm run build:vxl && npm run build` 把 `public/` 与 `dist/` 都刷成
当前构建（否则浏览器测的是旧 wasm——本轮与上一轮都踩过）。**换代哈希的改动还要
过金样**（见下），两道门都贴读数才算过。

## 浏览器对拍自检（PhysArena，**21** 探针 × 9 引擎；2026-09-22 起）

```bash
cd /d/KF/physarena
npm run build:vxl && npm run build      # 刷成当前构建（先做，否则测的是旧 wasm）
(npx vite preview --port 4173 &)        # 自检脚本走 http://localhost:4173
ARENA_TAG=verify node scripts/arena-drive.mjs selftest   # 落盘 out/selftest-verify.json
```
**基线（2026-09-20 实测，当前 HEAD）**：vxl-phys = **19 pass / 0 degraded / 0 fail**。
形状四项全部转为**真实现**：`shape-capsule`（解析支撑 + 窄相解析最近点）、`shape-cylinder`
（多面体棱柱 + 桥/适配层接线）、`shape-cone`（新增 `Shape::Cone`，多面化）、
`shape-compound`（新增 `Shape::Compound`，窄相按子形状展开）。**关节 5/5 与稳定性 5/5 全过**
（含 `stability-sleep`）。同场：Rapier 19/0/0、Crashcat 18/1、Bullet 16/3、Havok 15/4、
cannon-es 15/4、Jolt 13/6、PhysX 13/6、Oimo 10/9。脚本另报 1 条资源加载失败（HTTP 未找到；
判定"失败项 0"，不影响结论）。

**✅ 2026-09-22 复测（探针 19 → 21；wasm 按上面步骤由**当前 HEAD** 重建）**：vxl-phys =
**21 pass / 0 degraded / 0 fail**，**是 9 引擎里唯一全过的**。这次重建的靶子＝wasm 之后唯一的
引擎行为改动 **`a7482b4`（窄相 SAT 平局取 sep1）**——重建日志里 `vxl-phys-narrow` 确有重编 ⇒ 测的是新码。
新增/关键探针：`shape-wide-hull`、`shape-trimesh-sunk`（**陷网球体能否顶出**）、`shape-trimesh-hilly`
（起伏三角网静置高度）。其中 **`shape-trimesh-sunk` 其余 8 个引擎全 FAIL**、只有 vxl 通过
⇒ 这条是本仓「提供方深度契约 + 被埋体必须顶出」（P5/P6）的**浏览器侧独立验证**。

| 引擎 | pass / degraded / fail | boot |
|---|---|---|
| **vxl-phys (BSHSQ)** | **21 / 0 / 0** | 20 ms |
| Rapier 3D | 20 / 0 / 1 | 85 ms |
| Crashcat | 19 / 1 / 1 | 13 ms |
| Bullet (ammo.js) | 17 / 3 / 1 | 48 ms |
| Havok | 16 / 4 / 1 | 20 ms |
| cannon-es | 15 / 4 / 2 | 21 ms |
| Jolt Physics | 14 / 6 / 1 | 116 ms |
| NVIDIA PhysX 5 | 14 / 6 / 1 | 178 ms |
| Oimo.js | 10 / 9 / 2 | 6 ms |

（另报 1 条资源加载失败（HTTP 未找到）——与 2026-09-20 同，判定「失败项 0」，不影响结论；产物 `out/selftest-verify.json`。）
⚠️ 复测会**覆盖 `public/vendor/vxl/vxl_phys_wasm.wasm`**（构建产物；physarena 树里本就带改动）——
跑前先确认没人在用 4173 或正在构建（本仓与 physarena 都有并发协作者）。

**历史基线（同日早先，A9 收口之前）**：15 pass / 4 degraded / 0 fail（boot 4.5 ms）——4 项
degraded **全是形状近似**（capsule / cone 引擎侧没有这两种形状；cylinder 未接线；复合体退化为
AABB 角点并集凸包）。那正是 `TECH-SURVEY.md` §6 的 **A9**，当日四项全部收口。
⇒ **形状保真不再是本仓在浏览器对拍里的缺口**；下一步看的是稳定性/性能类探针。

## 高塔保真档：~~`16 / 1 / 96`~~ —— **2026-09-21 降级为备选/历史**

**⚠️ 本节已降级**：子块睡眠（逐体入睡，`SUBISLAND_SLEEP`）落地后，**塔在参考配方 `16/1/16` 下
就已睡到 96%**（超阈 483→1、KE 99→1.2 J）⇒ **不需要为塔单独加子步**。
下面的 `16/1/96` 读数保留为**历史与备选**（若将来关掉子块睡眠，或需要把塔推到 99%+ 时参考）。

**✅ 2026-09-22 再复测（子块睡眠之后）：塔有"最低全睡档 = `16/1/32`"**——只改 substeps：

| substeps | 末态入睡 | 全睡@tick | 超阈 线/角/双 | KE | \|v\|max | Δpos max/mean |
|---|---|---|---|---|---|---|
| `16/1/16`（参考） | 2396/2500（96%） | 从未（churn） | 0/**1**/0 | 1.2 J | 0.031 | 0.0950 / 0.0572 |
| **`16/1/32`** | **2500/2500** | ~2000 | 0/0/0 | **0.0** | **0.000** | 0.1247 / 0.0672 |
| `16/1/64` | **2500/2500** | ~2250 | 0/0/0 | **0.0** | **0.000** | 0.1327 / 0.0803 |
| `16/1/96` | **2500/2500** | ~200 | 0/0/0 | **0.0** | **0.000** | **0.1611** / 0.0950 |

⇒ ① **要"全睡 + 真静止"（KE 0.0、|v| 0.000）用 `32` 就够**，不必 64/96；
② ⚠️ **上面表格里 `16/1/96` 的 0.0817/0.0493 是子块睡眠**之前**的读数——代不同、不可与下表并列**
（当前代 `96` 的 Δpos 是 **0.1611**，反而最大）；
③ **Δpos 是"与 Rapier 的末态分歧"、不是精度**（两座塔都已停止）；**成本侧已专测**（交错 A/B ×3 轮、
600 tick、只改 substeps）：**`32` 比 `16` 更快 ~13%**（102.95 / 89.20 ms/活跃tick，轮间极差 1.7/1.0）
⇒ **"子步每翻倍 ×2"在本场景不成立**（更多子步 ⇒ 塔更安静 ⇒ 接触更少，还款超过多出的扫掠）。
⇒ **建议：高塔档取 `16/1/32`**——全睡 + 真静止 + 本场景更快，且比历史 `16/1/96` **便宜 3×**；
唯一更差的一项是"与 Rapier 的构型分歧"（0.1247 vs 0.0950）——若某验收以该分歧为准，则另议。
④ 平堆侧不退化：`col45`/`pile5` @sub32 仍 45/45、2000/2000 满睡，Δpos max 0.0050/0.0051。

**适用**：**高塔/高堆**（本仓的睡眠缺口场景）。**简单平堆不需要它**——见下面的对照。

```bash
cd "/d/KF/BSHSQ/gold-sample"
CARGO_TARGET_DIR=C:/vxl-wl-target-gold cargo run --release -q -- tower25 2400 16 0.01 1 3.0 30 96 - 0
# 注意：tower25 要**长跑**（2400 tick）才收敛；600 tick 时还在爬。
```

**读数（塔25、2400 tick、已落地粘着门下）**：

| 指标 | 基线 `16/1/16` | **`16/1/96`** |
|---|---|---|
| 超阈（线/角/双） | 191 / 261 / 31 | **0 / 0 / 0** |
| 阈值下 | 2017 / 2500 | **2500 / 2500** |
| 入睡 | 0 | **1475 / 2500（59%）** |
| KE | ~99 J | **1.4 J** |
| `max\|Δpos\|` | 0.0849（1200 tick 口径） | **0.0817** |
| **`mean\|Δpos\|`** | 0.0504 | **0.0493** |

⇒ **两项位置指标都优于基线，同时 59% 入睡**——即"维持现状"被支配。

**为什么是"塔专属档"而不是全局参考配方**（同档对照 col45 / pile5）：

| 场景 | `16/1/16`（现参考） | **`16/1/96`** |
|---|---|---|
| col45 600 | 45/45 睡、Δpos max 0.0048 | 45/45 睡、Δpos max **0.0053** |
| pile5 600 | 2000/2000 睡、Δpos max 0.0059 | 2000/2000 睡、Δpos max **0.0073** |

⇒ 简单平堆在 `16` 就已满睡，且位置**更准**（差值是 mm 级）⇒ **别为它们付 6× 代价**。
**按场景选档**：平堆/通用用 `16/1/16`；高塔用 `16/1/96`。

**代价与边界**：
- 子步是唯一轴，~~**代价每翻倍 ×2**~~ ⚠️ **2026-09-22：该"×2"在塔场景已不成立**（见上表后的交错 A/B：
  `32` 反而比 `16` **快 ~13%**——更多子步 ⇒ 塔更安静 ⇒ 接触更少）；**其他场景未测**，别外推。
  但**入睡后活跃 tick 归零**始终成立 ⇒ 稳态成本与"全程活跃"不是一回事，须按"睡眠后的活跃 tick"口径评估。
- ⚠️ **`inner=1` 需要足够子步**：`16/1/4` 会**发散**（KE 44 万 J，见 `PLAN-solver-limits.md`）。
- ⚠️ 长跑稳定性已在 2400 tick 上验过（y 带完整、最深 0.006）；**若升为任何默认仍需正式长跑门**。
- **本档是配方（金样侧），不动引擎默认** ⇒ 四哈希与 arena（它们测默认档）**不受影响**。

## 金样（保真度门，换代哈希时必跑）

```bash
cd "/d/KF/BSHSQ/gold-sample"     # 独立 workspace：-p 要在这里用
CARGO_TARGET_DIR=C:/vxl-wl-target-gold cargo run --release -q -- col45 600 16 0.01 1 3.0 30 16
# **参考配方（2026-09-20 起）= iters 16 / inner 1 / substeps 16**（同总扫掠数 256 下，
#   把预算从"重复扫"挪到"重新线性化"：残差与入睡两列同时变好，代价塔上 +30%）。
#   旧配方 16/4/4 的读数**按历史保留、不与新表混比**。
# 三场景 col45 / pile5 / tower25；判据：末态「全睡 + 最深穿透 ≈0 + y 带不塌」，
# 与 Rapier 同列对照。**本轮教训**：扫掠预积角向量改动时序 −3.8% 但让 col45
# 从 45/45 入睡退到 40/45 ⇒ 整项回退（见 EXPERIMENTS）。
```

**基线（2026-09-20 起，**参考配方 16/1/16**）**——600 tick 末态：

| 场景 | vxl 末态 | Rapier 同列 | 旧配方 16/4/4 对照 |
|---|---|---|---|
| col45 | **45/45 入睡**、KE 0.0、超阈 0、最深 0.000、y 带 [0.25, 2.25]（活跃 456/600 tick，**0.70 ms/活跃tick**） | 45/45、−0.000 | 45/45、KE 0.0（无变化） |
| pile5 | **1980/2000 入睡**、KE **0.1**、超阈 **0**、最深 0.006、y 带完整（**14.89 ms/活跃tick**） | 2000/2000、−0.000 | 1735/2000、KE 9.9 ⇒ **+245 体入睡、KE ÷99** |
| tower25 | **0/2500 入睡**、\|v\|max **0.091**、KE **103.5**、超阈 **483**、最深 0.008、y 带 [0.24, 12.20]（**136.6 ms/活跃tick**） | 2500/2500、KE 0.0 | 0/2500、\|v\| 0.224、KE 822、超阈 2206 ⇒ KE ÷8、超阈 ÷4.6（代价 +30%） |

⇒ 旧配方读数**一律按历史保留、不与本表混比**（跨时间点绝对值差会被会话降频污染，见上文）。
⇒ tower25 仍未入睡（超阈 483 体 × 单岛原子规则）是 `OPEN-PROBLEMS.md` P1 的已知缺口；
   **pile5 已接近满睡**（1980/2000）。

**⚠️ 参考配方的适用域：高摩擦（μ≥2.5）下 `16/1/16` 会垮 —— 已实测（2026-09-20）**：
`VXL_MU=2.5/3/4/5` + **col45**（45 体单列、**亚秒级复现**）从 **μ≥2.5 起整体垮塌**
（μ=5：KE 6752、y 带 2.25→0.80、Δpos 5.83 m）；μ=2.0 仍稳（45/45 睡、Δpos 0.0094）。
**同总扫掠 256、只改分配**（μ=5，col45）：

| 分配（iters/inner/substeps） | 重线性化次数 | μ=5 末态 |
|---|---|---|
| 16 / 4 / 4 | 4 | 30/45 睡、KE 0.4、y 带完整（稳） |
| **16 / 2 / 8** | 8 | **45/45 睡、KE 0.0（完好）** |
| 16 / 1 / 16 | 16 | **垮塌**、KE 6752、y 带塌到 0.80 |

⇒ ① 现行金样判据**只测 μ=0.5 ⇒ 测不出这个洞**，μ 档须进判据；
② 该失败**不随 dt 变小而消失**（substeps 64 更糟：y 带到 −121.98、KE 347 219），
   故**不是**积分稳定性极限；失败随重线性化次数增长（与"逐子步注入"同族）。

**⚠️ 另一侧的洞：`inner=1` 配**低子步**也会发散（2026-09-20）**：
`16/1/4`（inner=1、substeps=4）在塔 1200 tick 上 **KE 44 万 J**、y 带到 **−358** ⇒ **发散**。
⇒ **`inner=1` 需要足够的子步**（此前"inner=1 稳定"只在 substeps=16 测过 ⇒ 范围修正）。
**合起来看子步的稳定区随 μ 移动**：μ=0.5 需 substeps ≥ 8；μ=5 在 substeps=16 已破、
substeps=8 完好 ⇒ **`substeps=8` 是跨 μ 的稳健点**（这正是 `16/2/8` 的取值）。
**子步标度（窗口均值，塔 600–1200，inner=1）**：总超阈 1539(sub8) → 414(sub16) → **154(sub32)**，
比值 3.7×→2.7×（**减速**）；其中线性 561→168→18（加速崩塌）而角向 468→211→117（**减速 ⇒ 有地板**）
⇒ 角向残差**不能靠加子步消除**。

**`16/2/8` 在 μ=0.5 的实测（2026-09-20，候选替换配方；此前无读数）**：

| 场景 | 16/4/4（旧） | **16/2/8** | 16/1/16（现行参考） |
|---|---|---|---|
| col45 600 | 45/45、KE 0.0 | **45/45、KE 0.0** | 45/45、KE 0.0 |
| pile5 600 | 1735/2000、KE 9.9 | **2000/2000、KE 0.0** | 1980/2000、KE 0.1 |
| tower25 300 超阈 | 2206 | **1568** | 587 |
| tower25 600 超阈 / KE | — / 822 | **1476 / 326.6** | 483 / 103.5 |

⇒ **`16/2/8` 在旧配方与现行参考之间，且是唯一在高摩擦下不垮的档**：
塔残差 1476（比 16/1/16 差 3×、比 16/4/4 好 1.5×），但 **pile5 满睡 2000/2000（三者中最好）**
⇒ 若"格调统一、又要高摩擦鲁棒"是目标，**`16/2/8` 是 Pareto 更优的参考配方候选**；
塔残差与重线性化次数**单调**（2206 → 1476 → 483）⇒ 这是一条**可调的旋钮**，不是取舍。
（代价列未单独复测：同为 256 扫掠、重检测 8 次 < 16 次 ⇒ 应落在 105–131 ms/活跃tick 之间。）

**配方侧的"睡眠优先"替代（2026-09-20 实测，塔 300 tick）**——同**总扫掠数 256**
（`iters 16 × inner × substeps`）下，把预算从"重复扫"挪到"重新线性化"：

| 配方（iters / inner / substeps） | 每迭代扫掠 | \|v\|max | **超阈体数** | 阈值下 | ms/活跃tick |
|---|---|---|---|---|---|
| 16 / 4 / 4（现行保真配方） | 16 | 0.305 | **2206** | 294 | 105 |
| 16 / 1 / 16（睡眠优先） | 16 | 0.093 | **587** | 1913 | 131 |

⇒ 同扫掠数下**超阈体数少 3.8×**，代价 **+25%**（多出的 12 次检测很便宜，≈5 ms/次）；
⚠️ `|v|max` 是**离群指标**（子步再加到 32 时它反飙到 0.568，而超阈体数继续降到 277）
⇒ **判睡眠一律看"超阈体数"**。

**三场景验证（2026-09-20 实测，600 tick）**：

| 场景 | 现行 16/4/4 | **候选 16/1/16** | 判定 |
|---|---|---|---|
| col45 | 45/45 入睡、KE 0.0 | **45/45 入睡、KE 0.0、超阈 0** | 无变化（都满） |
| pile5 | 1735/2000、KE 9.9 | **1980/2000、KE 0.1、超阈 0** | **+245 体入睡、KE ÷99** |
| tower25 | 0/2500、超阈 2206 | 0/2500、**超阈 587** | 大幅接近（仍差 587 体） |

⇒ **"inner=1 会伤堆叠稳定性"这一风险被实测否掉**（col45 仍 45/45 全睡，pile5 反而多睡 245 体）
⇒ 这不是取舍：**残差与入睡两列同时变好**，代价 +25%（105→131 ms/活跃tick）。
**建议把 `16/1/16` 升为参考配方**：保真对拍若要跨时间比较，应在此配方下**重建基线**
（旧读数按历史保留，别混比）。
判据：四哈希（本改动不动引擎默认 ⇒ 应逐位不变）+ 金样三场景（本次已过）+ arena 19/0/0。

**保真档（2026-09-18 实测，用于"要更好的速度列/入睡列"时）**：把第 8 个参数
（`substeps`）从 4 加到 **8 或 16**——tower25 读数（同配方其余不变）：

| substeps | \|v\|max@400 | KE@400 | 最深 | 阈值下（可睡体）/2500 | 成本 |
|---|---|---|---|---|---|
| 4（默认） | ~0.29 | ~900 | 0.013–0.017 | 294 | 206 ms/tick |
| 8 | 0.162 | 301 | 0.009 | **1112** | ~2× |
| 16 | 0.170 | 109 | 0.008 | **2080** | ~4× |

⇒ 要更保真的读数用 `... 16 0.01 4 3.0 30 8`；**默认档不要换**（8B 侧回归不可接受，
理由见 EXPERIMENTS 末节）。

**保真档之二：无偏置末趟**（第 10 参 `stabilization`，0 = 关闭＝引擎默认；第 9 参是
`dump` 路径，实验时传 `-` ＝ 不转储）。它是 Rapier 的"带偏置趟 → 位置积分 → 无偏置趟"，
把去穿透偏置从**最终速度**里移除。
**当前最佳保真档 = `... 16 0.01 4 3.0 30 8 - 2`**（8 子步 + 末趟 2 遍）：

| 场景（600 tick） | 基线 | stab=2（4 子步） | 备注 |
|---|---|---|---|
| col45 | 45/45 入睡 | **45/45** | 中性 |
| pile5 | 1735/2000、KE ~10 | **1960/2000、KE 1.6** | 大改善 |
| tower25 | KE 905、最深 0.017 | KE 650、最深 **0.009** | 改善但不入睡 |

⚠️ **它不是普适改善**：T1 主靶 **125 体留缝角点场景退化**（末态 KE 1.6→18.1）——
`diag_min ... 4 0.02 <stab>` 可复现（第 13 参 skin 必须显式传，默认 0.02 与原场景相同）。
所以**默认档保持 0**；只在"以堆/塔保真为主"的对拍里开。

**性能权衡档：检测每步一次**（编译期开关 `detect_once_per_tick`，
`crates/vxl-phys/src/lib.rs` 顶部；默认 `false`）。开时非首子步跳过宽相+窄相、复用本
tick 流形表，且**仅在准静态**（`max|v|·dt ≤ 0.5·skin`）才复用：

| 判据 | 关 | 开 |
|---|---|---|
| pyramid 宽相+窄相 | 295 µs | **149 µs**（约 −14% 帧） |
| tower25 KE（stab=2） | 605 | 1046（×1.7，**不崩**） |
| tower25 可睡体 | 342 | 237 |
| 125 体 末态 KE | 1.6 | **0.5** |

**哈希世代（开启态）**：门槛 `0xb8d4bb4e0c71a1a5c54d6b2fdc2e4bfd`、压力
`0x94983ea167e4ef261646a24e943c8c4f`；确定性 `0xd8601988…` 未变（该示例未进入复用路径）。
关闭态与基线三哈希逐位一致。详见 `EXPERIMENTS.md` 末节 L。

**两个读数陷阱（本轮踩过）**：
1. `max_corrective_velocity`（第 6 参）**往下扫才有信息**：它钳的是去穿透偏置速度
   `erp_inv_dt·pen`，塔场景实测该值 ≈0.1–0.24 ⇒ **≥0.2 的三档逐位相同**（3.0/0.5/0.2）；
   0.1 起才变，0.02 会毁掉去穿透（|v|max→1.08）。
2. 判「Rapier 是不是因为阈值宽才睡」不能靠社区口径（线性 0.4 是错的）：**读源码**
   `rapier3d-0.35.3`（本地 registry 有）：`normalized_linear_threshold = 0.05`，比较
   **最远点速度** `|v|+|ω|·extent` **外加位置位移率**；角速度对带碰撞体的体被折进前者。
   ⇒ 我们塔的点速度 ~0.31 ≫ 0.05，**Rapier 也不会让它睡**——差距是真实运动差。

## 关节族（M2 首切片）自检

```bash
# PhysArena jointProbe 逐字复刻（5 种关节；期望：全 PASS、峰值 0.0000 m、
# 悬挂体末态 y 与初值相同 = 关节真的在顶住重力。掉到 y≈0.4 = 自由落体的假通过）
cargo run --release -p vxl-phys --example arena_bench joints
# 动态关节链：40 环铰链 + 40 段固定塔（600 步）；期望链 ≤0.02 m、塔 ≤0.03 m、cos≈1
cargo run --release -p vxl-phys --example arena_bench joint_chains
# 关节迭代预算敏感性（默认 joint_iterations=8；链分离 3 迭代 4.8cm → 8 迭代 2.0cm）
#   改档：编辑 PhysConfig::joint_iterations（无 CLI 开关，避免与接触 --iters 混淆）
```

| 判据 | 读数（joint_iterations=8） |
|---|---|
| 5 探针锚点分离 | 峰值 0.0000 m（容差 0.2/0.2/0.3/0.2/0.35） |
| 铰链链 40 环最大分离 | 0.0204 m（3.4% 链节长），0.135 ms/步 |
| 悬挂塔最大分离 / 姿态 | 0.0253 m / 相邻轴同向 cos = 1.0000，0.127 ms/步 |

## T1 求解稳定性（快回路，单轮 <1s）

```bash
# 125 体复现（泵定位专用）：5×5×5 留缝角点极限环，dE 峰值 148.9、125/125 不睡
cargo run --release -p vxl-phys --example diag_min -- 5 5 0.52 16 0.5 300 box 8 0.52 0.2 0 4
# 参数序：layers side spacing iters mu ticks floor threads xspacing baumgarte shock inner [skin]
# 单旋钮消融只改一个参数（μ=0 全睡 / 横距 0.55 全睡 / iters 32 只降能量）
```

| side | 体数 | 末态 |
|---|---|---|
| 2 / 3 | 20 / 45 | 全睡 ✅ |
| **5** | **125** | **125/125 极限环**（T1 主靶） |

## 8B 规模与分相（T2/T3 读数）

```bash
# 每相位每 tick 值（harness 已修 reset_timings）；树/查询/候选/岛数逐 tick 打印
cargo run --release -p vxl-phys --example m1_scale -- 8 102400 100000 120 16
# 解算成本扫描（§7）：末参 iters ∈ {4,16,32}，读「解算」列
cargo run --release -p vxl-phys --example m1_scale -- 8 102400 100000 40 <iters>
```

读数陷阱：`m1_scale` 的 `broad` 列 = 四项之和（每 tick）；但**别用累计值做逐相位
分析**（PhaseTimings 默认累计，harness 内部已 `reset_timings()`）。
**⚠️ 窗口决定读数（2026-09-22）**：该场景是"雨落+沉降"，**~tick 120 后全体入睡**（此后
`岛数 0 / 窄相 0.00`、~2.0 ms/tick）。同一份码：**120 tick 窗口 = 161.14 ms/tick（6.2 FPS）、
600 tick 窗口 = 35.32 ms/tick（28.3 FPS）**、活跃期（103 tick）均 **187–196 ms/tick**。
⇒ 报 8B 的数**必须同时说窗口与相位**（详见 `OPEN-PROBLEMS.md` P3）。
**⚠️ 逐岛三段探针已默认关（`ISLAND_SEG_PROBE = false`，2026-09-22）**：`IslandDiag.build/warm/iter`
的细分是**每岛 6 次读钟**（`Instant::now()` ≈20–25 ns）——"岛多"的场景（下落/碎片/喷溅）在旧默认下
会**把被测 tick 拖慢 2.4×**（8B 下落相实测 +27 ms/tick、tick 1: 46.6→18.7 ms）。要做该细分时
把常量置 true 重编；`arena_bench` / `m1_islands` 在三列为 0 时会打印提示（防误读）。
数值不变性已验：门槛/压力/确定性/T4 串并行哈希**全逐位一致**（纯计时改动）。

## 其余验收基准

```bash
# 流体↔刚体（2a，ROUTE §4「刚体↔液体」格的**示例半边**）：四盒密度 300/700/1200/2000 在水盆里
# 浮/沉 + 吃水随密度单调 + 健康（NaN/深穿透）+ 通过判定。测试半边见 `cargo test -p vxl-phys --test fluid_coupling`。
# ⚠️ 场景按**铸装**口径搭（水块按沉降后几何就位，[8,8,8]@0.05 对 0.5 m 盆腔）——带落差的入盆水块会触发
#   WCSPH 驻留瞬态"顶心喷泉"（PLAN-0.3 §4.2），演示与断言都会失效。
cargo run --release -p vxl-phys --example fluid_buoyancy
# 流体↔刚体（2b，双向：SPEC §4.8 Akinci 两层边界粒子）——同一示例加 `2b` 参数：
# 2a/2b 对照（吃水）+ 边界粒子数/粒子数 + 两档 ms/tick + 诚实判定表（重体标 ⚠️）。
# 边界粒子 = **冻结流体粒子**（同数组/同核/同式），反作用（力 + 绕体原点的力矩）回流；
# 默认关（`add_fluid`）⇒ 既有场景四哈希逐位不变。测试半边：`cargo test -p vxl-phys --test fluid_boundary`。
# ⚠️ 开局**别把体直接放在已有水格上**（重合 ⇒ ρ 爆 ⇒ CFL 尖峰）。两条正道：① "从水面上方落入"；
# ② **铸装挖空**——现在有现成 API：`vxl_phys_fluid::carve_sphere(&mut sys, center, r)`（或按谓词的
#   `carve_fluid`）：在 `add_fluid*` **之前**把体占位内的粒子移除。实测（`float_quiet_probe`）：
#   不挖空时体被弹到速度上限并穿透地板（y=−1319）；挖空后同一格停在平衡位。见 `OPEN-PROBLEMS` P7。
#   ⚠️ **尺寸取「体 AABB + 核半径 h」，别收紧**（2026-10-04 同格两档实测：0.11 球 ≈ 0.06+0.05 ⇒
#   停在平衡位；收紧到 0.08 ⇒ 反被弹到速度上限、穿透地板 y≈−5000）——残留的"核带内"粒子仍在
#   与体相互作用，那才是主扰动源。另备 `carve_box(fs, center, half)` 供盒形紧贴体使用。
cargo run --release -p vxl-phys --example fluid_buoyancy -- 180 2b
# SPH **规模档**（成本探针）：n³ 晶格水块、打印 ms/tick 与等效 FPS。
# 首测（2026-09-22，本机）：64k→135.7 / 125k→273.3 / 300k→**673.7 ms/tick**（SPEC §3 目标 30 万@30FPS
# = 33.3 ms ⇒ **≈20× 缺口**）；成因：流体步进**完全串行** + 标量核（见 PLAN-0.3 §6）。
cargo run --release -p vxl-phys-fluid --example sph_scale -- 67 4 20      # 串行（默认 threads=1）
cargo run --release -p vxl-phys-fluid --example sph_scale -- 67 4 20 8    # 并行 8 线程（≈5.2×，逐位一致）
# 2b 精度**探针**（仪表，只打印不断言；两轴 = 体尺寸/h × 分辨率 h；约 2–3 分钟）：
# 给出 f.y/ρVg（含**窗口均值**与波动）、侧向、边界粒子占比、ms/tick。
# ⚠️ 必须用 release（h=0.04 那格 debug 要跑很久），且**只信窗口均值**——
# 反作用是"两个大数之差"，单帧端点值可整号翻转（实测端点 −6.11× 而窗口均值是另一个值）。
# 结论与表见 docs/OPEN-PROBLEMS.md P7。
cargo test --release -p vxl-phys-fluid --test boundary_accuracy_probe -- --ignored --nocapture
# 漂浮体**安分度**（仪表，只打印）：把反作用波动落到用户看得见的量上——
# 轻盒漂稳后取窗口，给 y 峰峰 / |v| / |ω| / 力峰峰；含"层数扫描"（2/3/4/6 层）。
# 实测结论：2b 档漂浮体 y 峰峰 19.9 mm（2a 对照 10.9）、|ω| 峰 1.22 rad/s；层数**非单调**（4 层更差）。
cargo test --release -p vxl-phys --test float_quiet_probe -- --ignored --nocapture
# T4 并行扩展（12 000 体碎片雨）：扩展倍数 + 串行/并行哈希逐位一致
cargo run --release -p vxl-phys --example m1_islands
# T6 8A 碰撞行（10×1200 静态格 + 10k tiles + 100 探针；验收 p95 ≤1.5ms）
cargo run --release -p vxl-phys --example m1_collision_row
# T1 万级验收主体（10k 动力堆 600 tick）。⚠️ **必须带配方**：默认 `substeps=1` 是"延伸目标"、
# 落在稳定区之外（实测沸腾：|v|max 77、494/600 tick 深穿透）；稳定区在 **substeps ≥ 8**。
# 当前状态（2026-09-22 复查）：**不睡**（原配方末态 awake 9999；最优配置 9686，见 EXPERIMENTS）。
# 参数序 = <iters> <substeps> <threads> <ticks> <shock> <stab>（后两个 2026-09-22 起显式可给）。
# ⚠️ 原配方 `16 4 8` 是 substeps **4** 档：干净 ✓（0 深穿透 tick）但**有 14 体快体**（|v|max 10.17）；
#   无快体的那一档是 substeps 8（|v|max 0.163）。两档各自逐位可复现，别混写。
# ⚠️ `shock`/`stab` 压低缺口体但会**抬高 wake 率越过 SPEC §3 的 <1** ⇒ 别为了入睡打开它们。
#   矩阵与三条结论见 EXPERIMENTS.md「万级入睡复查」。
# ⭐ **万级实测最好的配方（第四轮落地）**：`... 16 4 8 600 2 2 8`
#   = iters 16 / substeps 4 / threads 8 / 600 tick / shock 2 / stab 2 / **wakeK 8**（唤醒接触数门）。
#   读数：wake 率 **1.40 → 0.20**、缺口 **8314 → 5987**、快速体 0；2000 tick 长窗口 awake 2570（74% 睡掉）。
#   `wakeK` 默认 0 = 现行行为逐位一致；门的**强撞直通**（≥0.32 m/s 立即唤醒）由
#   `tests/sleep_wake_contract.rs` 守（睡着 ≠ 隐形墙）。详见 EXPERIMENTS.md「第四轮」。
# ⭐⭐ **判据 3 达标配方（第五轮）**：加 `hold`（准静态安座趟，第 8 参）⇒ **入睡 tick 387、
#   末态 awake 0、深穿透 0、尾窗 p50 0.17 ms**（基线 292 ms）。参数序 = <iters> <substeps>
#   <threads> <ticks> <shock> <stab> <wakeK> <hold>；**两个机制都默认关**（身份不变），
#   只有验收配方开。`sub8 + hold 4` 更快（tick 120）。
cargo run --release -p vxl-phys --example m1_pile -- 16 4 8 600 2 2 8 4
# 对照（原配方，无机制）：`... 16 4 8 600 0 0`
cargo run --release -p vxl-phys --example m1_pile -- 16 4 8 600 0 0
```

## 宽相研究资产（不在生产路径，ADR 0001）

```bash
# 三树形 A/B（二叉 / WideBvh 宽叶 / BVH8）：measure_full + margin 扫描 + cand_total
cargo test --release -p vxl-phys-broad --test diag_wide
cargo test --release -p vxl-phys-broad   # wide 21 项 + bvh8 30 项测试
```

## 窄相 SIMD 守门（ADR 0002）

```bash
cargo test --release -p vxl-phys-narrow
# simd_matches_scalar_bitwise：4000 组正交基盒对，SIMD 与标量孪生逐位一致
# simd_tail_lanes_are_ignored：尾 lane 无效值不泄漏
```


## 听一间屋子（A6 离线音频渲染，2026-10-12 加）

`vxl-phys audio <voxel> [ticks] <出.wav> [干信号.wav]` —— 把声学 cue 流渲成**能听的 WAV**
（16 bit PCM 单声道 48 kHz）。干信号不给 = 确定性的**一记闷响**（低通激励；2026-10-12 起，之前的宽带"拍手"叠上尾巴像电锯）；给了就用它（**只认 WAV**）。

```bash
# 默认：6 s 里 214 声撞击（盒子落地）在一间带门洞的屋子里
cargo run --release -q -p vxl-phys-cli -- audio voxel 240 room.wav
# 单声撞击 = 房间的冲激响应（能听出 5 条腿：透射 / 门洞 / 绕射 / 反射 / 漫反射）
cargo run --release -q -p vxl-phys-cli -- audio voxel 27 ir.wav
# 用自己的素材（单声道；多声道会降混）
cargo run --release -q -p vxl-phys-cli -- audio voxel 27 out.wav my_material.wav
# 叠上 A7 的统计混响尾巴（Sabine 逐带 RT60；开场景按声明的包络算）
cargo run --release -q -p vxl-phys-cli -- audio voxel 27 out.wav my_material.wav --reverb
# 开 A8 的二阶镜像展开（多一次弹跳 ⇒ 多几条更晚更弱的早反射；候选 ≈ 面数²，慢）
cargo run --release -q -p vxl-phys-cli -- audio voxel 27 out.wav my_material.wav --order2
# 听者挪进屋里（默认在墙外，只能听到门洞/绕射/透射）——"屋里"那版才像房间
cargo run --release -q -p vxl-phys-cli -- audio voxel 27 out.wav my_material.wav --reverb --order2 --inside
```

- **压缩素材先转 WAV**（本仓**不解码** mp4/m4a/mp3：引解码器要背编解码器与许可）：
  `ffmpeg -i in.mp4 -vn -ac 1 -ar 48000 -c:a pcm_s16le dry.wav` —— CLI 见到这些扩展名会直接把
  这条命令打出来（别猜"为什么读不了"）。
- 本机工具：`C:\vxl-wl-tools\ffmpeg.exe`（7.1 essentials build，含 AAC/HE-AAC；**CI 不需要它**，
  只在本地转素材用）⇒ Git Bash 里是 `/c/vxl-wl-tools/ffmpeg.exe`。
- **IR 是给宿主的**：`audio voxel 27 ir.wav` 出的就是冲激响应（尖峰位置 = 时延、尖峰高 =
  `sqrt(能量)`），拿它做卷积就是宿主侧的用法，例如
  `ffmpeg -i dry.wav -i ir.wav -filter_complex "[0:a][1:a]afir=gtype=none" out.wav`。
- 边界：**单声道**、不做 HRTF/多普勒、**没有混响尾巴**（只渲显式路径）；时延量化到整数采样；
  输出窗长按**干信号自己的长度**留（至少 2 s）—— 长素材不会被截尾。
- 确定性：同输入两跑逐位一致（含 WAV 字节），渲染不碰 `state_hash`。

## 批量改文档的脚本必须自己校验输出形状（2026-10-18）

改多个 markdown 里的同一类表述时，**不要**写成"找到就替换、找不到就算了"。
`str.replace` 找不到锚点会**静默返回原文**——脚本退出码 0、你看到"改完了"，文件其实没动。

**最小可靠形态**（本仓一直在用，这次写下来）：

```python
for old, new in edits:
    n = t.count(old)
    assert n == 1, f"anchor count={n}: {old[:48]}"   # 0 = 没找到；>1 = 会连坐改错地方
    t = t.replace(old, new, 1)
p.write_text(t, encoding="utf-8", newline="\n")
```

两条断言各查一类事故：

- `n == 0` ⇒ 锚点写错了（缩进、全角标点、被换行拆开）。本仓踩过：锚点写成 4 空格缩进，
  实际文件是别的缩进 ⇒ 静默零改动。
- `n > 1` ⇒ 锚点太短，会**连坐**改到别处。改成 `n == 1` 就要求锚点唯一。

**改完要回头看**：再跑一次 `grep` 确认新串在、旧串计数为 0。本仓踩过：替换成功，
但新串里的中文句号写成半角，`grep` 旧串确实为 0，可读起来是断的。

**为什么不用 `sed -i` / PowerShell `-replace`**：两者都是"尽力而为"语义，没有"必须命中一次"
的表达能力；而这个仓里文档表述高度相似（同一个词出现在十几处），少了锚点唯一性检查，
一次批量改就能把不该动的地方一起改掉。

⚠️ 与本节配套的另一条：**基线数值变化必须带理由注释**（见 `docs/EXPERIMENTS.md`
与 `docs/PLAN-gpu.md` 的既有约定）。批量改成数字时，脚本里也要同时插理由注释，
不能只改数字。

## 文档说的判据 ≠ 代码做的判据（2026-10-18；四例实测）

写金样/契约/门禁文档时最容易犯的错**不是写错物理**，而是**描述了一个代码并不做的判定**。
这类错误纯文本审不出来——推理链条往往自洽，读起来毫无破绽，只有拿文档的说法去 grep 代码才露馅。

**扫法**（每次改文档或审金样时跑）：

```powershell
# 对**单个**文件用，不要对 crates/**/examples/*.rs 批量扫
Select-String -Path crates/vxl-phys/examples/m4_rope.rs -Pattern "^//! .*判据"
Select-String -Path crates/vxl-phys/examples/m4_rope.rs -Pattern "let ok|assert!|frozen\(|\.to_bits\(\)"
```

差异就是嫌疑。

### ⚠️ 这个扫法有适用边界（2026-10-18 实测，别当通用工具）

**只对「模块头用 `「1」「2」「3」` 编号列出判据」的金样有效。**

试过全仓批量扫 56 个 example，**误报一片**：`判据` 这个词在注释里太常见，正则无法区分

- 「**本档的**判据是 X」（该查代码），与
- 「**判据在** `tests/deep_penetration.rs`」（本来就指向别处，查代码当然对不上）

扫出来的 10 多个"嫌疑"逐个看下来全是后者。**批量扫的结果不可信，只能定向查。**

真正能批量做的是另一件事：**数一数模块头声称了几条判据、代码里有几个判定结构**，两者
差得离谱（比如声称 4 条、代码里一个 `let ok` 都没有）才值得人眼去看。数量对不上是信号，
数量对上不代表对。2026-10-18 一轮扫出四例：

| 文档原文 | 实际 |
|---|---|
| `m4_rope`「球速必须 `< 1e-3`」 | 代码里**没有**这条判据；注释还明写"不要断言球速 ≈ 0" |
| `m4_cantilever`「重力下垂到**稳态**」 | 垂度 600→3000 tick 从 `0.3129` 涨到 `0.4001`，一路在涨 |
| `PHYSICS-INVARIANTS` §2.4「收敛型：浮体、布、绳索」 | 绳 1200 tick 球速 `6.6e-2`（600 tick 是 `6.2e-2`，**变大**） |
| `m6_float_mooring`「`rest` 形同虚设，已登记」 | `922e685` 早修了，缺陷不存在 |

**四例的共性：代码全对，全是文档在描述代码不做的事。**

### 第三类最危险：归因错了，不是描述不准

`m6_float_mooring` 那个做法（浮体从绳长处起步）在修复前是**绕开 bug**，修复后是
**选了更稳的判据**。文档如果只改"修没修"而不改归因，下一个人会以为缺陷还在，
甚至"顺手"把更稳的写法改回原来那个更脆的。

**判据：凡文档里出现"已登记 / 未修 / 已知缺陷"，先 grep 回归测试确认它现在是否还成立。**

### 另一条：软体「收敛」这个词要慎用

"收敛到平衡"和"末态逐位可复现"是两件事。实测浮体（`m5_float_box` 的 `v_y` 恰为
`0.000000000`）会收敛；绳索、布料、悬臂带**都不会**——重力在供能，阻尼只把速度限在
一个量级上。它们照样能做位模式基线，因为**扰动被耗散**，不是因为**系统停下来**。

配方取哪个 tick 数的理由永远是"**那一点可复现**"，与"是否收敛"无关。

