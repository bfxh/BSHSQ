#!/usr/bin/env bash
# **金样门**（保真/睡眠轴的自动门；`RECIPES.md` §「金样门」）。
#
# 为什么有这个脚本：金样读数此前**只写在 `OPEN-PROBLEMS.md` 的 T5 行里、没有任何门看着**
# ⇒ 那行陈旧到与实际差一倍（入睡写 35/45、实测 45/45）都没人发现。harness 现在**自带冻结
# 基线自检**（不符即 `❌ … ≠ 基线 …` + exit 1），本脚本把"跑哪些场景、怎么判绿"固定下来：
# **三个 Rapier 对照场景**（col45/pile5/tower25）＋**一个 vxl-only M3 坍塌金样**（破坏路径没有
# Rapier 对照可做），免得每轮手敲命令还各写各的口径。
#
# 用法（从仓库根或任意目录均可；脚本自己找路径）：
#   bash scripts/gate_gold.sh
# 退出码：0 = 全绿；非 0 = 第一处失败项的退出码（并已打印诊断）。
#
# ⚠️ 跑它时**别并发其它构建**：Windows 会锁 `gold-sample.exe`，`cargo run` 报
#    `failed to remove file … os error 5`（本会话踩过一次）。
#
# ⚠️ 换代：有意改引擎而动了基线 ⇒ 在 `OPEN-PROBLEMS.md` T5 记旧值/新值/理由，
#    并同步改 `gold-sample/src/main.rs` 的 `frozen_baseline`（同 ADR-0004）。

set -u

# 脚本所在目录的上一级 = 仓库根（不依赖调用者的 cwd）。
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"
cd "$root/gold-sample" || {
    echo "找不到 gold-sample 目录（仓库根=${root}）" >&2
    exit 2
}
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR_GOLD:-C:/vxl-wl-target-gold}"
out="${GOLD_LOG_DIR:-/tmp}"

# 逐项跑、逐项贴退出码（管道会吞退出码 —— fb51911 事故的纪律）。
# `set +e`：任一场景失败要**先打诊断再退**，不要被 `-e` 吃掉输出（RELEASE.md 坑 1）。
fail() { # fail <名称> <码> <日志>
    echo "❌ ${1} 失败（退出码 ${2}）——日志尾部：" >&2
    # ⚠️ 必须**压成单行**：GitHub Actions 会把多行 echo 合并成一行，早先金样失败时
    # "期望 / 实测"两个关键行就是这样被吃掉的，只能回本地复现才拿到读数。
    # 用 ` ⏎ ` 当行分隔符，读起来仍然是分段的。
    tail -n 20 "$3" | sed -e :a -e 'N;s/\n/ ⏎ /;ta' >&2 || true
    exit "$2"
}

echo "== 金样门 @ ${root}（CARGO_TARGET_DIR=${CARGO_TARGET_DIR}）"

cargo fmt --all -- --check >"${out}/g_fmt.log" 2>&1
rc=$?
echo "gold_fmt=$rc"
[ $rc -eq 0 ] || fail "gold fmt" $rc "${out}/g_fmt.log"

set +e
cargo clippy --release -q -- -D warnings >"${out}/g_clippy.log" 2>&1
rc=$?
echo "gold_clippy=$rc"
[ $rc -eq 0 ] || fail "gold clippy" $rc "${out}/g_clippy.log"

# 三场景 = 冻结基线（配方见 RECIPES.md）。任一非 0（基线不符/编译失败）即退出。
# **必须判"真的做了基线判定"**：harness 对非基线配方会打印"跳过基线判定"并 exit 0
# （那是给实验用的正当行为），但**门里出现"跳过"就是失败**——否则配方写错会静默全绿
# （本脚本第一版就踩了：把场景名 `shift` 掉只当日志名用 ⇒ harness 收到的 argv 从 `600`
#   开始、场景名变成 "600"、三个场景全跑错，而退出码全是 0）。
run_scene() { # run_scene <场景名> <后随参数…>
    local name="$1"; shift
    local log="${out}/g_${name}.log"
    cargo run --release -q -- "$name" "$@" >"$log" 2>&1
    local rc=$?
    local line
    line="$(grep -m1 -E '金样基线 (PASS|FAIL)|跳过基线判定' "$log" || true)"
    echo "gold_${name}=${rc}  ${line}"
    [ $rc -eq 0 ] || fail "gold ${name}" $rc "$log"
    case "$line" in
        *"金样基线 PASS"*) ;;
        *) echo "❌ gold ${name}：**没有真正做基线判定**（配方与 frozen_baseline 不匹配？）" >&2
           # ⚠️ 同 `fail()`：GHA 会把多行 stderr 合并成一行 ⇒ 主动压成单行，
           # 行间用 ` ⏎ ` 分隔，否则"期望 / 实测"两个关键读数会一起消失。
           tail -n 20 "$log" | sed -e :a -e 'N;s/\n/ ⏎ /;ta' >&2 || true
           exit 3 ;;
    esac
}

run_scene col45  600 16 0.01 4 3.0 30 4
run_scene pile5  600 16 0.01 4 3.0 30 4
run_scene tower25 2400 16 0.01 1 3.0 30 16

# **vxl-only 金样**（`gold-sample` 是 Rapier 对照通道，装不了本仓的体素/布料）—— 三者**同款**：
# 跑**主 workspace** 的 example（`gold-sample` 自带 [workspace] ⇒ 在那里 `-p vxl-phys` 找不到包）、
# 要求真出现 `金样基线 PASS`（只打"跳过基线判定"即判失败）。判据与冻结值都在各 example 里，
# 换代按 ADR-0004 记新旧值与理由。
run_vxl_gold() { # run_vxl_gold <example> [--pkg <crate>] <配方参数…>
    local ex="$1"; shift
    local pkg="vxl-phys"
    if [ "${1:-}" = "--pkg" ]; then pkg="$2"; shift 2; fi
    local log="${out}/g_${ex}.log"
    ( cd "$root" && CARGO_TARGET_DIR="${CARGO_TARGET_DIR_M3:-C:/vxl-wl-target}" \
        cargo run --release -q -p "$pkg" --example "$ex" -- "$@" ) >"$log" 2>&1
    local rc=$?
    local line
    line="$(grep -m1 -E '金样基线 (PASS|FAIL)|跳过基线判定' "$log" || true)"
    echo "gold_${ex}=${rc}  ${line}"
    [ $rc -eq 0 ] || fail "gold ${ex}" $rc "$log"
    case "$line" in
        *"金样基线 PASS"*) ;;
        *) echo "❌ gold ${ex}：**没有真正做基线判定**（配方与 frozen 不匹配？）" >&2
           # ⚠️ 同 `fail()`：GHA 会把多行 stderr 合并成一行 ⇒ 主动压成单行，
           # 行间用 ` ⏎ ` 分隔，否则"期望 / 实测"两个关键读数会一起消失。
           tail -n 20 "$log" | sed -e :a -e 'N;s/\n/ ⏎ /;ta' >&2 || true
           exit 3 ;;
    esac
}

# M3 坍塌（体素破坏；配方 `1200 64`）＝ 悬空体素块预断裂成 32 个多格碎块、自由下落**全睡**。
run_vxl_gold m3_collapse 1200 64

# M4 悬臂（布料；配方 `600`）：0.4×0.08 m 布带一端钉住、重力下垂到稳态。冻结值存 **`f32` 位模式**
# （十进制往返对 7 位有效数字会失真 —— 本轮踩过，见 example 头注）。
run_vxl_gold m4_cantilever 600
# M4 旗飘（布料 + 气动；配方 `600`）：旗面左列钉旗杆、风沿 +z 垂直吹。⚠️ 旗是**动**的 ⇒ 冻结
# 读数只在同配方下逐位可复现，**不是**稳态解。
run_vxl_gold m4_flag 600

# M4 绳索（vxl-only；配方 `600`）：40 节点、两端钉死在 `y = 1.6`、初始水平 ⇒ 下垂 U 形；
# 动态球（r=0.12、密度 800）从 `y = 2.2` 落到绳中段被托住。四项判据：绳末态哈希（FNV-1a
# over f32 位模式）/ 绳最低点 / 球末态 y / 结构断言（绳真的垂下来了且球在绳低点之上）。
# 绳是收敛型系统 ⇒ 要位模式，不像车那样必须容差（判据口径见 docs/PHYSICS-INVARIANTS.md §2.4）。
run_vxl_gold m4_rope 600

# 声学（A1；配方 `40`）：体素地面 + 0.5 m 立方砸地（冲击 = 声源）+ 听者在 `z = 2`。
# 两档：**开阔**（直达 + 地板反射，共 2 条）与**遮挡**（`z = 1` 立强吸声墙，直达与反射全挡，0 条）。
# 判据：两档 `jsonl` 全量 FNV-1a 哈希 + 条数 + 结构断言（开阔 `direct≥1 且 total≥2`、
# 遮挡 `direct==0 且 total==0`）。声学是纯函数 ⇒ 要位模式。
run_vxl_gold a1_acoustic_gold --pkg vxl-phys-acoustics 40

# 高斯泼溅（M7；配方 `720`）：y=0 面铺 7x7 各向同性核（sigma=0.5、间距 0.25），0.7 m 立方
# 从等值面上方 0.5 m 落下静置。判据：末态位姿位模式哈希 + 盒底贴等值面（|差|<2 cm，
# 守 2026-09-21 那次 `contacts_point: depth = skin - f -> -f` 的修复）。
run_vxl_gold m7_splat_gold 720

# M5 溃坝（液体；配方 `400`）：体素盆（地板 + 围堰）+ 自由水柱 `0.25×0.25×0.65`（504 粒）
# 失支撑坍塌 ⇒ 质心沿 +x 前移、波前沿推进。判据 = 粒子数 / 末态质心 / 末态最大 x 的 `f32`
# 位模式逐位（与 M4 同口径；**不是**驻留瞬态断言 —— 自由柱坍塌本就该飞溅）。
run_vxl_gold m5_dam_break 400

# M5 浮箱（液体 × 刚体双向；配方 `720`）：水槽 + 铸装水块 + 轻盒（密度 300）从深潜位上浮。
# **实测选窗**：180/360 tick 时盒子还在动（v_y ≠ 0），**720 起完全入睡**（v_y 精确 0）且与
# 1200 的 y 逐位相同 ⇒ 取 720 才钉的是"浮到平衡"。判据 = 粒子数 / 末态盒心 y / v_y 的位模式逐位。
run_vxl_gold m5_float_box 720

# M6 浮体系泊（液体 × 刚体 + **可断裂约束**；配方 `720`）：水槽 + 铸装水块 + 系泊轻盒
# （绳 = `JointKind::Distance`，锚点在水面上方、绳长 0.30 m）。两个子场景：
# ① **被拉住**（`break_force = 0` ⇒ 绳永不断）⇒ 浮体停在绳长处 `y = 1.30`、`v_y ≈ 0`；
# ② **被扯断**（`break_force = 2 N` < 浮体重 ≈ 5.1 N）⇒ 绳断、浮体入水浮到水面 `y ≈ 1.21`。
# 判据 = 粒子数 / 两个子场景的末态 `y` 与 `v_y` 的 `f32` 位模式逐位 / 各自的断裂标志。
run_vxl_gold m6_float_mooring 720
# M6 帆：船体 + 帆 + 顺风（面元气动）——判据是「顺风档 vs 零风档」的差分，两档末态都冻成位模式。
run_vxl_gold m6_float_sail 720
# M6 车：厚板斜坡 + 车身 + 两个球轮（转动关节）—— 球是解析接触，纯滚动有闭式解。
run_vxl_gold m6_wheeled_car 180

# W1.1 阵风（气动 × 时变风；无配方参数）：静止平板（法线 ⊥ 风 ⇒ 升力项精确短路）在
# `U=8 / A=3 / T=12` 正弦阵风下一整个周期的**力矩包络**。判据 = 峰/谷/峰时刻 + 关阵风对照
# 四项 `f32` 位模式逐位，**外加**与解析包络 `½ρCd·A_face·(Σr_y)·(U±A)²` 的 ±5% 相对误差
# ——位级防"数值漂了"，±5% 防"公式错了但一直自洽地错"。采样数写死在 example（4096）⇒ 纯函数。
run_vxl_gold w1_gust_envelope --pkg vxl-phys-aero

# W1.2 空间剪切风（气动 × 高度分层 + Rankine 涡；无配方参数）：无阻尼单粒子在 `R=50 / V=20`
# 的涡场里走满一个解析周期（核内 r=25、核外 r=120），判据 = 闭合误差 < 1%，外加半周期对径、
# 四分之一周期逆时针 90°、半径漂移、分层剖面与关档逐位一致对照；六项 `f32` 位模式逐位，
# **外加**与解析式（`2πR/V`、`2πr²/(V·R)`、`base + rate·(y−y0)`）的相对误差。步数写死（4096）⇒ 纯函数。
run_vxl_gold w12_shear_vortex --pkg vxl-phys-aero

# W1.3 风生增水（气动 × 液面自由表面；配方 `600`）：解析水槽（1×1 m 底）+ 1600 粒满铺水池，
# 静置 300 tick 后开风跑 600 tick，**两条腿都开**（切向阻力出增水、法向风压是 W1.3 新增那一半）。
# 判据 = 粒子数 / 风生增水斜率 dη/dx 的 U=0/4/8 三档 / 法向风压腿净注入动量 Jx(U=8)，
# 全部 `f32` 位模式逐位，**外加**运行期断言「斜率随风速单调」。（判增水不判波高的理由见 example 头注。）
run_vxl_gold w13_wind_setup 600

# W2.1 雨滴（配方 `600`）：全钉住布上的动量通量（解析 `ρ_w·R·v_impact` ±10%）+ 四角钉住布的
# 下沉量（雨滴通道 vs 独立等效压强通道 ±10%），两条腿的读数冻成 `f32` 位模式 / 命中数。
# `terminal_speed` 显式给常数 ⇒ 判据链上无 `exp` ⇒ 跨平台逐位可复现。
run_vxl_gold w21_rain_cloth 600

# W2.2 地面湿度三值栅格（配方 `600`）：8×4 栅格（32 格 ⇒ 8 字节打包），按列给非均匀雨强
# `[300,120,60,30,15,6,4,1]` mm/h，每 tick 雨 + 蒸发 2 mm/h。判据 = 三态格数 / 四列代表水深与
# 一列相态 / 入账·蒸发·径流合计 / 打包字节 FNV-1a 冻结，**外加**四条结构断言（逐格守恒误差 0、
# 三态都出现、解析积分对账 < 1 量子/格、打包字节数 = ⌈格数/4⌉）。全程整数量子 ⇒ 冻结链上无
# `exp`/`sin`/`tan` ⇒ 跨平台逐位可复现。
run_vxl_gold w22_wetness --pkg vxl-phys-terrain 600

# W2.3 积水 → 流体（配方 `1200`）：地形侧 `pond` 抽阈值以上的水成粒子（整数量子 + 债务），
# 流体侧 `pond_layer` 把它们插进流体前缀末尾；4×2 格（格边 0.5 m ⇒ 2 m × 1 m 地面）+ 按列雨强
# `[2000,800,300,100]` mm/h + 蒸发 2 mm/h，地面是 6 m × 3 m 的边界盒（顶面 y = 0）。
# 判据 = 累计生成数 / 末态流体粒子数 / 三态格数 / 合计入账·蒸发·径流 / 地面反作用 y / 末态最低 y /
# 位置 FNV-1a 共 11 项逐位（两个 `f32` 存位模式），**外加**五条物理判据（栅格守恒、生成器守恒、
# 粒子数 = 生成数、没有粒子掉到地面底面以下、地面反作用向下且顶住 ≥ 90% 水重）。
# ⚠️ 薄层的平衡位置在表面以下（Akinci 两层边界粒子在表面之内），不许按 `y > 0` 判。
run_vxl_gold w23_pond_layer 1200

# W3.1 积雪（配方 `600`）：64×64 间距 0.05 m 平地上的中心点源堆（40 kg / 600 tick），松弛到收敛。
# 判据 = 最陡坡 tan / 松弛后总质量 / 堆顶 / 遍数四项冻结（位模式 + 遍数），**外加**三条物理判据：
# 休止角落带 30°–40°、松弛前后质量守恒 ≤0.5%、收敛后无超阈值边。
# `repose_tan` 显式给常数 0.7 ⇒ 冻结链上无 `tan` ⇒ 跨平台逐位可复现。
run_vxl_gold w31_snow_pile --pkg vxl-phys-terrain 600

# W3.3 冰面摩擦（配方 `120`）：水平板 + **倾斜重力**（`sinθ = t/√(1+t²)` 只用 `sqrt` ⇒ 冻结链上
# 无 sin/cos/atan），冰侧材质由 `IceTier::material_for_pair` 钉住对 μ。判据 = 四档各自的
# `k_球`（单接触点）/ `k_盒`（多点）/ 斜面临界比 `tanθ_c/μ` 共 12 项 `f32` 位模式逐位，外加三条
# 结构断言（单点精确、多点折损、临界角两侧粘/滑分明）。⚠️ 引擎实测缺口：各向同性摩擦在多点
# 接触下比标称软 13.25%（盒半底边 0.5 ⇒ k = 0.8675，与 μ 无关）—— 本片不修引擎（修它会动
# 冻结哈希），换代按 ADR-0004 记新旧值与理由。
run_vxl_gold w33_ice_friction 120

# W4.1 龙卷风（配方 `120`）：Rankine 涡 + 抛物线上升气流 + 由连续性推得的径向流，碎片受二次阻力与
# 旋衡压强梯度力。判据 = 钉住竖直的核内平衡半径 `r₁` 与两条独立周期（+x 轴穿越法 / 瞬时角速度，
# 都不用 `atan2`）、越过分离线后的核外平衡 `r₃` 与其周期、连续性残差、整层净径向通量、阻力与压强
# 梯度力大小、体耦合 `force.x`、布耦合 `Δv.y`、真实引擎 120 tick 后的高度，共 12 项 `f32` 位模式
# 逐位，**外加**五条结构断言（半径 ±1%/±2%、周期 ±15%、末态共转、连续性与净通量在尺度内、三维
# 引擎里离开不动点）。⚠️ 轨道区要求入流 ≈ 切向速度，**不是**典型龙卷风核（真实核参数下 `K' ≫
# 0.4048·R` ⇒ 无径向平衡）—— 本金样只钉"模型自洽 + 解析一致"，不主张真实碎片轨道。
run_vxl_gold w41_tornado 120

# W4.3 冰雹冲击（配方 `1`）：满铺体素块（50×30×50 格、格边 5 mm）+ 边长 4 cm 的**盒形**冰雹
# （密度 900 kg/m³ ≡ 直径约 5 cm）恰好贴住顶面、初速沿 −y，跑 1 tick 后调 `apply_hail_impacts`。
# 判据 = 五档速度各自的 `approach` / `energy` / `half_extent` / **量出来的坑深**（从体素末态逐列扫
# 顶面取最大下降量，不读 `half_extent`）四项 `f32` 位模式 + `budget` / `voxels` / `shards` 三个整数，
# 共 35 项逐位，**外加**四条结构断言（坑深按 `d ∝ v^{2/3}` 走 ±10%——不带 `powf` ⇒ 立方后比
# `d³/v²`、挖掉的格数 = 域内占据格数且 ≤ 预算且 > 预算一半、速度越大坑越深碎块越多、**默认档零
# 影响**）。⚠️ 用盒形不用球形：`contacts_sphere_voxel` 的 `depth = r − sdf(center)` 依赖 `sdf` 的
# `±1` 格邻域，半径超过约 2 格时退化成粗远界 ⇒ 假穿透；盒形走 `contacts_box_voxel`（按盒 AABB
# 自适应取格）⇒ 不受限。
run_vxl_gold w43_hail 1

# W4.2 波列 → 浮体横摇（配方 `1200`）：深水 Stokes 二阶规则波（k = 0.15、A = 2.0 ⇒ 波陡 kA = 0.3）
# + 门面真实刚体（0.2×0.1×1.0 m 盒、ρ_b = 500 半浸、长轴沿 z）；每 tick `StokesWave::apply_bodies`
# （整 tick 冲量 ÷ h_sub）+ 线性阻尼（辐射/黏性阻尼替身：C_LIN = 20、C_ANG = 0.12）→ `World::step`。
# 判据 = `|tan_amp/kA − 1| < 0.2`（tanφ = |u_x|/u_y 全代数量法，稳态窗口取后一半），并记录非线性偏差。
# 冻结 5 项 `f32` 位模式：tan_amp / slope_ratio（解析最大斜率比，网格 20000 点）/ 末态 u_x / u_y / y，
# 外加 4 条结构断言（判据 < 20%、偏差为正、slope_ratio ∈ [1.136, 1.137]、tan_amp ∈ (kA, kA·slope_ratio)）。
run_vxl_gold w42_wave_roll 1200

echo "✅ 金样门全绿（fmt / clippy / col45 / pile5 / tower25 / m3_collapse / m4_cantilever / m4_flag / m4_rope / a1_acoustic_gold / m7_splat_gold / m5_dam_break / m5_float_box / m6_float_mooring / m6_float_sail / m6_wheeled_car / w1_gust_envelope / w12_shear_vortex / w13_wind_setup / w21_rain_cloth / w22_wetness / w23_pond_layer / w31_snow_pile / w33_ice_friction / w41_tornado / w43_hail / w42_wave_roll 全 0）"
exit 0
