# yue × PHYS-AUDIO：C0 Impulse 事件数据契约（v1）

本文是 [`yue`](https://github.com/bfxh/yue) 向 PHYS-AUDIO 提交的 **C0 数据契约提案**，可直接复制到 PHYS-AUDIO 仓库的 `docs/interop/yue-c0.md`。C0 只约束**数据格式与拒绝规则**，不要求对方引入 Rust、链接任何库或改变物理模型；渲染对拍（C1）是后续独立阶段。

## 定位

- PHYS-AUDIO 负责物理侧：连续时间激励、模态、冲击响应、房间/麦克风模型。
- `yue` 是下游消费者：把物理侧输出的**离散 Impulse 事件**变成可混音的 Q31 样本。
- 两者之间只有一条边界：一行一个 JSON 对象的 `events.jsonl` 与同目录的 `manifest.json`。

C0 成功的判据只有一条：**双方都能解析同一份 JSONL，并对同样的非法输入给出拒绝。**

## 事件格式（`events.jsonl`）

UTF-8 文本，一行一个 JSON 对象，`\n` 分隔；空行忽略；未知字段忽略；已知字段重复出现必须拒绝。

```json
{"v":1,"frame":0,"position":[0.0,0.0,1.0],"normal":[0.0,0.0,-1.0],"energy":1.0,"material":"reference"}
```

| 字段 | JSON 类型 | 语义 |
| --- | --- | --- |
| `v` | 整数 | 契约版本，当前必须为 `1`；未知版本拒绝，不猜测 |
| `frame` | 非负整数 | 事件发生的样本帧，0 基；采样率由 manifest 声明 |
| `position` | 3 个有限浮点数 | 撞击点，米，右手系，+Y 向上 |
| `normal` | 3 个有限浮点数 | 表面法线，单位向量，指向**离开表面**的方向；由发送方归一化 |
| `energy` | 有限浮点数 | 归一化能量，`0.0..=1.0`；`1.0` 表示参考脉冲，不是焦耳 |
| `material` | 字符串 | 材质逻辑名，命名空间归 PHYS-AUDIO；`yue` 视为不透明字符串 |

校验规则（按顺序，遇到第一条失败即拒绝）：

1. JSON 语法合法；不允许注释、尾随逗号、前导零数字、`NaN`/`Infinity` 字面量。
2. 必需字段齐全：`v`、`frame`、`position`、`normal`、`energy`、`material`；已知字段重复拒绝。
3. `v == 1`。
4. `0 <= frame < frame_count`（来自 manifest；越界必须拒绝，不能截断后静默播放）。
5. `position`、`normal` 各恰有 3 个有限数（`NaN`/`±Inf` 拒绝）。
6. `energy` 有限且在 `[0.0, 1.0]`。
7. `normal` 的欧氏长度在 `1 ± 1e-6` 内（用 `f64` 计算）；首版选择拒绝而不是自动归一化。
8. 事件按 `frame` 非降序；同一帧多条事件允许，保持输入顺序。

## 外层 manifest（`manifest.json`）

```json
{
  "v": 1,
  "sample_rate": 48000,
  "channels": 1,
  "frame_count": 48000,
  "source": "phys-audio",
  "checksum": "<events.jsonl 原始字节的 SHA-256，64 位十六进制>",
  "delay_samples": 0
}
```

| 字段 | 必需 | 约束 |
| --- | --- | --- |
| `v` | 是 | 必须为 `1` |
| `sample_rate` | 是 | 整数，`1..=192000` |
| `channels` | 是 | 必须为 `1`（当前只支持单声道） |
| `frame_count` | 是 | 整数，`0..=10000000` |
| `source` | 是 | 字符串，不透明 |
| `checksum` | 是 | 恰好 64 位十六进制（`[0-9a-fA-F]`），对 `events.jsonl` **原始字节**做 SHA-256 |
| `delay_samples` | 否 | 非负整数，缺省 `0`；仅作为 C1 对拍时的固定延迟声明 |

- `checksum` 按文件原始字节计算：换行符、空格、字段顺序都会影响结果，验证方不得先重新序列化。
- 已知字段重复出现必须拒绝；未知字段忽略。

## 校验顺序（建议实现一致）

manifest：JSON 语法 → 字段类型/范围 → 版本 → 配置 → `checksum` 格式。

bundle：先验 manifest，再核 `SHA-256(events 原始字节) == checksum`，最后解析并逐条校验事件（顺序同上）。因此校验和不匹配时不应报告事件内容错误。

## Golden 向量

位于本提案配套的 `interop/phys-c0/golden/`（提交到对方仓库时可放到 `tests/golden/`）。所有事件文件均为 48 kHz、单声道、`frame_count = 48000`。

| 文件 | 事件 | 期望行为 | `events.jsonl` SHA-256 |
| --- | --- | --- | --- |
| `impulse_unit.jsonl` | `frame=0, position=[0,0,1], normal=[0,0,-1], energy=1.0, material="reference"` | 通过（1 条事件） | `5743c5715109ac989b38d6dd394e5f4afc1d921784773446f57dcb60a0e44b7d` |
| `impulse_delayed.jsonl` | `frame=480`，其余同上 | 通过（1 条事件） | `d0ae7b2bdde45ae6529373437398d168478b408c04b6a5475e9003c6acaa78af` |
| `impulse_double.jsonl` | 同帧两条 `frame=0, energy=1.0` | 通过（2 条事件，同帧保持顺序） | `5bbe1e4fd79e509b3e2069495158ac6e0323ee0fd03c601c991ee695440db0a6` |
| `impulse_silent.jsonl` | `frame=0, energy=0.0` | 通过（1 条事件） | `6c354007608691eaf9049d036511ea33e6f5245940d698f25276b742dfde9795` |
| `impulse_bad_normal.jsonl` | `normal=[0,0,0]` | 拒绝（非单位法线） | `9ace5f0252b8fa0f373c11cb11d258ae67de3230ce6ab971e65f47fc2135ec3c` |

## 最小验证脚本

提案附带 `interop/phys-c0/validate_c0.py`（仅 Python 3.11+ 标准库，无第三方依赖）：

```bash
# 校验单个文件对
python3 validate_c0.py path/to/manifest.json path/to/events.jsonl

# 跑完 5 个 golden 的自测（4 通过 + bad_normal 拒绝）
python3 validate_c0.py --self-test path/to/golden
```

退出码：`0` 接受（stdout `ok: <n> events`），`1` 拒绝（stderr `reject: <reason>`），`2` 用法或 IO 错误。脚本只做解析、校验与拒绝，**不渲染音频**。

## C1 参考渲染入口（BSHSQ 侧）

C0 仍只约束数据；为联合对拍，BSHSQ 侧补了一个确定性参考脉冲渲染入口，不改 A1–A10 物理模型：

- Rust API：`vxl_phys_acoustics::c0::render_c0_impulses(sample_rate, frame_count, &[C0Impulse])`，按 `energy * 0.25` 的 Q31 定标渲染为 `audio::Clip`；输出 PCM16 WAV 与 `yue-phys::render_impulses` 逐字节一致。
- 命令行：`python3 scripts/render_c0.py <manifest.json> <events.jsonl> <out.wav>`；复用 `validate_c0.py` 的 manifest/checksum/事件校验；`--self-test tests/golden` 覆盖 4 个通过 golden 与 `bad_normal` 拒绝。
- 联合对拍记录见 `yue` 仓库的 `docs/integration/PHYS-AUDIO.md`。

## 版本与兼容

- 任何字段增删或语义变化都必须升 `v`（并同步升 manifest 的 `v`）；`v=1` 不复用。
- `yue` 侧参考实现位于 `crates/yue-phys`（`parse_manifest` / `parse_events` / `parse_bundle`），规范见 `docs/specs/PHYS.md`。
- C0 不承诺实时回调（那是 C2，暂不做），也不要求双方渲染结果一致（渲染对拍属于 C1）。

## 不在此提案范围

- 物理模型、波动方程、房间声学、麦克风/扬声器仿真。
- 有损/无损编解码、混音图、素材库。
- C1 的 64 字节结构体 ABI 与 WAV 对拍（`yue` 侧已有离线参考实现，另行协商）。
