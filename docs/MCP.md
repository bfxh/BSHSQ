# MCP 服务器与多传输协议（`vxl-phys-mcp`）

> 目标：让外部 AI（Claude、Cursor、自研 Agent 等）用 **MCP（Model Context Protocol）+ JSON-RPC 2.0**
> 直接操控真实的 BSHSQ 物理世界制作场景：建世界、生成刚体、材质、关节、推进仿真、读状态、运动学驱动、
> 施加冲量/外力、传送姿态与接触诊断。**全部工具都打在同一套真实 `vxl_phys::World` 上，不提供任何“简化物理”模式。**

## 1. 快速启动

```bash
cargo build -p vxl-phys-mcp --release
./target/release/vxl-phys-mcp --help
```

| 传输 | 命令 | 端点 | 语义 |
|---|---|---|---|
| **stdio**（默认） | `vxl-phys-mcp` 或 `--transport stdio` | stdin/stdout | MCP 标准换行分隔 JSON-RPC；**stdout 只写协议响应**，日志走 stderr |
| **HTTP** | `--transport http --bind 127.0.0.1:8765 --path /mcp` | `POST http://127.0.0.1:8765/mcp` | Streamable HTTP 风格：JSON 响应、`Mcp-Session-Id` 响应头、CORS、OPTIONS/DELETE；`GET` 明确返回 `405` + `Allow`（不做假 SSE） |
| **WebSocket** | `--transport ws --bind 127.0.0.1:8765` | `ws://127.0.0.1:8765` | RFC 6455 握手 + 文本帧 JSON-RPC；支持 ping/pong、close、分片累积；服务端帧不掩码 |
| **TCP** | `--transport tcp --bind 127.0.0.1:8765` | `127.0.0.1:8765` | 换行分隔 JSON-RPC 本地桥；多个连接共享同一会话/世界 |

- 默认 `--bind 127.0.0.1:8765`（仅本机）；对外暴露请自行放到可信网络/反向代理后。
- 单条消息/帧上限 **64 MiB**；HTTP 每条连接一个请求后 `Connection: close`；`DELETE /mcp` 重置为全新空世界。
- 网络传输（HTTP/WS/TCP）内部统一经 `SessionHandle` 把字符串请求投递到专用会话线程串行执行
  （`World` 内含非 `Send` 的后端 trait object，这样既保持单世界串行确定性，又允许网络连接并发接入）。

## 2. MCP / JSON-RPC 方法

支持协议版本：`2024-11-05`、`2025-03-26`、`2025-06-18`（`initialize` 协商；未知版本回落到最新 `2025-06-18`）。

| 方法 | 说明 |
|---|---|
| `initialize` | 返回 `protocolVersion`、`capabilities`（`tools` + `resources`）、`serverInfo={name:"vxl-phys-mcp",version}`、`instructions` |
| `notifications/initialized` | 通知，无响应（HTTP 返回 202；stdio/TCP/WS 不回包） |
| `ping` | 空对象结果 |
| `tools/list` | 35 个工具及 JSON Schema（`inputSchema` + 返回对象 `outputSchema`） |
| `tools/call` | 分发工具；执行错误走 `result.isError=true`，未知工具/非法 params 走 JSON-RPC 错误 `-32602` |
| `resources/list` | `vxl://guide`、`vxl://world/state`、`vxl://engine/info` |
| `resources/templates/list` | 资源模板：`vxl://world/body/{id}`、`vxl://world/snapshot/{id}`、`vxl://world/contacts` |
| `resources/read` | 读取静态资源与资源模板实例（单体状态、完整快照、当前接触流形） |

错误码：解析错误 `-32700`、非法请求 `-32600`、未知方法 `-32601`、非法参数/未知工具 `-32602`、内部错误 `-32603`。
`tools/call` 成功的 `result` 同时含 `content:[{type:"text",text:<JSON>}]` 与 `structuredContent:<对象>`；
失败时只有 `content` 文本与 `isError:true`（不抛 panic 穿越协议边界）。

## 3. 工具清单

所有坐标 `[x,y,z]`，旋转四元数 `[x,y,z,w]`（非零有限，自动归一化），长度米、时间秒、密度 kg/m³（默认 1000）。
任何非有限/非正尺寸/非法四元数/静态体非零初速度/越界 id 都会明确拒绝且不弄脏世界。

| 工具 | 关键参数 | 行为 / 返回 |
|---|---|---|
| `engine_info` | — | 引擎版本、物理真实性约定、协议与工具摘要 |
| `world_create` | `gravity?`（默认 `[0,-9.81,0]`）、`bodies?[]` | **原子**新建/重置世界：先校验并在局部 World 建完所有体，全部合法才替换旧世界；返回摘要 + `created_count` |
| `body_spawn` | 体规格（`kind` + `shape` + 可选 `position`/`rotation`/`density`/`linvel`/`angvel`/`material`） | 追加一具体，返回 `id` 与该体状态；`material` 引用已注册材质 id |
| `world_step` | `ticks?`（默认 1，范围 `1..=1000000`） | 推进真实物理管线 `ticks` 个固定步（1 tick = 1/60s），返回摘要 + `stepped_ticks` |
| `world_state` | `body_ids?[]` | 世界配置、健康度、规范状态哈希、完整或过滤后的体列表 |
| `world_hash` | — | `0x` + 32 位十六进制 xxh3-128 规范状态哈希（确定性对拍） |
| `body_get` | `id` | 单体的位置/旋转/线角速度/唤醒/逆质量/形状类型 |
| `body_set_velocity` | `id`、`linvel?`、`angvel?` | 动态或运动学体直接设速度；静态体拒绝 |
| `body_set_kinematic_velocity` | `id`、`linvel`、`angvel?` | 仅运动学体：引擎运动学速度驱动，速度进入求解器（载荷被摩擦带走） |
| `body_set_kinematic_target` | `id`、`target` | 仅运动学体：按引擎固定 `dt` 反算本 tick 速度，本 tick 末落到目标 |
| `body_apply_impulse` | `id`、`impulse`、`point?` | 仅动态体：世界系脉冲；带 `point` 时用世界逆惯量张量产生真实角速度；自动唤醒 |
| `body_apply_force` | `id`、`force`、`torque?` | 仅动态体：累加外力/外力矩并唤醒，下一 tick 积分器消费并清零；返回 `pending_force/torque` |
| `world_settle_initial` | — | 引擎加载期预沉降：仅“已有真实支撑接触且速度近零”的动态体置睡，返回 `slept` 数量 |
| `material_add` | `type?`（默认 `coulomb`）、`restitution?`（0..=1）；按类型给 `mu` 或 `mu_s/mu_k/v_crit` 或 `mu1/mu2/angle/belt` | 注册引擎原生 `Material`（库仑/静动 Stribeck/各向异性+传送带），返回 `id` 与完整字段 |
| `material_update` | `id` + 至少一个材质字段（`type`/`restitution`/摩擦参数） | 原地更新已注册材质，未指定字段保留；不指定 `type` 时只接受当前摩擦模型字段；唤醒引用该材质的动态/运动学体并返回 `affected_bodies` |
| `body_set_material` | `id`、`material` | 把已注册材质绑定到静态/动态/运动学体；未知体/材质拒绝 |
| `body_set_pose` | `id`、`position?`、`rotation?`（至少给一个） | 传送动态/运动学体并唤醒，速度保持不变；静态体拒绝（静态几何需重建世界） |
| `joint_add` | `kind`（`spherical`/`revolute`/`fixed`/`prismatic`/`distance`）、`a`、`b`、`anchor_a?`、`anchor_b?`、`axis?`、`rest?`、`limits?`、`motor?`、`break_force?` | 创建引擎原生 `Joint`；锚点/轴是体局部坐标；distance 要求 `rest > 0`；limits/motor 仅 revolute/prismatic；可设断裂力（永久断开） |
| `joint_list` | — | 返回全部关节参数、马达/限位与 `broken` 状态 |
| `joint_set_motor` | `id`、`target_velocity`、`max_force`（>=0） | 修改关节马达目标速度与最大力/矩，唤醒两端动态体 |
| `joint_set_limits` | `id`、`limits`（`[lower, upper]`，`lower < upper`） | 仅 revolute/prismatic：修改角度/行程限位并唤醒两端动态体 |
| `joint_set_break_force` | `id`、`break_force`（>=0，0 = 不再断裂） | 修改关节断裂力阈值并唤醒两端；已断关节保持永久断裂 |
| `world_contacts` | `body_ids?[]` | 读取上一 tick 真实窄相/求解流形：`a/b`、法线、接触点/深度/特征 ID；可按体过滤 |
| `world_snapshot` | — | 保存真实世界快照（体类型/形状/位姿/速度/质量惯量/攒力/睡眠/材质、材质表、关节与断裂状态、重力、tick），返回 `snapshot_id` 与元信息 |
| `world_restore` | `snapshot_id` | 原子恢复快照：完整重建 `World`；未知 id 或重建失败保留当前世界；返回恢复后的世界摘要 |
| `world_snapshot_list` | — | 列出会话全部快照的 `snapshot_id/tick/state_hash/body_count/material_count/joint_count` |
| `body_remove` | `id` | 重建真实世界删除指定体，保留其余体精确状态/材质/关节；附着关节一并丢弃，返回 `body_id_map` / `joint_id_map` / `dropped_joints` |
| `material_list` | — | 列出当前世界全部材质（含槽 0 默认材质）与摩擦模型/恢复系数 |
| `joint_remove` | `id` | 永久移除关节（标记断裂并唤醒两端，索引保留，后续求解跳过） |
| `world_query_aabb` | `min`、`max`、`body_ids?[]` | 只读查询与查询 AABB 重叠的体：返回 id 与精确世界 AABB（box/sphere/cylinder/capsule/cone；不支持形状计入 `skipped_unsupported` 并令 `complete=false`） |
| `world_raycast` | `origin`、`direction`、`max_distance?`、`body_ids?[]` | 只读射线检测：返回最近精确命中体、距离、世界命中点/法线、`inside`；非支持形状显式报告不静默近似 |
| `scene_batch` | `steps?` 数组（`tool` + `args?`，1..=4096 步） | 原子批量编辑：按顺序执行 spawn/删体/传送/速度/冲量/外力/材质/关节等编辑工具；任一步失败恢复批处理前完整快照并返回步骤错误 |
| `world_export` | — | 导出可持久化 JSON：format/version、重力、tick、材质表、全部体精确状态与全部关节/断裂状态、state_hash |
| `world_import` | `data`（导出对象或其 JSON 字符串） | 原子导入：完整校验并重建临时 World，成功后替换；失败保留当前世界；返回导入摘要 |
| `world_diff` | `snapshot_id` | 只读对比当前世界与快照：哈希一致性、体/关节/材质增删与逐字段变化、重力变化 |

体规格形状：`box.half=[hx,hy,hz]`；`sphere.radius`；`cylinder`/`capsule`/`cone` 用 `radius` + `half_height`（沿 Y）。

**物理真实性硬约束**：`world_create` 只允许改重力；`dt=1/60`、`substeps=2`、`velocity_iterations=3`
等全部锁在 `PhysConfig::default()`，**不暴露低子步/低迭代/跳过接触/假休眠等简化档**。工具验证到的结果
就是游戏里真实物理管线的结果。

## 4. 客户端接法

### stdio（Claude Desktop / 通用 MCP 客户端配置）

```json
{
  "mcpServers": {
    "bshsq-physics": {
      "command": "/ABS/PATH/to/vxl-phys-mcp",
      "args": ["--transport", "stdio"]
    }
  }
}
```

### HTTP（curl 示例）

```bash
# 1) initialize（响应头 Mcp-Session-Id: vxl-...）
curl -sS -X POST http://127.0.0.1:8765/mcp \
  -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"demo","version":"1"}}}'

# 2) 建世界 + 落球
curl -sS -X POST http://127.0.0.1:8765/mcp \
  -H 'Content-Type: application/json' \
  -H 'Mcp-Session-Id: vxl-...' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"world_create","arguments":{"bodies":[{"kind":"static","shape":{"type":"box","half":[5,0.5,5]},"position":[0,-0.5,0]},{"kind":"dynamic","shape":{"type":"sphere","radius":0.25},"position":[0,2,0]}]}}}'

curl -sS -X POST http://127.0.0.1:8765/mcp \
  -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"world_step","arguments":{"ticks":60}}}'

# 重置会话
curl -sS -X DELETE http://127.0.0.1:8765/mcp
```

通知（无 `id`）返回 `202 Accepted` 空正文；`OPTIONS` 处理 CORS 预检；非 `/mcp` 路径返回 `Not Found`；
POST 非 JSON `Content-Type` 返回 `415`。

### WebSocket / TCP

- WebSocket：任意 RFC 6455 客户端（`websocat ws://127.0.0.1:8765`、浏览器、Python `websockets` 等）
  发送一条文本帧 JSON-RPC 即收一条文本帧响应；通知无响应。握手需 `Upgrade: websocket`、
  `Sec-WebSocket-Version: 13`、`Sec-WebSocket-Key`（服务端用 SHA-1 + Base64 计算 Accept）。
- TCP：`nc 127.0.0.1 8765`，每行一条 JSON-RPC；所有连接共享同一个世界。

## 5. 库嵌入（游戏引擎直接调用）

零外部依赖，核心类型均可从 `vxl_phys_mcp` 使用：

```rust
use vxl_phys_mcp::game::GameSession;
use vxl_phys_mcp::protocol::McpServer;

// 引擎已有真实 World：直接接管，不复制、不简化
let session = GameSession::from_world(existing_world);
let mut server = McpServer::new(session);
let reply = server.handle_message(r#"{"jsonrpc":"2.0","id":1,"method":"ping"}"#);
```

- `GameSession::{new, from_world, world, world_mut}` 暴露底层 `World`，方便引擎渲染/回放与 MCP 共用同一世界。
- 多线程网络服务使用 `transport::SessionHandle`（消息通道 + 专用会话线程），或直接用
  `transport::{stdio, tcp, http, ws}` 的 `serve_*` 入口。
- 全部 crate 启用 `#![forbid(unsafe_code)]`，源码无外部 crate 依赖。

## 6. 验证

```bash
cargo test -p vxl-phys-mcp -- --test-threads=1
bash scripts/gate_all.sh
```

契约测试 `crates/vxl-phys-mcp/tests/mcp_contract.rs` 覆盖：JSON-RPC 初始化/版本协商/资源/错误码、
真实落体与状态哈希变化、非法参数与原子建世界、静态/运动学/冲量/外力语义、stdio 行协议、
HTTP 会话/CORS/DELETE/状态码、WebSocket 握手/文本帧/ping-pong/close、TCP 跨连接共享会话。
场景编辑契约 `crates/vxl-phys-mcp/tests/mcp_authoring.rs` 覆盖：材质注册/参数校验/绑定与生成体引用、
姿态传送与静态拒绝、接触流形读取与过滤、关节创建/马达真实驱动/限位/归一化轴/距离约束/可断裂关节。
场景闭环契约 `crates/vxl-phys-mcp/tests/mcp_scene_edit.rs` 覆盖：材质列表、关节移除与快照保留断裂状态、
快照/恢复（含重置世界后再恢复、变体修改后哈希逐位一致、恢复后重复步进哈希一致）、
删体重建与 id 映射/附着关节丢弃/失败原子性。
空间查询契约 `crates/vxl-phys-mcp/tests/mcp_query.rs` 覆盖：最近射线命中、内部起点、最大距离/体过滤、
球/盒/圆柱/胶囊/圆锥与旋转体精确求交、AABB 重叠与精确包围盒、非法输入拒绝、只读操作不改变状态哈希、
不支持形状显式计入 `skipped_unsupported`。
批量/导出契约 `crates/vxl-phys-mcp/tests/mcp_batch_export.rs` 覆盖：scene_batch 与等价顺序调用哈希一致、
失败整体回滚与禁止工具拒绝、world_export/world_import 对象与字符串双路径往返哈希逐位一致及后续步进一致、
非法导入保留原世界、world_diff 增删/字段/关节断裂/材质变化与只读性。
调参/资源契约 `crates/vxl-phys-mcp/tests/mcp_tuning_resources.rs` 覆盖：material_update 字段保留/切换/校验与受影响体、
joint_set_limits/joint_set_break_force 校验与永久断裂、resources/templates/list、单体/快照/接触资源读取、
快照资源可直接导入以及错误 URI 拒绝。