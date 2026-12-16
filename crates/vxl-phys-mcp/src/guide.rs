//! MCP 资源 `vxl://guide`：给 AI 的速查说明（不依赖任何外部模型知识）。

/// 面向 AI/游戏制作工具的 MCP 快速指南（Markdown）。
pub const GUIDE: &str = "\
# BSHSQ vxl_phys MCP 操作指南

你正在直接操控真实 BSHSQ 物理引擎的 `World`（固定步长 1/60s，默认 2 substeps × 3 速度迭代）。
**没有简化物理、没有跳过碰撞/接触/积分/休眠的快捷模式**：先用工具搭场景，再步进并用 `world_state` 读取真实状态。

## 典型流程
1. `world_create`：设置重力（可选 `[0,-9.81,0]`）并可批量放入地面 + 物体。
2. 需要追加物体时调用 `body_spawn`（`kind`: static/dynamic/kinematic；`shape.type`: box/sphere/cylinder/capsule/cone）。
3. `world_step`：推进 1 或多个 tick（每次调用返回摘要与状态哈希）。
4. `world_state`：读取完整状态；可用 `body_ids` 只取关心的体。
5. 操控：`body_set_velocity` / `body_set_kinematic_velocity` / `body_set_kinematic_target` /
   `body_apply_impulse`（世界系、可给作用点产生转动）/ `body_apply_force`（下一 tick 积分器消费）。

## 单位与坐标
- 长度：米；时间：秒；质量由 `density`（kg/m³，默认 1000）和形状体积决定。
- 位置 `[x,y,z]`；旋转 `[x,y,z,w]` 四元数（自动归一化）；重力默认沿 -Y。
- 形状参数：`box.half=[hx,hy,hz]`；`sphere.radius`；`cylinder/capsule/cone` 用 `radius` + `half_height`（沿 Y）。
- `box.half`、`radius`、`half_height` 必须有限且 > 0；非法物体会被拒绝，绝不静默改成近似体。

## 确定性
- 同样输入序列得到同样 `state_hash`（xxh3-128），可用于回归对拍。
- 运动学体（`kind=kinematic`）速度进入求解器，放在上面的载荷会被真实摩擦带走；
  静态体（`static`）不能用速度/冲量驱动，调用会明确返回 `isError:true`。

## 最小例子（tools/call）
```json
{\"name\":\"world_create\",\"arguments\":{\"gravity\":[0,-9.81,0],\"bodies\":[
  {\"kind\":\"static\",\"shape\":{\"type\":\"box\",\"half\":[5,0.5,5]},\"position\":[0,-0.5,0]},
  {\"kind\":\"dynamic\",\"shape\":{\"type\":\"sphere\",\"radius\":0.25},\"position\":[0,2,0]}
]}}
```
然后 `{\"name\":\"world_step\",\"arguments\":{\"ticks\":60}}`，再 `{\"name\":\"world_state\",\"arguments\":{}}` 查看球体落点与接触。

## 传输协议
- stdio：MCP 标准换行分隔 JSON-RPC 2.0（`vxl-phys-mcp --transport stdio`）。
- HTTP：POST `/mcp`（`application/json`，支持 `Mcp-Session-Id` / OPTIONS CORS / DELETE）。
- WebSocket：`ws://HOST:PORT`（同一 JSON-RPC 文本帧）。
- TCP：换行分隔 JSON-RPC（给本地游戏桥/进程对接）。
详见仓库 `docs/MCP.md`。
";
