//! MCP `tools/list` 的工具清单与 JSON Schema（供 AI 客户端做参数校验与提示）。

use crate::json::Json;

fn obj(props: Vec<(&str, Json)>, required: &[&str]) -> Json {
    Json::object(vec![
        ("type", Json::text("object")),
        ("properties", Json::object(props)),
        (
            "required",
            Json::array(required.iter().map(|s| Json::text(*s)).collect()),
        ),
        ("additionalProperties", Json::boolean(false)),
    ])
}

fn arr3(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("array")),
        ("description", Json::text(desc)),
        ("items", Json::object(vec![("type", Json::text("number"))])),
        ("minItems", Json::uint(3)),
        ("maxItems", Json::uint(3)),
    ])
}

fn arr4(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("array")),
        ("description", Json::text(desc)),
        ("items", Json::object(vec![("type", Json::text("number"))])),
        ("minItems", Json::uint(4)),
        ("maxItems", Json::uint(4)),
    ])
}

fn shape_schema() -> Json {
    Json::object(vec![
        ("type", Json::text("object")),
        (
            "description",
            Json::text("shape.type 为 box/sphere/cylinder/capsule/cone；尺寸必须有限且 > 0"),
        ),
        (
            "properties",
            Json::object(vec![
                ("type", Json::object(vec![("type", Json::text("string"))])),
                ("half", arr3("box 半长 [x,y,z]")),
                ("radius", Json::object(vec![("type", Json::text("number"))])),
                (
                    "half_height",
                    Json::object(vec![("type", Json::text("number"))]),
                ),
            ]),
        ),
        ("required", Json::array(vec![Json::text("type")])),
        ("additionalProperties", Json::boolean(false)),
    ])
}

fn body_schema() -> Json {
    Json::object(vec![
        ("type", Json::text("object")),
        (
            "properties",
            Json::object(vec![
                (
                    "kind",
                    Json::object(vec![
                        ("type", Json::text("string")),
                        (
                            "enum",
                            Json::array(vec![
                                Json::text("static"),
                                Json::text("dynamic"),
                                Json::text("kinematic"),
                            ]),
                        ),
                    ]),
                ),
                ("shape", shape_schema()),
                ("position", arr3("初始位置 [x,y,z]，默认 [0,0,0]")),
                (
                    "rotation",
                    arr4("单位四元数 [x,y,z,w]；非零有限，自动归一化；默认 identity"),
                ),
                (
                    "density",
                    number_prop("动态体密度 kg/m^3，有限 > 0，默认 1000"),
                ),
                ("linvel", arr3("初始线速度 [x,y,z]；静态体必须为零")),
                ("angvel", arr3("初始角速度 [x,y,z]；静态体必须为零")),
            ]),
        ),
        (
            "required",
            Json::array(vec![Json::text("kind"), Json::text("shape")]),
        ),
        ("additionalProperties", Json::boolean(false)),
    ])
}

fn number_prop(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("number")),
        ("description", Json::text(desc)),
    ])
}

fn int_prop(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("integer")),
        ("minimum", Json::uint(0)),
        ("description", Json::text(desc)),
    ])
}

fn tool_obj(name: &str, desc: &str, schema: Json) -> Json {
    Json::object(vec![
        ("name", Json::text(name)),
        ("description", Json::text(desc)),
        ("inputSchema", schema),
    ])
}

/// 完整工具清单（键名与 `tools.rs` 的分发一一对应）。
pub fn list_tools() -> Vec<Json> {
    vec![
        tool_obj(
            "engine_info",
            "返回引擎版本、物理真实性约定、支持的传输协议与工具摘要。开始制作场景前可先调用。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "world_create",
            "新建/重置真实 BSHSQ 物理世界（锁默认物理档位：2 子步×3 迭代，不提供简化模式）。可同时批量创建初始物体；任一物体会非法则整个创建失败且不替换旧世界。返回世界摘要与 created_count，用 world_state 读取体列表。",
            obj(vec![
                ("gravity", arr3("重力加速度 [x,y,z]，默认 [0,-9.81,0]")),
                ("bodies", Json::object(vec![
                    ("type", Json::text("array")),
                    ("items", body_schema()),
                    ("description", Json::text("初始物体规格数组，按顺序分配 id 0..n-1")),
                ])),
            ], &[]),
        ),
        tool_obj(
            "body_spawn",
            "向当前世界追加一个刚体（真实物理求解；返回新体 id 与状态）。",
            body_schema(),
        ),
        tool_obj(
            "world_step",
            "按固定步长 1/60s 推进真实物理管线 ticks 次，返回摘要（tick、健康度与规范状态哈希，不含体列表）。",
            obj(vec![
                ("ticks", int_prop("推进步数，1..=1000000；默认 1")),
            ], &[]),
        ),
        tool_obj(
            "world_state",
            "读取世界配置、健康度、状态哈希和体状态；传 body_ids 可只读指定体。",
            obj(vec![
                ("body_ids", Json::object(vec![
                    ("type", Json::text("array")),
                    ("items", Json::object(vec![("type", Json::text("integer"))])),
                    ("description", Json::text("可选：只返回这些体 id 的状态")),
                ])),
            ], &[]),
        ),
        tool_obj(
            "world_hash",
            "返回当前世界规范状态哈希（xxh3-128），用于确定性对拍。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "body_get",
            "读取单个体的位置、旋转、速度、唤醒状态与逆质量。",
            obj(vec![("id", int_prop("体 id（0 起）"))], &["id"]),
        ),
        tool_obj(
            "body_set_velocity",
            "设置动态/运动学体的线速度和/或角速度；静态体拒绝。",
            obj(vec![
                ("id", int_prop("体 id")),
                ("linvel", arr3("线速度 [x,y,z]")),
                ("angvel", arr3("角速度 [x,y,z]")),
            ], &["id"]),
        ),
        tool_obj(
            "body_set_kinematic_velocity",
            "运动学体的速度驱动：线/角速度进入求解器，站在其上的载荷会被摩擦带走。",
            obj(vec![
                ("id", int_prop("运动学体 id")),
                ("linvel", arr3("线速度 [x,y,z]")),
                ("angvel", arr3("角速度 [x,y,z]，默认 0")),
            ], &["id", "linvel"]),
        ),
        tool_obj(
            "body_set_kinematic_target",
            "运动学位移驱动：按引擎固定 dt 反算本 tick 速度，使本 tick 末到达 target。",
            obj(vec![
                ("id", int_prop("运动学体 id")),
                ("target", arr3("本 tick 末目标位置 [x,y,z]")),
            ], &["id", "target"]),
        ),
        tool_obj(
            "body_apply_impulse",
            "给动态体施加世界系脉冲；给定 point 时按真实刚体惯量同时产生角速度。",
            obj(vec![
                ("id", int_prop("动态体 id")),
                ("impulse", arr3("脉冲向量 [x,y,z]（N·s）")),
                ("point", arr3("世界系作用点 [x,y,z]；省略则作用于质心")),
            ], &["id", "impulse"]),
        ),
        tool_obj(
            "body_apply_force",
            "给动态体累加外力/外力矩，下一 tick 由真实积分器消费并清零；自动唤醒睡眠体。",
            obj(vec![
                ("id", int_prop("动态体 id")),
                ("force", arr3("外力 [x,y,z]（N）")),
                ("torque", arr3("外力矩 [x,y,z]（N·m），默认 0")),
            ], &["id", "force"]),
        ),
        tool_obj(
            "world_settle_initial",
            "对已有真实支撑接触且速度近零的动态体执行引擎预沉降（加载期直接置睡），返回置睡数量。",
            obj(vec![], &[]),
        ),
    ]
}
