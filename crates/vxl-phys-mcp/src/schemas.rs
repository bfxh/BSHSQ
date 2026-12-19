//! MCP `tools/list` 的工具清单与 JSON Schema（供 AI 客户端做参数校验与提示）。
use crate::json::Json;

pub(crate) fn obj(props: Vec<(&str, Json)>, required: &[&str]) -> Json {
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

pub(crate) fn arr3(desc: &str) -> Json {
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
                (
                    "material",
                    int_prop("可选：材质 id（0=默认；先用 material_add 创建再追加体）"),
                ),
            ]),
        ),
        (
            "required",
            Json::array(vec![Json::text("kind"), Json::text("shape")]),
        ),
        ("additionalProperties", Json::boolean(false)),
    ])
}

pub(crate) fn number_prop(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("number")),
        ("description", Json::text(desc)),
    ])
}

pub(crate) fn int_prop(desc: &str) -> Json {
    Json::object(vec![
        ("type", Json::text("integer")),
        ("minimum", Json::uint(0)),
        ("description", Json::text(desc)),
    ])
}

fn output_schema() -> Json {
    Json::object(vec![
        ("type", Json::text("object")),
        (
            "description",
            Json::text(
                "成功时 structuredContent 的 JSON 对象；失败时 isError=true 且无 structuredContent",
            ),
        ),
        ("additionalProperties", Json::boolean(true)),
    ])
}

pub(crate) fn tool_obj(name: &str, desc: &str, schema: Json) -> Json {
    Json::object(vec![
        ("name", Json::text(name)),
        ("description", Json::text(desc)),
        ("inputSchema", schema),
        ("outputSchema", output_schema()),
    ])
}

/// 世界生命周期与查询工具。
fn tools_world() -> Vec<Json> {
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
    ]
}

/// 刚体操控工具。
fn tools_body_controls() -> Vec<Json> {
    vec![
        tool_obj(
            "body_get",
            "读取单个体的位置、旋转、速度、唤醒状态与逆质量。",
            obj(vec![("id", int_prop("体 id（0 起）"))], &["id"]),
        ),
        tool_obj(
            "body_set_velocity",
            "设置动态/运动学体的线速度和/或角速度；静态体拒绝。",
            obj(
                vec![
                    ("id", int_prop("体 id")),
                    ("linvel", arr3("线速度 [x,y,z]")),
                    ("angvel", arr3("角速度 [x,y,z]")),
                ],
                &["id"],
            ),
        ),
        tool_obj(
            "body_set_kinematic_velocity",
            "运动学体的速度驱动：线/角速度进入求解器，站在其上的载荷会被摩擦带走。",
            obj(
                vec![
                    ("id", int_prop("运动学体 id")),
                    ("linvel", arr3("线速度 [x,y,z]")),
                    ("angvel", arr3("角速度 [x,y,z]，默认 0")),
                ],
                &["id", "linvel"],
            ),
        ),
        tool_obj(
            "body_set_kinematic_target",
            "运动学位移驱动：按引擎固定 dt 反算本 tick 速度，使本 tick 末到达 target。",
            obj(
                vec![
                    ("id", int_prop("运动学体 id")),
                    ("target", arr3("本 tick 末目标位置 [x,y,z]")),
                ],
                &["id", "target"],
            ),
        ),
        tool_obj(
            "body_apply_impulse",
            "给动态体施加世界系脉冲；给定 point 时按真实刚体惯量同时产生角速度。",
            obj(
                vec![
                    ("id", int_prop("动态体 id")),
                    ("impulse", arr3("脉冲向量 [x,y,z]（N·s）")),
                    ("point", arr3("世界系作用点 [x,y,z]；省略则作用于质心")),
                ],
                &["id", "impulse"],
            ),
        ),
        tool_obj(
            "body_apply_force",
            "给动态体累加外力/外力矩，下一 tick 由真实积分器消费并清零；自动唤醒睡眠体。",
            obj(
                vec![
                    ("id", int_prop("动态体 id")),
                    ("force", arr3("外力 [x,y,z]（N）")),
                    ("torque", arr3("外力矩 [x,y,z]（N·m），默认 0")),
                ],
                &["id", "force"],
            ),
        ),
        tool_obj(
            "world_settle_initial",
            "对已有真实支撑接触且速度近零的动态体执行引擎预沉降（加载期直接置睡），返回置睡数量。",
            obj(vec![], &[]),
        ),
    ]
}

/// 材质与姿态编辑工具。
fn tools_materials() -> Vec<Json> {
    vec![
        tool_obj(
            "material_add",
            "注册引擎原生物理材质（库仑/静动 Stribeck/各向异性+传送带带速 + 恢复系数）。返回材质 id 与字段；随后用 body_set_material 绑定或 body_spawn 的 material 字段引用。",
            obj(vec![
                ("type", Json::object(vec![
                    ("type", Json::text("string")),
                    ("enum", Json::array(vec![
                        Json::text("coulomb"),
                        Json::text("static_kinetic"),
                        Json::text("anisotropic"),
                    ])),
                    ("description", Json::text("摩擦模型，默认 coulomb")),
                ])),
                ("mu", number_prop("coulomb 摩擦系数，有限 >= 0，默认 0.5")),
                ("mu_s", number_prop("static_kinetic 静摩擦系数，>= 0")),
                ("mu_k", number_prop("static_kinetic 动摩擦系数，>= 0")),
                ("v_crit", number_prop("static_kinetic 临界速度，>= 0")),
                ("mu1", number_prop("anisotropic 主轴 1 摩擦，>= 0")),
                ("mu2", number_prop("anisotropic 主轴 2 摩擦，>= 0")),
                ("angle", number_prop("anisotropic 主轴方向角（弧度），默认 0")),
                ("belt", number_prop("anisotropic 传送带带速 m/s，默认 0")),
                ("restitution", number_prop("恢复系数 0..=1，默认 0")),
            ], &[]),
        ),
        tool_obj(
            "material_update",
            "运行时修改已注册材质的摩擦模型/参数与恢复系数（至少给一个字段；不改 type 时只改当前模型对应字段），并唤醒引用该材质的动态/运动学体。返回更新后的材质与受影响体数。",
            obj(vec![
                ("id", int_prop("已注册材质 id")),
                ("type", Json::object(vec![
                    ("type", Json::text("string")),
                    ("enum", Json::array(vec![
                        Json::text("coulomb"),
                        Json::text("static_kinetic"),
                        Json::text("anisotropic"),
                    ])),
                    ("description", Json::text("可选：切换摩擦模型")),
                ])),
                ("mu", number_prop("coulomb 摩擦系数，>= 0")),
                ("mu_s", number_prop("static_kinetic 静摩擦系数，>= 0")),
                ("mu_k", number_prop("static_kinetic 动摩擦系数，>= 0")),
                ("v_crit", number_prop("static_kinetic 临界速度，>= 0")),
                ("mu1", number_prop("anisotropic 主轴 1 摩擦，>= 0")),
                ("mu2", number_prop("anisotropic 主轴 2 摩擦，>= 0")),
                ("angle", number_prop("anisotropic 主轴方向角（弧度）")),
                ("belt", number_prop("anisotropic 传送带带速 m/s")),
                ("restitution", number_prop("恢复系数 0..=1")),
            ], &["id"]),
        ),
        tool_obj(
            "body_set_material",
            "把已注册材质绑定到指定体（静态/动态/运动学均可）；返回体状态（含 material id）。",
            obj(vec![
                ("id", int_prop("体 id")),
                ("material", int_prop("已注册材质 id")),
            ], &["id", "material"]),
        ),
        tool_obj(
            "body_set_pose",
            "传送动态/运动学体：设置位置和/或旋转（四元数自动归一化）并唤醒；静态体拒绝（静态几何请重建世界）。速度保持不变。",
            obj(vec![
                ("id", int_prop("动态/运动学体 id")),
                ("position", arr3("新位置 [x,y,z]")),
                ("rotation", arr4("新旋转四元数 [x,y,z,w]")),
            ], &["id"]),
        ),
    ]
}

/// 关节与接触诊断工具。
fn tools_joints_contacts() -> Vec<Json> {
    vec![
        tool_obj(
            "joint_add",
            "在两个真实刚体之间创建引擎原生关节（球/转动/固定/棱柱/距离），支持局部锚点、轴、限位、马达与断裂力；不修改或简化求解器。",
            obj(vec![
                ("kind", Json::object(vec![
                    ("type", Json::text("string")),
                    ("enum", Json::array(vec![
                        Json::text("spherical"),
                        Json::text("revolute"),
                        Json::text("fixed"),
                        Json::text("prismatic"),
                        Json::text("distance"),
                    ])),
                ])),
                ("a", int_prop("第一个体 id")),
                ("b", int_prop("第二个体 id（必须与 a 不同）")),
                ("anchor_a", arr3("a 的体局部锚点，默认 [0,0,0]")),
                ("anchor_b", arr3("b 的体局部锚点，默认 [0,0,0]")),
                ("axis", arr3("体局部自由轴（revolute/prismatic 用），默认 [1,0,0]")),
                ("rest", number_prop("distance 关节静止距离，必须 > 0")),
                ("limits", Json::object(vec![
                    ("type", Json::text("array")),
                    ("items", Json::object(vec![("type", Json::text("number"))])),
                    ("minItems", Json::uint(2)),
                    ("maxItems", Json::uint(2)),
                    ("description", Json::text("[lower, upper] 限位（要求 lower < upper）")),
                ])),
                ("motor", Json::object(vec![
                    ("type", Json::text("object")),
                    ("properties", Json::object(vec![
                        ("target_velocity", number_prop("目标速度（rad/s 或 m/s），默认 0")),
                        ("max_force", number_prop("最大力/矩，有限 >= 0")),
                    ])),
                    ("required", Json::array(vec![Json::text("max_force")])),
                    ("description", Json::text("关节马达")),
                ])),
                ("break_force", number_prop("可选：断裂力阈值（N，有限 > 0），超过后永久断开")),
            ], &["kind", "a", "b"]),
        ),
        tool_obj(
            "joint_list",
            "列出当前世界全部关节的参数、马达/限位状态与是否已断裂。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "joint_set_motor",
            "修改已有关节的马达目标速度与最大力/矩，并唤醒两端动态体。",
            obj(vec![
                ("id", int_prop("关节 id")),
                ("target_velocity", number_prop("目标相对速度（rad/s 或 m/s）")),
                ("max_force", number_prop("最大力/矩（有限 >= 0）")),
            ], &["id", "target_velocity", "max_force"]),
        ),
        tool_obj(
            "joint_set_limits",
            "运行时修改转动/棱柱关节的限位 [lower, upper]（要求 lower < upper），并唤醒两端动态体。",
            obj(vec![
                ("id", int_prop("关节 id")),
                ("limits", Json::object(vec![
                    ("type", Json::text("array")),
                    ("items", Json::object(vec![("type", Json::text("number"))])),
                    ("minItems", Json::uint(2)),
                    ("maxItems", Json::uint(2)),
                    ("description", Json::text("[lower, upper] 限位（要求 lower < upper）")),
                ])),
            ], &["id", "limits"]),
        ),
        tool_obj(
            "joint_set_break_force",
            "运行时修改关节断裂力阈值（N；有限 >= 0，0 表示不再断裂），并唤醒两端动态体；已断关节保持断裂。",
            obj(vec![
                ("id", int_prop("关节 id")),
                ("break_force", number_prop("断裂力阈值（N，有限 >= 0）")),
            ], &["id", "break_force"]),
        ),
        tool_obj(
            "world_contacts",
            "读取上一 tick 真实窄相/求解阶段产生的全部接触流形（a/b、法线、接触点/深度/特征 ID），可按 body_ids 过滤。",
            obj(vec![
                ("body_ids", Json::object(vec![
                    ("type", Json::text("array")),
                    ("items", Json::object(vec![("type", Json::text("integer"))])),
                    ("description", Json::text("可选：只返回涉及这些体的流形")),
                ])),
            ], &[]),
        ),
    ]
}

/// 场景快照/删除与对象清理工具。
fn tools_scene_edit() -> Vec<Json> {
    vec![
        tool_obj(
            "world_snapshot",
            "保存当前真实世界快照（体类型/形状/位姿/速度/质量惯量/攒力/睡眠/材质、材质表、关节与断裂状态、重力、tick），返回 snapshot_id。恢复后可继续确定性演算。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "world_restore",
            "原子恢复指定快照：完整重建真实 World 并替换当前世界；未知 snapshot_id 或重建失败时保留原世界。返回恢复后的世界摘要。",
            obj(vec![("snapshot_id", int_prop("world_snapshot 返回的快照 id"))], &["snapshot_id"]),
        ),
        tool_obj(
            "world_snapshot_list",
            "列出当前会话全部快照的 id、tick、状态哈希与体/材质/关节数量。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "body_remove",
            "从场景删除指定体：重建真实世界并保留其余体精确状态/材质/关节；附着于该体的关节一并丢弃，返回体/关节新旧 id 映射与结果摘要。",
            obj(vec![("id", int_prop("要删除的体 id"))], &["id"]),
        ),
        tool_obj(
            "material_list",
            "列出当前世界全部物理材质（含 id=0 默认材质）及摩擦模型/恢复系数字段。",
            obj(vec![], &[]),
        ),
        tool_obj(
            "joint_remove",
            "手动移除关节：永久标记为断裂并唤醒两端，索引保留，后续求解跳过该关节。",
            obj(vec![("id", int_prop("要移除的关节 id"))], &["id"]),
        ),
    ]
}

/// 完整工具清单（键名与 `tools.rs` 的分发一一对应）。
pub fn list_tools() -> Vec<Json> {
    let mut tools = tools_world();
    tools.extend(tools_body_controls());
    tools.extend(tools_materials());
    tools.extend(tools_joints_contacts());
    tools.extend(tools_scene_edit());
    tools.extend(crate::query::tools_query());
    tools.extend(crate::batch::tools_batch());
    tools.extend(crate::export::tools_export());
    tools
}
