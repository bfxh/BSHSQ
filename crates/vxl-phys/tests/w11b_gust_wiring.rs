//! **W1.1b 接线判据**：物理侧自己吃阵风——`World` 有仿真时钟，`aero_pass` 按它逐子步预算一次
//! 风速增量，面元 / 布 / 介质三条腿都吃到（此前阵风只在渲染侧被采样）。
//!
//! 判据五条（口径出处：`docs/WEATHER-ROADMAP.md` §1 的 W1.1b、
//! `vxl-phys-aero/examples/w1_gust_cost.rs` 的"接线口径（给 W1.1b 的硬约束）"）：
//! ① 时钟 = `tick · config.dt`（与子步数无关）；
//! ② **默认档逐位不变**：不调阵风 vs 显式 `WindGust::OFF` ⇒ 末态位/速度/气动力**逐位**相同；
//! ③ **接线断言**：阵风档在 tick `k` 的面元合力，**逐位**等于把 `cfg.wind` 直接设成
//!    `WindGust::wind_at(base, k·dt)` 的常量风档 ⇒ 证明吃进去的就是那个 `t`；
//! ④ **反证**：同一读数与"常量基准风"必须**不等**（否则 ③ 在测一个没接线的空东西）；
//! ⑤ 布那条腿 + 对外读数：`cloth.aero.cfg.wind` 与 `World::aero_wind_at` 都落在同一支解析风上，
//!    且**方向不变、只调幅值**。
//!
//! ⚠️ 本文件不许出现 `unwrap` / `expect` / `panic!` / `.clone()`（新文件零基线）。
use vxl_phys::{AeroExt, AeroWakeExt, BodyBuildExt, MeshExt, SoftExt, Vec3, World};
use vxl_phys_aero::{AeroConfig, WindGust};
use vxl_phys_core::{PhysConfig, Quat, Shape};
use vxl_phys_soft::{ClothSheet, Stiffness};

/// 平铺网格（`n×n` 格、跨度 `±size`、落在 `y = 0` 平面；口径同 `aero_face_forces.rs`）。
fn plate(n: usize, size: f32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let mut pts = Vec::new();
    let mut tris = Vec::new();
    for iz in 0..=n {
        for ix in 0..=n {
            let s = 2.0 * size / n as f32;
            pts.push(Vec3::new(-size + s * ix as f32, 0.0, -size + s * iz as f32));
        }
    }
    for iz in 0..n as u32 {
        for ix in 0..n as u32 {
            let a = iz * (n as u32 + 1) + ix;
            let (c, d) = (a + 1, a + n as u32 + 1);
            tris.push([a, d, c]);
            tris.push([c, d, d + 1]);
        }
    }
    (pts, tris)
}

/// 静态薄板（面元速度恒 0 ⇒ 气动力只由风决定，可**逐位**对拍）+ 气动域。
/// `gust = Some(_)` ⇒ 开完域立刻接上阵风参数。
fn static_sheet(wind: [f32; 3], gust: Option<WindGust>) -> (World, u32) {
    let (pts, tris) = plate(2, 0.5);
    let mut w = World::new(PhysConfig::default());
    let mesh = w.add_trimesh(pts, tris);
    let half = w.trimesh_half_extents(mesh);
    let b = w.add_static(Shape::TriMesh { mesh, half }, Vec3::ZERO, Quat::IDENTITY);
    w.set_aero(AeroConfig {
        wind,
        ..AeroConfig::default()
    });
    if let Some(g) = gust {
        w.set_aero_gust(g);
    }
    (w, b)
}

/// 零重力下的动态薄板（末态位姿受气动力影响 ⇒ 用来钉"默认档逐位不变"）。
fn drifting_sheet(wind: [f32; 3], gust: Option<WindGust>) -> (World, u32) {
    let (pts, tris) = plate(2, 0.5);
    let mut w = World::new(PhysConfig {
        gravity: Vec3::ZERO,
        ..PhysConfig::default()
    });
    let mesh = w.add_trimesh(pts, tris);
    let b = w.spawn_trimesh_body(mesh, Vec3::ZERO, Quat::IDENTITY, 1000.0, 0.01);
    w.set_aero(AeroConfig {
        wind,
        ..AeroConfig::default()
    });
    if let Some(g) = gust {
        w.set_aero_gust(g);
    }
    (w, b)
}

/// 竖直旗面（顶边钉住、面法向 = `x`）+ 气动域；口径同 `cloth_wind_scene.rs`。
fn flag_in_wind(wind: [f32; 3], gust: Option<WindGust>) -> World {
    let mut w = World::new(PhysConfig::default());
    let (pts, tris, rail) = flag(3, 0.3);
    let mut sc = ClothSheet::new(pts, tris, 1000.0, 0.01, Stiffness::Standard);
    for i in rail {
        sc.set_pinned(i, true);
    }
    w.add_cloth(sc);
    w.set_aero(AeroConfig {
        wind,
        ..AeroConfig::default()
    });
    if let Some(g) = gust {
        w.set_aero_gust(g);
    }
    w
}

/// 竖直旗面网格（同 `cloth_wind_scene.rs` 的夹具）。
fn flag(n: usize, size: f32) -> (Vec<Vec3>, Vec<[u32; 3]>, Vec<usize>) {
    let (mut pts, mut tris, mut rail) = (Vec::new(), Vec::new(), Vec::new());
    let s = 2.0 * size / n as f32;
    for iy in 0..=n {
        for iz in 0..=n {
            pts.push(Vec3::new(0.0, -(iy as f32) * s, -size + s * iz as f32));
            if iy == 0 {
                rail.push(pts.len() - 1);
            }
        }
    }
    for iy in 0..n as u32 {
        for iz in 0..n as u32 {
            let a = iy * (n as u32 + 1) + iz;
            let (c, d) = (a + 1, a + n as u32 + 1);
            tris.push([a, d, c]);
            tris.push([c, d, d + 1]);
        }
    }
    (pts, tris, rail)
}

/// **① 时钟口径**：`sim_time` = `tick · config.dt`，且**与子步数无关**（一个 tick 内所有子步同值）。
#[test]
fn sim_time_is_the_tick_clock_scaled_by_dt() {
    let mut w = World::new(PhysConfig::default());
    assert_eq!(w.sim_time(), 0.0, "未步进 ⇒ 时钟读 0");
    for k in 1..=40usize {
        w.step();
        assert_eq!(
            w.sim_time(),
            k as f32 * w.config.dt,
            "第 {k} tick 后时钟应 = tick·dt（{:#?}）",
            w.sim_time()
        );
    }
    let mut fat = World::new(PhysConfig {
        substeps: 5,
        ..PhysConfig::default()
    });
    for _ in 0..40 {
        fat.step();
    }
    assert_eq!(
        fat.sim_time(),
        w.sim_time(),
        "时钟走 tick，不随 `substeps` 变（否则一子步一次的阵风会重复推进）"
    );
}

/// **② 默认档逐位不变**：`WindGust::OFF` 与"根本没调"必须给出同一末态（零代际）。
#[test]
fn gust_off_leaves_the_pipeline_bitwise_unchanged() {
    let base = [5.0f32, 0.0, -3.0];
    let (mut a, ba) = drifting_sheet(base, None);
    let (mut b, bb) = drifting_sheet(base, Some(WindGust::OFF));
    let (mut c, bc) = drifting_sheet(
        base,
        Some(WindGust {
            sine_amp: 4.0,
            period_s: 6.0,
            pink_amp: 2.0,
            octaves: 3,
            base_cell_s: 1.5,
            seed: 0x5EED,
            ..WindGust::OFF
        }),
    );
    for _ in 0..60 {
        a.step();
        b.step();
        c.step();
    }
    assert_eq!(
        a.aero_force(ba),
        b.aero_force(bb),
        "OFF 档的合力快照必须逐位等于不调"
    );
    assert_eq!(
        a.bodies.position[ba as usize], b.bodies.position[bb as usize],
        "OFF 档不该动末态位置"
    );
    assert_eq!(
        a.bodies.linvel[ba as usize], b.bodies.linvel[bb as usize],
        "OFF 档不该动末态速度"
    );
    // 第三条：正弦 + 1/f 都开着 ⇒ 末态必然偏离 OFF 档（这一条就是"接线没生效"的反证）。
    assert_ne!(
        a.bodies.position[ba as usize], c.bodies.position[bc as usize],
        "开着阵风的第三条必须走得不一样（一样 ⇒ 阵风根本没接上进物理）"
    );
}

/// **③ + ④ 面元腿**：阵风档 tick `k` 的合力 == 常量风档（风 = `g.wind_at(base, k·dt)`）**逐位**；
/// 同一读数与"常量基准风"**不等**（反证）。
#[test]
fn face_leg_consumes_the_gust_at_the_tick_clock() {
    let base = [6.0f32, 0.0, 2.0];
    let g = WindGust::sine(3.0, 7.0, 1.1);
    let base_v = Vec3::new(base[0], base[1], base[2]);
    let (mut a, ba) = static_sheet(base, Some(g));
    let (mut plain, bp) = static_sheet(base, None);
    for tick in 0..12u64 {
        a.step();
        plain.step();
        let t = tick as f32 * a.config.dt; // 本 tick 所有子步读到的同一个 t
        let want = g.wind_at(base_v, t);
        let mut ref_w = static_sheet([want.x, want.y, want.z], None);
        ref_w.0.step();
        assert_eq!(
            a.aero_force(ba),
            ref_w.0.aero_force(ref_w.1),
            "tick {tick}：面元腿必须逐位等于把风设成解析阵风值 `{want:?}` 的常量风档"
        );
        assert_ne!(
            a.aero_force(ba),
            plain.aero_force(bp),
            "tick {tick}：与常量基准风必须不同（相同 ⇒ 判据 ③ 在测空东西）"
        );
    }
}

/// **⑤a 布腿**：下发的 `cloth.aero.cfg.wind` = 解析阵风值（逐位），且方向不变。
#[test]
fn cloth_leg_gets_the_modulated_base_wind() {
    let base = [8.0f32, 0.0, 0.0];
    let g = WindGust::sine(4.0, 5.0, 0.9);
    let base_v = Vec3::new(base[0], base[1], base[2]);
    let mut w = flag_in_wind(base, Some(g));
    for tick in 0..5u64 {
        w.step();
        let t = tick as f32 * w.config.dt;
        let want = g.wind_at(base_v, t);
        let got = match w.cloth(0) {
            Some(c) => c.aero.cfg.wind,
            None => [f32::NAN; 3],
        };
        assert_eq!(
            got,
            [want.x, want.y, want.z],
            "tick {tick}：布腿的风必须是 `{want:?}`（实得 {got:?}）"
        );
        assert!(
            want.y == 0.0 && want.z == 0.0 && want.x > 0.0,
            "阵风只调幅值 ⇒ +x 基准风不该被转出别的分量（实得 {want:?}）"
        );
    }
}

/// **⑤b 对外读数 / 介质腿**：`aero_wind_at` 与 `MediumField::sample` 同源，都吃同一标量增量。
#[test]
fn the_read_api_reports_the_gusted_wind() {
    let base = [4.0f32, -1.0, 0.0];
    let g = WindGust::sine(2.5, 9.0, 0.7);
    let base_v = Vec3::new(base[0], base[1], base[2]);
    let (mut w, _b) = static_sheet(base, Some(g));
    for tick in 0..8u64 {
        w.step();
        let t = tick as f32 * w.config.dt;
        assert_eq!(
            w.aero_wind_at(Vec3::new(1.5, -0.25, 0.75)),
            g.wind_at(base_v, t),
            "tick {tick}：对外读数应 = 解析阵风风（读的就是 `aero_pass` 预算的那一份）"
        );
    }
}
