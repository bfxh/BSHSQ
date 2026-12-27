//! **W2.1 雨滴粒子判据**（模型在 `crates/vxl-phys/src/world_step/rain.rs`）。
//!
//! 判据（对应 `docs/WEATHER-ROADMAP.md` 的 W2.1 行「布面在给定雨强下的下沉量与解析（质量通量）
//! 一致 ±10%」）：
//! 1. **下落速度 vs 解析解**：二次拖曳的精确解 `v = v_t·sqrt(1 − exp(−2gH/v_t²))`，±1%
//!    （两个高度 + 三档子步 ⇒ 钉的是积分器精度，不是"整段碰巧对上"）。
//! 2. **动量通量 vs 质量通量 × 末速**：全钉住的水平布上实测 `ΔJ_y/(A·T)` 对 `ρ_w·R·v_impact`，±10%。
//! 3. **布下沉量 vs 等效压强通道**：雨滴通道 vs **独立实现**的均匀压强 `p = ρ_w·R·v_impact`
//!    （按**水平投影面积**分给三角顶点，与雨滴代码零共用），两者相对差 ≤ 10%。
//! 4. **关档逐位不动**：`rate = 0` ⇒ 零滴 ⇒ `cloth.vel` / `bodies.force` 逐位不变。
//! 5. **单滴打在自由体上**：`force = J/h_sub`（`÷h_sub` 口径，差一个 `substeps` 因子即红），
//!    端到端 `Δv = J/M`。
//! 6. **重心权拆分守恒**：线动量 `Σ m_i·Δv_i = J`、角动量 `Σ m_i·r_i×Δv_i = r_c × J`。
//! 7. **单调性**：雨强越大 ⇒ 交付的冲量通量越大。
//! 8. **质量守恒**：已生成 = 已落地 + 在飞。
//! 9. **相对速度口径**：表面与雨滴同速 ⇒ 冲量为零（钉住 `v_rel`，不是 `v_drop`）。
//! 10. `terminal_speed ≤ 0` ⇒ 无拖曳自由落体（钉住 `κ = 0` 那一支）。
//!
//! 新文件 ⇒ `unwrap`/`expect`/`panic!`/`todo!` 一律不用（各棘轮门对新文件零基线）。
use vxl_phys::world_step::rain::{drop_mass_of, mm_per_hour, terminal_speed_of, RainSystem};
use vxl_phys::{BodyBuildExt, World};
use vxl_phys_core::interop::NoProviders;
use vxl_phys_core::{PhysConfig, Quat, Shape, Vec3};
use vxl_phys_soft::{ClothSheet, Stiffness};

const DT: f32 = 1.0 / 60.0;
const G: f32 = 9.81;
const RHO_W: f32 = 1000.0;
/// 终端速度（显式常数 ⇒ 判据链上无 `exp`，逐位可复现）。
const VT: f32 = 6.5;
/// 雨滴直径 4 mm（`ρ_w·π/6·D³ ≈ 3.35e-5 kg`）。
const DIAMETER: f32 = 0.004;
/// 生成高度到布面的落差（m）。
const FALL: f32 = 5.0;
/// 预热 / 统计窗（tick）。
const SETTLE: usize = 300;
const WINDOW: usize = 300;
/// 下沉量判据的总 tick 与末段平均窗。
const SAG_TICKS: usize = 400;
const SAG_AVG: usize = 40;

fn gravity() -> Vec3 {
    Vec3::new(0.0, -G, 0.0)
}

/// 二次拖曳的**解析**末速：从静止相对空气下落 `h` 后的速度 `v_t·sqrt(1 − exp(−2g·h/v_t²))`。
fn impact_speed(vt: f32, g: f32, h: f32) -> f32 {
    vt * (1.0 - (-2.0 * g * h / (vt * vt)).exp()).sqrt()
}

/// 水平方布：`n × n` 格、边长 `side`、`y = 0`；`pin_all` = 全部钉住（测通量用，否则四角钉住）。
fn sheet(n: usize, side: f32, pin_all: bool) -> ClothSheet {
    let (mut pts, mut tris) = (Vec::new(), Vec::new());
    let step = side / n as f32;
    for iz in 0..=n {
        for ix in 0..=n {
            pts.push(Vec3::new(step * ix as f32, 0.0, step * iz as f32));
        }
    }
    let row = (n + 1) as u32;
    for iz in 0..n as u32 {
        for ix in 0..n as u32 {
            let a = iz * row + ix;
            tris.push([a, a + row, a + 1]);
            tris.push([a + 1, a + row, a + row + 1]);
        }
    }
    let mut cloth = ClothSheet::new(pts, tris, 40.0, 1e-3, Stiffness::Standard);
    let last = (n + 1) * (n + 1) - 1;
    let corners = [0, n, (n + 1) * n, last];
    for i in 0..cloth.pos.len() {
        if pin_all || corners.contains(&i) {
            cloth.set_pinned(i, true);
        }
    }
    cloth
}

/// 覆盖整张布的雨：`side × side` 撒落区、生成高度 `top`、雨强 `mm_per_h`。
fn rain_over(side: f32, top: f32, mm_per_h: f32) -> RainSystem {
    let mut rain = RainSystem::new(mm_per_hour(mm_per_h), drop_mass_of(DIAMETER), VT);
    rain.origin = Vec3::new(0.0, top, 0.0);
    rain.extent = Vec3::new(side, 0.0, side);
    rain.floor_y = -1.0;
    rain.substeps = 4;
    rain
}

/// 独立参照通道：均匀**向下**压强 `p`（Pa），按**水平投影面积**分给三角顶点。
/// 与雨滴通道零共用代码；投影面积口径 = 雨滴按水平面积交付动量通量。
fn apply_pressure(cloth: &mut ClothSheet, p: f32, dt: f32) {
    let mut dv = vec![Vec3::ZERO; cloth.pos.len()];
    for t in &cloth.tris {
        let (i0, i1, i2) = (t[0] as usize, t[1] as usize, t[2] as usize);
        let (p0, p1, p2) = (cloth.pos[i0], cloth.pos[i1], cloth.pos[i2]);
        let proj = 0.5 * (p1 - p0).cross(p2 - p0).y.abs();
        let f = Vec3::new(0.0, -p * proj, 0.0) * (dt / 3.0);
        dv[i0] += f * cloth.inv_mass[i0];
        dv[i1] += f * cloth.inv_mass[i1];
        dv[i2] += f * cloth.inv_mass[i2];
    }
    for (v, d) in cloth.vel.iter_mut().zip(dv.iter()) {
        *v += *d;
    }
}

fn mean_y(cloth: &ClothSheet) -> f32 {
    let (mut s, mut n) = (0.0f32, 0.0f32);
    for i in 0..cloth.pos.len() {
        if cloth.inv_mass[i] > 0.0 {
            s += cloth.pos[i].y;
            n += 1.0;
        }
    }
    s / n.max(1.0)
}

fn vel_bits(cloth: &ClothSheet) -> Vec<[u32; 3]> {
    cloth
        .vel
        .iter()
        .map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()])
        .collect()
}

/// 放一滴（相对空气静止）从 `from` 落到 `to`，返回 `(末速, 实际下落高度)`。
fn fall_to(from: f32, to: f32, substeps: u32) -> (f32, f32) {
    let mut rain = RainSystem::new(0.0, 1.0, VT);
    rain.substeps = substeps;
    rain.pos.push(Vec3::new(0.0, from, 0.0));
    rain.prev.push(Vec3::new(0.0, from, 0.0));
    rain.vel.push(Vec3::ZERO);
    let g = gravity();
    let mut n = 0;
    while rain.pos[0].y > to && n < 100_000 {
        rain.step(DT, g);
        n += 1;
    }
    (-rain.vel[0].y, from - rain.pos[0].y)
}

/// 1. 下落速度 vs 二次拖曳解析解（±1%），两个高度 × 三档子步。
#[test]
fn fall_speed_matches_the_analytic_quadratic_drag_solution() {
    for substeps in [1u32, 4, 16] {
        for to in [0.0f32, FALL * 0.5] {
            let (v, h) = fall_to(FALL, to, substeps);
            let want = impact_speed(VT, G, h);
            let rel = (v / want - 1.0).abs();
            println!("substeps={substeps:>2} h={h:.4} v={v:.6} 解析={want:.6} 相对误差={rel:.3e}");
            assert!(
                rel <= 0.01,
                "下落速度必须贴合解析解 ±1%：substeps={substeps} h={h:.4} v={v:.6} 解析={want:.6} 误差={rel:.3e}"
            );
        }
    }
}

/// 10. `terminal_speed ≤ 0` ⇒ 无拖曳 ⇒ 自由落体 `v = g·t`。
#[test]
fn zero_terminal_speed_means_plain_free_fall() {
    let mut rain = RainSystem::new(0.0, 1.0, 0.0);
    rain.pos.push(Vec3::ZERO);
    rain.prev.push(Vec3::ZERO);
    rain.vel.push(Vec3::ZERO);
    for _ in 0..30 {
        rain.step(DT, gravity());
    }
    let want = G * 30.0 * DT;
    println!("无拖曳 30 tick：v={:.6} 期望 g·t={want:.6}", -rain.vel[0].y);
    assert!(
        (-rain.vel[0].y / want - 1.0).abs() <= 1e-4,
        "κ=0 档必须是纯自由落体"
    );
}

/// 2. 动量通量 vs `ρ_w·R·v_impact`（±10%）。
#[test]
fn delivered_momentum_flux_matches_mass_flux_times_impact_speed() {
    let side = 1.0f32;
    let mut cloth = sheet(12, side, true);
    let mut rain = rain_over(side, FALL, 300.0);
    let g = gravity();
    for _ in 0..SETTLE {
        rain.step(DT, g);
        rain.strike_cloth(&mut cloth);
    }
    let j0 = rain.cloth_impulse;
    for _ in 0..WINDOW {
        rain.step(DT, g);
        rain.strike_cloth(&mut cloth);
    }
    let flux = (rain.cloth_impulse.y - j0.y).abs() / (side * side * WINDOW as f32 * DT);
    let want = RHO_W * mm_per_hour(300.0) * impact_speed(VT, G, FALL);
    let rel = (flux / want - 1.0).abs();
    println!(
        "动量通量 实测={flux:.6} Pa 解析 ρ_w·R·v={want:.6} Pa 相对误差={rel:.4} 命中={}",
        rain.cloth_hits
    );
    assert!(
        rel <= 0.10,
        "交付的动量通量必须等于质量通量×末速 ±10%：实测 {flux:.6} vs 解析 {want:.6}"
    );
}

/// 3. 布下沉量：雨滴通道 vs 独立等效压强通道（±10%）。
#[test]
fn cloth_sag_under_rain_matches_the_equivalent_pressure_channel() {
    let side = 1.0f32;
    let rate = 300.0f32;
    let p = RHO_W * mm_per_hour(rate) * impact_speed(VT, G, FALL);
    let (mut base, mut with_rain, mut with_press) = (
        sheet(12, side, false),
        sheet(12, side, false),
        sheet(12, side, false),
    );
    for c in [&mut base, &mut with_rain, &mut with_press] {
        c.damping = 0.98;
    }
    let mut rain = rain_over(side, FALL, rate);
    let g = gravity();
    let (mut s_base, mut s_rain, mut s_press) = (0.0f32, 0.0f32, 0.0f32);
    for t in 0..SAG_TICKS {
        rain.step(DT, g);
        rain.strike_cloth(&mut with_rain);
        apply_pressure(&mut with_press, p, DT);
        for c in [&mut base, &mut with_rain, &mut with_press] {
            c.step(DT, g, &NoProviders, 0, &[]);
        }
        if t + 1 > SAG_TICKS - SAG_AVG {
            s_base += mean_y(&base);
            s_rain += mean_y(&with_rain);
            s_press += mean_y(&with_press);
        }
    }
    let n = SAG_AVG as f32;
    let (d_rain, d_press) = (s_base / n - s_rain / n, s_base / n - s_press / n);
    let rel = ((d_rain - d_press) / d_press).abs();
    println!(
        "等效压强 p={p:.6} Pa | 附加下沉：雨滴 {d_rain:.6} m / 压强 {d_press:.6} m | 相对差={rel:.4}"
    );
    assert!(d_press > 0.0, "参照通道必须真的把布压下去：{d_press:.6}");
    assert!(
        rel <= 0.10,
        "雨滴通道与等效压强通道的下沉量必须一致 ±10%：雨 {d_rain:.6} vs 压 {d_press:.6}"
    );
}

/// 4. 关档（`rate = 0`）⇒ 零滴 ⇒ 布速度与体受力**逐位**不变。
#[test]
fn rain_off_leaves_cloth_and_bodies_bitwise_untouched() {
    let mut cloth = sheet(6, 0.5, false);
    for (i, v) in cloth.vel.iter_mut().enumerate() {
        *v = Vec3::new(0.1 * i as f32, -0.25, 0.0);
    }
    let mut rain = RainSystem::new(0.0, drop_mass_of(DIAMETER), VT);
    rain.origin = Vec3::new(0.0, FALL, 0.0);
    rain.extent = Vec3::new(0.5, 0.0, 0.5);
    let before = vel_bits(&cloth);
    for _ in 0..10 {
        rain.step(DT, gravity());
    }
    let hits = rain.strike_cloth(&mut cloth);
    assert_eq!(hits, 0, "关档不可能命中");
    assert_eq!(rain.pos.len(), 0, "关档不可能生成雨滴");
    assert_eq!(before, vel_bits(&cloth), "零滴 ⇒ 布速度必须逐位不变");

    let mut w = World::new(PhysConfig::default());
    let b = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.5),
        },
        Vec3::new(0.0, 2.0, 0.0),
        Quat::IDENTITY,
        10.0,
    ) as usize;
    w.bodies.force[b] = Vec3::new(1.0, 2.0, 3.0);
    let f0 = w.bodies.force[b];
    let h_sub = w.config.dt / w.config.substeps.max(1) as f32;
    assert_eq!(rain.strike_bodies(&mut w.bodies, h_sub), 0);
    assert_eq!(f0, w.bodies.force[b], "零滴 ⇒ 体受力必须逐位不变");
}

/// 5. 单滴打在自由体上：`force = J/h_sub`、端到端 `Δv = J/M`。
#[test]
fn a_single_drop_on_a_free_body_delivers_m_v_over_m() {
    let m = drop_mass_of(DIAMETER);
    let v = 6.0f32;
    // `add_dynamic` 的末位是**密度**；半边 0.5 的盒体积 = 1 m³ ⇒ 质量 = 密度。
    // 密度取 1e-3（不是"合理"的 8）：两个世界的速度都是 ~0.16 m/s 量级、而要判的差只有
    // J/M ≈ 2.5e-5 m/s —— f32 在 0.16 处的 ulp ≈ 1.5e-8，**相消**后残差已是差值的 6e-4，
    // 1e-4 的相对判据在真实雨滴质量下**不可达**（与物理无关）。把体做轻 ⇒ J/M ≈ 0.2 m/s，
    // 同样口径下残差降到 1e-7 量级。
    let density = 1e-3f32;
    let mass = density;
    let mut w = World::new(PhysConfig::default());
    let b = w.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.5),
        },
        Vec3::ZERO,
        Quat::IDENTITY,
        density,
    ) as usize;
    let h_sub = w.config.dt / w.config.substeps.max(1) as f32;
    let mut rain = RainSystem::new(0.0, m, VT);
    rain.prev.push(Vec3::new(0.0, 1.0, 0.0));
    rain.pos.push(Vec3::new(0.0, -0.1, 0.0));
    rain.vel.push(Vec3::new(0.0, -v, 0.0));
    assert_eq!(
        rain.strike_bodies(&mut w.bodies, h_sub),
        1,
        "线段必须扫过盒顶面"
    );
    let j = Vec3::new(0.0, -m * v, 0.0);
    let want_f = j * (1.0 / h_sub);
    assert!(
        (w.bodies.force[b].y / want_f.y - 1.0).abs() <= 1e-5,
        "注入值必须是 J/h_sub（÷ tick dt 会只交付 1/substeps）：实测 {} vs {}",
        w.bodies.force[b].y,
        want_f.y
    );
    assert!(w.bodies.torque[b].length() <= 1e-9, "过质心 ⇒ 无力矩");
    let mut w2 = World::new(PhysConfig::default());
    let b2 = w2.add_dynamic(
        Shape::Box {
            half: Vec3::splat(0.5),
        },
        Vec3::ZERO,
        Quat::IDENTITY,
        density,
    ) as usize;
    w.step();
    w2.step();
    let dv = w.bodies.linvel[b] - w2.bodies.linvel[b2];
    let want_dv = j * (1.0 / mass);
    println!("单滴 Δv={:?} 期望 J/M={:?}", dv, want_dv);
    assert!(
        (dv.y / want_dv.y - 1.0).abs() <= 1e-4,
        "端到端 Δv 必须等于 J/M：实测 {:?} vs {:?}",
        dv,
        want_dv
    );
}

/// 6. 重心权拆分同时守恒线动量与角动量。
#[test]
fn the_barycentric_split_conserves_linear_and_angular_momentum() {
    let pts = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let mut cloth = ClothSheet::new(pts, vec![[0, 1, 2]], 40.0, 1e-3, Stiffness::Standard);
    let mut rain = RainSystem::new(0.0, drop_mass_of(DIAMETER), VT);
    // 竖直下落在重心 (u, v) = (0.25, 0.5) ⇒ 接触点 r_c = (0.25, 0, 0.5)。
    rain.prev.push(Vec3::new(0.25, 1.0, 0.5));
    rain.pos.push(Vec3::new(0.25, -1.0, 0.5));
    rain.vel.push(Vec3::new(0.0, -6.0, 0.0));
    assert_eq!(rain.strike_cloth(&mut cloth), 1, "线段必须扫过该三角面");
    let j = rain.cloth_impulse;
    let (mut lin, mut ang) = (Vec3::ZERO, Vec3::ZERO);
    for i in 0..cloth.pos.len() {
        lin += cloth.vel[i] * cloth.mass[i];
        ang += cloth.pos[i].cross(cloth.vel[i]) * cloth.mass[i];
    }
    let rc = Vec3::new(0.25, 0.0, 0.5);
    println!(
        "线动量 {lin:?} vs J {j:?} | 角动量 {ang:?} vs r_c×J {:?}",
        rc.cross(j)
    );
    assert!((lin - j).length() <= 1e-4 * j.length(), "线动量必须守恒");
    assert!(
        (ang - rc.cross(j)).length() <= 1e-4 * j.length(),
        "角动量必须等于 r_c × J（重心权之和为 1）"
    );
}

/// 7. 交付的冲量通量随雨强单调。
#[test]
fn delivered_impulse_is_monotonic_in_rain_rate() {
    let side = 0.5f32;
    let mut prev_flux = 0.0f32;
    for rate in [50.0f32, 150.0, 450.0] {
        let mut cloth = sheet(8, side, true);
        let mut rain = rain_over(side, FALL, rate);
        let g = gravity();
        for _ in 0..SETTLE {
            rain.step(DT, g);
            rain.strike_cloth(&mut cloth);
        }
        let j0 = rain.cloth_impulse;
        for _ in 0..WINDOW {
            rain.step(DT, g);
            rain.strike_cloth(&mut cloth);
        }
        let flux = (rain.cloth_impulse.y - j0.y).abs() / (side * side * WINDOW as f32 * DT);
        println!("R={rate:>5} mm/h ⇒ 通量 {flux:.6} Pa");
        assert!(
            flux > prev_flux,
            "通量必须随雨强单调：{flux:.6} ≤ {prev_flux:.6}"
        );
        prev_flux = flux;
    }
}

/// 8. 质量守恒：已生成 = 已落地 + 在飞。
#[test]
fn spawned_mass_is_conserved_across_flight_and_landing() {
    let side = 0.5f32;
    let mut cloth = sheet(8, side, true);
    let mut rain = rain_over(side, FALL, 300.0);
    let g = gravity();
    for _ in 0..600 {
        rain.step(DT, g);
        rain.strike_cloth(&mut cloth);
    }
    let in_flight = rain.pos.len() as f32 * rain.drop_mass;
    let total = rain.landed_mass + in_flight;
    let rel = (rain.spawned_mass / total - 1.0).abs();
    println!(
        "生成 {:.6e} kg = 落地 {:.6e} + 在飞 {:.6e}（相对差 {rel:.3e}，布命中 {}）",
        rain.spawned_mass, rain.landed_mass, in_flight, rain.cloth_hits
    );
    assert!(rain.cloth_hits > 0, "这场雨必须真的打到布上");
    assert!(
        rel <= 1e-3,
        "质量必须守恒：生成 {} vs 落地+在飞 {}",
        rain.spawned_mass,
        total
    );
}

/// 9. 相对速度口径：表面与雨滴同速 ⇒ 冲量为零（钉住 `v_rel`，不是 `v_drop`）。
#[test]
fn a_surface_moving_with_the_drop_receives_no_impulse() {
    let mut cloth = sheet(4, 1.0, false);
    for v in cloth.vel.iter_mut() {
        *v = Vec3::new(0.0, -6.0, 0.0);
    }
    let mut rain = RainSystem::new(0.0, drop_mass_of(DIAMETER), VT);
    rain.prev.push(Vec3::new(0.5, 1.0, 0.5));
    rain.pos.push(Vec3::new(0.5, -1.0, 0.5));
    rain.vel.push(Vec3::new(0.0, -6.0, 0.0));
    assert_eq!(rain.strike_cloth(&mut cloth), 1, "几何上必须命中");
    assert!(rain.cloth_impulse.length() <= 1e-9, "同速 ⇒ 零冲量");
    for v in &cloth.vel {
        assert_eq!(*v, Vec3::new(0.0, -6.0, 0.0), "零冲量 ⇒ 速度不变");
    }
}

/// 终端速度拟合（Gunn–Kinzer 实测：2 mm ≈ 6.49 m/s、4 mm ≈ 8.83 m/s）。
#[test]
fn terminal_speed_of_matches_the_gunn_kinzer_fit() {
    let v2 = terminal_speed_of(0.002);
    let v4 = terminal_speed_of(0.004);
    println!("v_t(2mm)={v2:.4} v_t(4mm)={v4:.4}");
    assert!(
        (v2 - 6.49).abs() <= 0.15,
        "2 mm 档应贴 Gunn–Kinzer 的 6.49 m/s：{v2:.4}"
    );
    assert!(
        (v4 - 8.83).abs() <= 0.25,
        "4 mm 档应贴 Gunn–Kinzer 的 8.83 m/s：{v4:.4}"
    );
    assert!(v4 > v2, "大滴落得更快");
}

/// 11. **拖曳更新的阶数**（判据 1 补的缺口）。
///
/// 判据 1 比的是"解析末速 vs **数值积分出来的高度**"，而 `pos += v·h` 本身只有一阶 ⇒
///
/// 那条误差是**位置积分**的阶数在顶着，与拖曳更新无关：把半隐式换成显式欧拉（`v += (g − κ|v|v)h`）
/// 实测**照样全绿**（实测 2026-12-09：相对误差 1.135e-3 / 2.782e-4 / 6.878e-5，与半隐式的
/// 1.230e-3 / 3.175e-4 / 8.458e-5 同阶）。⇒ 这里改成**按时间**比：`u(0)=0` 的精确解是
/// `u(t) = v_t·tanh(g·t/v_t)`，走固定 `t`（不看高度）⇒ 位置误差不进判据，只剩拖曳离散。
///
/// 二阶格式在 `h → h/4` 时误差应掉 ~16×，一阶只掉 ~4× ⇒ 判 `≥ 8×`，显式欧拉必红。
#[test]
fn drag_update_is_second_order_in_time() {
    let t_end = 0.5f32;
    let exact = VT * (G * t_end / VT).tanh();
    let err = |substeps: u32| {
        let mut rain = RainSystem::new(0.0, 1.0, VT);
        rain.substeps = substeps;
        rain.pos.push(Vec3::ZERO);
        rain.prev.push(Vec3::ZERO);
        rain.vel.push(Vec3::ZERO);
        let n = (t_end / DT).round() as usize;
        for _ in 0..n {
            rain.step(DT, gravity());
        }
        (rain.vel[0].y.abs() / exact - 1.0).abs()
    };
    let (e1, e4) = (err(1), err(4));
    println!(
        "t={t_end}s 精确 u={exact:.6} | 相对误差 substeps=1 {e1:.3e} / substeps=4 {e4:.3e} | 收敛比 {:.2}",
        e1 / e4
    );
    assert!(
        e4 <= 1e-4,
        "半隐式在 h=dt/4 下应贴精确解 1e-4：实测 {e4:.3e}"
    );
    assert!(
        e1 / e4 >= 8.0,
        "h 缩 4 倍 ⇒ 误差应掉 ~16×（二阶）；实测只掉 {:.2}× —— 拖曳更新退化成一阶（显式欧拉）",
        e1 / e4
    );
}
