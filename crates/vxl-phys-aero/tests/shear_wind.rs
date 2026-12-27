//! **W1.2 空间剪切风判据**（`docs/WEATHER-ROADMAP.md` §1）。
//!
//! 判据先于实现：涡场轨道闭合 / 对径 / 定半径、分层剖面精确且单调、水平无散、
//! 关档逐位不变、非法参数显式拒绝、天气域真的吃得到高度剪切。

mod common;

use common::{air, background, cloud, near, TestResult};
use vxl_phys_aero::shear::{RankineVortex, ShearWind};
use vxl_phys_aero::weather::dynamics::WeatherDomain;
use vxl_phys_aero::weather::rain::WarmRain;
use vxl_phys_aero::weather::{WaterMixing, WeatherError};
use vxl_phys_core::interop::MediumField;
use vxl_phys_core::Vec3;

const TAU: f64 = std::f64::consts::TAU;

/// 构造器走 `Option`（非法参数显式拒绝）⇒ 判据里用 `?` 把它变成**红**，而不是静默跳过。
fn field_with(wind: [f32; 3], rate: Vec3, reference_height: f32) -> Option<ShearWind> {
    ShearWind::new(air(wind)).with_shear(rate, reference_height)
}

fn vortex(core_radius: f32, max_speed: f32) -> Option<RankineVortex> {
    RankineVortex::new(Vec3::ZERO, core_radius, max_speed)
}

fn sample_velocity(vortex: &RankineVortex, p: [f64; 3]) -> [f64; 3] {
    let u = vortex.velocity_at(Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32));
    [f64::from(u.x), f64::from(u.y), f64::from(u.z)]
}

/// 中点法（RK2）。积分器本身走 f64 ⇒ 读数只可能是**场**的误差，不是积分器的误差。
fn advance(vortex: &RankineVortex, p: [f64; 3], dt: f64) -> [f64; 3] {
    let k1 = sample_velocity(vortex, p);
    let mid = [
        p[0] + 0.5 * dt * k1[0],
        p[1] + 0.5 * dt * k1[1],
        p[2] + 0.5 * dt * k1[2],
    ];
    let k2 = sample_velocity(vortex, mid);
    [p[0] + dt * k2[0], p[1] + dt * k2[1], p[2] + dt * k2[2]]
}

fn parcel_domain(y: f32) -> Result<WeatherDomain, WeatherError> {
    let atmosphere = background()?;
    let mut domain = WeatherDomain::new(atmosphere, WarmRain::KESSLER, 4, 64)?;
    domain.add_cloud(cloud(atmosphere, y, 290.0, WaterMixing::default(), 20.0)?)?;
    Ok(domain)
}

#[test]
fn identity_field_is_bit_identical_to_base() {
    let base = air([1.0, -0.5, 2.0]);
    let field = ShearWind::new(base.clone());
    assert!(field.is_identity());
    assert!(field.vortices().is_empty());
    assert_eq!(field.shear(), Vec3::ZERO);
    for point in [
        Vec3::ZERO,
        Vec3::new(3.0, -7.0, 11.0),
        Vec3::new(-1.0e3, 2.5e3, 4.0),
    ] {
        let direct = base.sample(point);
        let wrapped = field.sample(point);
        assert_eq!(direct, wrapped);
        for (a, b) in [
            (direct.velocity.x, wrapped.velocity.x),
            (direct.velocity.y, wrapped.velocity.y),
            (direct.velocity.z, wrapped.velocity.z),
        ] {
            assert_eq!(a.to_bits(), b.to_bits());
        }
        assert_eq!(
            base.wind_at(point).x.to_bits(),
            field.velocity_at(point).x.to_bits()
        );
    }
}

/// 关档短路必须**真的**在：零剪切 + 非零参考高度下 `-0.0 + (+0.0)` 会翻号，
/// 只有短路才保得住逐位一致。
#[test]
fn zero_shear_short_circuits_to_base_bits() -> TestResult {
    let base = air([-0.0, 0.0, 0.0]);
    let field =
        field_with([-0.0, 0.0, 0.0], Vec3::ZERO, 0.0).ok_or(WeatherError::InvalidAtmosphere)?;
    assert!(field.is_identity());
    let point = Vec3::new(0.0, 10.0, 0.0);
    assert_eq!(base.wind_at(point).x.to_bits(), (-0.0f32).to_bits());
    assert_eq!(
        field.sample(point).velocity.x.to_bits(),
        base.wind_at(point).x.to_bits()
    );
    assert_eq!(
        field.velocity_at(point).x.to_bits(),
        base.wind_at(point).x.to_bits()
    );
    Ok(())
}

#[test]
fn shear_profile_matches_analytic_and_is_monotonic() -> TestResult {
    let rate = Vec3::new(0.02, 0.0, -0.01);
    let reference = 100.0;
    let base = air([1.0, 0.0, -0.5]);
    let field =
        field_with([1.0, 0.0, -0.5], rate, reference).ok_or(WeatherError::InvalidAtmosphere)?;
    let mut previous = f32::NEG_INFINITY;
    for step in 0..=10 {
        let y = 50.0 + 100.0 * step as f32;
        let point = Vec3::new(0.0, y, 0.0);
        let expected = base.wind_at(point) + rate * (y - reference);
        let actual = field.sample(point).velocity;
        assert_eq!(actual.x.to_bits(), expected.x.to_bits());
        assert_eq!(actual.y.to_bits(), expected.y.to_bits());
        assert_eq!(actual.z.to_bits(), expected.z.to_bits());
        assert!(actual.x > previous, "沿高度不单调：{actual:?}");
        previous = actual.x;
    }
    // 参考高度上偏移恒为 0 ⇒ 逐位等于基准风。
    let at_reference = Vec3::new(0.0, reference, 0.0);
    assert_eq!(
        field.sample(at_reference).velocity.x.to_bits(),
        base.wind_at(at_reference).x.to_bits()
    );
    // 参考高度以下偏移反向。
    let below = field.sample(Vec3::new(0.0, 50.0, 0.0)).velocity;
    near(f64::from(below.x), 1.0 - 0.02 * 50.0, 1.0e-6, 0.0);
    Ok(())
}

#[test]
fn rankine_profile_is_linear_in_core_and_inverse_outside() -> TestResult {
    let field = vortex(50.0, 20.0).ok_or(WeatherError::InvalidAtmosphere)?;
    assert_eq!(field.core_radius(), 50.0);
    assert_eq!(field.max_speed(), 20.0);
    assert_eq!(field.center(), Vec3::ZERO);
    assert_eq!(field.tangential_speed(0.0), 0.0);
    near(
        f64::from(field.tangential_speed(25.0)),
        10.0,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(field.tangential_speed(50.0)),
        20.0,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(field.tangential_speed(100.0)),
        10.0,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(field.tangential_speed(200.0)),
        5.0,
        1.0e-6,
        1.0e-6,
    );
    // 核内角速度恒定 V/R；核外按 1/r² 衰减。
    near(
        f64::from(field.tangential_speed(10.0) / 10.0),
        0.4,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(field.tangential_speed(40.0) / 40.0),
        0.4,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(field.tangential_speed(100.0) / 100.0),
        0.1,
        1.0e-6,
        1.0e-6,
    );
    // 峰值落在核半径上。
    for r in [1.0, 10.0, 25.0, 49.0, 51.0, 100.0, 500.0] {
        assert!(field.tangential_speed(r) <= field.max_speed());
    }
    Ok(())
}

/// W1.2 主判据：无阻尼单粒子走满一个解析周期 ⇒ 闭合误差 < 1%；
/// 半个周期落在对径点；四分之一周期落在逆时针 90° 点；半径全程不变。
#[test]
fn vortex_orbit_closes_within_one_percent() -> TestResult {
    for (r, core, max_speed) in [(25.0f32, 50.0f32, 20.0f32), (120.0, 50.0, 20.0)] {
        let field = vortex(core, max_speed).ok_or(WeatherError::InvalidAtmosphere)?;
        let period = f64::from(field.period_s(r).ok_or(WeatherError::InvalidVelocity)?);
        let analytic = if r <= core {
            TAU * f64::from(core) / f64::from(max_speed)
        } else {
            TAU * f64::from(r) * f64::from(r) / (f64::from(max_speed) * f64::from(core))
        };
        near(period, analytic, 1.0e-4, 1.0e-5);

        let radius = f64::from(r);
        let start = [radius, 3.0, 0.0];
        let steps = 4096;
        let dt = period / steps as f64;
        let mut snapshots = [[0.0f64; 3]; 3];
        let mut p = start;
        for index in 0..steps {
            p = advance(&field, p, dt);
            let now = (p[0] * p[0] + p[2] * p[2]).sqrt();
            assert!(
                (now - radius).abs() <= 0.01 * radius,
                "半径漂移：{now} vs {radius}"
            );
            if index + 1 == steps / 4 {
                snapshots[0] = p;
            }
            if index + 1 == steps / 2 {
                snapshots[1] = p;
            }
        }
        snapshots[2] = p;

        // 四分之一周期：逆时针 90°（+z）。
        assert!(snapshots[0][0].abs() <= 0.01 * radius);
        assert!(snapshots[0][2] >= 0.99 * radius);
        // 半个周期：对径点（-x）。
        assert!(snapshots[1][0] <= -0.99 * radius);
        assert!(snapshots[1][2].abs() <= 0.01 * radius);
        // 一个周期：回到出发点。
        let closure = ((p[0] - start[0]).powi(2) + (p[2] - start[2]).powi(2)).sqrt();
        assert!(closure <= 0.01 * radius, "闭合误差：{closure} vs {radius}");
        // 涡场竖直分量为 0 ⇒ y 一步都不动。
        assert_eq!(p[1], start[1]);
    }
    Ok(())
}

#[test]
fn vortex_field_is_horizontally_divergence_free() -> TestResult {
    let field = vortex(50.0, 20.0).ok_or(WeatherError::InvalidAtmosphere)?;
    let h = 0.5f32;
    // 全部避开 r ≈ R 的折点。
    for (x, z) in [
        (80.0f32, 30.0f32),
        (-60.0, 90.0),
        (200.0, -150.0),
        (10.0, -20.0),
    ] {
        let du_dx = (field.velocity_at(Vec3::new(x + h, 0.0, z)).x
            - field.velocity_at(Vec3::new(x - h, 0.0, z)).x)
            / (2.0 * h);
        let dw_dz = (field.velocity_at(Vec3::new(x, 0.0, z + h)).z
            - field.velocity_at(Vec3::new(x, 0.0, z - h)).z)
            / (2.0 * h);
        near(f64::from(du_dx + dw_dz), 0.0, 1.0e-4, 0.0);
    }
    Ok(())
}

#[test]
fn axis_and_stationary_vortex_have_no_orbit() -> TestResult {
    let field = vortex(50.0, 20.0).ok_or(WeatherError::InvalidAtmosphere)?;
    assert_eq!(field.velocity_at(Vec3::new(0.0, 7.0, 0.0)), Vec3::ZERO);
    assert!(field.period_s(0.0).is_none());
    assert!(field.period_s(1.0e-9).is_none());
    let still = vortex(50.0, 0.0).ok_or(WeatherError::InvalidAtmosphere)?;
    assert!(still.period_s(25.0).is_none());
    assert_eq!(still.velocity_at(Vec3::new(25.0, 0.0, 0.0)), Vec3::ZERO);
    // 负风速 = 顺时针，周期仍定义。
    let reversed = vortex(50.0, -20.0).ok_or(WeatherError::InvalidAtmosphere)?;
    near(
        f64::from(reversed.tangential_speed(25.0)),
        -10.0,
        1.0e-6,
        1.0e-6,
    );
    near(
        f64::from(reversed.velocity_at(Vec3::new(25.0, 0.0, 0.0)).z),
        -10.0,
        1.0e-6,
        1.0e-6,
    );
    assert!(reversed.period_s(25.0).is_some());
    Ok(())
}

#[test]
fn invalid_parameters_are_rejected() {
    assert!(RankineVortex::new(Vec3::ZERO, 0.0, 10.0).is_none());
    assert!(RankineVortex::new(Vec3::ZERO, -1.0, 10.0).is_none());
    assert!(RankineVortex::new(Vec3::ZERO, f32::NAN, 10.0).is_none());
    assert!(RankineVortex::new(Vec3::ZERO, 10.0, f32::INFINITY).is_none());
    assert!(RankineVortex::new(Vec3::new(f32::NAN, 0.0, 0.0), 10.0, 1.0).is_none());
    assert!(RankineVortex::new(Vec3::ZERO, 10.0, 0.0).is_some());
    let base = ShearWind::new(air([0.0; 3]));
    assert!(base
        .clone()
        .with_shear(Vec3::new(f32::NAN, 0.0, 0.0), 0.0)
        .is_none());
    assert!(base.with_shear(Vec3::ZERO, f32::INFINITY).is_none());
}

#[test]
fn shear_and_vortex_compose_additively() -> TestResult {
    let rate = Vec3::new(0.02, 0.0, 0.0);
    let reference = 100.0;
    let swirl = vortex(50.0, 20.0).ok_or(WeatherError::InvalidAtmosphere)?;
    let field = field_with([1.0, 0.0, -0.5], rate, reference)
        .ok_or(WeatherError::InvalidAtmosphere)?
        .with_vortex(swirl);
    assert!(!field.is_identity());
    assert_eq!(field.vortices().len(), 1);
    assert_eq!(field.reference_height(), reference);
    assert_eq!(field.shear(), rate);

    let base = air([1.0, 0.0, -0.5]);
    let point = Vec3::new(60.0, 250.0, -30.0);
    let expected = base.wind_at(point) + (rate * (point.y - reference) + swirl.velocity_at(point));
    let via_sample = field.sample(point).velocity;
    let via_velocity = field.velocity_at(point);
    for (a, b, c) in [
        (expected.x, via_sample.x, via_velocity.x),
        (expected.y, via_sample.y, via_velocity.y),
        (expected.z, via_sample.z, via_velocity.z),
    ] {
        assert_eq!(a.to_bits(), b.to_bits());
        assert_eq!(b.to_bits(), c.to_bits());
    }
    // 涡的贡献确实非零（否则上面那三行等于没测）。
    assert!(swirl.velocity_at(point).length() > 1.0);
    Ok(())
}

#[test]
fn deposit_accumulates_into_base_absorbed() {
    let mut field = ShearWind::new(air([0.0; 3]));
    field.deposit(Vec3::ZERO, Vec3::new(1.5, -2.0, 0.5), 1.0, 0.0);
    field.deposit(Vec3::new(9.0, 9.0, 9.0), Vec3::new(0.5, 0.0, 0.0), 1.0, 0.0);
    near(f64::from(field.base().absorbed.x), 2.0, 1.0e-6, 0.0);
    near(f64::from(field.base().absorbed.y), -2.0, 1.0e-6, 0.0);
    near(f64::from(field.base().absorbed.z), 0.5, 1.0e-6, 0.0);
}

/// 接线判据：天气域的云团**真的**吃得到高度剪切 —— 两个高度不同的云团，
/// 一步之后的横向位移差 = `shear·Δy·dt`；关档对照则逐位相同。
#[test]
fn weather_clouds_feel_height_shear() -> TestResult {
    let rate = 0.02f32;
    let field = field_with([1.0, 0.0, 0.0], Vec3::new(rate, 0.0, 0.0), 0.0)
        .ok_or(WeatherError::InvalidAtmosphere)?;
    let mut low = parcel_domain(100.0)?;
    let mut high = parcel_domain(900.0)?;
    low.step(0.5, &field)?;
    high.step(0.5, &field)?;
    let dx_low = f64::from(low.clouds()[0].position().x);
    let dx_high = f64::from(high.clouds()[0].position().x);
    near(
        dx_high - dx_low,
        f64::from(rate) * 800.0 * 0.5,
        1.0e-3,
        1.0e-4,
    );
    assert!(dx_low > 0.0 && dx_high > dx_low);

    let plain = ShearWind::new(air([1.0, 0.0, 0.0]));
    let mut low_off = parcel_domain(100.0)?;
    let mut high_off = parcel_domain(900.0)?;
    low_off.step(0.5, &plain)?;
    high_off.step(0.5, &plain)?;
    assert_eq!(
        low_off.clouds()[0].position().x.to_bits(),
        high_off.clouds()[0].position().x.to_bits()
    );
    Ok(())
}
