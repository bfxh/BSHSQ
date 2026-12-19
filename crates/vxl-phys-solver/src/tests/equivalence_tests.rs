//! 等价性回归：融合后的热路径实现与旧参考式**逐位一致**。

use crate::{contact_masses, tangents, InvInertiaFrame};
use vxl_phys_core::{Mat3, Quat, Vec3};

fn reference_mass(ra: Vec3, rb: Vec3, dir: Vec3, a: &InvInertiaFrame, b: &InvInertiaFrame) -> f32 {
    let mut k = a.inv_mass + b.inv_mass;
    if a.inv_mass > 0.0 {
        let rn = ra.cross(dir);
        let w = a.apply(rn);
        k += w.cross(ra).dot(dir);
    }
    if b.inv_mass > 0.0 {
        let rn = rb.cross(dir);
        let w = b.apply(rn);
        k += w.cross(rb).dot(dir);
    }
    if k > 1e-12 {
        1.0 / k
    } else {
        0.0
    }
}

fn reference_cross(
    ra: Vec3,
    rb: Vec3,
    d1: Vec3,
    d2: Vec3,
    a: &InvInertiaFrame,
    b: &InvInertiaFrame,
) -> f32 {
    let mut k = (a.inv_mass + b.inv_mass) * d1.dot(d2);
    if a.inv_mass > 0.0 {
        let w = a.apply(ra.cross(d2));
        k += ra.cross(d1).dot(w);
    }
    if b.inv_mass > 0.0 {
        let w = b.apply(rb.cross(d2));
        k += rb.cross(d1).dot(w);
    }
    k
}

fn reference_masses(
    frames: &[InvInertiaFrame; 2],
    ra: Vec3,
    rb: Vec3,
    normal: Vec3,
    t1: Vec3,
    t2: Vec3,
) -> (f32, f32, f32, [f32; 4]) {
    let nmass = reference_mass(ra, rb, normal, &frames[0], &frames[1]);
    let tmass1 = reference_mass(ra, rb, t1, &frames[0], &frames[1]);
    let tmass2 = reference_mass(ra, rb, t2, &frames[0], &frames[1]);
    let tcross = reference_cross(ra, rb, t1, t2, &frames[0], &frames[1]);
    let k11 = if tmass1 > 0.0 { 1.0 / tmass1 } else { 0.0 };
    let k22 = if tmass2 > 0.0 { 1.0 / tmass2 } else { 0.0 };
    let det = k11 * k22 - tcross * tcross;
    let inv = if det > 1e-12 { 1.0 / det } else { -1.0 };
    (nmass, tmass1, tmass2, [k11, k22, tcross, inv])
}

#[test]
fn contact_masses_matches_reference_bitwise() {
    let mut rng: u32 = 0x5EED_7A11;
    let mut next = move || {
        rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (rng >> 8) as f32 / 16_777_216.0
    };
    for k in 0..256 {
        let qa = Quat::from_axis_angle(
            Vec3::new(next() + 0.1, next() + 0.2, next() + 0.3).normalize(),
            next() * core::f32::consts::TAU,
        );
        let qb = Quat::from_axis_angle(
            Vec3::new(next() + 0.3, next() + 0.1, next() + 0.2).normalize(),
            next() * core::f32::consts::TAU,
        );
        let a = InvInertiaFrame {
            inv_mass: if k % 4 == 1 || k % 4 == 3 {
                0.0
            } else {
                next() + 0.1
            },
            rot: Mat3::from_quat(qa),
            diag: Vec3::new(next() + 0.2, next() + 0.4, next() + 0.6),
        };
        let b = InvInertiaFrame {
            inv_mass: if k % 4 >= 2 { 0.0 } else { next() + 0.15 },
            rot: Mat3::from_quat(qb),
            diag: Vec3::new(next() + 0.3, next() + 0.5, next() + 0.7),
        };
        let frames = [a, b];
        let ra = Vec3::new(next() - 0.5, next() - 0.5, next() - 0.5);
        let rb = Vec3::new(next() - 0.5, next() - 0.5, next() - 0.5);
        let normal = Vec3::new(next() - 0.5, next() - 0.5, next() + 0.1).normalize();
        let (t1, t2) = tangents(normal);
        let got = contact_masses(&frames, ra, rb, normal, t1, t2);
        let want = reference_masses(&frames, ra, rb, normal, t1, t2);
        let got_bits = [
            got.0.to_bits(),
            got.1.to_bits(),
            got.2.to_bits(),
            got.3[0].to_bits(),
            got.3[1].to_bits(),
            got.3[2].to_bits(),
            got.3[3].to_bits(),
        ];
        let want_bits = [
            want.0.to_bits(),
            want.1.to_bits(),
            want.2.to_bits(),
            want.3[0].to_bits(),
            want.3[1].to_bits(),
            want.3[2].to_bits(),
            want.3[3].to_bits(),
        ];
        assert_eq!(got_bits, want_bits, "k={k}");
    }
}
