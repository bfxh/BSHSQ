//! 恒等四元数体轴快路径与 `rotate_vec3` 的逐位等价回归。

use crate::box_axes;
use vxl_phys_core::{Quat, Vec3};

#[test]
fn identity_box_axes_matches_rotate_vec3_bitwise() {
    for q in [Quat::IDENTITY, Quat::new(-0.0, 0.0, 0.0, 1.0)] {
        let fast = box_axes(q);
        let slow = [
            q.rotate_vec3(Vec3::X),
            q.rotate_vec3(Vec3::Y),
            q.rotate_vec3(Vec3::Z),
        ];
        let bits = |v: &Vec3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
        assert_eq!(
            [bits(&fast[0]), bits(&fast[1]), bits(&fast[2]),],
            [bits(&slow[0]), bits(&slow[1]), bits(&slow[2]),],
            "q={q:?}"
        );
    }
}
