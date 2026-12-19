//! **W2.3 积水 → 流体（流体侧）**：把调用方算好位置的粒子插进**流体前缀末尾**（`docs/WEATHER-ROADMAP.md`
//! §2 的 W2.3 行；判据在 `tests/pond_layer.rs`）。
//!
//! 为什么是**自由函数**而不是 `FluidSystem` 的方法：该类型的方法数是 god 门的**已登记债务**（只准减）
//! ⇒ 新入口不占方法位（同 `carve_fluid` / `from_positions` 的先例）。
//!
//! 口径：
//! · 空批次 ⇒ 直接返回 0，**一字不动**（关档逐位不变）；
//! · 8 条平行数组在 `ParticleState::insert_fluid` 里一次改完（`at` 之前与之后的元素原样保序）；
//! · 边界段 `spans` 的全局粒子索引同步后移 ⇒ 每体仍指向同一批边界粒子；
//! · 邻域网格置空（每子步按 `pos` 重填，不留陈旧索引；同 `carve_fluid` 的口径）。
use crate::{FluidSystem, UniformGrid};
use vxl_phys_core::Vec3;

/// 把 `pos` 这批粒子插进流体前缀（索引 `n_fluid` 处），边界后缀整体后移；返回插入数。
pub fn spawn_fluid_particles(sys: &mut FluidSystem, pos: &[Vec3]) -> usize {
    let k = pos.len();
    if k == 0 {
        return 0;
    }
    let n = sys.n_fluid;
    sys.dom.ps.insert_fluid(n, pos, sys.dom.kern.mass);
    sys.n_fluid = n + k;
    for s in &mut sys.dom.bnd.spans {
        s.2 += k as u32;
        s.3 += k as u32;
    }
    sys.dom.grid = UniformGrid::default();
    k
}

#[cfg(test)]
mod tests {
    use super::spawn_fluid_particles;
    use crate::{FluidConfig, FluidSystem, Vec3};

    /// 手工挂 4 个边界粒子 + 一条段（全局 8..12）——`dom` 是 `pub(crate)`，段表重基只能在这里判。
    fn with_fake_boundary() -> FluidSystem {
        let mut fs = FluidSystem::new(FluidConfig::default(), Vec3::ZERO, [2, 2, 2], 0.1);
        let ps = &mut fs.dom.ps;
        ps.pos.extend([Vec3::new(9.0, 0.0, 0.0); 4]);
        ps.vel.extend([Vec3::ZERO; 4]);
        ps.acc.extend([Vec3::ZERO; 4]);
        ps.xsph.extend([Vec3::ZERO; 4]);
        ps.bforce.extend([Vec3::ZERO; 4]);
        ps.dens.extend([0.0; 4]);
        ps.press.extend([0.0; 4]);
        ps.pmass.extend([1.0; 4]);
        fs.dom.bnd.spans.push((7, Vec3::ZERO, 8, 12));
        // 网格先按当前 12 个位置建起来：否则它本来就是 default，「插入后置空」与「空批次不动网格」
        // 两条断言恒真、任何变异都杀不掉。
        let dom = &mut fs.dom;
        dom.grid.rebuild(&dom.ps.pos, dom.kern.h);
        fs
    }

    /// 邻域网格的可观测形状（`nz == 0` 即 default / 未建）。
    fn grid_of(fs: &FluidSystem) -> (u32, u32, u32, usize) {
        (
            fs.dom.grid.nx,
            fs.dom.grid.ny,
            fs.dom.grid.nz,
            fs.dom.grid.items.len(),
        )
    }

    /// 插在流体前缀末尾：旧流体在前、边界后缀在后、段表整体后移、八条数组同长。
    #[test]
    fn insert_rebases_spans_and_keeps_eight_arrays_aligned() {
        let mut fs = with_fake_boundary();
        let add = [Vec3::new(0.5, 0.5, 0.5), Vec3::new(0.6, 0.5, 0.5)];
        assert_eq!(spawn_fluid_particles(&mut fs, &add), 2);
        assert_eq!(fs.n_fluid, 10);
        let ps = &fs.dom.ps;
        let n = ps.pos.len();
        assert_eq!(n, 14);
        for (name, len) in [
            ("vel", ps.vel.len()),
            ("dens", ps.dens.len()),
            ("press", ps.press.len()),
            ("acc", ps.acc.len()),
            ("xsph", ps.xsph.len()),
            ("pmass", ps.pmass.len()),
            ("bforce", ps.bforce.len()),
        ] {
            assert_eq!(len, n, "平行数组 {name} 长度 {len} ≠ 位置长度 {n}");
        }
        assert_eq!(&ps.pos[8..10], &add[..], "新粒子应在索引 8..10");
        assert_eq!(ps.pos[10..], [Vec3::new(9.0, 0.0, 0.0); 4][..]);
        assert_eq!(ps.pmass[10..], [1.0f32; 4][..]);
        let s = fs.dom.bnd.spans[0];
        assert_eq!((s.0, s.2, s.3), (7, 10, 14), "段表未重基");
        assert_eq!(fs.dom.grid.nz, 0, "邻域网格应置空（每子步按 pos 重填）");
    }

    /// 空批次 ⇒ 连段表与网格都不动（关档逐位不变）。
    #[test]
    fn empty_batch_touches_nothing() {
        let mut fs = with_fake_boundary();
        let (n0, len0, span0) = (fs.n_fluid, fs.dom.ps.pos.len(), fs.dom.bnd.spans[0]);
        let grid0 = grid_of(&fs);
        assert!(grid0.2 > 0, "夹具的网格必须先建起来（否则本判据恒真）");
        assert_eq!(spawn_fluid_particles(&mut fs, &[]), 0);
        assert_eq!((fs.n_fluid, fs.dom.ps.pos.len()), (n0, len0));
        assert_eq!(fs.dom.bnd.spans[0], span0);
        assert_eq!(grid_of(&fs), grid0, "空批次不该重建邻域网格");
    }
}
