//! **W2.3 积水 → 流体（地形侧）**：把栅格里超过生成阈值的水深换算成"这一格这一 tick 该生成几个
//! 流体粒子"（`docs/WEATHER-ROADMAP.md` §2 的 W2.3 行；判据在 `tests/pond.rs`）。
//!
//! 口径：
//! · **只管"几粒"、不管"放哪"**：几何（格距、格面积、地面高度、粒子间距）归调用方——本类型只回答
//!   "格 `i` 该生成 `k` 个粒子"，位置由**同时看得见地形与流体的门面层**排布（地形 crate 不依赖流体
//!   crate，依赖方向不许倒）。
//! · **整数守恒**：每格一个**整数量子**的亚粒子债务（恒在 `[0, quanta_per_particle)`）；阈值以上的水
//!   **全部抽走**（对栅格账本而言就是径流离格），凑得整粒的生成粒子、凑不够的留在债务里
//!   ⇒ `抽走 == 生成 × 每粒量子 + 债务` 整数精确（零容差），一滴水不丢。
//! · **关档逐位不变**：`quanta_per_particle == 0` ⇒ 一粒不生成、栅格一字不动（默认档零影响）。
//! · 确定性：按格索引升序扫、无随机数、无浮点 ⇒ 同输入两次输出逐位相同。
//! · 不做：位置排布、下渗、坡面汇流、已生成粒子的回收。
use crate::wetness::WetnessGrid;

/// 积水生成配置（单位：量子）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PondConfig {
    /// 生成阈值：只有水深**超过** `spawn_q` 的格才排水成流体。
    pub spawn_q: u32,
    /// 一个流体粒子折合多少量子（0 = 关档）。
    pub quanta_per_particle: u32,
}

/// 积水生成器：逐格的亚粒子债务 + 累计账（调用方驱动；门面不调用 ⇒ 默认档零影响）。
#[derive(Debug)]
pub struct PondSpawner {
    nx: usize,
    cfg: PondConfig,
    debt_q: Vec<u32>,
    taken_q: Vec<u64>,
    spawned: Vec<u64>,
}

impl PondSpawner {
    /// 新建 `nx × nz` 的生成器（尺寸口径同 `WetnessGrid::new`；`nx` 必须与栅格一致）。
    pub fn new(nx: usize, nz: usize, cfg: PondConfig) -> Self {
        let n = nx * nz;
        Self {
            nx,
            cfg,
            debt_q: vec![0; n],
            taken_q: vec![0; n],
            spawned: vec![0; n],
        }
    }

    /// 第 `(ix, iz)` 格累计生成的粒子数。
    pub fn spawned(&self, ix: usize, iz: usize) -> u64 {
        self.spawned[iz * self.nx + ix]
    }

    /// 第 `(ix, iz)` 格累计从栅格抽走的量子。
    pub fn taken_q(&self, ix: usize, iz: usize) -> u64 {
        self.taken_q[iz * self.nx + ix]
    }

    /// 第 `(ix, iz)` 格当前的亚粒子债务（量子；恒 `< quanta_per_particle`）。
    pub fn debt_q(&self, ix: usize, iz: usize) -> u32 {
        self.debt_q[iz * self.nx + ix]
    }

    /// 扫全栅格：把阈值以上的水全部抽走，凑得整粒的生成粒子。
    ///
    /// `out` 先清空，再按**格索引升序**填 `(格索引, 粒子数)`（只含真有生成的格）；返回总粒子数。
    pub fn drain(&mut self, grid: &mut WetnessGrid, out: &mut Vec<(usize, u32)>) -> usize {
        out.clear();
        let qpp = u64::from(self.cfg.quanta_per_particle);
        if qpp == 0 {
            return 0;
        }
        let mut total = 0usize;
        for i in 0..self.debt_q.len() {
            let (ix, iz) = (i % self.nx, i / self.nx);
            let over = grid.depth_q(ix, iz).saturating_sub(self.cfg.spawn_q);
            if over == 0 {
                continue;
            }
            // 水量算术全在 u64 里做 ⇒ 不存在 u32 溢出把账算错的可能。
            let water = u64::from(over) + u64::from(self.debt_q[i]);
            let k = water / qpp;
            self.debt_q[i] = (water - k * qpp) as u32;
            self.taken_q[i] += u64::from(over);
            self.spawned[i] += k;
            grid.drain_above(i, self.cfg.spawn_q);
            if k > 0 {
                out.push((i, k as u32));
                total += k as usize;
            }
        }
        total
    }
}
