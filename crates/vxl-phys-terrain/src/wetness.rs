//! **W2.2 地面湿度三值栅格**：每格水深（整数量子）+ 由阈值导出的三态（干 / 湿 / 积水），相态按
//! 2 bit/格打包（`docs/WEATHER-ROADMAP.md` §2 的 W2.2 行「三值栅格的守恒：雨强积分 = 状态迁移总量
//! （逐格对账，误差 0）」）。判据在 `tests/wetness.rs`，金样在 `examples/w22_wetness.rs`。
//!
//! 口径：
//! · **不引 `trit`**：三值栅格在 `trit` 里今天不存在、路线图里也没有
//!   （`docs/PLAN-WEATHER-CEILING.md` §3.2），"等接口稳定"那条等待永远不会结束 ⇒ 栅格在这里自己写；
//!   `enum` 三态 + 位打包就够用，引外部三值库只在一个条件成立时才划算（同一批数据反复做 K3/Ł3
//!   运算，且要 5 trits/byte 的线格式）。
//! · **守恒量是每格水深，单位是整数量子**（1 量子 = 1 µm）：整数加减 ⇒ 「雨强积分 = 状态迁移总量」
//!   可以**逐格对账到误差 0**；f32 只出现在"速率 → 量子"的换算与亚量子余量里。
//! · **三态由阈值导出、互斥且完备**：`depth < wet_q` 干、`wet_q ≤ depth < flood_q` 湿、
//!   `depth ≥ flood_q` 积水；`pond_q` 是积水上限，超出部分**当场成径流**离格（不在邻格间分配，
//!   分配是 W2.3 的事）。
//! · **亚量子余量留账**（同 W2.1 的滴数债务）：每格一个 f32 余量（恒在 [0,1) 量子），所以长时间
//!   积分不会被逐 tick 截断吃掉；蒸发只扣格里的水，**扣不到的整数需求当场丢弃**（不跨 tick 攒成
//!   整数债去吞后面的雨）。
//! · **相态打包 2 bit/格**（4 格/字节，格 0 在低位）：栅格内存口径 = ⌈格数/4⌉ 字节；码 3 保留不用。
//! · 调用方驱动的独立类型（门面不调用 ⇒ 默认档零影响）；几何（格距 / 面积）归调用方——雨强本身
//!   就是深度速率，本类型只管每格水深。
//! · 不做：W2.3（积水→PBF 薄层）、下渗、坡面汇流、温度 / 相变耦合。

/// 水深量子（m）：1 µm。
pub const QUANTUM_M: f32 = 1e-6;
/// 1 mm/h 持续 1 s 折成多少量子（`1e-3 / 3600` m ÷ 量子）。
const QUANTA_PER_MM_PER_H_S: f32 = 1e-3 / 3600.0 / QUANTUM_M;
/// 干。
pub const DRY: u8 = 0;
/// 湿。
pub const WET: u8 = 1;
/// 积水。
pub const FLOODED: u8 = 2;

/// 三态阈值（单位：量子）。约定 `wet_q ≤ flood_q ≤ pond_q`。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WetnessConfig {
    /// 干 → 湿 的水深阈值。
    pub wet_q: u32,
    /// 湿 → 积水 的水深阈值。
    pub flood_q: u32,
    /// 积水上限：超出部分成径流。
    pub pond_q: u32,
}

/// 逐格账本（量子）：`入账 == 在格 + 蒸发 + 径流`，恒等。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ledger {
    /// 累计入账（雨）。
    pub inflow_q: u64,
    /// 累计蒸发离格。
    pub evap_q: u64,
    /// 累计径流离格。
    pub runoff_q: u64,
}

/// 地面湿度栅格：调用方驱动的独立类型（门面不调用 ⇒ 默认档零影响）。
#[derive(Debug)]
pub struct WetnessGrid {
    nx: usize,
    cfg: WetnessConfig,
    depth_q: Vec<u32>,
    inflow_q: Vec<u64>,
    evap_q: Vec<u64>,
    runoff_q: Vec<u64>,
    rain_debt: Vec<f32>,
    evap_debt: Vec<f32>,
    packed: Vec<u8>,
}

impl WetnessGrid {
    /// 新建 `nx × nz` 栅格（水深全 0 ⇒ 全干；行主序，`iz * nx + ix`）。
    pub fn new(nx: usize, nz: usize, cfg: WetnessConfig) -> Self {
        let n = nx * nz;
        Self {
            nx,
            cfg,
            depth_q: vec![0; n],
            inflow_q: vec![0; n],
            evap_q: vec![0; n],
            runoff_q: vec![0; n],
            rain_debt: vec![0.0; n],
            evap_debt: vec![0.0; n],
            packed: vec![0; n.div_ceil(4)],
        }
    }

    /// 格数。
    pub fn len(&self) -> usize {
        self.depth_q.len()
    }

    /// 是否空栅格。
    pub fn is_empty(&self) -> bool {
        self.depth_q.is_empty()
    }

    /// 打包后的相态字节（2 bit/格、格 0 在低位；长度 = ⌈格数/4⌉）。
    pub fn packed_bytes(&self) -> &[u8] {
        &self.packed
    }

    /// `(ix, iz)` 格的水深（量子）。
    pub fn depth_q(&self, ix: usize, iz: usize) -> u32 {
        self.depth_q[iz * self.nx + ix]
    }

    /// `(ix, iz)` 格的三态码（`DRY` / `WET` / `FLOODED`）。
    pub fn phase(&self, ix: usize, iz: usize) -> u8 {
        pack_get(&self.packed, iz * self.nx + ix)
    }

    /// `(ix, iz)` 格的账本。
    pub fn ledger(&self, ix: usize, iz: usize) -> Ledger {
        let i = iz * self.nx + ix;
        Ledger {
            inflow_q: self.inflow_q[i],
            evap_q: self.evap_q[i],
            runoff_q: self.runoff_q[i],
        }
    }

    /// 全栅格均匀降雨 `mm_per_h`，持续 `dt` 秒。
    pub fn rain(&mut self, mm_per_h: f32, dt: f32) {
        if !positive(mm_per_h) || !positive(dt) {
            return;
        }
        let exact = mm_per_h * QUANTA_PER_MM_PER_H_S * dt;
        for i in 0..self.depth_q.len() {
            self.rain_into(i, exact);
        }
    }

    /// 逐格降雨（`rates` 单位 mm/h，行主序）：只作用于 `rates` 覆盖到的前若干格。
    pub fn rain_field(&mut self, rates: &[f32], dt: f32) {
        if !positive(dt) {
            return;
        }
        let n = self.depth_q.len();
        for (i, &rate) in rates.iter().enumerate().take(n) {
            if positive(rate) {
                self.rain_into(i, rate * QUANTA_PER_MM_PER_H_S * dt);
            }
        }
    }

    /// 全栅格均匀蒸发 `mm_per_h`，持续 `dt` 秒（付不起的格只蒸发到干）。
    pub fn evaporate(&mut self, mm_per_h: f32, dt: f32) {
        if !positive(mm_per_h) || !positive(dt) {
            return;
        }
        let exact = mm_per_h * QUANTA_PER_MM_PER_H_S * dt;
        for i in 0..self.depth_q.len() {
            self.evaporate_from(i, exact);
        }
    }

    /// 第 `i` 格入账：亚量子余量留账，整数部分才进格。
    fn rain_into(&mut self, i: usize, exact: f32) {
        let total = exact + self.rain_debt[i];
        let whole = total.floor();
        self.rain_debt[i] = total - whole;
        self.deposit_q(i, whole as u32);
    }

    /// 第 `i` 格蒸发：只扣格里的水；扣不到的整数需求当场丢弃，亚量子余量留账（恒在 [0,1) 量子）。
    fn evaporate_from(&mut self, i: usize, exact: f32) {
        let want = exact + self.evap_debt[i];
        let whole = want.floor();
        let have = self.depth_q[i];
        let give = (whole as u32).min(have);
        self.evap_debt[i] = want - whole;
        self.depth_q[i] = have - give;
        self.evap_q[i] += u64::from(give);
        self.sync_phase(i);
    }

    /// 第 `i` 格入账 `add` 量子：留在格里的部分不超过积水上限，其余成径流。
    fn deposit_q(&mut self, i: usize, add: u32) {
        if add == 0 {
            return;
        }
        self.inflow_q[i] += u64::from(add);
        let room = self.cfg.pond_q.saturating_sub(self.depth_q[i]);
        let keep = add.min(room);
        self.depth_q[i] += keep;
        self.runoff_q[i] += u64::from(add - keep);
        self.sync_phase(i);
    }

    /// 第 `i` 格把水深抽到只剩 `keep_q`，返回抽走的量子（`keep_q ≥ 水深` ⇒ 抽 0、逐位不动）。
    ///
    /// 抽走的水计入**径流**（对栅格账本而言它就是离格）⇒ `入账 == 在格 + 蒸发 + 径流` 不破。
    /// 供 W2.3 的积水→流体用（`pond::PondSpawner`）：水离开格子变成流体粒子。
    pub(crate) fn drain_above(&mut self, i: usize, keep_q: u32) -> u32 {
        let have = self.depth_q[i];
        let give = have.saturating_sub(keep_q);
        if give == 0 {
            return 0;
        }
        self.depth_q[i] = have - give;
        self.runoff_q[i] += u64::from(give);
        self.sync_phase(i);
        give
    }

    /// 按当前水深刷新第 `i` 格的相态码（打包字节里的 2 bit）。
    fn sync_phase(&mut self, i: usize) {
        let code = phase_code(self.depth_q[i], &self.cfg);
        pack_set(&mut self.packed, i, code);
    }
}

/// 由水深与阈值定三态码（互斥且完备；保留码 3 不产生）。
fn phase_code(depth_q: u32, cfg: &WetnessConfig) -> u8 {
    if depth_q >= cfg.flood_q {
        FLOODED
    } else if depth_q >= cfg.wet_q {
        WET
    } else {
        DRY
    }
}

/// 读第 `i` 格的 2 bit 码。
fn pack_get(bytes: &[u8], i: usize) -> u8 {
    (bytes[i / 4] >> ((i % 4) * 2)) & 0b11
}

/// 写第 `i` 格的 2 bit 码（格 0 在低位）。
fn pack_set(bytes: &mut [u8], i: usize, code: u8) {
    let shift = (i % 4) * 2;
    let byte = &mut bytes[i / 4];
    *byte = (*byte & !(0b11 << shift)) | ((code & 0b11) << shift);
}

/// 只认有限正数（NaN / ±inf / ≤ 0 一律当"没下雨、没蒸发"⇒ 默认档逐位不动）。
fn positive(x: f32) -> bool {
    x.is_finite() && x > 0.0
}
