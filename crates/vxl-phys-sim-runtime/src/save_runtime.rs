//! **运行时存档**：把「剧情 + 世界」写成一段字节，读回来两边一起复原。
//!
//! `vxl_story::save`（`VXLS`）只写剧情：读回来能退剧情、退不动物理（§7.2 的边界）。
//! 这里在它外面套一层 `VXLR`，把**当前世界**（全体可变量 + 帧号）也写进去 ——
//! 读档后剧情与世界严格对齐，不会出现「故事在第 3 拍、世界在第 900 帧」的错位。
//!
//! ```text
//! magic "VXLR" 4 | version u16 (=5) | world_tick u64 | body_count u32 | story_len u32 | sum u64
//! story  story_len × u8            （内含 VXLS v2，解码末步强制审计）
//! bodies body_count × 57           （pos 12 | rot 16 | linvel 12 | angvel 12 | awake 1 | sleep 4）
//! hist   history_count u32         （v3 起；v2 视为 0）
//!        × [ epoch 8 | tick 8 | beat 4 | body_count 4 | bodies 57×n ]
//! guard  guard_count u32           （v4 起；v2/v3 视为 0）
//!        × [ beat 4 | digest 8 ]   （规则指纹，见 `world_gate::manifest`）
//! ```
//!
//! `sum` 覆盖**除它自己以外的整个头部 + 全部载荷**：帧号、体数这些头字段
//! 被改一样会被拒。它防的不是密码学对手，而是意外位翻转、半截写入与拼接 —— 也就是
//! “结构还合法、内容已经歪了”的那类坏档。**v5 起用 XXH3-64**（对多 MB 载荷 ~几十 GB/s）；
//! v2–v4 仍是 FNV-1a 64，读旧档按版本分派。
//!
//! 三条硬约束，和叙事侧同源：
//! - **读档必审计**：`story` 段走 `vxl_story::decode`，破损档拿不到运行时，世界也不动；
//! - **先校验后落笔**：校验和、长度账、解码、体数比对全在写世界之前做完 —— 坏字节不会留下半个状态；
//! - **改档要重新封口**：[`seal`] 给有意改字节的工具用，不封口的改动一律按篡改拒掉。
//!
//! **回滚历史一起落盘（v3 起）**：尾部按「旧 → 新」带最多 [`SAVE_HISTORY`] 份存档点
//! （epoch + 帧号 + 全体状态），读档后 `saves` 直接恢复成多份 —— `rewind()` 照常能退几格，
//! 而不是“读档之后只能退一格”。代价是每份整份世界（10 万体 ≈5.5 MB），所以默认只带 3 份、
//! 不压缩：要更深的回退是容量取舍，不是正确性取舍。v2 档没有这一段，视为空（退不动就明确拒）。

use std::fmt;

use vxl_story::{LoadError, SaveError};

use crate::rewind::{apply_parts, BodyPose};
use crate::RuntimeError;

/// 运行时存档魔数。
pub const MAGIC: [u8; 4] = *b"VXLR";
/// 当前版本。
///
/// v5 = v4 + 校验和换 **XXH3-64**（多 MB 载荷从 ~4 GB/s 的串行 FNV 链换到宽并行哈希）。
/// 头布局不变（sum 仍 8 字节）。
/// v4 仍可读（FNV 校验，含规则清单）；v3 仍可读（清单视为空）；v2 仍可读（历史与
/// 清单都视为空）；v1 走 [`upgrade_v1`]（升级产物直接是当前 v5）。
pub const VERSION: u16 = 5;
/// 单个体的定长记录：pos(12) + rot(16) + linvel(12) + angvel(12) + awake(1) + sleep_timer(4)。
const BODY_BYTES: usize = 57;
/// 校验和字段在头里的偏移。
const CHECKSUM_AT: usize = 22;
/// 头部长度：magic 4 + version 2 + tick 8 + body_count 4 + story_len 4 + sum 8。
const HEADER_BYTES: usize = 30;
/// 历史段的每份定长头：epoch 8 + tick 8 + beat 4 + body_count 4。
const HISTORY_HEAD: usize = 24;
/// 落盘最多带几份历史（连同当前那份，一共 `SAVE_HISTORY + 1` 帧全量世界）。
///
/// 每份是整份世界（57 B/体），10 万体约 5.5 MB/份 ⇒ 默认 3 份约 16 MB。
/// 不压缩、不做增量：那要么引第三方压缩库，要么自己写差分，两者都比“少带几份”贵。
pub const SAVE_HISTORY: usize = 3;

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

/// v5 起：XXH3-64（流式喂头 + 载荷，不拼接、不额外分配）。
fn xxh3_of(head: &[u8], payload: &[u8]) -> u64 {
    let mut h = xxhash_rust::xxh3::Xxh3::new();
    h.update(head);
    h.update(payload);
    h.digest()
}

/// v2–v4 的 FNV-1a 64：先喂头（校验和之前那截），再喂载荷。
pub(crate) fn story_digest(bytes: &[u8]) -> u64 {
    checksum_of(bytes, &[])
}

fn checksum_of(head: &[u8], payload: &[u8]) -> u64 {
    let mut h = FNV_OFFSET;
    for part in [head, payload] {
        for byte in part {
            h ^= u64::from(*byte);
            h = h.wrapping_mul(FNV_PRIME);
        }
    }
    h
}

/// 按档版本分派校验和：v5+ 用 XXH3-64，v2–v4 用 FNV-1a 64。
fn checksum_for(version: u16, head: &[u8], payload: &[u8]) -> u64 {
    if version >= 5 {
        xxh3_of(head, payload)
    } else {
        checksum_of(head, payload)
    }
}

/// 重算并写入校验和 —— **给有意改档的工具用**。
///
/// 手工改过字节就必须重新封口，否则 [`crate::Runtime::decode_save`] 会按“被篡改”拒掉。
/// 正常读写路径不需要它；形状不对（不足一个头）返回 [`SaveIoError::Short`]。
pub fn seal(bytes: &mut [u8]) -> Result<(), SaveIoError> {
    if bytes.len() < HEADER_BYTES {
        return Err(SaveIoError::Short);
    }
    let version = u16::from_le_bytes([bytes[4], bytes[5]]);
    let (head, rest) = bytes.split_at_mut(CHECKSUM_AT);
    let sum = checksum_for(version, head, &rest[HEADER_BYTES - CHECKSUM_AT..]);
    rest[..8].copy_from_slice(&sum.to_le_bytes());
    Ok(())
}

/// 只读一份档的“剧情身份”：`(epoch, 剧情指纹)`，不解世界、不改任何状态。
///
/// 给“回滚后清扫盘上未来代次”用：剧情在目标之后（epoch 更大）或同 epoch
/// 但状态不同（重走）的档，读回来都会把玩家推过回滚点。
pub(crate) fn save_identity(bytes: &[u8]) -> Option<(u64, u64)> {
    if bytes.len() < HEADER_V1 || bytes.get(..4)? != MAGIC.as_slice() {
        return None;
    }
    let raw = bytes.get(4..6)?;
    let version = u16::from_le_bytes([raw[0], raw[1]]);
    // v1 头 22 字节；v2 起 30 字节（多一个校验和字段）。
    let head = match version {
        1 => HEADER_V1,
        2..=5 => HEADER_BYTES,
        _ => return None,
    };
    if bytes.len() < head {
        return None;
    }
    let story_len = u32_at(bytes, 18).ok()? as usize;
    let end = head.checked_add(story_len)?;
    let story = bytes.get(head..end)?;
    let runner = vxl_story::decode(story).ok()?;
    Some((runner.state().epoch(), story_digest(story)))
}

/// v1 的头长度：magic 4 + version 2 + tick 8 + body_count 4 + story_len 4（没有 sum）。
const HEADER_V1: usize = 22;

/// 定偏移读一个 `u32`（升级路径只读两个计数，不值得再抬一个游标）。
fn u32_at(bytes: &[u8], at: usize) -> Result<u32, SaveIoError> {
    let b = match bytes.get(at..) {
        Some(tail) if tail.len() >= 4 => tail,
        _ => return Err(SaveIoError::Short),
    };
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

/// **旧档升级**：`VXLR` v1 → 当前版本（v5，补校验和并封 XXH3-64）；其它版本一律按版本拒。
///
/// v1 与 v2 只差两处：头 22 → 30 字节（v2 多一个 `sum u64`），以及末尾的校验和。
/// 体记录 57 B/体、字段顺序完全一致，所以升级是**字节搬运**，不重解世界：
/// 抄头 → 版本号写当前版本 → 插 8 字节占位 → 接上载荷（剧情段 + 体记录）
/// → 补空的 hist/guard 计数段 → 封口（v5 用 XXH3-64）。
///
/// 长度账不平就拒（`Short` / `Corrupt`），绝不产出半个档。返回的字节可以直接
/// 走 [`crate::Runtime::decode_save`]；也能写回盘上 —— 旧文件不用删，它不再是
/// “最新”，剪枝会自然把它收掉（新版本之前它只会被跳过，见 `save_file`）。
pub fn upgrade_v1(bytes: &[u8]) -> Result<Vec<u8>, SaveIoError> {
    let magic = match bytes.get(..4) {
        Some(magic) => magic,
        None => return Err(SaveIoError::Short),
    };
    if magic != MAGIC {
        return Err(SaveIoError::Magic);
    }
    let raw = match bytes.get(4..6) {
        Some(raw) => raw,
        None => return Err(SaveIoError::Short),
    };
    let version = u16::from_le_bytes([raw[0], raw[1]]);
    if version != 1 {
        return Err(SaveIoError::Version(version));
    }
    let body_count = u32_at(bytes, 14)? as usize;
    let story_len = u32_at(bytes, 18)? as usize;
    let need = HEADER_V1
        .checked_add(story_len)
        .and_then(|n| {
            body_count
                .checked_mul(BODY_BYTES)
                .and_then(|b| n.checked_add(b))
        })
        .ok_or(SaveIoError::Corrupt("v1 length overflow"))?;
    if bytes.len() != need {
        return Err(SaveIoError::Corrupt("v1 length mismatch"));
    }
    let mut out = Vec::with_capacity(need + (HEADER_BYTES - HEADER_V1) + 8);
    put(&mut out, &MAGIC);
    put(&mut out, &VERSION.to_le_bytes());
    let mid = match bytes.get(6..HEADER_V1) {
        Some(mid) => mid,
        None => return Err(SaveIoError::Short),
    };
    put(&mut out, mid);
    put(&mut out, &0u64.to_le_bytes());
    let payload = match bytes.get(HEADER_V1..) {
        Some(payload) => payload,
        None => return Err(SaveIoError::Short),
    };
    put(&mut out, payload);
    // 升级出来的档没有历史段：v1 里本来就没存，别假装有。
    put(&mut out, &0u32.to_le_bytes());
    // v4 的规则清单同样为空：v1 没有规则概念，读档方按需登记。
    put(&mut out, &0u32.to_le_bytes());
    seal(&mut out)?;
    Ok(out)
}

/// 运行时存档的读写失败。
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum SaveIoError {
    /// 字节不够（截断或不是本格式）。
    Short,
    /// 魔数不符。
    Magic,
    /// 版本不认识。
    Version(u16),
    /// 字段自相矛盾（长度对不上等）。
    Corrupt(&'static str),
    /// 校验和不符：内容被改过（位翻转、半截写入、拼接）。
    Checksum {
        /// 头里写的值。
        expected: u64,
        /// 按内容算出来的值。
        found: u64,
    },
    /// 剧情段被拒（含审计破损：`VXLS` 的 `Load(Damaged)`）。
    Story(SaveError),
    /// 体数不符：这份档不属于当前场景。
    Shape {
        /// 档里的体数。
        expected: usize,
        /// 当前世界的体数。
        found: usize,
    },
    /// 字节与剧情都过了，但读回来**当前节点的世界不变量**不成立（`breaks` 条）。
    ///
    /// 这类档不是“坏字节”，是“歪世界”：叙事账本没问题，人却站在墙外。
    /// 环里遇到它按坏档处理（继续往旧试），但盘上不隔离（文件本身没坏）。
    /// 读档落笔前用当前规则预检时也用它：新加的规则在旧档里不成立，同样读不进来。
    WorldBroken(usize),
    /// 档里要求某节点挂世界规则，但当前运行时没登记（读档方漏了）。
    GuardMissing(u32),
    /// 当前登记的规则与写档时不是同一份（阈值/体号被改过）。
    GuardChanged(u32),
    /// 这份档写于回滚之前，已经越过盘上的回滚屏障（重启时不许再被当成最新）。
    FutureEpoch {
        /// 档里的剧情 epoch。
        epoch: u64,
        /// 屏障钉住的回滚目标 epoch。
        bar: u64,
    },
    /// 运行时没接叙事层，没有可写的故事。
    NoStory,
}

impl fmt::Display for SaveIoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Short => write!(f, "runtime save truncated"),
            Self::Magic => write!(f, "runtime save magic mismatch"),
            Self::Version(v) => write!(f, "runtime save version {v} unsupported"),
            Self::Corrupt(why) => write!(f, "runtime save corrupt: {why}"),
            Self::Checksum { expected, found } => write!(
                f,
                "runtime save checksum mismatch: header {expected:#018x}, content {found:#018x}"
            ),
            Self::Story(err) => write!(f, "runtime save story rejected: {err}"),
            Self::Shape { expected, found } => write!(
                f,
                "runtime save shape mismatch: saved {expected} bodies, world has {found}"
            ),
            Self::WorldBroken(n) => {
                write!(
                    f,
                    "runtime save has {n} broken world invariant(s) at its beat"
                )
            }
            Self::GuardMissing(beat) => write!(
                f,
                "runtime save expects world guards on beat {beat}, but none are registered"
            ),
            Self::FutureEpoch { epoch, bar } => write!(
                f,
                "runtime save epoch {epoch} is after rollback barrier {bar}"
            ),
            Self::GuardChanged(beat) => write!(
                f,
                "runtime save expects different world guards on beat {beat}"
            ),
            Self::NoStory => write!(f, "runtime has no story to save"),
        }
    }
}

impl std::error::Error for SaveIoError {}

/// 读档结果：干净放行，还是补演修过。
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum LoadOutcome {
    /// 审计一次通过，一个节点都没补。
    Clean,
    /// 读进来是“缺前置”型歪档，向前补演后转为健康。
    ///
    /// 上层应当如实告诉玩家“这一档跳过了一段，已补齐：钥匙”，而不是当成正常读档。
    Repaired {
        /// 补演**真正补齐**的节点（按图序），不只是计数。
        ///
        /// 这样提示能落到具体节点（“补上了：钥匙”），而不是一句“已修复”。
        repaired: Vec<vxl_story::BeatId>,
    },
}

impl LoadOutcome {
    /// 补了几拍（`Clean` 为 0）。
    pub fn repaired_count(&self) -> usize {
        match self {
            Self::Clean => 0,
            Self::Repaired { repaired } => repaired.len(),
        }
    }
}

impl From<RuntimeError> for SaveIoError {
    fn from(value: RuntimeError) -> Self {
        match value {
            RuntimeError::SaveShape { expected, found } => Self::Shape { expected, found },
            _ => Self::Corrupt("world restore rejected"),
        }
    }
}

/// 读档结果：世界已写回、剧情已换新。
struct Parsed {
    tick: u64,
    story: Vec<u8>,
    bodies: Vec<BodyPose>,
    /// 回滚历史（旧 → 新）；v2 档为空。
    history: Vec<crate::SavePoint>,
    /// 规则清单（节点 → 指纹）；v2/v3 档为空（不检查规则）。
    guards: Vec<(u32, u64)>,
}

/// 游标：所有读取都做边界检查，越界一律 `Short`。
struct Cursor<'a> {
    buf: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, at: 0 }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], SaveIoError> {
        let end = self.at.checked_add(n).ok_or(SaveIoError::Short)?;
        let out = self.buf.get(self.at..end).ok_or(SaveIoError::Short)?;
        self.at = end;
        Ok(out)
    }

    fn u16(&mut self) -> Result<u16, SaveIoError> {
        let b = self.take(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    fn u32(&mut self) -> Result<u32, SaveIoError> {
        let b = self.take(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    fn u64(&mut self) -> Result<u64, SaveIoError> {
        let b = self.take(8)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(b);
        Ok(u64::from_le_bytes(a))
    }
}

/// 写一条体记录（与上面的当前帧同一字段顺序：pos / rot / linvel / angvel / awake / sleep）。
///
/// 先拼成 57 字节的小数组再一次性追加：按字段逐段 `extend` 是每条记录 15 次
/// 容量检查与拷贝，10 万体就是 600 万次 —— 存档成本会翻倍。
fn write_pose(rec: &mut [u8], p: &BodyPose) {
    rec[0..4].copy_from_slice(&p.position.x.to_le_bytes());
    rec[4..8].copy_from_slice(&p.position.y.to_le_bytes());
    rec[8..12].copy_from_slice(&p.position.z.to_le_bytes());
    rec[12..16].copy_from_slice(&p.rotation.x.to_le_bytes());
    rec[16..20].copy_from_slice(&p.rotation.y.to_le_bytes());
    rec[20..24].copy_from_slice(&p.rotation.z.to_le_bytes());
    rec[24..28].copy_from_slice(&p.rotation.w.to_le_bytes());
    rec[28..32].copy_from_slice(&p.linvel.x.to_le_bytes());
    rec[32..36].copy_from_slice(&p.linvel.y.to_le_bytes());
    rec[36..40].copy_from_slice(&p.linvel.z.to_le_bytes());
    rec[40..44].copy_from_slice(&p.angvel.x.to_le_bytes());
    rec[44..48].copy_from_slice(&p.angvel.y.to_le_bytes());
    rec[48..52].copy_from_slice(&p.angvel.z.to_le_bytes());
    rec[52] = u8::from(p.awake);
    rec[53..57].copy_from_slice(&p.sleep_timer.to_le_bytes());
}

/// 在预分配缓冲的游标处写一段字节（无容量检查、无重分配）。
fn put_at(out: &mut [u8], at: &mut usize, part: &[u8]) {
    let end = *at + part.len();
    out[*at..end].copy_from_slice(part);
    *at = end;
}

/// 成块写体表：先把整块切出来，再按 57 B 记录直写，省掉每条记录的 `Vec::extend`。
fn put_poses(out: &mut [u8], at: &mut usize, poses: &[BodyPose]) {
    let start = *at;
    let end = start + poses.len() * BODY_BYTES;
    for (rec, pose) in out[start..end]
        .as_chunks_mut::<BODY_BYTES>()
        .0
        .iter_mut()
        .zip(poses)
    {
        write_pose(rec, pose);
    }
    *at = end;
}

fn put(out: &mut Vec<u8>, part: &[u8]) {
    out.extend_from_slice(part);
}

/// 一份**冻结**的存档输入：只含可 `Send` 的纯数据，不借用世界。
///
/// 主线程只负责把当前帧拷进来（`Runtime::save_image`），编码与落盘可以交给
/// 后台线程；这样 22 MB 的编码不再占帧，帧循环只付一次 `Vec` 拷贝。
pub(crate) struct SaveImage {
    tick: u64,
    epoch: u64,
    /// 捕获时剧情状态的指纹：同 epoch 也可能因回滚重走而状态不同。
    digest: u64,
    story: Vec<u8>,
    bodies: Vec<BodyPose>,
    history: Vec<crate::SavePoint>,
    guards: Vec<(u32, u64)>,
}

impl SaveImage {
    /// 存档时捕获的世界帧。
    pub(crate) fn tick(&self) -> u64 {
        self.tick
    }

    /// 捕获时的剧情 epoch：完成时若当前 epoch 更小，说明中途回滚过。
    pub(crate) fn epoch(&self) -> u64 {
        self.epoch
    }

    /// 捕获时剧情状态的指纹。
    pub(crate) fn digest(&self) -> u64 {
        self.digest
    }

    /// 把冻结的数据编成 `VXLR` 字节。纯函数，不碰世界、不碰磁盘。
    pub(crate) fn encode(&self) -> Result<Vec<u8>, SaveIoError> {
        let bodies = self.bodies.len();
        let room = HEADER_BYTES
            + self.story.len()
            + 4
            + bodies * BODY_BYTES
            + self.history.len() * (HISTORY_HEAD + bodies * BODY_BYTES)
            + 4
            + self.guards.len() * 12;
        let mut out = vec![0u8; room];
        let mut at = 0usize;
        put_at(&mut out, &mut at, &MAGIC);
        put_at(&mut out, &mut at, &VERSION.to_le_bytes());
        put_at(&mut out, &mut at, &self.tick.to_le_bytes());
        put_at(&mut out, &mut at, &(bodies as u32).to_le_bytes());
        put_at(&mut out, &mut at, &(self.story.len() as u32).to_le_bytes());
        put_at(&mut out, &mut at, &0u64.to_le_bytes()); // 校验和占位，最后一趟再封口
        put_at(&mut out, &mut at, &self.story);
        put_poses(&mut out, &mut at, &self.bodies);
        put_at(
            &mut out,
            &mut at,
            &(self.history.len() as u32).to_le_bytes(),
        );
        for sp in &self.history {
            put_at(&mut out, &mut at, &sp.story_epoch().to_le_bytes());
            put_at(&mut out, &mut at, &sp.tick().to_le_bytes());
            put_at(&mut out, &mut at, &sp.beat().0.to_le_bytes());
            put_at(&mut out, &mut at, &(bodies as u32).to_le_bytes());
            put_poses(&mut out, &mut at, sp.bodies());
        }
        put_at(&mut out, &mut at, &(self.guards.len() as u32).to_le_bytes());
        for (beat, digest) in &self.guards {
            put_at(&mut out, &mut at, &beat.to_le_bytes());
            put_at(&mut out, &mut at, &digest.to_le_bytes());
        }
        debug_assert_eq!(at, out.len());
        seal(&mut out)?;
        Ok(out)
    }
}

impl crate::Runtime {
    /// 把「剧情 + 当前世界」写成一段字节。没接叙事层时拒绝（写不出齐整的档）。
    ///
    /// 回滚历史按默认深度 [`SAVE_HISTORY`] 带；要按世界规模调深浅用
    /// [`Self::encode_save_with`]。
    pub fn encode_save(&self) -> Result<Vec<u8>, SaveIoError> {
        self.encode_save_with(SAVE_HISTORY)
    }

    /// 同 [`Self::encode_save`]，但显式指定带几份回滚历史（0 = 不带，读回来只有基点）。
    ///
    /// 深度是**存档时**的取舍：大世界（10 万体约 5.5 MB/份）可以调小给磁盘让路，
    /// 读档侧不需要知道当初写了几份 —— 档里写着几份就恢复几份，退到底仍明确拒绝。
    pub fn encode_save_with(&self, depth: usize) -> Result<Vec<u8>, SaveIoError> {
        self.save_image(depth)?.encode()
    }

    /// 冻结当前状态：拷贝当前帧与要带的历史，之后不再借用 `self`。
    ///
    /// 主线程成本 = `bodies × 57 B` 的整表拷贝 + 历史各一份；编码与磁盘 IO 可移出帧循环。
    pub(crate) fn save_image(&self, depth: usize) -> Result<SaveImage, SaveIoError> {
        let depth = depth.min(crate::rewind::MAX_SAVES);
        let runner = self.story().ok_or(SaveIoError::NoStory)?;
        let story = vxl_story::encode(runner);
        let digest = story_digest(&story);
        // 直接按当前世界构造体表：只分配一次，不经过 `SavePoint` 再拷一遍。
        let b = &self.world().bodies;
        let bodies: Vec<BodyPose> = (0..b.len())
            .map(|i| BodyPose {
                position: b.position[i],
                rotation: b.rot(i),
                linvel: b.linvel[i],
                angvel: b.angvel(i),
                awake: b.awake[i],
                sleep_timer: b.sleep_timer[i],
            })
            .collect();
        // 历史段（v3）：旧 → 新，最多 `depth` 份，且只带**严格早于当前 epoch** 的
        // —— 与当前帧同 epoch 的那份就是当前状态本身，重复写只是白占几 MB。
        let cur_epoch = runner.state().epoch();
        let older: Vec<&crate::SavePoint> = self
            .saves
            .iter()
            .filter(|sp| sp.story_epoch() < cur_epoch)
            .collect();
        let skip = older.len().saturating_sub(depth);
        let history: Vec<crate::SavePoint> = older
            .get(skip..)
            .unwrap_or(&[])
            .iter()
            .map(|sp| (*sp).to_owned())
            .collect();
        // 规则清单：只写“节点 + 指纹”，不写整份规则 —— 规则由关卡在装载时登记。
        let guards = crate::world_gate::manifest(self);
        Ok(SaveImage {
            tick: self.world().tick,
            epoch: cur_epoch,
            digest,
            story,
            bodies,
            history,
            guards,
        })
    }

    /// 读档：**先全部校验，再落笔**。任何一步失败都不留下半个状态。
    ///
    /// 成功后 `saves` 换成「历史段 + 当前帧」：v3 档读回来还能照原样退几格；
    /// 世界、帧号、时钟、剧情四者严格对齐。
    pub fn decode_save(&mut self, bytes: &[u8]) -> Result<(), SaveIoError> {
        let parsed = parse(bytes)?;
        let runner = vxl_story::decode(&parsed.story).map_err(SaveIoError::Story)?;
        self.install(parsed, runner, true)
    }

    /// 读档，**并且允许向前补演自愈**。
    ///
    /// 与 [`Self::decode_save`] 的差别只有一条：读进来如果是“缺前置”型歪档，
    /// 先试着沿声明边补演到全绿（`Damaged::salvage`）——补成了就继续，返回
    /// [`LoadOutcome::Repaired`]（带补了哪几个节点）；补不成就原样拒绝，世界一个字节不动。
    ///
    /// 为什么值得留这条路：读档失败等于玩家进度全丢。缺前置是最常见的歪档形态
    /// （跳了一段、少记了一拍），而且**能补**的时候补演不会替玩家通关 ——
    /// 每一步都走 `advance`，门禁与前置照常裁决。
    ///
    /// 边界要讲清：补演只把**叙事账本**补齐，不推进世界 —— 世界仍是存档那一帧。
    /// 补演停在“审计转绿”那一刻，不会替玩家把剩下的节点演完；上层据此重放或预沉降。
    pub fn decode_save_repairing(&mut self, bytes: &[u8]) -> Result<LoadOutcome, SaveIoError> {
        let parsed = parse(bytes)?;
        let (runner, outcome) = match vxl_story::decode(&parsed.story) {
            Ok(runner) => (runner, LoadOutcome::Clean),
            Err(SaveError::Load(LoadError::Damaged(damaged))) => {
                // 先记下“补之前已经做完哪些”，补完再比 —— 差集就是真正补齐的节点。
                let n = damaged.graph().beat_count();
                let before: Vec<bool> = (0..n)
                    .map(|i| damaged.state().is_done(vxl_story::BeatId(i as u32)))
                    .collect();
                match damaged.salvage() {
                    Ok(runner) => {
                        let repaired: Vec<vxl_story::BeatId> = (0..n)
                            .filter(|i| {
                                !before.get(*i).copied().unwrap_or(true)
                                    && runner.state().is_done(vxl_story::BeatId(*i as u32))
                            })
                            .map(|i| vxl_story::BeatId(i as u32))
                            .collect();
                        (runner, LoadOutcome::Repaired { repaired })
                    }
                    // 补不动：把补演退回后的破损档原样交回，世界仍然没动。
                    Err(back) => {
                        return Err(SaveIoError::Story(SaveError::Load(LoadError::Damaged(
                            back,
                        ))))
                    }
                }
            }
            Err(other) => return Err(SaveIoError::Story(other)),
        };
        let keep_history = matches!(outcome, LoadOutcome::Clean);
        self.install(parsed, runner, keep_history)?;
        Ok(outcome)
    }

    /// 读档的唯一落笔点：世界、时钟、剧情、回滚历史四者一起对齐。
    ///
    /// 体数与当前场景不符是**这条路上最后一道校验**（`apply_parts` 拒），
    /// 所以它必须能把错误传出去 —— 不能吞。
    ///
    /// `keep_history`：补演过的档不带历史 —— 补演改写了叙事账本，旧的物理存档点
    /// 与新的 epoch 对不上，硬接回去只会让 `rewind` 退到“剧情与物理错位”的状态。
    fn install(
        &mut self,
        parsed: Parsed,
        runner: vxl_story::StoryRunner,
        keep_history: bool,
    ) -> Result<(), SaveIoError> {
        let Parsed {
            tick,
            story: _,
            bodies,
            history,
            guards,
        } = parsed;
        // 规则覆盖检查必须在落笔之前：缺规则/规则变了就拒绝装载，世界一个字节不动。
        crate::world_gate::check_manifest(self, &guards)?;
        // 清单只证明“当时那套规则还在”，证明不了“新加的规则在旧档里成立”。
        // 用当前规则审一遍目标节点的存档体状态；不成立就不落笔 —— 否则读档成功、
        // 下一帧 step_gated 立刻判 WorldBroken，玩家卡在“读得进、动不了”。
        let beat = runner.state().cur();
        let broken = crate::world_gate::audit_parts(self, beat, &bodies).len();
        if broken > 0 {
            return Err(SaveIoError::WorldBroken(broken));
        }
        apply_parts(self.world_mut(), &bodies, tick)?;
        self.clock.set_tick(tick);
        // 旧历史整份作废：要么按档里的历史重放，要么从读档处重新开始（补演路径）。
        self.clear_saves();
        if keep_history {
            for sp in history {
                // 新规则可能比历史里的旧帧更严：那种帧退回去也只会立刻冻结，
                // 不进栈（只影响可退深度，不影响读档本身）。
                if crate::world_gate::audit_parts(self, sp.beat(), sp.bodies()).is_empty() {
                    self.push_save(sp);
                }
            }
        }
        self.attach_story(runner);
        Ok(())
    }
}

/// 解析字节，返回（帧号、剧情段、全体状态、回滚历史）。不碰运行时。
fn parse(bytes: &[u8]) -> Result<Parsed, SaveIoError> {
    let mut cur = Cursor::new(bytes);
    if cur.take(4)? != MAGIC {
        return Err(SaveIoError::Magic);
    }
    let version = cur.u16()?;
    // v2 / v3 / v4 / v5 都读：v2 没有历史段（视为空），v3 没有规则清单（视为空），
    // v5 只把校验和换成 XXH3-64（头布局一致）。
    if !(2..=5).contains(&version) {
        return Err(SaveIoError::Version(version));
    }
    let tick = cur.u64()?;
    let body_count = cur.u32()? as usize;
    let story_len = cur.u32()? as usize;
    let want = cur.u64()?;
    // 先做长度账与内容校验：长度不合、校验和不对，都在建 `BodyPose` 之前拒掉。
    let span = body_count
        .checked_mul(BODY_BYTES)
        .and_then(|n| n.checked_add(story_len))
        .ok_or(SaveIoError::Corrupt("length overflow"))?;
    let payload = bytes.get(HEADER_BYTES..).ok_or(SaveIoError::Short)?;
    if payload.len() < span {
        return Err(SaveIoError::Short);
    }
    let got = checksum_for(
        version,
        bytes.get(..CHECKSUM_AT).ok_or(SaveIoError::Short)?,
        payload,
    );
    if got != want {
        return Err(SaveIoError::Checksum {
            expected: want,
            found: got,
        });
    }
    let story = cur.take(story_len)?.to_vec();
    let body_block = cur.take(body_count * BODY_BYTES)?;
    let mut bodies = Vec::with_capacity(body_count.min(1 << 20));
    for rec in body_block.as_chunks::<BODY_BYTES>().0 {
        bodies.push(read_pose(rec));
    }
    let mut history = Vec::new();
    if version >= 3 {
        let count = cur.u32()? as usize;
        if count > crate::rewind::MAX_SAVES {
            return Err(SaveIoError::Corrupt("history too deep"));
        }
        for _ in 0..count {
            // 连一份历史头都放不下：当场按结构破损拒，而不是读到半个头再报 `Short`。
            if bytes.len().saturating_sub(cur.at) < HISTORY_HEAD {
                return Err(SaveIoError::Corrupt("history short"));
            }
            let story_epoch = cur.u64()?;
            let tick = cur.u64()?;
            let beat = cur.u32()?;
            let n = cur.u32()? as usize;
            // 历史里的体数必须与当前帧一致：不同的世界不该出现在同一份档里。
            if n != body_count {
                return Err(SaveIoError::Corrupt("history body count"));
            }
            let block = cur.take(n * BODY_BYTES)?;
            let mut poses = Vec::with_capacity(n.min(1 << 20));
            for rec in block.as_chunks::<BODY_BYTES>().0 {
                poses.push(read_pose(rec));
            }
            history.push(crate::SavePoint::from_parts(
                tick,
                story_epoch,
                vxl_story::BeatId(beat),
                poses,
            ));
        }
    }
    let mut guards = Vec::new();
    if version >= 4 {
        let count = cur.u32()? as usize;
        if count > 1_000_000 {
            return Err(SaveIoError::Corrupt("guard manifest too deep"));
        }
        for _ in 0..count {
            if bytes.len().saturating_sub(cur.at) < 12 {
                return Err(SaveIoError::Corrupt("guard manifest short"));
            }
            let beat = cur.u32()?;
            let digest = cur.u64()?;
            guards.push((beat, digest));
        }
    }
    if cur.at != bytes.len() {
        return Err(SaveIoError::Corrupt("trailing bytes"));
    }
    Ok(Parsed {
        tick,
        story,
        bodies,
        history,
        guards,
    })
}

/// 读一条体记录（`rec` 必为 57 字节块；固定下标无 Option 分支）。
fn read_pose(rec: &[u8]) -> BodyPose {
    BodyPose {
        position: vxl_phys::Vec3::new(f32_at(rec, 0), f32_at(rec, 4), f32_at(rec, 8)),
        rotation: vxl_phys::Quat::new(
            f32_at(rec, 12),
            f32_at(rec, 16),
            f32_at(rec, 20),
            f32_at(rec, 24),
        ),
        linvel: vxl_phys::Vec3::new(f32_at(rec, 28), f32_at(rec, 32), f32_at(rec, 36)),
        angvel: vxl_phys::Vec3::new(f32_at(rec, 40), f32_at(rec, 44), f32_at(rec, 48)),
        awake: rec[52] != 0,
        sleep_timer: f32_at(rec, 53),
    }
}

/// 从 57 字节记录里取一个小端 f32。
fn f32_at(rec: &[u8], at: usize) -> f32 {
    let mut word = [0u8; 4];
    word.copy_from_slice(&rec[at..at + 4]);
    f32::from_le_bytes(word)
}

#[cfg(test)]
mod identity_tests {
    use super::{save_identity, MAGIC};
    use vxl_story::{build, Beat, BeatId, Edge, Guard};

    fn story_bytes() -> Result<Vec<u8>, Box<dyn std::error::Error>> {
        let beats = vec![Beat::root("序章"), Beat::terminal("结局", [BeatId(0)])];
        let edges = vec![Edge::new(BeatId(0), BeatId(1), Guard::open())];
        let runner = build(beats, edges)?;
        Ok(vxl_story::encode(&runner))
    }

    fn wrap(version: u16, story: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&version.to_le_bytes());
        out.extend_from_slice(&0u64.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&(story.len() as u32).to_le_bytes());
        if version >= 2 {
            out.extend_from_slice(&0u64.to_le_bytes());
        }
        out.extend_from_slice(story);
        out
    }

    #[test]
    fn identity_reads_v1_and_v4_headers() -> Result<(), Box<dyn std::error::Error>> {
        let story = story_bytes()?;
        let v1 = wrap(1, &story);
        let v4 = wrap(4, &story);
        let a = save_identity(&v1).ok_or("v1 头应能解析")?;
        let b = save_identity(&v4).ok_or("v4 头应能解析")?;
        if a != b {
            return Err(format!("v1/v4 身份不一致：{a:?} vs {b:?}").into());
        }
        Ok(())
    }
}
