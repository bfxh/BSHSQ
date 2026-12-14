//! **运行时存档**：把「剧情 + 世界」写成一段字节，读回来两边一起复原。
//!
//! `vxl_story::save`（`VXLS`）只写剧情：读回来能退剧情、退不动物理（§7.2 的边界）。
//! 这里在它外面套一层 `VXLR`，把**当前世界**（全体可变量 + 帧号）也写进去 ——
//! 读档后剧情与世界严格对齐，不会出现「故事在第 3 拍、世界在第 900 帧」的错位。
//!
//! ```text
//! magic "VXLR" 4 | version u16 (=1) | world_tick u64 | body_count u32 | story_len u32
//! story  story_len × u8            （内含 VXLS v2，解码末步强制审计）
//! bodies body_count × 57           （pos 12 | rot 16 | linvel 12 | angvel 12 | awake 1 | sleep 4）
//! ```
//!
//! 两条硬约束，和叙事侧同源：
//! - **读档必审计**：`story` 段走 `vxl_story::decode`，破损档拿不到运行时，世界也不动；
//! - **先校验后落笔**：解析、解码、体数比对全在写世界之前做完 —— 坏字节不会留下半个状态。
//!
//! 历史不落盘：`VXLR` 只带当前那一帧，读回来 `saves` 压成一份基点（回滚历史从读档处重新开始，
//! 和大多数游戏一致）。要连历史一起存，等于每次推进存全量世界（10 万体 ≈12 MB/份），
//! 口径留给集成方。

use std::fmt;

use vxl_story::SaveError;

use crate::rewind::{apply_parts, BodyPose};
use crate::RuntimeError;

/// 运行时存档魔数。
pub const MAGIC: [u8; 4] = *b"VXLR";
/// 当前版本。
pub const VERSION: u16 = 1;
/// 单个体的定长记录：pos(12) + rot(16) + linvel(12) + angvel(12) + awake(1) + sleep_timer(4)。
const BODY_BYTES: usize = 57;
/// 头部长度：magic 4 + version 2 + tick 8 + body_count 4 + story_len 4。
const HEADER_BYTES: usize = 22;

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
    /// 剧情段被拒（含审计破损：`VXLS` 的 `Load(Damaged)`）。
    Story(SaveError),
    /// 体数不符：这份档不属于当前场景。
    Shape {
        /// 档里的体数。
        expected: usize,
        /// 当前世界的体数。
        found: usize,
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
            Self::Story(err) => write!(f, "runtime save story rejected: {err}"),
            Self::Shape { expected, found } => write!(
                f,
                "runtime save shape mismatch: saved {expected} bodies, world has {found}"
            ),
            Self::NoStory => write!(f, "runtime has no story to save"),
        }
    }
}

impl std::error::Error for SaveIoError {}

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

    fn u8(&mut self) -> Result<u8, SaveIoError> {
        Ok(self.take(1)?[0])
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

    fn f32(&mut self) -> Result<f32, SaveIoError> {
        let b = self.take(4)?;
        Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    fn vec3(&mut self) -> Result<vxl_phys::Vec3, SaveIoError> {
        Ok(vxl_phys::Vec3::new(self.f32()?, self.f32()?, self.f32()?))
    }
}

fn put(out: &mut Vec<u8>, part: &[u8]) {
    out.extend_from_slice(part);
}

impl crate::Runtime {
    /// 把「剧情 + 当前世界」写成一段字节。没接叙事层时拒绝（写不出齐整的档）。
    pub fn encode_save(&self) -> Result<Vec<u8>, SaveIoError> {
        let runner = self.story().ok_or(SaveIoError::NoStory)?;
        let story = vxl_story::encode(runner);
        let bodies = self.world().bodies.len();
        let mut out = Vec::with_capacity(HEADER_BYTES + story.len() + bodies * BODY_BYTES);
        put(&mut out, &MAGIC);
        put(&mut out, &VERSION.to_le_bytes());
        put(&mut out, &self.world().tick.to_le_bytes());
        put(&mut out, &(bodies as u32).to_le_bytes());
        put(&mut out, &(story.len() as u32).to_le_bytes());
        put(&mut out, &story);
        for i in 0..bodies {
            let b = &self.world().bodies;
            put(&mut out, &b.position[i].x.to_le_bytes());
            put(&mut out, &b.position[i].y.to_le_bytes());
            put(&mut out, &b.position[i].z.to_le_bytes());
            let q = b.rot(i);
            put(&mut out, &q.x.to_le_bytes());
            put(&mut out, &q.y.to_le_bytes());
            put(&mut out, &q.z.to_le_bytes());
            put(&mut out, &q.w.to_le_bytes());
            let v = b.linvel[i];
            put(&mut out, &v.x.to_le_bytes());
            put(&mut out, &v.y.to_le_bytes());
            put(&mut out, &v.z.to_le_bytes());
            let w = b.angvel(i);
            put(&mut out, &w.x.to_le_bytes());
            put(&mut out, &w.y.to_le_bytes());
            put(&mut out, &w.z.to_le_bytes());
            put(&mut out, &[u8::from(b.awake[i])]);
            put(&mut out, &b.sleep_timer[i].to_le_bytes());
        }
        Ok(out)
    }

    /// 读档：**先全部校验，再落笔**。任何一步失败都不留下半个状态。
    ///
    /// 成功后 `saves` 压成一份基点（回滚历史从读档处重新开始），
    /// 世界、帧号、时钟、剧情四者严格对齐。
    pub fn decode_save(&mut self, bytes: &[u8]) -> Result<(), SaveIoError> {
        let parsed = parse(bytes)?;
        // 剧情先解码（末步强制审计）：破损档在这里就被挡住，世界一个字节没动。
        let runner = vxl_story::decode(&parsed.story).map_err(SaveIoError::Story)?;
        apply_parts(self.world_mut(), &parsed.bodies, parsed.tick)?;
        self.clock.set_tick(parsed.tick);
        // 历史从读档处重新开始：清空旧的配对，再由 `attach_story` 记下这一帧当基点。
        self.clear_saves();
        self.attach_story(runner);
        Ok(())
    }
}

/// 解析字节，返回（帧号、剧情段、全体状态）。不碰运行时。
fn parse(bytes: &[u8]) -> Result<Parsed, SaveIoError> {
    let mut cur = Cursor::new(bytes);
    if cur.take(4)? != MAGIC {
        return Err(SaveIoError::Magic);
    }
    let version = cur.u16()?;
    if version != VERSION {
        return Err(SaveIoError::Version(version));
    }
    let tick = cur.u64()?;
    let body_count = cur.u32()? as usize;
    let story_len = cur.u32()? as usize;
    let story = cur.take(story_len)?.to_vec();
    let mut bodies = Vec::with_capacity(body_count.min(1 << 20));
    for _ in 0..body_count {
        let position = cur.vec3()?;
        let rotation = vxl_phys::Quat::new(cur.f32()?, cur.f32()?, cur.f32()?, cur.f32()?);
        let linvel = cur.vec3()?;
        let angvel = cur.vec3()?;
        let awake = cur.u8()? != 0;
        let sleep_timer = cur.f32()?;
        bodies.push(BodyPose {
            position,
            rotation,
            linvel,
            angvel,
            awake,
            sleep_timer,
        });
    }
    if cur.at != bytes.len() {
        return Err(SaveIoError::Corrupt("trailing bytes"));
    }
    Ok(Parsed {
        tick,
        story,
        bodies,
    })
}
