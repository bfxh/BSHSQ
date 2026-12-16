//! **存档落盘**：`tmp` → `rename` 原子写，按代次从新到旧读。
//!
//! 内存里的 [`crate::SaveRing`] 只能防“档内容坏了”，防不了“写到一半断电”——
//! 半截写入的真实来源在磁盘。这里给落盘补上同一条规矩：
//!
//! - **先写临时文件，`sync_all` 之后再 `rename`**：`rename` 在同一文件系统内是原子的，
//!   所以目录里**永远不会出现半截的正式档**；崩在中间只会留下 `*.tmp`，而 `*.tmp` 不参与读取；
//! - **代次写在文件名里**（`save-<16 位十进制>.vxlr`）：新旧不依赖 mtime，时钟乱跳/时区变化
//!   也不会把“最新”排错；
//! - **读完再剪枝**：提交后只保留最新 `slots` 份，剪掉的永远是更旧的，不会删掉刚写的。
//!
//! 边界（与 `VXLR` 校验和同理，不在 Lean 里）：`rename` 的原子性、`sync_all` 的持久性都是
//! 操作系统语义，形式化只能重述 POSIX。这里改用行为口径钉住：写到一半的残留文件不被读取、
//! 坏档会被跳过、刚提交的档不会被剪枝剪掉（`tests/save_file.rs`）。

use std::fmt;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};

use crate::WorldGuardExt;

const BARRIER_MAGIC: &[u8; 4] = b"VXLB";
const BARRIER_VERSION: u16 = 2;
const BARRIER_BYTES: usize = 38;
const BARRIER_FILE: &str = "rollback.bar";
const BARRIER_TMP: &str = "rollback.tmp";

fn barrier_u64(bytes: &[u8], at: usize) -> u64 {
    let mut slot = [0u8; 8];
    slot.copy_from_slice(&bytes[at..at + 8]);
    u64::from_le_bytes(slot)
}

fn barrier_sum(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/// 落盘失败。
#[derive(Debug)]
pub enum StoreError {
    /// 文件系统出错。
    Io(std::io::Error),
    /// 目录已被另一个写入者独占（`SaveDir::lock` 拿不到）。
    Locked,
    /// `rollback.bar` 存在但长度、魔数、版本或校验和不完整。
    BarrierCorrupt,
    /// 捕获之后发生过回滚（屏障 `seq` 已前进），这份档不许再提交。
    RolledBack,
}

impl fmt::Display for StoreError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "save store io: {err}"),
            Self::Locked => write!(f, "save dir locked by another writer"),
            Self::BarrierCorrupt => write!(f, "rollback barrier is corrupt"),
            Self::RolledBack => write!(f, "a rollback superseded this save"),
        }
    }
}

impl std::error::Error for StoreError {}

impl From<std::io::Error> for StoreError {
    fn from(value: std::io::Error) -> Self {
        Self::Io(value)
    }
}

fn slot_name(gen: u64) -> String {
    format!("save-{gen:016}.vxlr")
}

fn tmp_name(gen: u64) -> String {
    format!("save-{gen:016}.tmp")
}

/// 目录锁文件名（不是任何存档格式的名字，读取路径看不见它）。
const LOCK_NAME: &str = "lock";

/// 提交门的锁文件名：跨进程、跨独立 opener 串行“核屏障 → 发号 → rename”。
/// 同样不是存档格式的名字；和 `LOCK_NAME` 的“谁能写”独占锁是两回事，
/// 这份只在一次提交/落屏障期间持有。
const GATE_NAME: &str = "commit.lock";

/// 坏屏障隔离后的名字（保留证据，不再参与解析）。
const BAD_BARRIER: &str = "rollback.bar.bad";

/// 坏档的隔离名：`*.vxlr.bad` 不是正式档（`parse_gen` 不认），
/// 所以它既不参与读取、也不占剪枝的槽位，但证据留在盘上。
fn bad_name(gen: u64) -> String {
    format!("save-{gen:016}.vxlr.bad")
}

/// 从文件名里取代次；不是本格式的名字一律 `None`（`*.tmp` 也走这里被忽略）。
fn parse_gen(name: &str) -> Option<u64> {
    let stem = name.strip_prefix("save-")?.strip_suffix(".vxlr")?;
    if stem.len() != 16 || !stem.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    stem.parse().ok()
}

/// 从残留临时名里取代次（`save-<gen>.tmp`）；代次不回收，它也算一号。
fn tmp_gen(name: &str) -> Option<u64> {
    let stem = name.strip_prefix("save-")?.strip_suffix(".tmp")?;
    if stem.len() != 16 || !stem.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    stem.parse().ok()
}

/// 从隔离名里取代次（`save-<gen>.vxlr.bad` / `.vxlr.bad.<n>`）。
fn parse_bad(name: &str) -> Option<u64> {
    let rest = name.strip_prefix("save-")?;
    let gen = rest.get(..16)?;
    let tail = rest.get(16..)?;
    if !tail.starts_with(".vxlr.bad") || !gen.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    gen.parse().ok()
}

/// 提交/落屏障的串行门：`SaveDir::clone` 共享同一把本地互斥量；
/// 独立 opener、甚至另一个进程，则靠目录里的 `commit.lock` 文件锁串行。
///
/// 没有它，“核屏障 → 发号 → rename” 会和 “读最大代次 → 写屏障” 交错：
/// 捕获在回滚前的 worker 可能在屏障落下之后才 rename，留下一份回滚前的档；
/// 两个独立 opener 也会各自读到同一个“最大代次 + 1”，撞号后静默覆盖掉一份。
/// 同一把门内完成检查与写入后，屏障之后的提交必然拿到 `max_gen + 1` 或更大的代次，
/// 也再不会冒出回滚前捕获的档。
#[derive(Clone, Default)]
struct Gate(Arc<Mutex<()>>);

/// 持门凭据：本地互斥量 + 跨进程文件锁（drop 时解锁）。
struct GateGuard<'a> {
    _local: MutexGuard<'a, ()>,
    cross: fs::File,
}

impl Drop for GateGuard<'_> {
    fn drop(&mut self) {
        let _r = self.cross.unlock();
    }
}

impl PartialEq for Gate {
    fn eq(&self, _other: &Self) -> bool {
        // 门只是同步设施，不是目录身份的一部分。
        true
    }
}

impl Eq for Gate {}

impl fmt::Debug for Gate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Gate")
    }
}

/// 一个存放 `VXLR` 的目录：原子写 + 环形剪枝。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct SaveDir {
    dir: PathBuf,
    slots: usize,
    gate: Gate,
}

/// **目录独占锁**：同一目录同一时间只允许一个写入者。
///
/// 为什么必须有：两实例同开一个目录会互相踩 —— A 按自己的“最新代次 + 1”发号，
/// B 也发同一个号；谁后写谁赢，另一份被静默覆盖；剪枝还会互相删对方刚写的档。
///
/// 用**操作系统的文件锁**而不是自制 pid 文件：进程崩了由内核在句柄关闭时释放，
/// 不会留下“上次忘了删”的死锁。drop 即释放；跨进程、跨崩溃都成立。
#[derive(Debug)]
pub struct DirLock {
    file: fs::File,
}

impl Drop for DirLock {
    fn drop(&mut self) {
        // 关句柄本身就会放锁；显式解锁只是让意图写在代码里。
        let _r = self.file.unlock();
    }
}

impl SaveDir {
    /// 独占这个目录：拿不到就回 [`StoreError::Locked`]，绝不“等等再写”。
    ///
    /// 拿锁不改任何存档字节；纯读诊断（`entries`/`read`）不需要锁。
    pub fn lock(&self) -> Result<DirLock, StoreError> {
        let path = self.dir.join(LOCK_NAME);
        let file = fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(&path)?;
        match file.try_lock() {
            Ok(()) => Ok(DirLock { file }),
            Err(fs::TryLockError::WouldBlock) => Err(StoreError::Locked),
            Err(fs::TryLockError::Error(err)) => Err(StoreError::Io(err)),
        }
    }
    /// 打开（必要时创建）目录，`slots` 是最多保留几份（至少 1）。
    pub fn open(dir: impl Into<PathBuf>, slots: usize) -> Result<Self, StoreError> {
        let dir = dir.into();
        fs::create_dir_all(&dir)?;
        Ok(Self {
            dir,
            slots: slots.max(1),
            gate: Gate::default(),
        })
    }

    /// 拿门：本地互斥量（同一 `SaveDir` 的克隆共享）→ 目录里 `commit.lock` 的
    /// OS 独占文件锁（独立 opener、其它进程都看得见）。锁中毒（持锁线程 panic）时
    /// 本地互斥量照常继续；文件锁随句柄关闭释放，进程崩了不会留下死锁。
    fn gate_guard(&self) -> Result<GateGuard<'_>, StoreError> {
        let local = match self.gate.0.lock() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        };
        let cross = fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(self.dir.join(GATE_NAME))?;
        cross.lock()?;
        Ok(GateGuard {
            _local: local,
            cross,
        })
    }

    /// 目录路径。
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// 最多保留几份。
    pub fn slots(&self) -> usize {
        self.slots
    }

    /// 已提交的档：`(代次, 路径)`，**从新到旧**。`*.tmp` 与陌生文件名不在其中。
    pub fn entries(&self) -> Result<Vec<(u64, PathBuf)>, StoreError> {
        let mut out = Vec::new();
        for entry in fs::read_dir(&self.dir)? {
            let entry = entry?;
            let name = entry.file_name();
            let text = match name.to_str() {
                Some(text) => text,
                None => continue,
            };
            if let Some(gen) = parse_gen(text) {
                out.push((gen, entry.path()));
            }
        }
        out.sort_by_key(|pair| std::cmp::Reverse(pair.0));
        Ok(out)
    }

    /// 最新代次；空目录为 `None`。
    pub fn newest_gen(&self) -> Result<Option<u64>, StoreError> {
        Ok(self.entries()?.first().map(|(gen, _)| *gen))
    }

    /// **落回滚屏障**：把“接下来只认 `epoch` 及更早，或代次大于 `max_gen`”钉到盘上。
    ///
    /// 在 `Runtime::rewind*` **动状态之前**调用；写失败要拒绝这次回滚。这样即使进程
    /// 在下一帧补写之前崩掉，重启时 `load_newest` 也不会把回滚前的未来档当成最新。
    /// 返回钉住的 `max_gen`。
    pub fn mark_rollback(&self, epoch: u64, seq: u64) -> Result<u64, StoreError> {
        let _gate = self.gate_guard()?;
        // 与提交在同一把门里发号：读到的就是屏障之前盘上的全部代次，
        // 屏障之后的第一份提交必然拿到 max_gen + 1 或更大，不会被读档当成未来档。
        let max_gen = self.max_gen_on_disk()?.unwrap_or(0);
        let mut out = Vec::with_capacity(BARRIER_BYTES);
        out.extend_from_slice(BARRIER_MAGIC);
        out.extend_from_slice(&BARRIER_VERSION.to_le_bytes());
        out.extend_from_slice(&epoch.to_le_bytes());
        out.extend_from_slice(&max_gen.to_le_bytes());
        out.extend_from_slice(&seq.to_le_bytes());
        let sum = barrier_sum(&out);
        out.extend_from_slice(&sum.to_le_bytes());
        let tmp = self.dir.join(BARRIER_TMP);
        {
            let mut file = fs::File::create(&tmp)?;
            file.write_all(&out)?;
            file.sync_all()?;
        }
        fs::rename(&tmp, self.dir.join(BARRIER_FILE))?;
        Ok(max_gen)
    }

    /// 读回滚屏障；文件不存在返回 `None`，存在但坏掉返回 `BarrierCorrupt`。
    ///
    /// 坏屏障绝不当作“没有屏障”：后者会让回滚前的未来档重新变成最新档。
    pub fn rollback_bar(&self) -> Result<Option<RollbackBar>, StoreError> {
        let bytes = match fs::read(self.dir.join(BARRIER_FILE)) {
            Ok(bytes) => bytes,
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(err) => return Err(StoreError::Io(err)),
        };
        if bytes.len() != BARRIER_BYTES
            || bytes.get(..4) != Some(BARRIER_MAGIC)
            || u16::from_le_bytes([bytes[4], bytes[5]]) != BARRIER_VERSION
            || barrier_sum(&bytes[..30]) != barrier_u64(&bytes, 30)
        {
            return Err(StoreError::BarrierCorrupt);
        }
        Ok(Some(RollbackBar {
            epoch: barrier_u64(&bytes, 6),
            max_gen: barrier_u64(&bytes, 14),
            seq: barrier_u64(&bytes, 22),
        }))
    }

    /// **坏屏障的显式恢复入口**：把解不开的 `rollback.bar` 改名成
    /// `rollback.bar.bad[.n]`（保留现场证据，同名不覆盖）。
    ///
    /// 返回是否真的隔离了一份坏屏障：屏障不存在或完好 ⇒ `Ok(false)`，
    /// I/O 出错照常上抛。只动屏障文件、不碰任何档；恢复后目录回到“没有屏障”，
    /// 读档按普通规则从新到旧挑第一个健康的 —— 原屏障挡住的“回滚前未来档”
    /// 因此可能重新入选。这是显式恢复要接受的代价，所以它**不自动**发生在
    /// 读档路径里：坏屏障始终 fail-closed，只有调用方明确调用它才放行。
    /// 持门执行，不会与并发的 `mark_rollback`/提交交错。
    pub fn quarantine_barrier(&self) -> Result<bool, StoreError> {
        let _gate = self.gate_guard()?;
        match self.rollback_bar() {
            Ok(_) => Ok(false),
            Err(StoreError::BarrierCorrupt) => {
                let from = self.dir.join(BARRIER_FILE);
                let mut target = self.dir.join(BAD_BARRIER);
                let mut n = 0u32;
                while target.exists() {
                    n += 1;
                    target = self.dir.join(format!("{BAD_BARRIER}.{n}"));
                }
                fs::rename(&from, &target)?;
                Ok(true)
            }
            Err(err) => Err(err),
        }
    }

    /// **原子提交**：写 `save-<gen>.tmp` → `sync_all` → `rename` 成 `save-<gen>.vxlr`，再剪枝。
    ///
    /// 返回新档的代次。中途崩掉只留 `*.tmp`，正式档要么是旧的、要么是完整的新档。
    /// 同一目录的克隆、独立 opener、别的进程都过同一把门（本地互斥量 + `commit.lock`
    /// 文件锁）：并发提交串行发号，不会撞同一个代次。坏屏障存在时 fail-closed
    /// （返回 [`StoreError::BarrierCorrupt`]，一个字节不写）。
    pub fn commit(&self, bytes: &[u8]) -> Result<u64, StoreError> {
        let _gate = self.gate_guard()?;
        self.commit_locked(bytes, None)
    }

    /// 只在捕获时的回滚序号仍然有效时提交（后台 worker 用）。
    ///
    /// “核对屏障 + 发号 + rename”都在同一把门内：捕获之后发生过回滚 ⇒
    /// [`StoreError::RolledBack`]，一个字节都不写；没发生过 ⇒ 拿到的代次必然大于
    /// 屏障的 `max_gen`，读档不会把它当成未来档。捕获在回滚前、抢在屏障落下瞬间
    /// 写入的旧时间线档也不会再有：它要么先拿到号（屏障的 `max_gen` 把它记进去，
    /// 读档按 `FutureEpoch` 跳过），要么被这道检查拒绝。坏屏障照常 fail-closed。
    pub fn commit_seq(&self, bytes: &[u8], seq: u64) -> Result<u64, StoreError> {
        let _gate = self.gate_guard()?;
        self.commit_locked(bytes, Some(seq))
    }

    /// 已持门时的提交流程。
    ///
    /// 屏障先核：解不开 ⇒ fail-closed（写了也没人读得回来）；带捕获序号且落后于
    /// 屏障 ⇒ `RolledBack`，同样一个字节不写。
    fn commit_locked(&self, bytes: &[u8], seq: Option<u64>) -> Result<u64, StoreError> {
        if let Some(bar) = self.rollback_bar()? {
            if let Some(seq) = seq {
                if bar.seq > seq {
                    return Err(StoreError::RolledBack);
                }
            }
        }
        let next = self.max_gen_on_disk()?.map_or(1, |gen| gen + 1);
        let tmp = self.dir.join(tmp_name(next));
        let dst = self.dir.join(slot_name(next));
        {
            let mut file = fs::File::create(&tmp)?;
            file.write_all(bytes)?;
            file.sync_all()?;
        }
        fs::rename(&tmp, &dst)?;
        self.prune()?;
        Ok(next)
    }

    /// 读出某一代次的字节。
    pub fn read(&self, gen: u64) -> Result<Vec<u8>, StoreError> {
        Ok(fs::read(self.dir.join(slot_name(gen)))?)
    }

    /// 盘上出现过的最大代次（正式档、隔离档、残留 `*.tmp` 都算）。
    ///
    /// 只按正式档算会让「刚被隔离掉的号」被下一次提交重新用掉：剪枝、取证、事后对账
    /// 都会把两份不同的档当成同一份 —— 代次是单调的证据编号，不能回收。
    fn max_gen_on_disk(&self) -> Result<Option<u64>, StoreError> {
        let mut max: Option<u64> = None;
        for entry in fs::read_dir(&self.dir)? {
            let entry = entry?;
            let name = entry.file_name();
            let text = match name.to_str() {
                Some(text) => text,
                None => continue,
            };
            let tmp = tmp_gen(text);
            let gen = parse_gen(text).or_else(|| parse_bad(text)).or(tmp);
            if let Some(gen) = gen {
                max = Some(max.map_or(gen, |seen| seen.max(gen)));
            }
        }
        Ok(max)
    }

    /// 把一份坏档挪出正式槽位（改名为 `*.vxlr.bad`），返回是否真的挪了。
    ///
    /// 为什么要挪：坏档留在槽位里会**挤掉好档** —— 剪枝只数份数，最新那份坏了仍旧占一格，
    /// 再存一次就把最老的好档删了。挪出去之后槽位只装能读的档，证据也还在盘上。
    /// 同名 `.bad` 已存在时自动加 `.1`/`.2` 后缀：绝不覆盖上一次的现场。
    pub fn quarantine(&self, gen: u64) -> Result<bool, StoreError> {
        let from = self.dir.join(slot_name(gen));
        if !from.exists() {
            return Ok(false);
        }
        let mut target = self.dir.join(bad_name(gen));
        let mut n = 0u32;
        while target.exists() {
            n += 1;
            target = self.dir.join(bad_name(gen) + &format!(".{n}"));
        }
        fs::rename(&from, &target)?;
        Ok(true)
    }

    /// 只保留最新 `slots` 份，返回删掉的份数；顺手清掉失联的 `*.tmp`。
    ///
    /// 剪掉的永远是更旧的：`entries` 已按代次降序，`skip(slots)` 之后的才是该删的。
    pub fn prune(&self) -> Result<usize, StoreError> {
        let entries = self.entries()?;
        let mut removed = 0usize;
        for (_, path) in entries.iter().skip(self.slots) {
            removed += remove_if_present(path)?;
        }
        let mut bad: Vec<(u64, PathBuf)> = Vec::new();
        for entry in fs::read_dir(&self.dir)? {
            let entry = entry?;
            let name = entry.file_name();
            let text = match name.to_str() {
                Some(text) => text,
                None => continue,
            };
            // 残留 tmp 不参与读取，但会占盘；读路径绝不碰它。
            if text.starts_with("save-") && text.ends_with(".tmp") {
                removed += remove_if_present(&entry.path())?;
                continue;
            }
            if let Some(gen) = parse_bad(text) {
                bad.push((gen, entry.path()));
            }
        }
        // 隔离档留证据，但不许无界长：只留最新 `slots` 份，更旧的现场才清。
        bad.sort_by_key(|pair| std::cmp::Reverse(pair.0));
        for (_, path) in bad.iter().skip(self.slots) {
            removed += remove_if_present(path)?;
        }
        Ok(removed)
    }
}

/// 读档前留底：试读可能已经改过世界，全部失败时要能放回调用前那一帧。
fn restore_after_failed_load(rt: &mut crate::Runtime, original: &Option<Vec<u8>>) {
    if let Some(bytes) = original {
        // 原始状态就在手上；解回失败也不该盖掉真正的错误。
        let _r = rt.decode_save(bytes);
    }
}

/// 字节被拒的档挪出槽位，返回被挪的代次。
///
/// 三类**不挪**：
/// - 体数不符是「别的场景的档」，它本身是好的，挪走会让那个场景也读不到；
/// - 版本不认识是「旧版本引擎写的档」—— 旧档不是坏档，隔离它等于把玩家的老进度
///   藏进角落；读不了就跳过，文件原样留在正式槽位里，留给将来的迁移工具。
/// - 世界不变量不成立是「歪世界」—— 字节与剧情都好的，隔离等于把一份可诊断的现场
///   也挪走；它只是不满足当前规则，规则改了可能还能用。
/// - 规则清单不符同理：档里的规则没挂上（`GuardMissing`）或改过（`GuardChanged`），
///   坏的是读档方的登记，不是文件；挪走只会让重新登记之后也找不回这份进度。
///
/// 隔离失败（权限、占用）不该让还能读的档也读不到 —— 只记账，不退。
fn quarantine_if_damaged(dir: &SaveDir, gen: u64, err: &crate::SaveIoError) -> Option<u64> {
    match err {
        crate::SaveIoError::Shape { .. }
        | crate::SaveIoError::Version(_)
        | crate::SaveIoError::WorldBroken(_)
        | crate::SaveIoError::GuardMissing(_)
        | crate::SaveIoError::GuardChanged(_)
        | crate::SaveIoError::FutureEpoch { .. } => None,
        _ => match dir.quarantine(gen) {
            Ok(true) => Some(gen),
            Ok(false) | Err(_) => None,
        },
    }
}

fn remove_if_present(path: &Path) -> Result<usize, StoreError> {
    match fs::remove_file(path) {
        Ok(()) => Ok(1),
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => Ok(0),
        Err(err) => Err(StoreError::Io(err)),
    }
}

/// 回滚屏障：记录回滚目标 epoch 与当时盘上的最大代次。
///
/// `gen <= max_gen && epoch > epoch` 的档是回滚前写下的“未来”，读档时必须跳过；
/// 回滚后新写的档代次一定大于 `max_gen`，不受影响。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RollbackBar {
    /// 回滚目标剧情 epoch。
    pub epoch: u64,
    /// 回滚发生时盘上出现过的最大代次。
    pub max_gen: u64,
    /// 回滚序号：worker 捕获早于它就不再 commit（防止屏障之后又冒出未来档）。
    pub seq: u64,
}

/// 从目录读档的结果。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct FileLoad {
    /// 胜出的代次。
    pub gen: u64,
    /// 在它之前被跳过的份数（读不出来 / 校验不符 / 补不动）。
    pub skipped: usize,
    /// 被挪出槽位的坏档代次（`*.vxlr.bad`），按跳过顺序。
    pub quarantined: Vec<u64>,
    /// 干净放行，还是补演修过。
    pub outcome: crate::LoadOutcome,
}

/// 落盘存档的读写失败。
#[derive(Debug)]
pub enum FileError {
    /// 目录/文件系统出错。
    Store(StoreError),
    /// 档字节被拒（校验、结构、审计）。
    Save(crate::SaveIoError),
    /// 目录里一份档都没有。
    Empty,
}

impl fmt::Display for FileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Store(err) => write!(f, "{err}"),
            Self::Save(err) => write!(f, "{err}"),
            Self::Empty => write!(f, "no runtime save in directory"),
        }
    }
}

impl std::error::Error for FileError {}

impl From<StoreError> for FileError {
    fn from(value: StoreError) -> Self {
        Self::Store(value)
    }
}

impl From<crate::SaveIoError> for FileError {
    fn from(value: crate::SaveIoError) -> Self {
        Self::Save(value)
    }
}

impl crate::Runtime {
    /// 把当前状态提交到目录（原子写），返回代次。没接叙事层时拒绝且不落盘。
    ///
    /// **歪世界不写档**：当前节点的世界不变量不成立 ⇒ `WorldBroken(n)`，不落盘。
    /// 写一份注定被读档门跳过的档会占掉槽位、挤掉好档。诊断要原始字节请用
    /// `encode_save`（它不做这道检查）。
    ///
    /// **存档也是一条冷接触边界**：提交成功后清空 warm-start 表。这样“存了继续跑”
    /// 与“读档后继续跑”从同一个冷态起步 —— 逐位比较才能相等（`tests/replay_determinism.rs`
    /// 的 `save_then_continue_matches_load_then_continue`）。代价是存档那一帧少一次 warm 命中。
    pub fn save_to(&mut self, dir: &SaveDir) -> Result<u64, FileError> {
        self.save_to_with(dir, crate::SAVE_HISTORY)
    }

    /// 同 [`Self::save_to`]，但显式指定带几份回滚历史（大世界可以调小省磁盘）。
    pub fn save_to_with(&mut self, dir: &SaveDir, depth: usize) -> Result<u64, FileError> {
        crate::world_gate::require_world_sound(self).map_err(FileError::Save)?;
        let bytes = self.encode_save_with(depth)?;
        let gen = dir.commit(&bytes)?;
        self.world_mut().invalidate_warm_start();
        Ok(gen)
    }

    /// 读出指定代次的那一份（手动档、诊断、回放都要用）。
    ///
    /// 与 [`Self::load_newest`] 共用同一条自愈与落笔规矩：歪档先补演，补不动就拒，世界不动。
    /// 指定代次**不做降级** —— 要的就是这一份，坏就报错，不悄悄换成别的；
    /// 但**坏字节这一份会就地隔离**，别让它继续占着剪枝槽位挤掉好档。
    pub fn load_from(&mut self, dir: &SaveDir, gen: u64) -> Result<FileLoad, FileError> {
        let bytes = dir.read(gen)?;
        if let Some(bar) = dir.rollback_bar()? {
            if gen <= bar.max_gen {
                if let Some((epoch, _)) = crate::save_runtime::save_identity(&bytes) {
                    if epoch > bar.epoch {
                        return Err(FileError::Save(crate::SaveIoError::FutureEpoch {
                            epoch,
                            bar: bar.epoch,
                        }));
                    }
                }
            }
        }
        let original = self.encode_save().ok();
        let outcome = match self.decode_save_repairing(&bytes) {
            Ok(outcome) => outcome,
            Err(err) => {
                let _ = quarantine_if_damaged(dir, gen, &err);
                return Err(FileError::Save(err));
            }
        };
        // 指定代次不降级：世界歪了就是这份不能用，报错并放回调用前那一帧；
        // 但**不隔离** —— 文件本身没坏，挪走只会让以后也找不到它。
        let broken = self.audit_world().len();
        if broken > 0 {
            restore_after_failed_load(self, &original);
            return Err(FileError::Save(crate::SaveIoError::WorldBroken(broken)));
        }
        Ok(FileLoad {
            gen,
            skipped: 0,
            quarantined: Vec::new(),
            outcome,
        })
    }

    /// **从目录挑最新一份能读的**：坏档跳过，缺前置型歪档就地补演。
    ///
    /// “能读”与内存环同口径：字节能解、剧情审计为空、**当前节点的世界不变量成立**。
    /// 世界歪的档跳过但**不隔离**（它不是坏字节，隔离会让以后的迁移/诊断也找不到它）；
    /// 一份都不行就报错，并把世界放回调用前那一帧。
    /// `skipped` 如实记下跳了几份，上层可以据此提示“最近那份坏了”。
    pub fn load_newest(&mut self, dir: &SaveDir) -> Result<FileLoad, FileError> {
        let entries = dir.entries()?;
        if entries.is_empty() {
            return Err(FileError::Empty);
        }
        let original = self.encode_save().ok();
        let bar = dir.rollback_bar()?;
        let mut skipped = 0usize;
        let mut quarantined: Vec<u64> = Vec::new();
        let mut last: Option<FileError> = None;
        for (gen, path) in entries {
            let bytes = match fs::read(&path) {
                Ok(bytes) => bytes,
                Err(err) => {
                    skipped += 1;
                    last = Some(FileError::Store(StoreError::Io(err)));
                    continue;
                }
            };
            if let Some(bar) = bar {
                if gen <= bar.max_gen {
                    if let Some((epoch, _)) = crate::save_runtime::save_identity(&bytes) {
                        if epoch > bar.epoch {
                            skipped += 1;
                            last = Some(FileError::Save(crate::SaveIoError::FutureEpoch {
                                epoch,
                                bar: bar.epoch,
                            }));
                            continue;
                        }
                    }
                }
            }
            match self.decode_save_repairing(&bytes) {
                Ok(outcome) => {
                    let broken = self.audit_world().len();
                    if broken == 0 {
                        return Ok(FileLoad {
                            gen,
                            skipped,
                            quarantined,
                            outcome,
                        });
                    }
                    skipped += 1;
                    last = Some(FileError::Save(crate::SaveIoError::WorldBroken(broken)));
                }
                Err(err) => {
                    skipped += 1;
                    // 坏档不许占坑：它留着会在下次剪枝时挤掉好档。
                    if let Some(bad) = quarantine_if_damaged(dir, gen, &err) {
                        quarantined.push(bad);
                    }
                    last = Some(FileError::Save(err));
                }
            }
        }
        restore_after_failed_load(self, &original);
        match last {
            Some(err) => Err(err),
            None => Err(FileError::Empty),
        }
    }
}
