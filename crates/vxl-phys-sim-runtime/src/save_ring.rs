//! **存档环**：坏档不等于进度全丢。
//!
//! 一份档坏了，玩家不该被迫从头再来。这里给 `VXLR` 字节留几个槽，写入按环形推进
//! （最旧的被覆盖），读档时**从新到旧**试，第一个通过校验、审计与世界条件的胜出。
//!
//! 四条规矩：
//! - **只读不写**：挑槽阶段不碰世界，全坏就原样返回错误，世界停在读档前那一帧
//!   （试读可能已经改过世界，函数开头留一份原始字节用于放回）；
//! - **只跳坏档**：被跳过的槽一定解不开（校验/结构/审计之一），不是“随机挑一个能开的”；
//! - **歪世界也算坏档**：字节与剧情都好、但当前节点的世界不变量不成立 ⇒ `WorldBroken`，
//!   继续往旧试 —— 否则会捡回一份下一帧就拒跑的档，玩家卡死在里面；
//! - **退到最近的好档**：宁可退一格，也不退十格 —— 除非那几格真的都坏了。
//!
//! 选择逻辑的规格在 Lean 里锚成 `VxlStory/Recover.lean`：`firstHealthy` 的“健康”、
//! “最小下标”、“全坏才 none”三条。Rust 侧用 `tests/save_ring.rs` 行为对齐。

use crate::{Runtime, WorldGuardExt};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// 环里默认留几份档。
pub const RING_SLOTS: usize = 3;

/// 环形存档槽：最旧的被覆盖，读档从新往旧试。
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct SaveRing {
    slots: Vec<Option<Vec<u8>>>,
    /// 下一次写入落在这里（最旧的那格）。
    at: usize,
    /// 已写入的份数（不足一圈时小于 `slots.len()`）。
    filled: usize,
}

impl SaveRing {
    /// 建立一个能放 `slots` 份的空环。
    pub fn new(slots: usize) -> Self {
        Self {
            slots: vec![None; slots.max(1)],
            at: 0,
            filled: 0,
        }
    }

    /// 槽位数。
    pub fn capacity(&self) -> usize {
        self.slots.len()
    }

    /// 已写入的份数。
    pub fn len(&self) -> usize {
        self.filled
    }

    /// 一份都没有。
    pub fn is_empty(&self) -> bool {
        self.filled == 0
    }

    /// 写入一份档；环满时覆盖最旧的那份。
    pub fn push(&mut self, bytes: Vec<u8>) {
        if let Some(slot) = self.slots.get_mut(self.at) {
            *slot = Some(bytes);
        }
        self.at = (self.at + 1) % self.slots.len();
        self.filled = (self.filled + 1).min(self.slots.len());
    }

    /// 从新到旧遍历：`(槽位下标, 字节)`。
    pub fn newest_first(&self) -> impl Iterator<Item = (usize, &[u8])> {
        let n = self.slots.len();
        let filled = self.filled;
        (0..filled).filter_map(move |back| {
            let idx = (self.at + n - 1 - back) % n;
            let bytes = self.slots.get(idx)?.as_deref()?;
            Some((idx, bytes))
        })
    }

    /// 某格的字节（诊断、迁移用）。
    pub fn slot(&self, index: usize) -> Option<&[u8]> {
        self.slots.get(index)?.as_deref()
    }

    /// 某格的可变字节 —— 隔离坏档、打补丁时用。**改完必须重新封口**
    /// （[`crate::seal_save`]），否则读档会按篡改拒掉，这是故意的。
    pub fn slot_mut(&mut self, index: usize) -> Option<&mut Vec<u8>> {
        self.slots.get_mut(index)?.as_mut()
    }
}

impl Default for SaveRing {
    fn default() -> Self {
        Self::new(RING_SLOTS)
    }
}

/// 自动存档节流：每 `every` 个世界帧尝试写一次环。
///
/// 三条口径：
/// - **到期才试**：距上次写档不足 `every` 帧就什么都不做；
/// - **歪帧不写、也不消耗间隔**：到期但世界不健全 ⇒ 跳过（返回 `Ok(None)`），
///   下一帧继续试 —— 否则玩家会在“刚歪了一下”之后白等 `every` 帧；
/// - **只有环写成功才记账**：失败不会把 `last` 推后，避免“失败一次就沉默一段”。
///
/// 两种节拍：
/// - [`Self::new`]：固定间隔，调用方自己定；
/// - [`Self::adaptive`]：按**实测写档耗时**自动拉长。目标是把自动存档的均值开销
///   压在每帧预算的千分比以内（`50` = 5%）。耗时涨 ⇒ 间隔立刻涨；耗时降 ⇒
///   每次只减 1 帧，避免一次快盘把间隔打回 1、下帧又被慢盘顶回去。
pub struct Autosave {
    every: u64,
    last: Option<u64>,
    /// 上一份成功档的剧情 epoch：当前 epoch 更小就是外部回滚。
    last_epoch: Option<u64>,
    /// 上一份成功档记下的回滚序号：`Runtime::rollback_seq` 前进过就是回滚，
    /// 哪怕剧情已经重走回同一 epoch 也能识破。
    last_seq: Option<u64>,
    /// 是否已经成功写过盘；回滚清 `last` 时不能把首档轻量化又打开。
    wrote: bool,
    /// `Some(千分比)` = 自适应；`None` = 固定节拍。
    budget: Option<u16>,
    last_cost: Option<Duration>,
    /// 首次写档最早发生在这一世界帧；默认 0（立即）。
    first_tick: u64,
    /// 首次盘档只写当前帧（不带回滚历史），把首档体积压到 1/4。
    light_first: bool,
    /// 后台正在编码/落盘的那一份；同一时间只允许一份。
    pending: Option<Pending>,
    /// 常驻后台 worker（首次异步写档时懒启动，跨写档复用，避免每份档 CreateThread）。
    worker: Option<Worker>,
}

/// 后台存档完成后的归类：正常入环，或因中途回滚而作废。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiskDone {
    /// 已进环、已记账。
    Saved(u64),
    /// 捕获后剧情回滚过：字节不进环，盘上那份就地隔离。
    Stale(u64),
}

/// 捕获时的身份：完成时用来判断中途有没有回滚/重走。
struct Done {
    tick: u64,
    /// 捕获时的剧情 epoch；完成时当前 epoch 更小 ⇒ 中途回滚过。
    epoch: u64,
    /// 捕获时的回滚序号；完成时当前序号更大 ⇒ 捕获之后发生过回滚
    /// （哪怕剧情已经重走回同一 epoch、指纹也相同）。
    seq: u64,
    /// 捕获时的剧情状态指纹：同 epoch 也可能因重走而不同。
    digest: u64,
    /// 完成时若作废，用它把刚写下的那一代隔离掉。
    dir: crate::SaveDir,
    started: Instant,
}

/// 一帧的自动存档报告：本帧领到了什么、跳过了没有、排上了什么。
#[derive(Debug)]
pub struct FrameReport {
    /// 推进后的世界帧。
    pub tick: u64,
    /// 本帧为了自愈退了几格（0 = 没坏，直接推进）。
    pub rewound: u32,
    /// 推进后剧情停在哪个节点（没接叙事层时为 0）。
    pub at: u32,
    /// 本帧领到的上一份后台结果（`None` = 还没完成）。
    pub polled: Option<Result<DiskDone, crate::FileError>>,
    /// 到期了但上一份还在飞，本拍被跳过。
    pub skipped: bool,
    /// 本帧排上的后台档（`None` = 未到期/被跳过/出错）。
    pub queued: Option<u64>,
    /// 排档失败（盘错/未接叙事等）；帧本身照常推进。
    pub queue_error: Option<crate::FileError>,
}

/// 后台任务回传：编码后的字节（作废时为 `None`）和提交代次。
type JobResult = (Option<Vec<u8>>, Result<u64, crate::FileError>);

/// 常驻后台 worker 的任务：冻结的存档输入 + 提交目标与序号 + 回传通道。
struct AsyncJob {
    image: crate::save_runtime::SaveImage,
    target: crate::SaveDir,
    seq: u64,
    reply: mpsc::Sender<JobResult>,
}

/// 常驻后台 worker 句柄（Drop 时关通道并等当前任务收尾）。
struct Worker {
    tx: Option<mpsc::Sender<AsyncJob>>,
    handle: Option<JoinHandle<()>>,
}

impl Drop for Worker {
    fn drop(&mut self) {
        // 先断发送端，worker 的 `recv()` 才会返回 Err 退出；再 join，否则死锁。
        drop(self.tx.take());
        if let Some(handle) = self.handle.take() {
            let _r = handle.join();
        }
    }
}

fn spawn_worker() -> Result<Worker, crate::FileError> {
    let (tx, rx) = mpsc::channel::<AsyncJob>();
    let handle = thread::Builder::new()
        .name("vxl-autosave".into())
        .spawn(move || {
            while let Ok(job) = rx.recv() {
                let payload = match job.image.encode() {
                    Ok(bytes) => {
                        // 核屏障、发号、rename 在 SaveDir 的同一把门里完成：
                        // 捕获之后又回滚过 ⇒ `RolledBack`，一个字节不写；
                        // 否则拿到的新代次必然越过屏障的 max_gen。
                        match job
                            .target
                            .commit_seq(&bytes, job.seq)
                            .map_err(crate::FileError::Store)
                        {
                            Ok(gen) => (Some(bytes), Ok(gen)),
                            Err(err @ crate::FileError::Store(crate::StoreError::RolledBack)) => {
                                (None, Err(err))
                            }
                            Err(err) => (Some(bytes), Err(err)),
                        }
                    }
                    Err(err) => (None, Err(crate::FileError::Save(err))),
                };
                let _r = job.reply.send(payload);
            }
        })
        .map_err(|err| crate::FileError::Store(crate::StoreError::Io(err)))?;
    Ok(Worker {
        tx: Some(tx),
        handle: Some(handle),
    })
}

/// 后台存档任务：主线程只等结果，不等编码和磁盘。
struct Pending {
    done: Done,
    rx: Receiver<JobResult>,
}

impl Drop for Autosave {
    fn drop(&mut self) {
        if let Some(pending) = self.pending.take() {
            // 等当前任务把结果发回来（等价于旧实现的 join：在飞提交必须收尾）。
            let _r = pending.rx.recv();
        }
        drop(self.worker.take());
    }
}

/// 自适应的上限：600 帧（60Hz 下 10 秒）。再慢也不让崩溃丢掉十秒以上。
const MAX_EVERY: u64 = 600;

impl Autosave {
    /// `every == 0` 按 1 处理（每帧都试）。
    pub const fn new(every: u64) -> Self {
        Self {
            every: if every == 0 { 1 } else { every },
            last: None,
            last_epoch: None,
            last_seq: None,
            wrote: false,
            budget: None,
            last_cost: None,
            first_tick: 0,
            light_first: false,
            pending: None,
            worker: None,
        }
    }

    /// 自适应节拍：`per_mille` 是允许自动存档占用的每帧预算千分比
    /// （`50` = 5%，夹在 `1..=1000`）。默认首帧立即写，之后按实测耗时调间隔；
    /// 大世界用 [`Self::defer_first`] 把首次写档挪到加载之后。
    pub const fn adaptive(per_mille: u16) -> Self {
        Self {
            every: 1,
            last: None,
            last_epoch: None,
            last_seq: None,
            wrote: false,
            budget: Some(if per_mille == 0 {
                1
            } else if per_mille > 1000 {
                1000
            } else {
                per_mille
            }),
            last_cost: None,
            first_tick: 0,
            light_first: false,
            pending: None,
            worker: None,
        }
    }

    /// 把首次写档推迟到第 `tick` 帧（世界帧号，不是“再等几帧”）。
    ///
    /// 首次写档是一次完整编码 + 落盘，**没法摊到多帧**；十万体约 25ms。
    /// 大世界应把它放在加载界面结束之后，而不是第 1 帧。
    /// 推迟期间 `due()` 恒假；到点后按正常节拍照写。
    pub const fn defer_first(mut self, tick: u64) -> Self {
        self.first_tick = tick;
        self
    }

    /// 首次**盘档**只写当前帧（`depth = 0`），不带回滚历史。
    ///
    /// 十万体一份历史约 5.5MB；首次盘档带 3 份 ≈22.8MB / 25ms，不带约 5.7MB / 6ms。
    /// 代价是“从这份首档读回来”退不动 —— 只影响崩溃恢复后的第一份档，
    /// 下一份盘档就恢复完整历史。内存环不受影响（仍是调用方给的深度）。
    pub const fn light_first(mut self) -> Self {
        self.light_first = true;
        self
    }

    /// 当前间隔（世界帧）。自适应模式下会随写档耗时变化。
    pub const fn every(&self) -> u64 {
        self.every
    }

    /// 自适应预算（千分比）；固定节拍为 `None`。
    pub const fn budget(&self) -> Option<u16> {
        self.budget
    }

    /// 上一次写档实测耗时（含编码、落盘、进环）；从未写过为 `None`。
    pub const fn last_cost(&self) -> Option<Duration> {
        self.last_cost
    }

    /// 把一次实测耗时折进节拍。固定模式只记成本，不动 `every`。
    fn observe(&mut self, cost: Duration, dt: f32) {
        self.last_cost = Some(cost);
        let Some(per_mille) = self.budget else {
            return;
        };
        let fitted = fit_every(cost, dt, per_mille);
        if fitted > self.every {
            self.every = fitted;
        } else if fitted < self.every {
            // 降档慢一点：一次快盘不代表以后都快。
            self.every -= 1;
        }
    }

    /// 上次真正写下这一帧的世界帧（环写成功即算，盘可能降级）；从未写过为 `None`。
    pub const fn last(&self) -> Option<u64> {
        self.last
    }

    /// 现在是否到期（首次写档的推迟未到点则恒假）。
    pub fn due(&self, tick: u64) -> bool {
        if tick < self.first_tick {
            return false;
        }
        match self.last {
            None => true,
            Some(at) => tick >= at.saturating_add(self.every),
        }
    }

    /// 外部回滚后重置节拍并清掉盘上的未来代次。
    ///
    /// 两条判据任一条成立就算回滚：
    /// - 当前 epoch 小于上一份成功档的 epoch（退回去了）；
    /// - 当前回滚序号大于上一份成功档记下的序号 —— 回滚后又**重走回同一 epoch**
    ///   时 epoch 相同，只有序号能证明回滚发生过。
    ///
    /// 回滚没发生在在飞档期间时 poll 的 stale 判据抓不到；这里兜住，
    /// 避免 `last` 停在回滚前把补写压到旧 tick 追上来。
    fn invalidate_if_rewound(&mut self, rt: &mut Runtime, dir: Option<&crate::SaveDir>) {
        let Some(saved_epoch) = self.last_epoch else {
            return;
        };
        let rewound = story_epoch(rt) < saved_epoch
            || self.last_seq.is_some_and(|seq| rt.rollback_seq() > seq);
        if !rewound {
            return;
        }
        // 先把在飞档收回来：它捕获在回滚之前，若让它继续 commit，
        // 清理完之后盘上又会出现一份未来代次。
        if self.pending.is_some() {
            let _ = self.flush_disk(rt);
        }
        self.last = None;
        self.last_epoch = None;
        self.last_seq = None;
        if let Some(dir) = dir {
            quarantine_future(dir, rt);
        }
    }

    /// 每帧调一次：到期且世界健全才写；歪世界跳过、不算一次成功。
    ///
    /// 返回写入时的世界帧（`Some`）或“这帧没写”（`None`）。除歪世界外的错误照常上抛。
    pub fn tick(&mut self, rt: &mut Runtime) -> Result<Option<u64>, crate::SaveIoError> {
        self.invalidate_if_rewound(rt, None);
        let tick = rt.world().tick;
        if !self.due(tick) {
            return Ok(None);
        }
        let started = Instant::now();
        match rt.push_autosave() {
            Ok(()) => {
                self.last = Some(tick);
                self.last_epoch = Some(story_epoch(rt));
                self.last_seq = Some(rt.rollback_seq());
                self.observe(started.elapsed(), rt.world().config.dt);
                Ok(Some(tick))
            }
            Err(crate::SaveIoError::WorldBroken(_)) => Ok(None),
            Err(err) => Err(err),
        }
    }

    /// 同 [`Self::tick`]，但**同时**写内存环与磁盘目录（崩溃后还在）。
    ///
    /// 一份字节、两处落地：先 `commit`，成功与否都把这一帧推进环。
    /// **盘写失败不丢这一帧**：环照常前进、节拍照常记账，错误以 [`crate::FileError::Store`]
    /// 上抛，调用方可降级继续，下一个节拍再试盘；成功后环与盘是同一份字节。
    /// 歪世界照旧跳过（`Ok(None)`），除歪世界与编码错误外的错误上抛。
    ///
    /// 帧循环只该选一个入口：要崩溃恢复就用这个，只是内存回退用 [`Self::tick`]；
    /// 两个都调会让同一帧写两次。
    pub fn tick_disk(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
    ) -> Result<Option<u64>, crate::FileError> {
        self.tick_disk_with(rt, dir, crate::SAVE_HISTORY)
    }

    /// 同 [`Self::tick_disk`]，但显式指定带几份回滚历史（夹在 `0..=MAX_SAVES`）。
    ///
    /// 十万体一份历史 ≈5.5 MB，`depth = 3` 时单次写盘 ≈22.8 MB / 25 ms：
    /// 帧预算紧就调小，`0` 只写当前帧（读回来退不动，但崩溃恢复的进度还在）。
    pub fn tick_disk_with(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
        depth: usize,
    ) -> Result<Option<u64>, crate::FileError> {
        rt.bind_save_dir(dir).map_err(crate::FileError::Store)?;
        self.invalidate_if_rewound(rt, Some(dir));
        let tick = rt.world().tick;
        if !self.due(tick) {
            return Ok(None);
        }
        match crate::world_gate::require_world_sound(rt) {
            Ok(()) => {}
            Err(crate::SaveIoError::WorldBroken(_)) => return Ok(None),
            Err(err) => return Err(crate::FileError::Save(err)),
        }
        let started = Instant::now();
        // 首份盘档可以只保进度、不带历史：崩溃恢复要的是当前帧，不是回滚深度。
        let depth = if self.light_first && !self.wrote && !store_has_saves(dir) {
            0
        } else {
            depth
        };
        let epoch = story_epoch(rt);
        let bytes = rt.encode_save_with(depth)?;
        // 先落盘；失败也把同一份字节推进环，至少保住内存回退点。
        let committed = dir.commit(&bytes);
        rt.ring_mut().push(bytes);
        rt.world_mut().invalidate_warm_start();
        self.last = Some(tick);
        self.last_epoch = Some(epoch);
        self.last_seq = Some(rt.rollback_seq());
        self.observe(started.elapsed(), rt.world().config.dt);
        match committed {
            Ok(_) => {
                self.wrote = true;
                Ok(Some(tick))
            }
            Err(err) => Err(crate::FileError::Store(err)),
        }
    }

    /// 后台版写档：主线程只冻结当前状态（一次 `Vec` 拷贝），编码与落盘交给线程。
    ///
    /// 同一时间只允许一份在飞；若上一份还没完成，返回 `Ok(None)`。
    /// 完成结果由 [`Self::poll_disk`] 领取（写环、记账、报盘错误）。
    pub fn tick_disk_async(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
    ) -> Result<Option<u64>, crate::FileError> {
        rt.bind_save_dir(dir).map_err(crate::FileError::Store)?;
        self.invalidate_if_rewound(rt, Some(dir));
        if self.pending.is_some() {
            return Ok(None);
        }
        let tick = rt.world().tick;
        if !self.due(tick) {
            return Ok(None);
        }
        match crate::world_gate::require_world_sound(rt) {
            Ok(()) => {}
            Err(crate::SaveIoError::WorldBroken(_)) => return Ok(None),
            Err(err) => return Err(crate::FileError::Save(err)),
        }
        let depth = if self.light_first && !self.wrote && !store_has_saves(dir) {
            0
        } else {
            crate::SAVE_HISTORY
        };
        // 计时从捕获前开始：`save_image` 的体表拷贝是主线程实打实付的帧成本，
        // 漏掉它会把自适应节拍低估（十万体约 5.7 MB 拷贝）。
        let seq = rt.rollback_seq();
        let started = Instant::now();
        let image = rt.save_image(depth)?;
        let captured = image.tick();
        let epoch = image.epoch();
        let digest = image.digest();
        let (tx, rx) = mpsc::channel();
        if self.worker.is_none() {
            self.worker = Some(spawn_worker()?);
        }
        let target = dir.to_owned();
        let watch = dir.to_owned();
        let send_failed = {
            let Some(worker) = self.worker.as_ref() else {
                return Err(crate::FileError::Store(crate::StoreError::Io(
                    std::io::Error::other("autosave worker missing"),
                )));
            };
            let Some(worker_tx) = worker.tx.as_ref() else {
                return Err(crate::FileError::Store(crate::StoreError::Io(
                    std::io::Error::other("autosave worker missing"),
                )));
            };
            worker_tx
                .send(AsyncJob {
                    image,
                    target,
                    seq,
                    reply: tx,
                })
                .is_err()
        };
        if send_failed {
            // 常驻 worker 已退出（异常退出/通道断开）：丢掉死句柄，下一次写档重新拉起，
            // 否则后续每拍都会卡在同一个死通道上，自动存档永久失效。
            self.worker = None;
            return Err(crate::FileError::Store(crate::StoreError::Io(
                std::io::Error::other("autosave worker exited"),
            )));
        }
        self.pending = Some(Pending {
            done: Done {
                tick: captured,
                epoch,
                seq,
                digest,
                dir: watch,
                started,
            },
            rx,
        });
        Ok(Some(tick))
    }

    /// 是否有一份后台存档还在飞（此时新的到期拍会被跳过，不排队堆积）。
    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }

    /// **游戏帧入口**：固定顺序 `step_recovering → poll_disk → tick_disk_async`。
    ///
    /// 调用方不用自己排顺序：先推进这一帧（世界/叙事破损先退回健康检查点），
    /// 再裁决在飞的后台档——回退发生时上一份捕获属于未来代次，直接作废并清扫；
    /// 最后按推进后的世界决定要不要排下一份。排档失败只记在报告里，不打断帧。
    pub fn frame(
        &mut self,
        rt: &mut Runtime,
        dir: &crate::SaveDir,
    ) -> Result<FrameReport, crate::RuntimeError> {
        // 绑定失败不在这里中断帧：世界照常推进、在飞档照常收；队列错误由下面
        // `tick_disk_async` 的同一个绑定结果落进 `queue_error`，健康状态可查。
        let _bound = rt.bind_save_dir(dir);
        let advanced = rt.step_recovering()?;
        let polled = self.poll_disk(rt);
        let tick = rt.world().tick;
        let skipped = self.busy() && self.due(tick);
        let mut queue_error = None;
        let queued = match self.tick_disk_async(rt, dir) {
            Ok(queued) => queued,
            Err(err) => {
                queue_error = Some(err);
                None
            }
        };
        Ok(FrameReport {
            tick,
            rewound: advanced.rewound,
            at: advanced.at.0,
            polled,
            skipped,
            queued,
            queue_error,
        })
    }

    /// 每帧调一次：领走后台结果。`None` = 还没有结果。
    ///
    /// 盘失败不丢帧：字节照常进环、节拍照走，错误原样返回。
    /// 捕获后剧情 epoch 变小（中途回滚过）⇒ 字节不进环，盘上那一代就地隔离，
    /// 返回 [`DiskDone::Stale`]；否则返回 [`DiskDone::Saved`]。
    pub fn poll_disk(&mut self, rt: &mut Runtime) -> Option<Result<DiskDone, crate::FileError>> {
        let pending = self.pending.as_ref()?;
        let payload = match pending.rx.try_recv() {
            Ok(payload) => payload,
            Err(TryRecvError::Empty) => return None,
            Err(TryRecvError::Disconnected) => {
                let failed = self.pending.take()?;
                // 死 worker 不复用：下一次写档需要重新拉起，避免永久卡在断开的通道上。
                self.worker = None;
                self.observe(failed.done.started.elapsed(), rt.world().config.dt);
                return Some(Err(crate::FileError::Store(crate::StoreError::Io(
                    std::io::Error::other("autosave worker exited without a result"),
                ))));
            }
        };
        let pending = self.pending.take()?;
        let Pending { done, rx: _ } = pending;
        Some(self.finish(rt, done, payload))
    }

    /// 阻塞到后台那一份完成（退出前用）。没有在飞的任务则返回 `None`。
    pub fn flush_disk(&mut self, rt: &mut Runtime) -> Option<Result<DiskDone, crate::FileError>> {
        self.pending.as_ref()?;
        if let Some(result) = self.poll_disk(rt) {
            return Some(result);
        }
        let received = self.pending.as_ref()?.rx.recv();
        let payload = match received {
            Ok(payload) => payload,
            Err(_) => return self.poll_disk(rt),
        };
        let pending = self.pending.take()?;
        let Pending { done, rx: _ } = pending;
        Some(self.finish(rt, done, payload))
    }

    /// 统一收尾：判回滚、入环/隔离、记节拍。
    fn finish(
        &mut self,
        rt: &mut Runtime,
        done: Done,
        payload: (Option<Vec<u8>>, Result<u64, crate::FileError>),
    ) -> Result<DiskDone, crate::FileError> {
        let cost = done.started.elapsed();
        let (bytes, result) = payload;
        let current = rt.story().map(|r| r.state().epoch()).unwrap_or(0);
        // 回滚：epoch 直接变小。重走到同一 epoch：剧情状态指纹必须一致。
        // worker 被屏障闸拒绝（`RolledBack`）或当前回滚序号已经越过捕获时的序号，
        // 同样说明捕获之后发生过回滚：即使剧情已经重走到同一 epoch、指纹也相同，
        // 那份捕获仍属于旧时间线，照样作废。
        let rolled_back = matches!(
            &result,
            Err(crate::FileError::Store(crate::StoreError::RolledBack))
        ) || rt.rollback_seq() > done.seq;
        let stale = rolled_back
            || if current < done.epoch {
                true
            } else if current == done.epoch {
                let now = rt
                    .story()
                    .map(|r| crate::save_runtime::story_digest(&vxl_story::encode(r)))
                    .unwrap_or(done.digest);
                now != done.digest
            } else {
                false
            };
        self.observe(cost, rt.world().config.dt);
        if stale {
            // 刚 commit 的这份（如果有）和盘上所有未来代次一起隔离；旧帧不进环。
            if let Ok(gen) = result {
                let _r = done.dir.quarantine(gen);
            }
            quarantine_future(&done.dir, rt);
            // 节拍回到“还没写过”：回滚后 tick 可能比 last 小，留着 last
            // 会把补写一路压到旧 tick 追上来，这期间盘上可能一份都没有。
            self.last = None;
            self.last_epoch = None;
            self.last_seq = None;
            return Ok(DiskDone::Stale(done.tick));
        }
        match result {
            Ok(_) => {
                if let Some(bytes) = bytes {
                    rt.ring_mut().push(bytes);
                    rt.world_mut().invalidate_warm_start();
                    self.last = Some(done.tick);
                    self.last_epoch = Some(done.epoch);
                    self.last_seq = Some(rt.rollback_seq());
                    self.wrote = true;
                }
                Ok(DiskDone::Saved(done.tick))
            }
            Err(err) => {
                // 盘失败仍保这一帧（非回滚帧）。
                if let Some(bytes) = bytes {
                    rt.ring_mut().push(bytes);
                    rt.world_mut().invalidate_warm_start();
                    self.last = Some(done.tick);
                    self.last_epoch = Some(done.epoch);
                    self.last_seq = Some(rt.rollback_seq());
                }
                Err(err)
            }
        }
    }
}

/// 目录里是否已有正式档（坏档/隔离档不算）。
fn store_has_saves(dir: &crate::SaveDir) -> bool {
    dir.entries().map(|e| !e.is_empty()).unwrap_or(true)
}

/// 当前剧情 epoch（没接叙事层按 0）。
fn story_epoch(rt: &Runtime) -> u64 {
    rt.story().map(|r| r.state().epoch()).unwrap_or(0)
}

/// 回滚后清扫盘上“未来”的代次：剧情 epoch 大于当前，或同 epoch 但状态不同。
///
/// 只隔离，不删；读档按代次从新往旧挑，剩下的都是回滚点及其之前的安全档。
fn quarantine_future(dir: &crate::SaveDir, rt: &Runtime) {
    let Some(runner) = rt.story() else {
        return;
    };
    let current = runner.state().epoch();
    let digest = crate::save_runtime::story_digest(&vxl_story::encode(runner));
    let Ok(entries) = dir.entries() else {
        return;
    };
    for (gen, _) in entries {
        let Ok(bytes) = dir.read(gen) else {
            continue;
        };
        let Some((epoch, saved)) = crate::save_runtime::save_identity(&bytes) else {
            continue;
        };
        if epoch > current || (epoch == current && saved != digest) {
            let _r = dir.quarantine(gen);
        }
    }
}

/// 把“一次写档耗时”折算成“至少隔几帧”。`dt` 非有限/非正 ⇒ 1（不冒险拉长）。
fn fit_every(cost: Duration, dt: f32, per_mille: u16) -> u64 {
    if !dt.is_finite() || dt <= 0.0 {
        return 1;
    }
    // 帧长先取整到微秒再换纳秒：0.02f32 这类表示误差不会把 25.0000006 顶成 26。
    // 求解核心禁 f64（f64-gate），这里全用 f32 + 整数。
    if dt > 1.0e6 {
        return 1;
    }
    let frame_us = (dt * 1.0e6).round() as u128;
    if frame_us == 0 {
        return 1;
    }
    let budget_ns = (frame_us * 1000 * per_mille as u128).div_ceil(1000).max(1);
    let needed = cost.as_nanos().div_ceil(budget_ns);
    needed.min(MAX_EVERY as u128) as u64
}

#[cfg(test)]
mod tests {
    use super::{fit_every, Autosave};
    use std::time::Duration;

    #[test]
    fn fit_stretches_to_the_frame_budget() {
        // 50Hz 帧（20ms）× 5% = 1ms 预算；25ms 写档 ⇒ 25 帧。
        let every = fit_every(Duration::from_millis(25), 0.02, 50);
        assert_eq!(every, 25);
        // 写档比预算还便宜 ⇒ 每帧都可以写。
        assert_eq!(fit_every(Duration::from_micros(100), 0.02, 50), 1);
    }

    #[test]
    fn fit_clamps_and_rejects_bad_dt() {
        assert_eq!(fit_every(Duration::from_secs(60), 0.02, 50), 600);
        assert_eq!(fit_every(Duration::from_millis(25), 0.0, 50), 1);
        assert_eq!(fit_every(Duration::from_millis(25), f32::NAN, 50), 1);
    }

    #[test]
    fn defer_first_gates_due_until_the_tick() {
        let auto = Autosave::new(1).defer_first(5);
        assert!(!auto.due(0));
        assert!(!auto.due(4));
        assert!(auto.due(5));
        assert!(auto.due(6));
    }

    #[test]
    fn adaptive_raises_at_once_and_lowers_one_step() {
        let mut auto = Autosave::adaptive(50);
        auto.observe(Duration::from_millis(25), 0.02);
        assert_eq!(auto.every(), 25);
        assert_eq!(auto.last_cost(), Some(Duration::from_millis(25)));
        // 快盘只降一档，不直接回 1。
        auto.observe(Duration::from_micros(50), 0.02);
        assert_eq!(auto.every(), 24);
        // 固定节拍不受耗时影响。
        let mut fixed = Autosave::new(2);
        fixed.observe(Duration::from_millis(500), 0.02);
        assert_eq!(fixed.every(), 2);
        assert_eq!(fixed.budget(), None);
    }
}

/// 读档降级的结果：落在哪一格、跳过了几份坏档。
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct LoadReport {
    /// 胜出的槽位下标。
    pub slot: usize,
    /// 在它之前被跳过的坏档份数。
    pub skipped: usize,
}

impl Runtime {
    /// 环的只读视图。
    pub fn ring(&self) -> &SaveRing {
        &self.ring
    }

    /// 环的可变视图（隔离坏档、打补丁用）。
    pub fn ring_mut(&mut self) -> &mut SaveRing {
        &mut self.ring
    }

    /// 把当前状态写进环（`VXLR` 字节）。没接叙事层时拒绝，环不动。
    ///
    /// **歪世界不写档**：当前节点的世界不变量不成立 ⇒ `WorldBroken(n)`，环一个字节不动。
    /// 一份注定被 `restore_newest_healthy` 跳过的档会占掉槽位，把最老的好档顶掉；
    /// 连续歪几帧就能让玩家一个能读的档都不剩。要手工造坏档现场请走
    /// `ring_mut().push(encode_save()?)`（低层，不做这道检查）。
    ///
    /// 与 [`crate::Runtime::save_to`] 同一条口径：**自动存档也是冷接触边界** ——
    /// 写进环之后清空 warm-start，这样“存了继续”与“restore 之后继续”从同一冷态起步。
    pub fn push_autosave(&mut self) -> Result<(), crate::SaveIoError> {
        crate::world_gate::require_world_sound(self)?;
        let bytes = self.encode_save()?;
        self.ring.push(bytes);
        self.world_mut().invalidate_warm_start();
        Ok(())
    }

    /// **从新到旧读，第一个健康的胜出**。全坏时返回最后一次错误，世界一个字节不动。
    ///
    /// 这里的“健康”是**两道**：字节能解、剧情审计为空（`decode_save` 管），
    /// 且读回来当前节点的世界不变量成立（本函数管）。后者不能省 —— 叙事账本
    /// 完全正确、人却站在墙外，下一帧 `step_gated` 就会拒跑，捡回来等于把玩家
    /// 卡死在一份“看起来好”的档里。
    ///
    /// 代价：调用前先 `encode_save` 留一份原始字节，全坏时用它把世界放回原样
    /// （世界是否被改，只有解成功之后才知道；十万体约 25 ms，只在读档时付一次）。
    ///
    /// 返回的 [`LoadReport`] 说明退到了哪一格、跳过了几份坏档 —— 上层可以据此提示
    /// 玩家“最近那份坏了，已回到上一格”，而不是悄悄换一份档继续跑。
    pub fn restore_newest_healthy(&mut self) -> Result<LoadReport, crate::SaveIoError> {
        // 环先拎出来：读档要独占 `&mut self`，环只借不改，最后原样放回。
        // 这样挑槽阶段不需要把档字节复制一遍（十万体的一份档 ≈12 MB）。
        let ring = core::mem::take(&mut self.ring);
        // 试读会改世界；全坏时要能原样放回，所以先留一份调用前的字节。
        let original = self.encode_save().ok();
        let mut skipped = 0usize;
        let mut outcome = None;
        for (slot, bytes) in ring.newest_first() {
            match self.decode_save(bytes) {
                Ok(()) => {
                    let broken = self.audit_world().len();
                    if broken == 0 {
                        outcome = Some(Ok(LoadReport { slot, skipped }));
                        break;
                    }
                    // 字节与剧情都好，但世界是歪的：按坏档继续往旧试。
                    skipped += 1;
                    outcome = Some(Err(crate::SaveIoError::WorldBroken(broken)));
                }
                Err(err) => {
                    skipped += 1;
                    outcome = Some(Err(err));
                }
            }
        }
        self.ring = ring;
        if matches!(outcome, Some(Err(_))) {
            if let Some(bytes) = original {
                // 原始状态就在手上；解回失败也不该盖掉真正的错误。
                let _r = self.decode_save(&bytes);
            }
        }
        match outcome {
            Some(result) => result,
            // 空环：没有任何一份可试，世界不动。
            None => Err(crate::SaveIoError::Short),
        }
    }
}
