/-
  自动存档“回滚后清扫”的规格（对应 Rust 侧 `save_ring::quarantine_future`）。

  后台存档可能在剧情回滚之后才写完。Rust 侧的做法不是只丢掉刚写的那一份，
  而是扫一遍盘上所有代次：剧情 `epoch` 大于当前，或同 `epoch` 但状态指纹不同，
  都视为“回滚点之后的未来”，就地隔离。这里锚定清扫后的核心不变量：

  - **清扫只留安全代次**：`purge` 之后，任何一份都不再是“未来”
    （`purged_not_future`）；
  - **未来代次一定被清掉**：只要是未来，就不在 `purge` 的结果里
    （`future_not_mem_purge`）；
  - **清扫是子集**：不清扫出盘上原本没有的档（`purge_subset`）。

  这条不变量是“重启不会把玩家退回回滚前”的底座：读档只可能从剩余代次里挑，
  而剩余代次全部不晚于回滚点。
-/

namespace VxlStory

/-- 盘上一份档的剧情身份：代次、剧情 epoch、剧情状态指纹。 -/
structure Saved where
  /-- 盘上代次，单调递增。 -/
  gen : Nat
  /-- 存档时的剧情 epoch。 -/
  epoch : Nat
  /-- 存档时的剧情状态指纹（同 epoch 重走也可能不同）。 -/
  digest : Nat
deriving Repr, DecidableEq

/-- `s` 是否在回滚点 `cur` 之后：epoch 更大，或同 epoch 但状态不同。 -/
def Future (cur s : Saved) : Prop :=
  s.epoch > cur.epoch ∨ (s.epoch = cur.epoch ∧ s.digest ≠ cur.digest)

/-- `Future` 的可判定版本，给 `List.filter` 用。 -/
def futureB (cur s : Saved) : Bool :=
  s.epoch > cur.epoch || (s.epoch == cur.epoch && s.digest != cur.digest)

theorem futureB_iff (cur s : Saved) : futureB cur s = true ↔ Future cur s := by
  simp [futureB, Future]

/-- 回滚后清扫：只保留不晚于回滚点的代次。 -/
def purge (cur : Saved) (disk : List Saved) : List Saved :=
  disk.filter (fun s => !futureB cur s)

/-- 清扫结果的成员判据：原本在盘上，且不是未来。 -/
theorem mem_purge_iff {cur s : Saved} {disk : List Saved} :
    s ∈ purge cur disk ↔ s ∈ disk ∧ futureB cur s = false := by
  simp [purge, List.mem_filter]

/-- **清扫后不存在未来代次**：剩下的每一份都不晚于回滚点。 -/
theorem purged_not_future {cur s : Saved} {disk : List Saved}
    (h : s ∈ purge cur disk) : ¬ Future cur s := by
  have hs := (mem_purge_iff).1 h
  have hb : futureB cur s = false := hs.2
  intro hf
  have ht : futureB cur s = true := (futureB_iff cur s).2 hf
  rw [ht] at hb
  cases hb

/-- **未来代次一定被清掉**：只要晚于回滚点，就不在清扫结果里。 -/
theorem future_not_mem_purge {cur s : Saved} {disk : List Saved}
    (h : Future cur s) : s ∉ purge cur disk := by
  intro hm
  exact purged_not_future hm h

/-- 清扫不会凭空造档：结果一定是原盘上的子集。 -/
theorem purge_subset {cur : Saved} {disk : List Saved} :
    ∀ s, s ∈ purge cur disk → s ∈ disk := by
  intro s h
  exact ((mem_purge_iff).1 h).1

/-- 回滚屏障：回滚目标 epoch、回滚时盘上最大代次、回滚序号。 -/
structure Barrier where
  /-- 回滚目标剧情 epoch。 -/
  epoch : Nat
  /-- 回滚发生时盘上出现过的最大代次。 -/
  maxGen : Nat
  /-- 回滚序号（后台 worker 捕获旧序号就不 commit）。 -/
  seq : Nat
deriving Repr, DecidableEq

/-- 屏障之下，哪些档还能读：代次比屏障新（回滚后写的），或 epoch 不晚于目标。 -/
def Accepts (b : Barrier) (s : Saved) : Prop :=
  s.gen > b.maxGen ∨ s.epoch ≤ b.epoch

/-- `Accepts` 的可判定版本，对应 Rust 侧读档过滤。 -/
def acceptB (b : Barrier) (s : Saved) : Bool :=
  decide (s.gen > b.maxGen) || decide (s.epoch ≤ b.epoch)

theorem acceptB_iff (b : Barrier) (s : Saved) : acceptB b s = true ↔ Accepts b s := by
  simp [acceptB, Accepts]

/-- **回滚前的未来档被屏障挡住**：代次不晚于 maxGen，epoch 又晚于目标，不能读。 -/
theorem future_rejected {b : Barrier} {s : Saved}
    (hepoch : s.epoch > b.epoch) (hgen : s.gen ≤ b.maxGen) : ¬ Accepts b s := by
  intro h
  cases h with
  | inl hnew => exact Nat.not_lt_of_ge hgen hnew
  | inr hold => exact Nat.not_le_of_gt hepoch hold

/-- **回滚后新写的档能读**：代次已经越过 maxGen，不受旧屏障的 epoch 限制。 -/
theorem new_gen_accepted {b : Barrier} {s : Saved} (h : s.gen > b.maxGen) : Accepts b s :=
  Or.inl h

/-- 屏障之后提交发的新代次：盘上最大代次 + 1。 -/
def nextGen (diskMax : Nat) : Nat := diskMax + 1

/-- **屏障之后的提交必被接受**：同门串行化保证盘上最大代次不小于屏障记下的
    `maxGen`，新代次严格越过它，不受屏障 epoch 限制 —— 回滚后先推进到更高 epoch
    再写的第一份档也一样能读回来。 -/
theorem commit_after_barrier_accepted {b : Barrier} {s : Saved} {diskMax : Nat}
    (hmax : b.maxGen ≤ diskMax) (hgen : s.gen = nextGen diskMax) : Accepts b s := by
  show s.gen > b.maxGen ∨ s.epoch ≤ b.epoch
  left
  rw [hgen, nextGen]
  exact Nat.lt_succ_of_le hmax

/-- **同门串行的两次提交不会撞号**：每次提交在门内读到盘上最大代次并发 `+1`，
    第二次读到的是第一次落下的代次，于是两次拿到的号必然不同（严格递增）。 -/
theorem serial_commit_gen_lt {g₁ g₂ : Nat} (h : g₂ = nextGen g₁) : g₁ < g₂ := by
  rw [h, nextGen]
  exact Nat.lt_succ_self g₁

/-- 同上，直接以“不相等”说：独立 opener / 跨进程也过同一把门时不会覆盖对方。 -/
theorem serial_commits_distinct {m g₁ g₂ : Nat}
    (h₁ : g₁ = nextGen m) (h₂ : g₂ = nextGen g₁) : g₁ ≠ g₂ := by
  cases h₁
  exact Nat.ne_of_lt (serial_commit_gen_lt h₂)

/-- 自动存档节拍的上一笔记账：上一份成功档的 epoch 与回滚序号。 -/
structure Cadence where
  /-- 上一份成功档的剧情 epoch。 -/
  lastEpoch : Nat
  /-- 上一份成功档记下的回滚序号。 -/
  lastSeq : Nat
deriving Repr, DecidableEq

/-- 是否检测到回滚：回滚序号前进，或剧情 epoch 变小。 -/
def Rewound (curSeq curEpoch : Nat) (c : Cadence) : Prop :=
  curSeq > c.lastSeq ∨ curEpoch < c.lastEpoch

/-- **重走过同一 epoch 也能识破回滚**：序号前进时，即使 epoch 相同甚至更高，
    节拍照样重置 —— 否则补写会被压到旧 tick 追上来，盘上可能一直空着。 -/
theorem replay_same_epoch_still_rewound {curSeq curEpoch : Nat} {c : Cadence}
    (hseq : curSeq > c.lastSeq) : Rewound curSeq curEpoch c :=
  Or.inl hseq

/-- `Rewound` 的可判定版本，对应 Rust 侧 `invalidate_if_rewound` 的两条判据。 -/
def rewoundB (curSeq curEpoch : Nat) (c : Cadence) : Bool :=
  curSeq > c.lastSeq || curEpoch < c.lastEpoch

theorem rewoundB_iff (curSeq curEpoch : Nat) (c : Cadence) :
    rewoundB curSeq curEpoch c = true ↔ Rewound curSeq curEpoch c := by
  simp [rewoundB, Rewound]

/-- 没回滚的充要条件：序号没前进且 epoch 没变小 —— 只有这时才保持原节拍。 -/
theorem not_rewound_iff (curSeq curEpoch : Nat) (c : Cadence) :
    ¬ Rewound curSeq curEpoch c ↔ curSeq ≤ c.lastSeq ∧ c.lastEpoch ≤ curEpoch := by
  simp [Rewound, Nat.not_lt]

end VxlStory