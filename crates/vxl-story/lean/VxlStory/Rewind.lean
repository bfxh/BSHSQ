/-
  叙事 × 物理的**配对存档点**：把 `Runtime::rewind` / `rewind_to` 的承诺形式化。

  对应 Rust 侧（`crates/vxl-phys-sim-runtime/src/rewind.rs`）：
  - 每次**被接受的**叙事推进，在剧情检查点之外再留一份物理存档点；
  - 回滚时两边一起退，退到「剧情仍停在该节点」的那一帧，而不是只退剧情文本。

  要锚定的三件事（缺一条，玩家就会看到「故事退回去了，世界没退」）：
  - **回滚必然带世界退**（`rewind_syncs_frame`）：成功的回滚之后，世界帧号恰是配对里记的那一帧；
  - **有推进就可退**（`rewind_some_of_nonempty`）：只要账本里有一份配对，回滚就不会落空；
  - **无配对就不动**（`rewind_none_of_empty`）：账本空 ⇒ 回滚返回 `none`，调用方只能原样不动
    —— 这一条正是 Rust 侧 `NoSavePoint` 先查后动的形式对应。
-/
import VxlStory.Story

namespace VxlStory

/-- 一份配对：剧情 epoch ↔ 物理帧号。两者由**同一次**被接受的推进写下。 -/
structure SavePoint where
  /-- 留底时剧情所处的 epoch（与 `Checkpoint.epoch` 同源）。 -/
  epoch : Nat
  /-- 留底时世界的帧号。 -/
  frame : Nat
  deriving Repr, DecidableEq

/-- 回滚账本：`pairs` 与剧情检查点栈**同序同长**；`frame` 是世界当前的帧号。 -/
structure Ledger where
  /-- 配对表（旧 → 新）。 -/
  pairs : List SavePoint
  /-- 世界当前帧号。 -/
  frame : Nat
  deriving Repr

/-- 一次被接受的推进：把（当前剧情 epoch, 当前物理帧）压进账本，再把两边各推一格。 -/
def Ledger.accept (l : Ledger) (epoch : Nat) (frame : Nat) : Ledger :=
  { pairs := l.pairs ++ [⟨epoch, l.frame⟩], frame := frame }

/-- 回滚一格：弹出最后一份配对，世界帧号退回到**那份配对记的帧**。 -/
def Ledger.rewind? (l : Ledger) : Option (Ledger × SavePoint) :=
  match l.pairs.reverse with
  | [] => none
  | p :: rest => some ({ pairs := rest.reverse, frame := p.frame }, p)

/-- **回滚必然带世界退**：成功的回滚之后，世界帧号恰好等于配对里记的那一帧。 -/
theorem rewind_syncs_frame {l l' : Ledger} {p : SavePoint}
    (h : l.rewind? = some (l', p)) : l'.frame = p.frame := by
  unfold Ledger.rewind? at h
  split at h
  · simp at h
  · next _ _ _ =>
    cases h
    rfl

/-- 回滚一次，账本恰好少一份（其余顺序保持）。 -/
theorem rewind_shrinks {l l' : Ledger} {p : SavePoint}
    (h : l.rewind? = some (l', p)) : l'.pairs.length + 1 = l.pairs.length := by
  unfold Ledger.rewind? at h
  generalize hrev : l.pairs.reverse = rev at h
  cases rev with
  | nil => simp at h
  | cons hd rest =>
    simp only [Option.some.injEq, Prod.mk.injEq] at h
    obtain ⟨rfl, -⟩ := h
    have hlen : rest.length + 1 = l.pairs.length := by
      have := congrArg List.length hrev
      simpa using this.symm
    have hrevlen : rest.reverse.length = rest.length := by simp
    rw [hrevlen]
    exact hlen

/-- **有推进就可退**：账本非空 ⇒ `rewind?` 一定给得出结果（不会「剧情退了、物理没档」）。 -/
theorem rewind_some_of_nonempty {l : Ledger} (h : l.pairs ≠ []) :
    ∃ r, l.rewind? = some r := by
  unfold Ledger.rewind?
  cases hrev : l.pairs.reverse with
  | nil =>
    have hp : l.pairs = [] := by
      have := congrArg List.reverse hrev
      simpa using this
    exact absurd hp h
  | cons p rest => exact ⟨_, rfl⟩

/-- **无配对就不动**：账本空 ⇒ 回滚返回 `none`，调用方拿不到任何新状态。 -/
theorem rewind_none_of_empty {l : Ledger} (h : l.pairs = []) : l.rewind? = none := by
  unfold Ledger.rewind?
  simp [h]

/-- 一次被接受的推进之后一定可退：`accept` 之后账本非空。 -/
theorem accept_makes_rewindable (l : Ledger) (epoch : Nat) (frame : Nat) :
    ∃ r, (l.accept epoch frame).rewind? = some r := by
  apply rewind_some_of_nonempty
  unfold Ledger.accept
  exact List.append_ne_nil_of_right_ne_nil _ (List.cons_ne_nil _ _)

/-- 从落盘的历史重建账本（`VXLR` v3 的 `hist` 段）：`pairs` 旧 → 新，`frame` 是当前帧号。 -/
def Ledger.restored (pairs : List SavePoint) (frame : Nat) : Ledger :=
  { pairs, frame }

/-- **带历史读档：只要历史段非空就退得动**（v3）。
    v2 没有这一段，读回来只有 `Ledger.base` 那一份，退一步就空。 -/
theorem restored_rewind_of_nonempty {pairs : List SavePoint} {frame : Nat}
    (h : pairs ≠ []) :
    ∃ r, (Ledger.restored pairs frame).rewind? = some r :=
  rewind_some_of_nonempty (l := Ledger.restored pairs frame) h

/-- 读档后的账本：**只有一份基点**（剧情 epoch, 世界帧）。这是 v2 的形状 ——
    v3 的历史段由 `Ledger.restored` 建模。 -/
def Ledger.base (epoch frame : Nat) : Ledger :=
  { pairs := [⟨epoch, frame⟩], frame := frame }

/-- **读档后能退一步，退的正是读档那一帧**（世界与剧情配对没丢）。 -/
theorem base_rewind_uses_loaded_frame (epoch frame : Nat) :
    ∃ l', (Ledger.base epoch frame).rewind? = some (l', ⟨epoch, frame⟩) := by
  unfold Ledger.base Ledger.rewind?
  simp

/-- 读档后的账本退一步就空了（`pairs` 里只有那一份基点）。 -/
theorem base_rewind_then_empty (epoch frame : Nat) :
    (Ledger.base epoch frame).rewind?.bind (fun r => r.1.rewind?) = none := by
  unfold Ledger.base Ledger.rewind?
  simp

end VxlStory