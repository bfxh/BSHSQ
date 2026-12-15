/-
  世界不变量闸的规格（对应 Rust 侧 `crates/vxl-phys-sim-runtime/src/world_gate.rs`）。

  叙事层只看得见 DAG，看不见物理世界；两侧一旦脱钩，就会出现「剧情到终章、
  玩家还在墙外」的跳档。Rust 侧的做法是把「这一拍要求的世界状态」写成谓词，
  在三个位置判：

  - **进节点**：目标节点的条件不成立 ⇒ 拒绝推进（剧情、时钟、世界都不动）；
  - **每一拍**：当前节点的条件被破坏 ⇒ `step_gated` 一帧不推进（不烧时间）；
  - **自愈**：`step_recovering` 退回上一个健康检查点，再继续演。

  这里锚定其中两条最容易被实现写错的：
  - **关着的闸不消耗时间**：`sound = false` 时 `gated` 交不出新帧
    （`gated_closed_stays` / `gated_never_moves_when_closed`）；
  - **自愈只会停在健康的帧上**：只要每次回退都落在检查点（检查点按定义健康），
    燃料耗尽前吐出的任何结果都 `sound = true`（`recover_sound`）；
    燃料为 0 且当前就坏，则交不出结果、原地不动（`recover_zero_broken`）。
-/

namespace VxlStory

/-- 一帧的可观测状态：时钟、当前节点、这一格的世界条件是否成立。 -/
structure Frame where
  /-- 固定步时钟。 -/
  tick : Nat
  /-- 当前剧情节点。 -/
  beat : Nat
  /-- 当前节点的世界不变量是否全部成立。 -/
  sound : Bool
deriving Repr, DecidableEq

/-- 过闸一步：条件成立才推进一帧；不成立则**什么都不发生**。 -/
def gated (w : Frame) : Option Frame :=
  if w.sound then some { w with tick := w.tick + 1 } else none

/-- 闸关着时，这一步交不出任何新帧（不是“推进了但没记时间”）。 -/
theorem gated_closed_stays (w : Frame) (h : w.sound = false) : gated w = none := by
  simp [gated, h]

/-- 闸关着时，不存在“推进后的帧”：时间一格都没走。 -/
theorem gated_never_moves_when_closed (w : Frame) (h : w.sound = false) :
    ∀ out, gated w = some out → False := by
  intro out hmove
  rw [gated_closed_stays w h] at hmove
  cases hmove

/-- 闸开着时，正常推进一帧。 -/
theorem gated_open_advances (w : Frame) (h : w.sound = true) :
    gated w = some { w with tick := w.tick + 1 } := by
  simp [gated, h]

/-- 自愈：坏了就回退一格再试，最多 `fuel` 次；没坏就正常推进一帧。 -/
def recover (stepBack : Frame → Frame) : Nat → Frame → Option Frame
  | 0, w => if w.sound then some { w with tick := w.tick + 1 } else none
  | n + 1, w =>
      if w.sound then some { w with tick := w.tick + 1 }
      else recover stepBack n (stepBack w)

/-- 燃料耗尽且当前就坏：交不出结果（世界与时钟原地不动，不假装演过）。 -/
theorem recover_zero_broken (stepBack : Frame → Frame) (w : Frame)
    (h : w.sound = false) : recover stepBack 0 w = none := by
  simp [recover, h]

/-- 没坏时自愈等价于正常推进一帧。 -/
theorem recover_open_advances (stepBack : Frame → Frame) (n : Nat) (w : Frame)
    (h : w.sound = true) :
    recover stepBack (n + 1) w = some { w with tick := w.tick + 1 } := by
  simp [recover, h]

/-- **自愈结果一定是健康的**：`recover` 只在条件成立时吐出帧，
    所以燃料耗尽前拿到的每一帧都满足世界条件 —— 引擎不会把破损的帧当成演过了。
    这个结论不依赖回退函数挑得好不好（挑坏了只会多退几格，不会吐坏帧）。 -/
theorem recover_sound (stepBack : Frame → Frame) :
    ∀ (fuel : Nat) (w out : Frame), recover stepBack fuel w = some out → out.sound = true := by
  intro fuel
  induction fuel with
  | zero =>
      intro w out h
      by_cases hw : w.sound = true
      · simp [recover, hw] at h
        cases h
        simp
      · have hf : w.sound = false := by simpa using hw
        simp [recover, hf] at h
  | succ n ih =>
      intro w out h
      by_cases hw : w.sound = true
      · simp [recover, hw] at h
        cases h
        simp
      · have hf : w.sound = false := by simpa using hw
        simp [recover, hf] at h
        exact ih (stepBack w) out h

end VxlStory