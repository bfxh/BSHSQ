/-
  运行中自愈：破损时沿回滚退到「审计全绿」的检查点，再推进这一帧。

  对应 Rust 侧 `Runtime::step_recovering`（`crates/vxl-phys-sim-runtime/src/lib.rs`）：
  `step_gated` 是「破了就冻住」，自愈是「破了先退到还能演的地方」——
  一次账本错位不该把玩家永久卡在墙里，但**假装修好**比卡住更坏。

  要锚定的三件事：
  - **退出来的必然健康**（`heal_healthy`）：自愈交出的状态一定审计通过；
  - **只能落到检查点上**（`rolls_healthy`）：回滚不是凭空造状态，落点必须已审计通过；
  - **没得退就一格都退不了**（`heal_stuck_without_roll`）：退回不了时只能原样冻结。
-/
import VxlStory.Audit

namespace VxlStory

/-- 回退一步：`cp` 是检查点栈里的那一份。结构上就不允许“退到没审计过的状态”。 -/
inductive Rolls (story : Story) : State → State → Prop
  /-- 落到一份检查点，它本身审计通过。 -/
  | step {s cp : State} (hb : Breaks story cp) : Rolls story s cp

/-- 有穷自愈：`fuel` 步之内退到审计通过为止；`fuel` 用完仍破损就没有结果。 -/
inductive Heal (story : Story) : Nat → State → State → Prop
  /-- 已经健康：原地不动（对应 Rust 侧 `while damaged > 0` 一次都不进）。 -/
  | done {s : State} (hb : Breaks story s) : Heal story 0 s s
  /-- 破损就退一格，再从那一格继续。 -/
  | roll {n : Nat} {s cp t : State}
      (hbad : ¬ Breaks story s) (hr : Rolls story s cp)
      (rest : Heal story n cp t) : Heal story (n + 1) s t

/-- 回滚的落点必然审计通过 —— “退到任何一份检查点都安全”的最小形式。 -/
theorem rolls_healthy {story : Story} {s cp : State} (h : Rolls story s cp) :
    Breaks story cp := by
  cases h with
  | step hb => exact hb

/-- **自愈交出的状态必然审计通过**：不会出现“退着退着退出一份歪档”。 -/
theorem heal_healthy {story : Story} {n : Nat} {s t : State} (h : Heal story n s t) :
    Breaks story t := by
  induction h with
  | done hb => exact hb
  | roll _ _ _ ih => exact ih

/-- **没得退就退不了**：破损、且栈里没有任何可落点 ⇒ 自愈只能原地不动。
    这一条正是 Rust 侧 `rewind()?` 报错、世界一帧不动（不假装修好）的形式对应。 -/
theorem heal_stuck_without_roll {story : Story} {n : Nat} {s t : State}
    (hno : ¬ ∃ cp, Rolls story s cp) (h : Heal story n s t) : t = s := by
  cases h with
  | done _ => rfl
  | roll _ hr _ => exact absurd ⟨_, hr⟩ hno

end VxlStory