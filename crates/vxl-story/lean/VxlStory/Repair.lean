/-
  补演判定：`allDone` 是“目标前置是否全部完成”的可判定版本。
  对应 Rust `vxl_story::state::StoryState::first_missing` 与 `repair::plan` 的判定面。
-/
import VxlStory.Story

namespace VxlStory

/-- 前置列表是否全部已完成。 -/
def allDone (s : State) : List Nat → Bool
  | [] => true
  | r :: rs => decide (r ∈ s.done) && allDone s rs

/-- `allDone = true` 等价于“每个前置都已完成”。 -/
theorem allDone_iff (s : State) (rs : List Nat) :
    allDone s rs = true ↔ ∀ r ∈ rs, r ∈ s.done := by
  induction rs with
  | nil => simp [allDone]
  | cons x xs ih =>
      simp [allDone, ih, List.mem_cons, Bool.and_eq_true]

/-- 前置全部完成时，沿声明边推进就满足 `Accepted` 的前置条件。 -/
theorem repair_enables {story : Story} {s : State} {to : Nat}
    (h : allDone s (story.reqOf to) = true) :
    ∀ r ∈ story.reqOf to, r ∈ s.done :=
  (allDone_iff s (story.reqOf to)).mp h

/-- 反向：前置全满足时 `allDone` 必为真（补演判定没有假阴性）。 -/
theorem repair_detects {story : Story} {s : State} {to : Nat}
    (h : ∀ r ∈ story.reqOf to, r ∈ s.done) : allDone s (story.reqOf to) = true :=
  (allDone_iff s (story.reqOf to)).mpr h

end VxlStory
