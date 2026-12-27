/-
  审计与读档门：`Breaks` 把「起点已完成 / 当前节点已完成 / 闭包成立」合成一条。

  对应 Rust 侧 `vxl_story::audit::{audit, Break}` 与 `vxl_story::load`，
  要锚定的是读档门的两条承诺：
  - **过了门就不会跑脏**：审计通过的档，任何被接受的推进之后仍然审计通过
    （`accepted_keeps_breaks`，以及任意长度的 `chain_keeps_breaks`）；
  - **进度守卫不会误判**：每次被接受的推进都把目标写进已完成集合
    （`accepted_cur_done`），所以“done 计数不涨就收手”不会丢掉有效补演。
-/
import VxlStory.Story
import VxlStory.Repair

namespace VxlStory

/-- 审计通过：起点已完成、当前节点已完成、且闭包成立。 -/
def Breaks (story : Story) (s : State) : Prop :=
  story.root ∈ s.done ∧ s.cur ∈ s.done ∧ Closed story s

/-- 审计与补演判定面等价：闭包 ⇔ 每个已完成节点的前置都 `allDone`。 -/
theorem closed_iff_all_done {story : Story} {s : State} :
    Closed story s ↔ ∀ id ∈ s.done, allDone s (story.reqOf id) = true := by
  constructor
  · intro hc id hid
    exact (allDone_iff s (story.reqOf id)).mpr (hc id hid)
  · intro h id hid r hr
    exact (allDone_iff s (story.reqOf id)).mp (h id hid) r hr

/-- 推进后当前节点一定在已完成集合里（不会制造“当前节点没记账”）。 -/
theorem accepted_cur_done {story : Story} {s : State} {to : Nat} {s' : State}
    (h : Accepted story s to s') : s'.cur ∈ s'.done := by
  rcases h with ⟨_, _, hEq⟩
  subst hEq
  simp [State.advance]

/-- **读档门的核心承诺**：审计通过的档，推进之后仍然审计通过。 -/
theorem accepted_keeps_breaks {story : Story} {s : State} {to : Nat} {s' : State}
    (hb : Breaks story s) (h : Accepted story s to s') : Breaks story s' := by
  rcases hb with ⟨hRoot, _, hClosed⟩
  exact
    ⟨accepted_monotone (story := story) (to := to) h story.root hRoot,
      accepted_cur_done (story := story) (to := to) h,
      accepted_preserves_closed hClosed h⟩

/-- 有穷推进链。 -/
inductive AcceptedChain (story : Story) : State → State → Prop
  | refl (s : State) : AcceptedChain story s s
  | tail {s t u : State} {to : Nat} :
      Accepted story s to t → AcceptedChain story t u → AcceptedChain story s u

/-- 任意长度的推进链都保持审计通过：读档放行之后连跑多帧也不会变脏。 -/
theorem chain_keeps_breaks {story : Story} {s t : State}
    (h : AcceptedChain story s t) : Breaks story s → Breaks story t := by
  induction h with
  | refl _ => exact id
  | tail hstep _ ih => exact fun hb => ih (accepted_keeps_breaks hb hstep)

/-- 起点无前置时，初始状态审计通过（`load` 从零开局的那条路）。 -/
theorem initial_breaks {story : Story} (hRoot : story.reqOf story.root = []) :
    Breaks story (story.initial) := by
  refine ⟨?_, ?_, initial_closed hRoot⟩
  · simp [Story.initial]
  · simp [Story.initial]

end VxlStory
