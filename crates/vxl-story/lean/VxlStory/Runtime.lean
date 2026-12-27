/-
  运行时闸与自动留底：把 `Runtime::step_gated` 与 `StoryRunner::advance` 的自动检查点
  建模成两个关系，并证明它们对审计的承诺。

  对应 Rust 侧：
  - `vxl_phys_sim_runtime::Runtime::step_gated`（叙事破损时一帧都不推进）；
  - `vxl_story::StoryRunner::advance` 成功前自动存一份检查点 —— 试错机制的底座。

  要锚定的三条：
  - **闸保持审计**：过了闸的 tick 不会把世界弄脏（`gated_keeps_breaks`）；
  - **破损即停**：审计破损后，闸只能原地不动（`gated_from_damaged_stays`），
    而且任意长链都停在原地（`gated_chain_from_damaged_stays`）；
  - **留底皆健康**：自动压栈的每一份检查点都满足审计（`checkpointed_sound`），
    所以“回滚到任何一份都安全”不是口头承诺。
-/
import VxlStory.Audit

namespace VxlStory

/-- 一个 tick：审计通过就推进，破损就原地不动。这是 `step_gated` 的全部语义。 -/
inductive GatedStep (story : Story) : State → State → Prop
  /-- 审计破损：世界冻结，状态不变。 -/
  | halted {s : State} (hbad : ¬ Breaks story s) : GatedStep story s s
  /-- 审计通过：照常推进一格。 -/
  | stepped {s t : State} {to : Nat} (hb : Breaks story s) (h : Accepted story s to t) :
      GatedStep story s t

/-- 闸保持审计：过了闸的 tick 之后仍然审计通过。 -/
theorem gated_keeps_breaks {story : Story} {s t : State}
    (hb : Breaks story s) (h : GatedStep story s t) : Breaks story t := by
  cases h with
  | halted _ => exact hb
  | stepped _ hac => exact accepted_keeps_breaks hb hac

/-- **破损即停**：审计破损的状态，闸只能把它原样留在原地。 -/
theorem gated_from_damaged_stays {story : Story} {s t : State}
    (hbad : ¬ Breaks story s) (h : GatedStep story s t) : t = s := by
  cases h with
  | halted _ => rfl
  | stepped hb _ => exact absurd hb hbad

/-- 有穷的闸序列（游戏循环：每帧一次 `step_gated`）。 -/
inductive GatedChain (story : Story) : State → State → Prop
  | refl (s : State) : GatedChain story s s
  | tail {s t u : State} : GatedStep story s t → GatedChain story t u → GatedChain story s u

/-- **破损之后任意长链都停在原地**：歪档连一帧都跑不起来，不是只停一帧。 -/
theorem gated_chain_from_damaged_stays {story : Story} :
    ∀ {s t : State}, ¬ Breaks story s → GatedChain story s t → t = s
  | _, _, hbad, .refl _ => rfl
  | _, _, hbad, .tail hstep rest => by
      have hEq : _ = _ := gated_from_damaged_stays hbad hstep
      subst hEq
      exact gated_chain_from_damaged_stays hbad rest

/-- 检查点栈：`nil` 要求当前状态审计通过；`push` 在每次被接受的推进前压入旧状态。
    这就是 `advance` 里自动留底的关系版。 -/
inductive Checkpointed (story : Story) : State → List State → Prop
  /-- 空栈：当前状态必须审计通过。 -/
  | nil (s : State) (hb : Breaks story s) : Checkpointed story s []
  /-- 推进一格：旧状态入栈，新状态成为当前。 -/
  | push {s t : State} {to : Nat} {cps : List State}
      (hb : Breaks story s) (h : Accepted story s to t)
      (rest : Checkpointed story t cps) : Checkpointed story t (s :: cps)

/-- **留底皆健康**：自动压栈的每一份检查点都满足审计，且当前状态也满足。
    ⇒ 回滚到栈里任何一份都不会把世界送回脏状态。 -/
theorem checkpointed_sound {story : Story} {s : State} {cps : List State}
    (h : Checkpointed story s cps) :
    Breaks story s ∧ ∀ cp ∈ cps, Breaks story cp := by
  induction h with
  | nil _ hb => exact ⟨hb, by intro cp hcp; cases hcp⟩
  | push hb _ _ ih =>
      refine ⟨ih.1, ?_⟩
      intro cp hcp
      simp [List.mem_cons] at hcp
      rcases hcp with rfl | hin
      · exact hb
      · exact ih.2 cp hin

/-- 回滚：把栈顶放回当前。`Restore cp s cp` 就是“用快照替换当前状态”。 -/
def Restore (cp _s : State) : State := cp

/-- **回滚保住审计**：只要栈里那份是健康的，回滚之后依然健康
    （与 `checkpointed_sound` 合起来，就是“任意深度回退都安全”）。 -/
theorem restore_keeps_breaks {story : Story} {cp s : State}
    (hb : Breaks story cp) : Breaks story (Restore cp s) := by
  simpa [Restore] using hb

end VxlStory
