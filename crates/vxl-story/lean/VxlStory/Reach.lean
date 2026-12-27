/-
  补演可达性：`needs_rollback` 与 `salvage` 背后的那张图关系。

  对应 Rust 侧（`crates/vxl-story/src/load_gate.rs`）：
  - `route`：从某节点沿**声明边**做 BFS，只看结构可达（门禁与前置换由 `advance` 判）；
  - `needs_rollback`：破损是回退型，或补演目标里有一个从 `cur` 走不到 ⇒ 该回滚而不是补演；
  - `salvage`：沿 `route` 给出的边路逐步 `advance`，走不通就原样退回。

  要锚定的四件事：
  - **每一步都在图上走边**（`chain_reach`）：被接受的推进链只能落在可达节点上；
  - **不可达就补不回来**（`unreachable_blocks_chain`）：任何长度的补演都到不了那个目标
    —— 所以 `needs_rollback` 不是保守，是**必要**；
  - **可达才谈得上走**（`reach_take_edge`）：可达且不是原地，就一定存在可行的第一条边，
    补演实现有东西可走（这正是 `route` 该满足的规格）；
  - **闭合**（`reach_trans`）：可达关系可传递，补演可以分段接力。
-/
import VxlStory.Audit

namespace VxlStory

/-- 结构可达：沿**声明边**（忽略门禁与前置）能走到的节点。`route` 必须与它同义。 -/
inductive Reach (story : Story) : Nat → Nat → Prop
  /-- 原地：零步可达。 -/
  | refl (a : Nat) : Reach story a a
  /-- 走一条边，再接着可达。 -/
  | step {a b c : Nat} : (a, b) ∈ story.edges → Reach story b c → Reach story a c

/-- 可达关系自反。 -/
theorem reach_refl (story : Story) (a : Nat) : Reach story a a :=
  Reach.refl a

/-- 可达关系可传递：分段补演可以接力。 -/
theorem reach_trans {story : Story} {b c : Nat} :
    ∀ {a : Nat}, Reach story a b → Reach story b c → Reach story a c
  | _, Reach.refl _, hbc => hbc
  | _, Reach.step hedge rest, hbc => Reach.step hedge (reach_trans rest hbc)

/-- 可达且不是原地 ⇒ 第一条边走得到（`salvage` 的实现有东西可走）。 -/
theorem reach_take_edge {story : Story} {a b : Nat} (h : Reach story a b) (hne : a ≠ b) :
    ∃ c, (a, c) ∈ story.edges ∧ Reach story c b := by
  cases h with
  | refl _ => exact absurd rfl hne
  | step hedge rest => exact ⟨_, hedge, rest⟩

/-- **每一步都在图上走边**：被接受的推进链只能落在可达节点上。 -/
theorem chain_reach {story : Story} {s t : State} (h : AcceptedChain story s t) :
    Reach story s.cur t.cur := by
  induction h with
  | refl s => exact Reach.refl s.cur
  | tail hstep _ ih =>
      rcases hstep with ⟨hedge, _, hEq⟩
      subst hEq
      exact Reach.step hedge ih

/-- **不可达就补不回来**：任何长度的被接受推进链都停不到那个目标上。 -/
theorem unreachable_blocks_chain {story : Story} {a b : Nat} (h : ¬ Reach story a b) :
    ∀ {s t : State}, s.cur = a → AcceptedChain story s t → t.cur ≠ b := by
  intro s t hstart hchain hcur
  subst hstart
  have hr : Reach story s.cur t.cur := chain_reach hchain
  rw [hcur] at hr
  exact h hr

/-- `needs_rollback` 的可达性那一半：目标为空，或有目标从当前节点走不到。 -/
def NeedsRollbackReach (story : Story) (cur : Nat) (goals : List Nat) : Prop :=
  goals = [] ∨ ∃ g ∈ goals, ¬ Reach story cur g

/-- **被判“要回滚”时补演一定补不全**：目标里总有一个，任何被接受链都到不了。 -/
theorem needs_rollback_rules_out_salvage {story : Story} {s : State} {goals : List Nat}
    (h : NeedsRollbackReach story s.cur goals) (hne : goals ≠ []) :
    ∃ g ∈ goals, ∀ {t : State}, AcceptedChain story s t → t.cur ≠ g := by
  rcases h with hEmpty | ⟨g, hmem, hno⟩
  · exact absurd hEmpty hne
  · exact ⟨g, hmem, fun {t} hch => unreachable_blocks_chain hno (s := s) rfl hch⟩

end VxlStory