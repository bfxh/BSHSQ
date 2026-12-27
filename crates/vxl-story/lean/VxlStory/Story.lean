/-
  故事图与状态机：`Accepted` 是唯一允许的推进关系。

  证明的核心不变量：
  - `accepted_no_skip`   ：进入某节点后，它的全部前置都已在新状态里；
  - `accepted_preserves_closed`：闭包在推进后保持；
  - `accepted_monotone`  ：已完成集合只增不减；
  - `accepted_epoch`     ：epoch 严格 +1（可检测重放/陈旧输入）；
  - `accepted_deterministic`：同一输入只有唯一后继状态；
  - `terminal_no_step`   ：终态没有出边就没有任何推进。

  对应 Rust 侧：`StoryState::advance` 与 `StoryRunner::advance`。
-/
import VxlStory.Tri

namespace VxlStory

/-- 叙事节点。`req` 是必需前置的 id 列表。 -/
structure Beat where
  id : Nat
  req : List Nat
  terminal : Bool
deriving DecidableEq, Repr

/-- 故事图：节点、声明边 `(from, to)`、起点 id。 -/
structure Story where
  beats : List Beat
  edges : List (Nat × Nat)
  root : Nat
deriving Repr

/-- 某节点的必需前置；未知节点按空处理。 -/
def Story.reqOf (story : Story) (id : Nat) : List Nat :=
  match story.beats.find? (fun b => b.id == id) with
  | some b => b.req
  | none => []

/-- 状态：当前节点、已完成集合、单调 epoch。 -/
structure State where
  cur : Nat
  done : List Nat
  epoch : Nat
deriving DecidableEq, Repr

/-- 初始状态：站在起点，只有起点已完成。 -/
def Story.initial (story : Story) : State :=
  { cur := story.root, done := [story.root], epoch := 0 }

/-- 一步推进后的状态。 -/
def State.advance (s : State) (to : Nat) : State :=
  { cur := to, done := to :: s.done, epoch := s.epoch + 1 }

/-- 闭包：已完成集合里每个节点，其全部前置也已完成。 -/
def Closed (story : Story) (s : State) : Prop :=
  ∀ id ∈ s.done, ∀ r ∈ story.reqOf id, r ∈ s.done

/-- 唯一允许的推进关系：边存在、前置满足、结果是 `advance`。 -/
inductive Accepted (story : Story) : State → Nat → State → Prop
  | mk {s to s'} :
      (s.cur, to) ∈ story.edges →
      (∀ r ∈ story.reqOf to, r ∈ s.done) →
      s' = s.advance to →
      Accepted story s to s'

/-- 被接受的推进保证了目标的前置在**推进前**已满足。 -/
theorem accepted_requires {story : Story} {s : State} {to : Nat} {s' : State}
    (h : Accepted story s to s') : ∀ r ∈ story.reqOf to, r ∈ s.done := by
  rcases h with ⟨_, hReq, _⟩
  exact hReq

/-- 已完成集合只增不减。 -/
theorem accepted_monotone {story : Story} {s : State} {to : Nat} {s' : State}
    (h : Accepted story s to s') : ∀ x ∈ s.done, x ∈ s'.done := by
  rcases h with ⟨_, _, hEq⟩
  subst hEq
  intro x hx
  exact List.mem_cons_of_mem to hx

/-- **不跳步**：推进后，目标的前置全部在新状态里。 -/
theorem accepted_no_skip {story : Story} {s : State} {to : Nat} {s' : State}
    (h : Accepted story s to s') : ∀ r ∈ story.reqOf to, r ∈ s'.done := by
  rcases h with ⟨_, hReq, hEq⟩
  subst hEq
  intro r hr
  exact List.mem_cons_of_mem to (hReq r hr)

/-- 闭包在推进后保持。 -/
theorem accepted_preserves_closed {story : Story} {s : State} {to : Nat} {s' : State}
    (hc : Closed story s) (h : Accepted story s to s') : Closed story s' := by
  rcases h with ⟨_, hReq, hEq⟩
  subst hEq
  intro id hid r hr
  simp [State.advance, List.mem_cons] at hid
  rcases hid with hidEq | hidOld
  · rw [hidEq] at hr
    exact List.mem_cons_of_mem to (hReq r hr)
  · exact List.mem_cons_of_mem to (hc id hidOld r hr)

/-- 起点无前置时，初始状态是闭的。 -/
theorem initial_closed {story : Story} (hRoot : story.reqOf story.root = []) :
    Closed story (story.initial) := by
  intro id hid r hr
  simp [Story.initial, List.mem_cons] at hid
  rw [hid, hRoot] at hr
  cases hr

/-- 同一输入只有唯一后继状态。 -/
theorem accepted_deterministic {story : Story} {s : State} {to : Nat} {s1 s2 : State}
    (h1 : Accepted story s to s1) (h2 : Accepted story s to s2) : s1 = s2 := by
  rcases h1 with ⟨_, _, hEq1⟩
  rcases h2 with ⟨_, _, hEq2⟩
  rw [hEq1, hEq2]

/-- epoch 严格递增一格；回放里可据此检测重放。 -/
theorem accepted_epoch {story : Story} {s : State} {to : Nat} {s' : State}
    (h : Accepted story s to s') : s'.epoch = s.epoch + 1 := by
  rcases h with ⟨_, _, hEq⟩
  subst hEq
  rfl

/-- 终态没有出边 ⇒ 不存在任何推进。 -/
theorem terminal_no_step {story : Story} {s : State}
    (hNo : ∀ x, (s.cur, x) ∉ story.edges) : ∀ to s', ¬ Accepted story s to s' := by
  intro to s' h
  rcases h with ⟨hEdge, _, _⟩
  exact hNo to hEdge

end VxlStory
