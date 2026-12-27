/-
  门禁表达式：两层扁平结构（`all` 合取组 + `any` 析取组）。
  与 Rust `vxl_story::guard` 同构。

  核心结论 `guard_eval_pass`：门禁整体为 `pass` 时，
  合取组每一项都必须 `pass`，且析取组要么为空、要么有一组全 `pass`。
  因此不存在“某个子条件未知/为假，但整体仍放行”的路径。

  `any` 为空的语义是“不施加分支约束”（不是“没有分支”），
  这与 Rust `Guard::eval` 的 `if self.any.is_empty()` 分支一致。
-/
import VxlStory.Tri

namespace VxlStory

/-- 原子门禁。 -/
inductive Prim where
  | flag (i : Nat)
  | flagBlocked (i : Nat)
  | done (b : Nat)
  | notDone (b : Nat)
deriving DecidableEq, Repr

/-- 求值观测面：标志位列表 + 已完成节点列表。 -/
structure Facts where
  flags : List Tri
  done : List Nat
deriving Repr

/-- 按下标取三值；越界按 `deny`（缺失数据 = 不放行）。 -/
def nthTri : List Tri → Nat → Tri
  | [], _ => Tri.deny
  | x :: _, 0 => x
  | _ :: xs, n + 1 => nthTri xs n

/-- 标志位。 -/
def Facts.flag (f : Facts) (i : Nat) : Tri := nthTri f.flags i

/-- 节点是否已完成。 -/
def Facts.isDone (f : Facts) (b : Nat) : Bool := decide (b ∈ f.done)

/-- 原子门禁求值。 -/
def Prim.eval (f : Facts) : Prim → Tri
  | flag i => f.flag i
  | flagBlocked i => (f.flag i).not
  | done b => if f.isDone b then Tri.pass else Tri.deny
  | notDone b => if f.isDone b then Tri.deny else Tri.pass

/-- 合取组：空组为 `pass`。 -/
def allTri (f : Facts) : List Prim → Tri
  | [] => Tri.pass
  | p :: ps => (Prim.eval f p).and (allTri f ps)

/-- 析取组：空列表不施加约束（`pass`）；单组直接取该组；
    多组按 Kleene 析取。 -/
def anyTri (f : Facts) : List (List Prim) → Tri
  | [] => Tri.pass
  | [g] => allTri f g
  | g :: gs => (allTri f g).or (anyTri f gs)

/-- 门禁。 -/
structure Guard where
  all : List Prim
  any : List (List Prim)
deriving Repr

/-- 门禁整体求值：析取组 ∧ 合取组。 -/
def Guard.eval (f : Facts) (g : Guard) : Tri :=
  (anyTri f g.any).and (allTri f g.all)

/-- 合取组为 `pass` 时，每个成员都 `pass`。 -/
theorem allTri_pass_mem (f : Facts) (ps : List Prim) :
    allTri f ps = Tri.pass → ∀ p ∈ ps, Prim.eval f p = Tri.pass := by
  induction ps with
  | nil =>
      intro _ p hp
      simp at hp
  | cons x xs ih =>
      intro h p hp
      change (Prim.eval f x).and (allTri f xs) = Tri.pass at h
      rw [and_eq_pass_iff] at h
      rcases h with ⟨hx, hxs⟩
      simp only [List.mem_cons] at hp
      rcases hp with rfl | hmem
      · exact hx
      · exact ih hxs p hmem

/-- 析取组为 `pass` 时，要么没有组，要么存在一组全 `pass`。 -/
theorem anyTri_pass_or_empty (f : Facts) (gs : List (List Prim)) :
    anyTri f gs = Tri.pass → gs = [] ∨ ∃ g ∈ gs, allTri f g = Tri.pass := by
  induction gs with
  | nil =>
      intro _
      exact Or.inl rfl
  | cons x xs ih =>
      cases xs with
      | nil =>
          intro h
          exact Or.inr ⟨x, by simp, by simpa [anyTri] using h⟩
      | cons y ys =>
          intro h
          change (allTri f x).or (anyTri f (y :: ys)) = Tri.pass at h
          rw [or_eq_pass_iff] at h
          rcases h with hx | hrest
          · exact Or.inr ⟨x, by simp, hx⟩
          · rcases ih hrest with hnil | ⟨g, hg, hgg⟩
            · simp at hnil
            · exact Or.inr ⟨g, by simp [hg], hgg⟩

/-- 门禁放行的完整分解：合取组全真，且析取组为空或有一组全真。 -/
theorem guard_eval_pass (f : Facts) (g : Guard) :
    Guard.eval f g = Tri.pass →
      (∀ p ∈ g.all, Prim.eval f p = Tri.pass) ∧
        (g.any = [] ∨ ∃ grp ∈ g.any, allTri f grp = Tri.pass) := by
  intro h
  unfold Guard.eval at h
  rw [and_eq_pass_iff] at h
  rcases h with ⟨hany, hall⟩
  exact ⟨allTri_pass_mem f g.all hall, anyTri_pass_or_empty f g.any hany⟩

end VxlStory
