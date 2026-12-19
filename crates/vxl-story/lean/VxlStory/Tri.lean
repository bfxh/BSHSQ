/-
  三值门禁值：与 Rust `vxl_story::Tri` 同构。

  Rust:  `Tri::Open`    ≙ Lean: `Tri.pass`
  Rust:  `Tri::Pending` ≙ Lean: `Tri.pending`
  Rust:  `Tri::Blocked` ≙ Lean: `Tri.deny`

  核心结论 `isOpen_eq_true_iff`：只有 `pass` 会被判为放行。
  这是“未知条件不会悄悄变成放行”的形式化保证。
-/
namespace VxlStory

/-- 三值：阻止 / 待定 / 放行。`pending` 表示条件尚不可判定。 -/
inductive Tri where
  | deny
  | pending
  | pass
deriving DecidableEq, Repr

namespace Tri

/-- Kleene 否定：`pending` 取反仍是 `pending`。 -/
def not : Tri → Tri
  | deny => pass
  | pending => pending
  | pass => deny

/-- Kleene 合取：任一 `deny` 即 `deny`。 -/
def and : Tri → Tri → Tri
  | deny, _ => deny
  | _, deny => deny
  | pass, pass => pass
  | pass, pending => pending
  | pending, pass => pending
  | pending, pending => pending

/-- Kleene 析取：任一 `pass` 即 `pass`。 -/
def or : Tri → Tri → Tri
  | pass, _ => pass
  | _, pass => pass
  | pending, deny => pending
  | deny, pending => pending
  | deny, deny => deny
  | pending, pending => pending

/-- 是否放行：只有 `pass` 为真。 -/
def isOpen : Tri → Bool
  | pass => true
  | _ => false

end Tri

/-- 只有 `pass` 会被判为放行。 -/
theorem isOpen_eq_true_iff (t : Tri) : t.isOpen = true ↔ t = Tri.pass := by
  cases t <;> simp [Tri.isOpen]

/-- `pending` 永不放行。 -/
theorem pending_not_open : Tri.pending.isOpen = false := by
  simp [Tri.isOpen]

/-- 合取为 `pass` 等价于两侧都 `pass`。 -/
theorem and_eq_pass_iff (a b : Tri) : a.and b = Tri.pass ↔ a = Tri.pass ∧ b = Tri.pass := by
  revert b
  cases a <;> intro b <;> cases b <;> simp [Tri.and]

/-- 析取为 `pass` 等价于任一侧 `pass`。 -/
theorem or_eq_pass_iff (a b : Tri) : a.or b = Tri.pass ↔ a = Tri.pass ∨ b = Tri.pass := by
  revert b
  cases a <;> intro b <;> cases b <;> simp [Tri.or]

end VxlStory
