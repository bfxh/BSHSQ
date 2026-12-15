/-
  存档环的挑档规格：从新到旧，第一个健康的胜出。

  对应 Rust 侧（`crates/vxl-phys-sim-runtime/src/save_ring.rs`）：
  `SaveRing::newest_first` 从新往旧吐槽位，`Runtime::restore_newest_healthy`
  逐个试，第一个通过校验与审计的胜出，全坏就原样返回错误（世界不动）。

  要锚定的三件事 —— 也正好是玩家能感知的三件事：
  - **不跳好档**：胜出的那一格一定健康（`firstHealthy_spec` 的前半）；
  - **只跳坏档**：它前面的每一格都确实坏了，不是“随机挑一个能开的”
    （`firstHealthy_spec` 的后半；两条合起来就是“退到最近的好档”）；
  - **全坏才退无可退**：所有槽都坏时才交出 `none`（`firstHealthy_none` /
    `all_false_none`），而不是随便给一格。

  “健康”在 Rust 侧是三道合流：字节能解、剧情审计为空、**当前节点的世界不变量成立**
  （`SaveIoError::WorldBroken` 也算坏档）。本文件只用 `Bool` 建模合成结果，
  三种否因谁先谁后不影响“最近好档”的结论。
-/

namespace VxlStory

/-- 从新到旧挑第一个健康槽。`slots` 的顺序是“最新在前”。 -/
def firstHealthy : List Bool → Option Nat
  | [] => none
  | b :: rest => if b then some 0 else (firstHealthy rest).map Nat.succ

/-- 第 `n` 格健康，且它前面的每一格都坏了。

“只跳坏档”和“不跳好档”压在同一条定义里：它成立就等于“`n` 是最近的那份好档”。 -/
def HealthyAt : List Bool → Nat → Prop
  | [], _ => False
  | b :: _, 0 => b = true
  | _ :: rest, n + 1 => HealthyAt rest n

/-- 胜出的那一格：健康，且前面全坏。 -/
theorem firstHealthy_spec : ∀ {slots : List Bool} {n : Nat},
    firstHealthy slots = some n → HealthyAt slots n
  | [], _, h => by cases h
  | true :: rest, n, h => by
      have h0 : firstHealthy (true :: rest) = some 0 := by simp [firstHealthy]
      rw [h0] at h
      have hn : n = 0 := (Option.some.inj h).symm
      subst hn
      rfl
  | false :: rest, n, h => by
      have hstep : firstHealthy (false :: rest) = (firstHealthy rest).map Nat.succ := by
        simp [firstHealthy]
      rw [hstep] at h
      cases hr : firstHealthy rest with
      | none => rw [hr] at h; simp at h
      | some m =>
          rw [hr] at h
          have hmn : Nat.succ m = n := by simpa using h
          rw [← hmn]
          exact firstHealthy_spec (slots := rest) (n := m) hr

/-- 全坏才退无可退：交不出胜出格时，每个槽都是坏的。 -/
theorem firstHealthy_none : ∀ {slots : List Bool},
    firstHealthy slots = none → ∀ b ∈ slots, b = false
  | [], _, _, hb => by cases hb
  | true :: rest, h, _, _ => by
      have h0 : firstHealthy (true :: rest) = some 0 := by simp [firstHealthy]
      rw [h0] at h
      exact absurd h (by simp)
  | false :: rest, h, b, hb => by
      have hstep : firstHealthy (false :: rest) = (firstHealthy rest).map Nat.succ := by
        simp [firstHealthy]
      rw [hstep] at h
      have hnone : firstHealthy rest = none := by
        cases hr : firstHealthy rest with
        | none => rfl
        | some k => rw [hr] at h; simp at h
      rcases List.mem_cons.mp hb with hhead | htail
      · exact hhead
      · exact firstHealthy_none hnone b htail

/-- 反过来：全坏就一定交不出胜出格（不会随便给一格）。 -/
theorem all_false_none : ∀ {slots : List Bool},
    (∀ b ∈ slots, b = false) → firstHealthy slots = none
  | [], _ => by simp [firstHealthy]
  | true :: rest, hall => by
      have hmem : true ∈ (true :: rest) := by simp
      have h := hall true hmem
      exact absurd h (by simp)
  | false :: rest, hall => by
      have hstep : firstHealthy (false :: rest) = (firstHealthy rest).map Nat.succ := by
        simp [firstHealthy]
      rw [hstep]
      have hrest : ∀ b ∈ rest, b = false := by
        intro b hb
        exact hall b (by simp [hb])
      have hnone : firstHealthy rest = none := all_false_none hrest
      rw [hnone]
      rfl

end VxlStory