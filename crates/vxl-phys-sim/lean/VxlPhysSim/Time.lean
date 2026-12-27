/-
固定步时钟的代数模型。

口径与 Rust 侧一致：`time = tick * dt`，不存“每步累加”的第二个真源。
这里用 `Nat` 的离散 tick/微秒做精确算术；Rust 侧是 f32，误差由运行时的
数值测试负责。
-/
namespace VxlPhysSim

structure Clock where
  tick : Nat
  dt_us : Nat
deriving Repr, DecidableEq

namespace Clock

def time_us (c : Clock) : Nat := c.tick * c.dt_us

def advance (c : Clock) : Clock := { c with tick := c.tick + 1 }

theorem time_advance (c : Clock) :
    (advance c).time_us = c.time_us + c.dt_us := by
  unfold advance time_us
  exact Nat.succ_mul c.tick c.dt_us

theorem tick_lt_advance (c : Clock) : c.tick < (advance c).tick := by
  unfold advance
  exact Nat.lt_succ_self c.tick

end Clock

end VxlPhysSim
