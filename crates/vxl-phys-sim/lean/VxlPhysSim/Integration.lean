/-
固定步半隐式欧拉的精确模型。

Rust 侧每个子步做：
  v' = v + dt * g
  p' = p + dt * v'
这里用 `Rat` 表达同一递推，证明“同样输入给同样输出”，并把一步的
速度/位置更新拆成可复用的引理。
-/
namespace VxlPhysSim

structure Vec3 where
  x : Rat
  y : Rat
  z : Rat
deriving Repr, DecidableEq

namespace Vec3

def add (a b : Vec3) : Vec3 :=
  { x := a.x + b.x, y := a.y + b.y, z := a.z + b.z }

def scale (a : Vec3) (s : Rat) : Vec3 :=
  { x := a.x * s, y := a.y * s, z := a.z * s }

end Vec3

structure State3 where
  pos : Vec3
  vel : Vec3
deriving Repr, DecidableEq

def step (g : Vec3) (dt : Rat) (s : State3) : State3 :=
  let v' := Vec3.add s.vel (Vec3.scale g dt)
  { vel := v', pos := Vec3.add s.pos (Vec3.scale v' dt) }

theorem step_vel (g : Vec3) (dt : Rat) (s : State3) :
    (step g dt s).vel = Vec3.add s.vel (Vec3.scale g dt) := rfl

theorem step_pos (g : Vec3) (dt : Rat) (s : State3) :
    (step g dt s).pos =
      Vec3.add s.pos (Vec3.scale (Vec3.add s.vel (Vec3.scale g dt)) dt) := rfl

theorem step_deterministic (g : Vec3) (dt : Rat) :
    ∀ s : State3, step g dt s = step g dt s := by
  intro _s
  rfl

end VxlPhysSim
