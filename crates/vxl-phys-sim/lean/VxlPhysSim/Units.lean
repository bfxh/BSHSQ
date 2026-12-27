/-
单位桥：毫米 <-> 微米。

场景模型若来自整数毫米的宿主，运行时映射到 BSHSQ 的米制 f32；这里先证明
整数微米下的往返恒等，浮点舍入误差不在本模型内。
-/
namespace VxlPhysSim

def mmToUm (mm : Nat) : Nat := mm * 1000

def umToMm (um : Nat) : Nat := um / 1000

theorem umToMm_mmToUm (mm : Nat) : umToMm (mmToUm mm) = mm := by
  unfold umToMm mmToUm
  exact Nat.mul_div_left mm (by decide : 0 < 1000)

end VxlPhysSim
