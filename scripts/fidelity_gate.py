#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fidelity-gate：零简化铁律（物理引擎 + 游戏/模拟运行时）。

两级硬判（无基线，存量必须为 0）：
1) 策略锚点：物理宪法、核心、门面与游戏运行时源码必须保留
   `PHYSICS-FIDELITY-RULE: NO-SIMPLIFICATION` 声明，防止规则被静默删除。
2) 代码禁令：引擎面 `.rs` 的代码（掩码掉注释/字符串）不得出现物理简化/绕过
   标识符（如 simplify_physics / skip_physics / approximate_physics /
   physics_off / fake_physics 等）；命中即红。
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gates_common as gc

MARKER = "PHYSICS-FIDELITY-RULE: NO-SIMPLIFICATION"
ANCHORS = [
    "docs/PHYSICS-INVARIANTS.md",
    "crates/vxl-phys-core/src/lib.rs",
    "crates/vxl-phys/src/lib.rs",
    "crates/vxl-phys-sim-runtime/src/lib.rs",
]

BANNED_RE = re.compile(
    r"\b(?:"
    r"simplif(?:y|ied|ication)?_physics|physics_simplif\w*|"
    r"approx(?:imate)?_physics|physics_approx\w*|"
    r"skip_physics|physics_skip\w*|fake_physics|cheat_physics|"
    r"physics_off|no_physics"
    r")\b",
    re.IGNORECASE,
)


def main():
    root = gc.repo_root()
    missing = []
    for rel in ANCHORS:
        p = os.path.join(root, rel)
        if not os.path.exists(p):
            missing.append(rel + "（文件缺失）")
            continue
        with open(p, encoding="utf-8", errors="replace") as f:
            if MARKER not in f.read():
                missing.append(rel)
    hits = []
    for rel in gc.list_rs(root, git_tracked=False):
        with open(os.path.join(root, rel), encoding="utf-8", errors="replace") as f:
            src = gc.mask(f.read())
        for m in BANNED_RE.finditer(src):
            line = src.count("\n", 0, m.start()) + 1
            hits.append((rel, line, m.group(0)))
    if not missing and not hits:
        print(f"✅ fidelity-gate: 零简化铁律锚点齐全，无物理简化/绕过标识符（{len(ANCHORS)} 个锚点）")
        sys.exit(0)
    print("❌ fidelity-gate: 违反零简化铁律（物理引擎与游戏运行时不得简化/绕过物理规则）")
    for rel in missing:
        print(f"   缺策略锚点 `{MARKER}`：{rel}")
    for rel, line, name in hits[:40]:
        print(f"   {rel}:{line}  {name}")
    sys.exit(1)


if __name__ == "__main__":
    main()