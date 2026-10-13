#!/usr/bin/env python3
"""Assemble docs/robot/index.html from the template + robot .puml sources + test output.

Mirrors `build_site_3d.py`: single source of truth is `diagrams/robot/*.puml` +
`requirements.md` + `tests/robot/output.txt`; the page is regenerated from those
files so it cannot drift from code / diagrams / metrics.

Usage:
    python scripts/build_site_robot.py
"""

from __future__ import annotations

import html
import re
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
TEMPLATE = PROJECT_ROOT / "docs" / "robot" / "site.template.html"
OUTPUT = PROJECT_ROOT / "docs" / "robot" / "index.html"
DIAGRAMS = PROJECT_ROOT / "diagrams" / "robot"
TEST_OUT = PROJECT_ROOT / "tests" / "robot" / "output.txt"

# placeholder -> source file
DIAGRAM_MAP = {
    "{{PUML_01_ARCHITECTURE}}": "01_architecture.puml",
    "{{PUML_02_EXECUTION_FLOW}}": "02_execution_flow.puml",
    "{{PUML_03_LUA_PIPELINE}}": "03_lua_pipeline.puml",
    "{{PUML_04_EVENTS}}": "04_events.puml",
}


def main() -> int:
    template = TEMPLATE.read_text(encoding="utf-8")

    for placeholder, fname in DIAGRAM_MAP.items():
        src = (DIAGRAMS / fname).read_text(encoding="utf-8").rstrip("\n")
        if placeholder not in template:
            print(f"[warn] placeholder not found in template: {placeholder}")
        template = template.replace(placeholder, html.escape(src))

    test_out = TEST_OUT.read_text(encoding="utf-8").rstrip("\n")
    template = template.replace("{{TEST_OUTPUT}}", html.escape(test_out))

    OUTPUT.write_text(template, encoding="utf-8")
    print(f"[done] wrote {OUTPUT} ({OUTPUT.stat().st_size} bytes)")
    leftover = re.findall(r"\{\{[A-Z0-9_]+\}\}", template)
    if leftover:
        print(f"[warn] unresolved placeholders: {sorted(set(leftover))}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())