#!/usr/bin/env python3
"""
CI Gate 4: Documentation & Relative Media Link Auditor.
Checks every local relative file/image/PDF link across top-level Markdown docs.
"""

import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
MD_FILES = ["README.md", "README.tr.md", "CONTRIBUTING.md", "ROADMAP.md"]

LINK_PATTERNS = [
    re.compile(r'(?:src|href)="([^"]+)"'),
    re.compile(r'!?\[[^\]]*\]\(([^)#]+)(?:#[^)]*)?\)'),
]

total_checked = 0
errors = []

for rel_md in MD_FILES:
    md_path = ROOT / rel_md
    if not md_path.exists():
        errors.append(f"Missing expected documentation file: {rel_md}")
        continue
    text = md_path.read_text(encoding="utf-8")
    refs = set()
    for pat in LINK_PATTERNS:
        for m in pat.findall(text):
            target = m.strip()
            if not target or target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            refs.add(target)
    missing = [r for r in sorted(refs) if not (md_path.parent / r).exists()]
    total_checked += len(refs)
    if missing:
        for m in missing:
            errors.append(f"{rel_md}: broken relative link -> {m}")
    else:
        print(f"  [PASS] {rel_md}: {len(refs)} relative links verified")

if errors:
    for err in errors:
        print(f"  [FAIL] {err}", file=sys.stderr)
    sys.exit(1)

print(f"\nDocumentation link audit PASSED ({total_checked} links across {len(MD_FILES)} files).")
