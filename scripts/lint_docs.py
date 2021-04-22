#!/usr/bin/env python3
"""Lint Windward Deck public documentation for policy compliance."""

from pathlib import Path
import sys


FORBIDDEN_PHRASES = [
    "\u2014",  # em dash
    "\u2013",  # en dash used as prose dash
]


def check_file(path: Path) -> list[str]:
    issues: list[str] = []
    text = path.read_text(encoding="utf-8")
    for lineno, line in enumerate(text.splitlines(), start=1):
        if "\u2014" in line:
            issues.append(f"{path}:{lineno}: contains forbidden em dash (U+2014)")
        # Disallow double-hyphen prose dashes outside code fences, CLI flags, YAML frontmatter, or ASCII tables
        stripped = line.strip()
        if " -- " in line and not stripped.startswith("|") and "`" not in line:
            issues.append(f"{path}:{lineno}: contains double-hyphen prose dash ' -- '")
    return issues


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    targets = []
    readme = root / "README.md"
    if readme.exists():
        targets.append(readme)
    docs_dir = root / "docs"
    if docs_dir.exists():
        targets.extend(sorted(docs_dir.rglob("*.md")))

    all_issues: list[str] = []
    for path in targets:
        all_issues.extend(check_file(path))

    if all_issues:
        for issue in all_issues:
            print(issue, file=sys.stderr)
        return 1
    print(f"lint_docs: passed ({len(targets)} markdown files checked)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
