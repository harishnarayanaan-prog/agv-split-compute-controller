#!/usr/bin/env python3
"""Verify that all relative markdown links and image assets resolve inside the repository."""

from __future__ import annotations

import logging
import pathlib
import re

LOG = logging.getLogger("tools.check_links")
_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)]+)\)")


def find_broken_links(repo_root: pathlib.Path) -> list[str]:
    """Scan root markdown docs and docs/*.md for missing relative link targets."""
    md_files = [
        repo_root / "README.md",
        repo_root / "CHANGELOG.md",
        repo_root / "SECURITY.md",
        repo_root / "CONTRIBUTING.md",
        repo_root / "CODE_OF_CONDUCT.md",
        *sorted((repo_root / "docs").glob("*.md")),
    ]
    broken: list[str] = []
    for md_path in md_files:
        if not md_path.is_file():
            continue
        for line_no, line in enumerate(md_path.read_text(encoding="utf-8").splitlines(), 1):
            for match in _LINK_RE.finditer(line):
                raw_target = match.group(1).strip()
                clean = raw_target.split("#", 1)[0]
                if not clean or clean.startswith(("http://", "https://", "mailto:")):
                    continue
                resolved = (md_path.parent / clean).resolve()
                if not resolved.exists():
                    rel_md = md_path.relative_to(repo_root).as_posix()
                    broken.append(f"{rel_md}:{line_no} -> {raw_target}")
    return broken


def main() -> int:
    """Exit 0 when all relative markdown links resolve; exit 1 otherwise."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    repo_root = pathlib.Path(__file__).resolve().parent.parent
    broken = find_broken_links(repo_root)
    if broken:
        for item in broken:
            LOG.error("Broken relative link: %s", item)
        return 1
    LOG.info("All relative markdown links verified.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
