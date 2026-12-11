#!/usr/bin/env python3
"""The commit a picture is made from, for its footer: the short hash of HEAD, with "-dirty" when
the working tree has any change git sees (tracked or untracked; ignored files such as out/ do not
count). A footer never names a commit the files were not made from. Standard library only.

  stamp.py [REPO]        prints the stamp (default: this checkout); exit 1 if no git can read it

From WSL a checkout on a Windows drive may be a worktree whose .git file names a Windows path;
then git.exe is tried, with the Windows form of the path.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]


def _gits(repo: Path) -> list[tuple[str, str]]:
    out = [("git", str(repo))]
    if shutil.which("git.exe") and shutil.which("wslpath"):
        win = subprocess.run(["wslpath", "-w", str(repo)], capture_output=True, text=True)
        if win.returncode == 0:
            out.append(("git.exe", win.stdout.strip()))
    return out


def source_stamp(repo: Path = REPO) -> str:
    for git, path in _gits(repo):
        head = subprocess.run([git, "-C", path, "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
        if head.returncode != 0:
            continue
        status = subprocess.run([git, "-C", path, "status", "--porcelain"], capture_output=True, text=True)
        if status.returncode != 0:
            continue
        return head.stdout.strip() + ("-dirty" if status.stdout.strip() else "")
    raise RuntimeError(f"stamp.py: no git can read {repo}")


def main(argv: list[str]) -> int:
    try:
        print(source_stamp(Path(argv[0]) if argv else REPO))
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
