#!/usr/bin/env python3
"""The commit a picture is made from, for its footer: the short hash of HEAD, with "-dirty" when
the working tree has any change git sees (tracked or untracked; ignored files such as out/ do not
count). A footer never names a commit the files were not made from. Standard library only.

  stamp.py [REPO]        prints the stamp (default: this checkout); exit 1 if no git can read it
  stamp.py --render-set DIR STAMP   before a render into DIR: see render_set
  stamp.py --composed-from [--review] FILE...   the stamps a clip or poster was composed with

The pictures and the footer can come from different runs: make_3d.sh renders the 3D frames, and
compose.py may draw the footer later (--skip-render, or a compose-only rerun). So the render step
records its stamp next to the frames (rendered_at.txt, see render_set), and compose.py takes the
footer's commit from footer_commit: the stamp when the frames' stamp is the same, and otherwise a
refusal, or, for review frames only (--review), both commits on the footer.

From WSL a checkout on a Windows drive may be a worktree whose .git file names a Windows path;
then git.exe is tried, with the Windows form of the path.
"""

from __future__ import annotations

import json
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


RENDERED_AT = "rendered_at.txt"


MIXED = ", 3D rendered at "  # in a review footer: "<composed>, 3D rendered at <rendered>"


class StaleFrames(RuntimeError):
    """The frames were rendered at another commit than the one composing them, or at an unknown one."""


def read_rendered(frames: Path) -> str | None:
    f = Path(frames) / RENDERED_AT
    if not f.exists():
        return None
    return f.read_text(encoding="utf-8").strip() or None


def render_set(frames: Path, stamp: str) -> bool:
    """Before a render into `frames`. Keeps the frames already there only if that set was rendered
    at this same clean stamp (the render then resumes it); otherwise (another or an unrecorded
    commit, or a dirty tree, whose changes a stamp does not pin down) removes them, so one set never
    mixes commits. Then records `stamp` as the set's commit. Returns whether the old frames were kept."""
    frames = Path(frames)
    keep = read_rendered(frames) == stamp and not stamp.endswith("-dirty")
    if not keep and frames.exists():
        shutil.rmtree(frames)
    frames.mkdir(parents=True, exist_ok=True)
    (frames / RENDERED_AT).write_text(stamp + "\n", encoding="utf-8")
    return keep


def footer_commit(rendered: str | None, composed: str, review: bool = False) -> str:
    """The commit a footer names. Equal stamps: that commit. Otherwise StaleFrames, unless the
    pictures are for review only, where the footer names both, so no file carries a single commit
    its pixels did not come from."""
    if rendered == composed:
        return composed
    if not review:
        raise StaleFrames(f"frames rendered at {rendered or 'an unrecorded commit'}, composing at {composed}: "
                          "render them again (make_3d.sh without --skip-render), or pass --review for review frames")
    return f"{composed}{MIXED}{rendered or 'unrecorded'}"


def composed_from(files: list[Path], review: bool = False) -> dict[str, dict | None]:
    """For files built from composed pictures (overview_3d.sh: the 2x clips and the poster): each
    one's <name>.stamp.json from compose.py. StaleFrames if one has none, or was rendered at another
    commit than it was composed at, unless review."""
    out: dict[str, dict | None] = {}
    for f in files:
        side = Path(f).with_suffix(".stamp.json")
        d = json.loads(side.read_text(encoding="utf-8")) if side.exists() else None
        out[str(f)] = d
        if review:
            continue
        if d is None:
            raise StaleFrames(f"{f}: no {side.name}; compose it again with make_3d.sh")
        if d.get("review") or d.get("rendered_at") != d.get("composed_at"):
            raise StaleFrames(f"{f}: rendered at {d.get('rendered_at')}, composed at {d.get('composed_at')}")
    return out


def main(argv: list[str]) -> int:
    if argv[:1] == ["--composed-from"]:  # stamp.py --composed-from [--review] FILE... (overview_3d.sh)
        review = "--review" in argv
        files = [Path(x) for x in argv[1:] if x != "--review"]
        try:
            print(json.dumps(composed_from(files, review), indent=1))
        except StaleFrames as e:
            print(f"stamp.py: {e}", file=sys.stderr)
            return 1
        return 0
    if argv[:1] == ["--render-set"]:  # stamp.py --render-set DIR STAMP (make_3d.sh, before render.py)
        kept = render_set(Path(argv[1]), argv[2])
        print(f"stamp.py: {argv[1]} rendered at {argv[2]}" + (" (resumed)" if kept else ""), file=sys.stderr)
        return 0
    try:
        print(source_stamp(Path(argv[0]) if argv else REPO))
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
