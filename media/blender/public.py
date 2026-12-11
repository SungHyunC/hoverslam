#!/usr/bin/env python3
"""The output set is published, so no text file of it may name this machine: no absolute path, no
home directory, no user name.

  public.py FILE...    exit 1, listing each hit, if any file holds one

make_3d.sh runs it over the flight's text outputs (check.json, inert*.json, story.json, the
.stamp.json files) and overview_3d.sh over the overview's (stamps.json, guard.json, the VTT, the
storyboard). What counts as local: a POSIX path under a machine root (/home/, /mnt/, /tmp/, /Users/,
/root/, /var/, /run/, /private/, /Volumes/), a Windows drive path (C:\\ or C:/) or a WSL share
(\\\\wsl), a path from ~/, and the values of $HOME and $USER themselves. URLs are not paths:
https:// is not a drive.
Standard library only."""

from __future__ import annotations

import os
import re
import sys
from pathlib import Path

LOCAL = re.compile(
    r"(?<![\w.:/-])/(?:home|mnt|tmp|Users|root|var|run|private|Volumes)/"  # a machine root, not a URL's path
    r"|(?<![A-Za-z])[A-Za-z]:[\\/]"                                         # C:\ or C:/, not https://
    r"|\\\\wsl"                                                             # \\wsl.localhost\...
    r"|(?<![\w.])~/"                                                        # ~/...
)


def hits(text: str, home: str | None = None, user: str | None = None) -> list[str]:
    """Each local thing in text, with a little context."""
    found = [m.start() for m in LOCAL.finditer(text)]
    if home and len(home) > 1:
        found += [m.start() for m in re.finditer(re.escape(home), text)]
    if user and len(user) > 2:
        found += [m.start() for m in re.finditer(r"(?<![A-Za-z0-9])" + re.escape(user) + r"(?![A-Za-z0-9])", text)]
    return [text[max(0, i - 20):i + 40].replace("\n", " ") for i in sorted(set(found))]


def main(argv: list[str]) -> int:
    if not argv:
        print("usage: public.py FILE...", file=sys.stderr)
        return 2
    home, user = os.environ.get("HOME"), os.environ.get("USER")
    bad = 0
    for f in map(Path, argv):
        for h in hits(f.read_text(encoding="utf-8", errors="replace"), home, user):
            print(f"public.py: {f.name}: a local path or name: ...{h}...", file=sys.stderr)
            bad += 1
    if bad:
        print(f"public.py: {bad} local paths or names in the output set; it would publish them", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
