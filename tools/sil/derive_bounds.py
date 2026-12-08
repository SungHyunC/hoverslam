#!/usr/bin/env python3
"""Derive the precision-landing regression bounds from campaigns (docs/sil.md, "Re-deriving").

    tools/sil/derive_bounds.py out/bounds/precision_landing out/bounds/precision_headwind \
        out/bounds/precision_crosswind [--write tools/sil/precision_bounds.toml] [--out bounds.md]

Each argument is a campaign directory (its report.json), flown with hs_sil.py on one
scenario. For every scenario it takes the worst run of each gated quantity and applies the
margin rule of the first bounds (#15, precision_bounds.toml header):

* fsw-estimated miss and touchdown speeds: worst x 1.2, rounded up to the next 0.05;
* truth miss: worst + 0.10 m, rounded up to the next 0.05 m, capped at the scenario's
  precision limit (summary.json landing.limits.max_miss_distance_m).

It refuses a campaign with a run that has no value for a quantity, or that the simulator
failed: a bound is not derived from a run that did not land. With --write it replaces the
`derivation` string and the four numeric lines of each scenario's table in the bounds file
and keeps everything else; it prints (and with --out writes) a markdown table of the worst
cases and the bounds, with the commands that flew the campaigns.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Sequence

# (bounds key, metric, label, unit, rule)
QUANTITIES = (
    ("max_truth_miss_m", "landing_miss_m", "truth miss", "m", "plus"),
    ("max_fsw_miss_m", "fsw_miss_m", "fsw-estimated miss", "m", "times"),
    ("max_touchdown_vertical_mps", "touchdown_vertical_mps", "touchdown down", "m/s", "times"),
    ("max_touchdown_lateral_mps", "touchdown_lateral_mps", "touchdown lateral", "m/s", "times"),
)
FACTOR = 1.2
ADDITIVE_M = 0.10
STEP = 0.05


def round_up(x: float, step: float = STEP) -> float:
    """x rounded up to the next multiple of step (a multiple stays; float noise below 1e-9 steps is ignored)."""
    n = math.ceil(round(x / step, 9))
    return round(n * step, 10)


def bound_for(rule: str, worst: float, cap: float | None) -> tuple[float, str]:
    """The bound and the comment that shows its arithmetic."""
    if rule == "times":
        raw = worst * FACTOR
        return round_up(raw), f"{worst:.3f} x {FACTOR:g} = {raw:.3f}"
    raw = worst + ADDITIVE_M
    b = round_up(raw)
    note = f"{worst:.3f} + {ADDITIVE_M:.2f} = {raw:.3f}"
    if cap is not None and b > cap:
        return cap, note + f", capped at the {cap:g} m limit"
    return b, note


def seed_range(seeds: Sequence[int]) -> str:
    s = sorted(seeds)
    if s == list(range(s[0], s[-1] + 1)):
        return f"{s[0]}-{s[-1]}"
    return ",".join(str(x) for x in s)


def derive(campaign: Path) -> dict[str, Any]:
    report = json.loads((campaign / "report.json").read_text(encoding="utf-8"))
    runs = report["runs"]
    names = {r["metrics"].get("scenario") for r in runs}
    if len(names) != 1 or None in names:
        raise ValueError(f"{campaign}: expected one scenario, got {sorted(map(str, names))}")
    scenario = names.pop()
    problems = []
    for r in runs:
        m = r["metrics"]
        if not m.get("landed_on_target") or not m.get("precision_ok"):
            problems.append(f"seed {r['seed']} did not land on target within the precision score")
        problems += [f"seed {r['seed']} has no {q[1]}" for q in QUANTITIES if m.get(q[1]) is None]
    if problems:
        raise ValueError(f"{campaign}: " + "; ".join(problems))
    cap = None
    summary = campaign / runs[0]["name"] / "sim" / "summary.json"
    if summary.exists():
        cap = (json.loads(summary.read_text(encoding="utf-8")).get("landing") or {}).get("limits", {}).get(
            "max_miss_distance_m")
    out = {"scenario": scenario, "seeds": seed_range([r["seed"] for r in runs]), "runs": len(runs),
           "command": report.get("config", {}).get("command", ""), "quantities": []}
    for key, metric, label, unit, rule in QUANTITIES:
        worst_run = max(runs, key=lambda r: r["metrics"][metric])
        worst = worst_run["metrics"][metric]
        bound, note = bound_for(rule, worst, cap if key == "max_truth_miss_m" else None)
        out["quantities"].append({"key": key, "label": label, "unit": unit, "worst": worst,
                                  "seed": worst_run["seed"], "bound": bound, "note": note})
    return out


def derivation_string(d: dict[str, Any], commit: str | None = None) -> str:
    parts = [f"{q['label']} {q['worst']:.3f} {q['unit']} (seed {q['seed']})" for q in d["quantities"]]
    on = f"commit {commit}, " if commit else ""
    return f"{on}seeds {d['seeds']}, worst " + ", ".join(parts)


def write_bounds(path: Path, derived: Sequence[dict[str, Any]], commit: str | None = None) -> None:
    text = path.read_text(encoding="utf-8")
    for d in derived:
        m = re.search(rf"^\[{re.escape(d['scenario'])}\]\n(.*?)(?=^\[|\Z)", text, flags=re.S | re.M)
        if m is None:
            raise ValueError(f"{path}: no table [{d['scenario']}]")
        body = m.group(1)
        body, n = re.subn(r'^derivation = ".*"$', f'derivation = "{derivation_string(d, commit)}"', body, flags=re.M)
        if n != 1:
            raise ValueError(f"{path}: [{d['scenario']}] has no derivation line")
        for q in d["quantities"]:
            line = f"{q['key']} = {q['bound']:g}"
            line = f"{line:<37}# {q['note']}"
            body, n = re.subn(rf"^{q['key']} = .*$", line, body, flags=re.M)
            if n != 1:
                raise ValueError(f"{path}: [{d['scenario']}] has no {q['key']} line")
        text = text[: m.start(1)] + body + text[m.end(1):]
    path.write_text(text, encoding="utf-8")


def render(derived: Sequence[dict[str, Any]], old: dict[str, dict[str, float]] | None) -> str:
    lines = ["| Scenario (seeds) | Quantity | Worst in the campaign | Bound" + (" | Before |" if old else " |"),
             "|---|---|---|---" + ("|---|" if old else "|")]
    for d in derived:
        for i, q in enumerate(d["quantities"]):
            head = f"`{d['scenario']}` ({d['seeds']})" if i == 0 else ""
            row = f"| {head} | {q['label']} | {q['worst']:.3f} {q['unit']} (seed {q['seed']}) | {q['bound']:g} {q['unit']}"
            if old:
                before = old.get(d["scenario"], {}).get(q["key"])
                unit = q["unit"]
                row += " | " + ("ungated" if before is None else f"{before:g} {unit}")
            lines.append(row + " |")
    lines += ["", "Margin rule (#15): fsw-estimated miss and touchdown speeds worst x 1.2, truth miss worst "
              "+ 0.10 m, each rounded up to the next 0.05 (the truth miss capped at the scenario's 1.0 m "
              "limit). Campaigns:", ""]
    lines += [f"* `{d['scenario']}`, {d['runs']} runs: `{d['command']}`" for d in derived]
    return "\n".join(lines) + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("campaigns", nargs="+", type=Path)
    ap.add_argument("--write", type=Path, help="bounds file to update in place")
    ap.add_argument("--out", type=Path, help="also write the markdown table here")
    ap.add_argument("--before", type=Path, help="bounds file to compare with (a 'Before' column)")
    ap.add_argument("--commit", help="the commit the campaigns flew, for the derivation strings")
    args = ap.parse_args(argv)
    try:
        derived = [derive(c) for c in args.campaigns]
        old = None
        if args.before:
            import tomllib

            data = tomllib.loads(args.before.read_text(encoding="utf-8"))
            old = {name: {k: v for k, v in t.items() if k.startswith("max_")}
                   for name, t in data.items() if isinstance(t, dict)}
        if args.write:
            write_bounds(args.write, derived, args.commit)
    except (OSError, ValueError, KeyError) as e:
        print(f"derive_bounds: {e}", file=sys.stderr)
        return 2
    md = render(derived, old)
    sys.stdout.write(md)
    if args.out:
        args.out.write_text(md, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
