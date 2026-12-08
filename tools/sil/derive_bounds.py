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
import statistics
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
# Median bounds (campaign level, hs_sil.campaign_failures): (bounds key, metric, label).
MEDIANS = (
    ("max_median_truth_miss_m", "landing_miss_m", "truth miss"),
    ("max_median_fsw_miss_m", "fsw_miss_m", "fsw-estimated miss"),
)
MEDIAN_FACTOR = 1.2
MEDIAN_STEP = 0.01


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


def campaign_salt(campaign: Path, runs: Sequence[dict[str, Any]]) -> int:
    """The sensor-noise salt the campaign flew (summary.json sensor_noise_salt; absent is 0)."""
    salts = set()
    for r in runs:
        summary = campaign / r["name"] / "sim" / "summary.json"
        if not summary.exists():
            raise ValueError(f"{campaign}: seed {r['seed']} has no summary.json")
        salts.add(json.loads(summary.read_text(encoding="utf-8")).get("sensor_noise_salt", 0))
    if len(salts) != 1:
        raise ValueError(f"{campaign}: runs flew different sensor-noise salts {sorted(salts)}")
    return salts.pop()


def derive_medians(campaigns: Sequence[Path]) -> list[dict[str, Any]]:
    """Median bounds per scenario from campaigns of CI's seed set, each under one sensor-noise salt.

    Rule: the largest campaign median over the salts, x MEDIAN_FACTOR, rounded up to the next
    MEDIAN_STEP. Every campaign of a scenario must fly the same seeds, each salt once.
    """
    by_scenario: dict[str, list[dict[str, Any]]] = {}
    for c in campaigns:
        report = json.loads((c / "report.json").read_text(encoding="utf-8"))
        runs = report["runs"]
        names = {r["metrics"].get("scenario") for r in runs}
        if len(names) != 1 or None in names:
            raise ValueError(f"{c}: expected one scenario, got {sorted(map(str, names))}")
        problems = []
        for r in runs:
            m = r["metrics"]
            if not m.get("landed_on_target") or not m.get("precision_ok"):
                problems.append(f"seed {r['seed']} did not land on target within the precision score")
            problems += [f"seed {r['seed']} has no {metric}" for _k, metric, _l in MEDIANS if m.get(metric) is None]
        if problems:
            raise ValueError(f"{c}: " + "; ".join(problems))
        by_scenario.setdefault(names.pop(), []).append({
            "salt": campaign_salt(c, runs), "seeds": [r["seed"] for r in runs], "runs": runs,
            "command": report.get("config", {}).get("command", "")})
    out = []
    for scenario, camps in by_scenario.items():
        seeds = {tuple(sorted(c["seeds"])) for c in camps}
        if len(seeds) != 1:
            raise ValueError(f"{scenario}: the campaigns fly different seeds {sorted(seeds)}")
        salts = [c["salt"] for c in camps]
        if len(set(salts)) != len(salts):
            raise ValueError(f"{scenario}: a sensor-noise salt flown twice ({sorted(salts)})")
        d = {"scenario": scenario, "seeds": seed_range(camps[0]["seeds"]), "runs": len(camps[0]["runs"]),
             "salts": sorted(salts), "commands": [c["command"] for c in camps], "quantities": []}
        for key, metric, label in MEDIANS:
            medians = sorted(((statistics.median(r["metrics"][metric] for r in c["runs"]), c["salt"]) for c in camps),
                             key=lambda t: t[1])
            worst, salt = max(medians)
            raw = worst * MEDIAN_FACTOR
            d["quantities"].append({
                "key": key, "label": label, "unit": "m", "worst": worst, "salt": salt,
                "low": min(medians)[0], "medians": medians,
                "bound": round_up(raw, MEDIAN_STEP),
                "note": f"{worst:.3f} x {MEDIAN_FACTOR:g} = {raw:.3f}"})
        out.append(d)
    return out


def salt_range(salts: Sequence[int]) -> str:
    return seed_range(salts)


def median_derivation_string(d: dict[str, Any], commit: str | None = None) -> str:
    on = f"commit {commit}, " if commit else ""
    parts = [f"{q['label']} {q['worst']:.3f} m (salt {q['salt']})" for q in d["quantities"]]
    return (f"{on}seeds {d['seeds']} under sensor-noise salts {salt_range(d['salts'])}, "
            "largest campaign median " + ", ".join(parts))


def derivation_string(d: dict[str, Any], commit: str | None = None) -> str:
    parts = [f"{q['label']} {q['worst']:.3f} {q['unit']} (seed {q['seed']})" for q in d["quantities"]]
    on = f"commit {commit}, " if commit else ""
    return f"{on}seeds {d['seeds']}, worst " + ", ".join(parts)


def write_bounds(path: Path, derived: Sequence[dict[str, Any]], commit: str | None = None,
                 medians: Sequence[dict[str, Any]] = ()) -> None:
    """Replace the derivation strings and bound lines of each scenario's table; keep the rest."""
    text = path.read_text(encoding="utf-8")
    jobs = ([(d, "derivation", derivation_string(d, commit)) for d in derived]
            + [(d, "median_derivation", median_derivation_string(d, commit)) for d in medians])
    for d, key, string in jobs:
        m = re.search(rf"^\[{re.escape(d['scenario'])}\]\n(.*?)(?=^\[|\Z)", text, flags=re.S | re.M)
        if m is None:
            raise ValueError(f"{path}: no table [{d['scenario']}]")
        body = m.group(1)
        body, n = re.subn(rf'^{key} = ".*"$', f'{key} = "{string}"', body, flags=re.M)
        if n != 1:
            raise ValueError(f"{path}: [{d['scenario']}] has no {key} line")
        for q in d["quantities"]:
            line = f"{q['key']} = {q['bound']:g}"
            line = f"{line:<37}# {q['note']}"
            body, n = re.subn(rf"^{q['key']} = .*$", line, body, flags=re.M)
            if n != 1:
                raise ValueError(f"{path}: [{d['scenario']}] has no {q['key']} line")
        text = text[: m.start(1)] + body + text[m.end(1):]
    path.write_text(text, encoding="utf-8")


def render(derived: Sequence[dict[str, Any]], old: dict[str, dict[str, float]] | None,
           medians: Sequence[dict[str, Any]] = ()) -> str:
    lines: list[str] = []
    if derived:
        lines += ["| Scenario (seeds) | Quantity | Worst in the campaign | Bound" + (" | Before |" if old else " |"),
                  "|---|---|---|---" + ("|---|" if old else "|")]
        for d in derived:
            for i, q in enumerate(d["quantities"]):
                head = f"`{d['scenario']}` ({d['seeds']})" if i == 0 else ""
                row = (f"| {head} | {q['label']} | {q['worst']:.3f} {q['unit']} (seed {q['seed']}) "
                       f"| {q['bound']:g} {q['unit']}")
                if old:
                    before = old.get(d["scenario"], {}).get(q["key"])
                    unit = q["unit"]
                    row += " | " + ("ungated" if before is None else f"{before:g} {unit}")
                lines.append(row + " |")
        lines += ["", "Margin rule (#15): fsw-estimated miss and touchdown speeds worst x 1.2, truth miss worst "
                  "+ 0.10 m, each rounded up to the next 0.05 (the truth miss capped at the scenario's 1.0 m "
                  "limit). Campaigns:", ""]
        lines += [f"* `{d['scenario']}`, {d['runs']} runs: `{d['command']}`" for d in derived]
    if medians:
        if lines:
            lines.append("")
        lines += ["| Scenario (seeds) | Median of | Campaign medians over the salts | Bound"
                  + (" | Before |" if old else " |"),
                  "|---|---|---|---" + ("|---|" if old else "|")]
        for d in medians:
            for i, q in enumerate(d["quantities"]):
                head = f"`{d['scenario']}` ({d['seeds']})" if i == 0 else ""
                row = (f"| {head} | {q['label']} | {q['low']:.3f}-{q['worst']:.3f} m (largest: salt {q['salt']}) "
                       f"| {q['bound']:g} m")
                if old:
                    before = old.get(d["scenario"], {}).get(q["key"])
                    row += " | " + ("none" if before is None else f"{before:g} m")
                lines.append(row + " |")
        salts = sorted({s for d in medians for s in d["salts"]})
        lines += ["", f"Median rule: each scenario's CI seeds flown once per sensor-noise salt "
                  f"({salt_range(salts)}; salt 0 is the unchanged noise), the largest campaign median "
                  f"x {MEDIAN_FACTOR:g}, rounded up to the next {MEDIAN_STEP:g} m. hs_sil checks it over a "
                  f"campaign of at least 4 runs."]
    return "\n".join(lines) + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("campaigns", nargs="*", type=Path, help="bounds campaigns (worst-case bounds)")
    ap.add_argument("--medians", nargs="+", type=Path, default=[],
                    help="campaigns of CI's seed set, one per scenario and sensor-noise salt (median bounds)")
    ap.add_argument("--write", type=Path, help="bounds file to update in place")
    ap.add_argument("--out", type=Path, help="also write the markdown table here")
    ap.add_argument("--before", type=Path, help="bounds file to compare with (a 'Before' column)")
    ap.add_argument("--commit", help="the commit the campaigns flew, for the derivation strings")
    args = ap.parse_args(argv)
    if not args.campaigns and not args.medians:
        ap.error("give bounds campaigns, --medians campaigns, or both")
    try:
        derived = [derive(c) for c in args.campaigns]
        medians = derive_medians(args.medians) if args.medians else []
        old = None
        if args.before:
            import tomllib

            data = tomllib.loads(args.before.read_text(encoding="utf-8"))
            old = {name: {k: v for k, v in t.items() if k.startswith("max_")}
                   for name, t in data.items() if isinstance(t, dict)}
        if args.write:
            write_bounds(args.write, derived, args.commit, medians)
    except (OSError, ValueError, KeyError) as e:
        print(f"derive_bounds: {e}", file=sys.stderr)
        return 2
    md = render(derived, old, medians)
    sys.stdout.write(md)
    if args.out:
        args.out.write_text(md, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
