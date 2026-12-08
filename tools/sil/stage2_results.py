#!/usr/bin/env python3
"""Every number of the README's stage-2 section, from the outputs of scripts/stage2-results.sh.

    tools/sil/stage2_results.py out/stage2

Reads, under the directory scripts/stage2-results.sh wrote: the precision campaigns under
the bounds (precision-gated/), the derived bounds (bounds.md), the navigation flight check
of the 200 precision flights (nav_check.json), the CI campaigns and the navigation
cross-check (ci/, crosscheck-*/), the timing runs and fsw's allocation and stack test
(timing/), the wind sweep (wind/sweep.json) and the figures. Writes results.md (the tables
the README quotes) and results.json (the same numbers) next to them, with the commit, the
host and the toolchains they came from. Missing parts are reported as missing, not
skipped silently. Standard library only.
"""

from __future__ import annotations

import json
import os
import platform
import re
import statistics
import subprocess
import sys
from pathlib import Path
from typing import Any, Sequence

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stage2_table  # noqa: E402

SCENARIOS = (("Nominal (2.2 m/s)", "precision_landing"), ("Headwind 6 m/s", "precision_headwind"),
             ("Crosswind 6 m/s", "precision_crosswind"))
STACK_BUDGET_BYTES = 64 * 1024  # fsw/tests/test_no_alloc.cpp kStackBudgetBytes
CYCLE_BUDGET_US = 10_000


def _mm(values: Sequence[float]) -> dict[str, float] | None:
    if not values:
        return None
    return {"min": min(values), "median": statistics.median(values), "max": max(values), "n": len(values)}


def _run(cmd: Sequence[str]) -> str:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, check=False).stdout.strip()
    except OSError:
        return ""


def provenance() -> dict[str, Any]:
    cpu = ""
    try:
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines():
            if line.startswith("model name"):
                cpu = line.split(":", 1)[1].strip()
                break
    except OSError:
        pass
    return {
        # HS_COMMIT names the commit where git cannot run (a checkout shared with another OS).
        "commit": _run(["git", "rev-parse", "HEAD"]) or os.environ.get("HS_COMMIT", "unknown"),
        "dirty": bool(_run(["git", "status", "--porcelain", "--untracked-files=no"])),
        "cpu": cpu,
        "os": platform.platform(),
        "rustc": _run(["rustc", "--version"]),
        "cxx": (_run(["c++", "--version"]).splitlines() or [""])[0],
        "python": platform.python_version(),
        # scripts/stage2-results.sh exports its options as used (--out relative to the repository);
        # main() replaces this with <out>/commands.txt, every invocation that wrote the directory.
        "commands": [os.environ.get("HS_STAGE2_COMMAND") or "scripts/stage2-results.sh"],
    }


def precision(out: Path) -> dict[str, Any]:
    rows = {}
    for label, name in SCENARIOS:
        d = out / "precision-gated" / name
        if not (d / "report.json").is_file():
            rows[name] = None
            continue
        rep = stage2_table.load_report(d)
        runs = rep["runs"]
        s = stage2_table.summarize(rep)
        rows[name] = {
            "label": label, "seeds": stage2_table.seed_ranges(rep["config"]["seeds"]), "runs": s["runs"],
            "passed": s["passed"], "landed": s["landed"], "within_1m": s["precise"],
            "truth_miss_m": _mm(s["truth_miss"]), "fsw_miss_m": _mm(s["fsw_miss"]),
            "touchdown_vertical_mps": _mm(s["vertical"]), "touchdown_lateral_mps": _mm(s["lateral"]),
            "propellant_land_at_to_touchdown_kg": _mm(s["propellant"]),
            "faults": sorted({f for r in runs for f in r["metrics"].get("fsw_faults_raised", [])}),
            "command": rep["config"].get("command"),
        }
    return rows


def nav(out: Path) -> dict[str, Any] | None:
    f = out / "nav_check.json"
    if not f.is_file():
        return None
    rep = json.loads(f.read_text(encoding="utf-8"))
    runs = [r for r in rep.get("runs", []) if "metrics" in r]
    m = [r["metrics"] for r in runs]
    return {
        "runs": len(rep.get("runs", [])), "passed": sum(1 for r in rep.get("runs", []) if r.get("pass")),
        "touchdown_horizontal_error_m": _mm([x["touchdown_horizontal_error_m"] for x in m
                                             if x.get("touchdown_horizontal_error_m") is not None]),
        "mean_nees": _mm([x["mean_nees"] for x in m]),
        "pooled_mean_nees": (rep.get("pooled") or {}).get("mean_nees"),
        "nees_over_999_fraction_max": max((x["nees_over_999_fraction"] for x in m), default=None),
        "rms_position_m": _mm([x["rms_position_m"] for x in m]),
    }


def crosscheck(out: Path) -> dict[str, Any]:
    res = {}
    for p in ("default", "variant"):
        f = out / f"crosscheck-{p}" / "summary.json"
        if not f.is_file():
            res[p] = None
            continue
        s = json.loads(f.read_text(encoding="utf-8"))
        cases = s["cases"]
        pairs = [q for c in cases for q in c["pairs"]]
        read = [c for c in cases if c.get("expect") != "refuse"]
        frames = sum(max((q.get("report", {}).get("frames_compared") or 0) for q in c["pairs"]) if c["pairs"] else 0
                     for c in read)
        res[p] = {
            "agree": s["agree"], "logs": len(read), "refused": len(cases) - len(read),
            "implementations": [i["label"] for i in s["implementations"]],
            "comparisons": len(pairs), "bit_identical": sum(1 for q in pairs if q.get("bit_identical")),
            "frames": frames,
            "frame_comparisons": sum(q.get("report", {}).get("frames_compared") or 0 for q in pairs),
        }
    return res


def timing(out: Path) -> dict[str, Any]:
    runs = []
    for _label, name in SCENARIOS:
        f = out / "timing" / name / "report.json"
        if f.is_file():
            runs += json.loads(f.read_text(encoding="utf-8"))["runs"]
    m = [r["metrics"] for r in runs if r["metrics"].get("exec_max_us") is not None]
    worst = max(m, key=lambda x: x["exec_max_us"]) if m else None
    res: dict[str, Any] = {
        "runs": len(runs), "jobs": 1,
        "exec_p99_us": _mm([x["exec_p99_us"] for x in m]),
        "exec_mean_us": _mm([x["exec_mean_us"] for x in m]),
        "exec_max_us": _mm([x["exec_max_us"] for x in m]),
        "worst": None if worst is None else {"scenario": worst.get("scenario"), "seed": next(
            r["seed"] for r in runs if r["metrics"] is worst), "exec_max_us": worst["exec_max_us"]},
        "overruns": sum(x.get("overruns") or 0 for x in m), "cycle_budget_us": CYCLE_BUDGET_US,
    }
    for when in ("before", "after"):
        la = out / "timing" / f"loadavg-{when}.txt"
        res[f"loadavg_{when}"] = float(la.read_text().split()[0]) if la.is_file() else None
    t = out / "timing" / "alloc_test.txt"
    if t.is_file():
        text = t.read_text(encoding="utf-8", errors="replace")
        res["allocations"] = [{"test": a, "cycles": int(b), "allocations": int(c)} for a, b, c in
                              re.findall(r"\[(no-alloc[^\]]*)\] (\d+) cycles, (\d+) allocations", text)]
        st = re.search(r"\[stack\] LAND_AT flight, \d+ cycles: (\d+) bytes; the fault flight .*?: (\d+) bytes; "
                       r"nav filter steps alone .*?: (\d+) bytes", text)
        res["stack_bytes"] = None if st is None else {
            "land_at_flight": int(st.group(1)), "fault_flight": int(st.group(2)), "filter_steps": int(st.group(3)),
            "budget": STACK_BUDGET_BYTES}
        res["alloc_test_passed"] = "[  PASSED  ]" in text and "FAILED" not in text
    return res


def faults(out: Path) -> dict[str, Any] | None:
    f = out / "ci" / "sil-faults" / "results.json"
    if not f.is_file():
        return None
    rows = json.loads(f.read_text(encoding="utf-8"))
    cases: dict[str, dict[str, Any]] = {}
    for r in rows:
        c = cases.setdefault(r["case"], {"runs": 0, "landed": 0, "final_modes": set(), "faults": set(),
                                         "vertical": [], "lateral": [], "abort_to_touchdown_m": [],
                                         "start_to_touchdown_m": []})
        c["runs"] += 1
        # The campaign's own gate (fsw/tests/sil_faults.py): touched down within the limits, no impact.
        c["landed"] += bool(r.get("touchdown_ok")) and not r.get("hard_impact") and not r.get("impact_events")
        c["final_modes"].add(r.get("final_mode"))
        c["faults"].update(r.get("faults_raised") or [])
        for k, key in (("vertical", "touchdown_vertical_mps"), ("lateral", "touchdown_lateral_mps"),
                       ("abort_to_touchdown_m", "abort_to_touchdown_m"),
                       ("start_to_touchdown_m", "start_to_touchdown_m")):
            if r.get(key) is not None:
                c[k].append(r[key])
    return {name: {**{k: v for k, v in c.items() if not isinstance(v, (set, list))},
                   "final_modes": sorted(m for m in c["final_modes"] if m), "faults": sorted(c["faults"]),
                   **{k: _mm(v) for k, v in c.items() if isinstance(v, list)}} for name, c in cases.items()}


def wind(out: Path) -> dict[str, Any] | None:
    f = out / "wind" / "sweep.json"
    if not f.is_file():
        return None
    s = json.loads(f.read_text(encoding="utf-8"))
    return {"seeds": s["seeds"], "command": s["command"], "points": {
        d: {sp: {"runs": p["runs"], "landed": p["landed"], "categories": p.get("categories", {}),
                 "landed_truth_miss_m": p.get("landed_truth_miss_m")} for sp, p in pts.items()}
        for d, pts in s["points"].items()}}


def _f(v: Any, fmt: str = "{:.2f}") -> str:
    return "n/a" if v is None else fmt.format(v)


def _commands(cmds: Sequence[str] | None) -> str:
    cmds = list(cmds or ["scripts/stage2-results.sh"])
    if len(cmds) == 1:
        return f"Command: `{cmds[0]}`."
    return "Commands, in order: " + "; then ".join(f"`{c}`" for c in cmds) + "."


def render(r: dict[str, Any]) -> str:
    p = r["provenance"]
    lines = ["# Stage-2 results", "",
             f"Commit `{p['commit'][:12] if re.fullmatch(r'[0-9a-f]{40}', p['commit']) else p['commit']}`{' (with local changes)' if p['dirty'] else ''}, {p['cpu']}, "
             f"{p['os']}; {p['rustc']}; {p['cxx']}; Python {p['python']}. " + _commands(p.get("commands")), "",
             "## Precision landing on TP-1 (under the bounds)", "",
             "| Scenario | Seeds | Passed | Truth miss median / max | fsw-estimated miss median / max | "
             "Touchdown down median / max | Touchdown lateral median / max | Propellant LAND_AT → touchdown "
             "median (min-max) | Faults raised |", "|---|---|---|---|---|---|---|---|---|"]
    for name, row in r["precision"].items():
        if row is None:
            lines.append(f"| {name} | missing | | | | | | | |")
            continue
        tm, fm = row["truth_miss_m"], row["fsw_miss_m"]
        v, la, pr = row["touchdown_vertical_mps"], row["touchdown_lateral_mps"], row["propellant_land_at_to_touchdown_kg"]
        lines.append(
            f"| {row['label']} | {row['seeds']} | {row['passed']}/{row['runs']} | "
            f"{_f(tm and tm['median'])} / {_f(tm and tm['max'])} m | {_f(fm and fm['median'])} / {_f(fm and fm['max'])} m | "
            f"{_f(v and v['median'])} / {_f(v and v['max'])} m/s | {_f(la and la['median'])} / {_f(la and la['max'])} m/s | "
            f"{_f(pr and pr['median'], '{:.1f}')} ({_f(pr and pr['min'], '{:.1f}')}-{_f(pr and pr['max'], '{:.1f}')}) kg | "
            f"{', '.join(row['faults']) or 'none'} |")
    lines += ["", "Faults raised: LOOP_OVERRUN is a wall-clock fault, so whether a run raises it depends on "
              "the host's load during the campaign; the bounds allow it. Any other fault fails the run."]
    bmd = r.get("bounds_md")
    lines += ["", "## Regression bounds", "", bmd if bmd else "missing (bounds.md)", ""]
    n = r["nav"]
    lines += ["## Navigation", ""]
    if n:
        lines.append(
            f"Reference filter against truth on the {n['runs']} precision flights ({n['passed']} pass the "
            f"flight check): touchdown horizontal nav error median {_f(n['touchdown_horizontal_error_m']['median'], '{:.3f}')} m, "
            f"max {_f(n['touchdown_horizontal_error_m']['max'], '{:.3f}')} m; mean NEES per flight "
            f"{_f(n['mean_nees']['min'])} to {_f(n['mean_nees']['max'])} (9 states), pooled "
            f"{_f(n['pooled_mean_nees'], '{:.2f}')}; at most {_f(100 * n['nees_over_999_fraction_max'], '{:.2f}')} % "
            f"of a flight's frames above the 99.9 % chi-square bound; RMS position error "
            f"{_f(n['rms_position_m']['min'], '{:.3f}')} to {_f(n['rms_position_m']['max'], '{:.3f}')} m.")
    else:
        lines.append("missing (nav_check.json)")
    lines.append("")
    for pas, c in r["crosscheck"].items():
        if c is None:
            lines.append(f"* Cross-check, {pas} configuration: missing")
            continue
        lines.append(
            f"* Cross-check, {pas} configuration: {', '.join(c['implementations'])} on {c['logs']} logs "
            f"({c['frames']} frames); {c['comparisons']} pairwise comparisons, {c['bit_identical']} bit-identical "
            f"({c['frame_comparisons']} frame comparisons); {c['refused']} malformed logs refused by all; "
            f"{'all agree' if c['agree'] else 'DIFFER'}.")
    t = r["timing"]
    lines += ["", "## Real time", ""]
    if t.get("exec_p99_us"):
        w = t["worst"]
        lines.append(
            f"{t['runs']} sil-precision runs one at a time: cycle p99 {_f(t['exec_p99_us']['min'], '{:.0f}')} to "
            f"{_f(t['exec_p99_us']['max'], '{:.0f}')} µs, mean {_f(t['exec_mean_us']['median'], '{:.0f}')} µs (median); "
            f"worst cycle (the first divert plan) {_f(t['exec_max_us']['max'] / 1000, '{:.2f}')} ms "
            f"({w['scenario']} seed {w['seed']}) against the {t['cycle_budget_us'] / 1000:g} ms budget; "
            f"{t['overruns']} overruns. Host load average (1 min) {_f(t.get('loadavg_before'))} before, "
            f"{_f(t.get('loadavg_after'))} after: the cycle times are valid only on an idle host (below 1).")
    st = t.get("stack_bytes")
    if st:
        lines.append(f"Stack: {st['land_at_flight']} bytes per cycle on the LAND_AT flight, {st['fault_flight']} on the "
                     f"fault flight, {st['filter_steps']} for the filter step, against a {st['budget']}-byte budget.")
    for a in t.get("allocations", []):
        lines.append(f"Allocations, {a['test']}: {a['allocations']} in {a['cycles']} cycles.")
    lines += ["", "## Sensor faults (7 cases x seeds 1-3)", "",
              "| Case | Flights landed | Final mode | Faults raised | Touchdown down / lateral max | "
              "Abort start to touchdown | Fault start to touchdown |", "|---|---|---|---|---|---|---|"]
    for name, c in (r["faults"] or {}).items():
        lines.append(
            f"| {name} | {c['landed']}/{c['runs']} | {', '.join(c['final_modes'])} | {', '.join(c['faults']) or 'none'} | "
            f"{_f(c['vertical'] and c['vertical']['max'])} / {_f(c['lateral'] and c['lateral']['max'])} m/s | "
            f"{_f(c['abort_to_touchdown_m'] and c['abort_to_touchdown_m']['min'])}-"
            f"{_f(c['abort_to_touchdown_m'] and c['abort_to_touchdown_m']['max'])} m | "
            f"{_f(c['start_to_touchdown_m'] and c['start_to_touchdown_m']['min'])}-"
            f"{_f(c['start_to_touchdown_m'] and c['start_to_touchdown_m']['max'])} m |")
    w = r["wind"]
    lines += ["", "## Wind envelope", ""]
    if w:
        speeds = sorted({float(s) for pts in w["points"].values() for s in pts})
        lines += ["| Wind | " + " | ".join(f"{d}wind landed, truth miss median / max" for d in w["points"]) + " |",
                  "|---|" + "---|" * len(w["points"])]
        for sp in speeds:
            cells = []
            for d, pts in w["points"].items():
                p = pts.get(f"{sp:g}")
                if p is None:
                    cells.append("")
                    continue
                m = p["landed_truth_miss_m"]
                cats = ", ".join(f"{k} {v}" for k, v in p["categories"].items())
                cells.append(f"{p['landed']}/{p['runs']}, {_f(m and m['median'])} / {_f(m and m['max'])} m"
                             + (f" ({cats})" if cats else ""))
            lines.append(f"| {sp:g} m/s | " + " | ".join(cells) + " |")
        lines += ["", f"`{w['command']}`"]
    else:
        lines.append("missing (wind/sweep.json)")
    figs = r["figures"]
    lines += ["", "## Figures", ""] + [f"* `{f}`" for f in figs] + [""]
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if len(args) != 1:
        print("usage: stage2_results.py OUT_DIR", file=sys.stderr)
        return 2
    out = Path(args[0])
    bmd = out / "bounds.md"
    prov = provenance()
    cmd_file = out / "commands.txt"
    if cmd_file.is_file():
        prov["commands"] = [c for c in cmd_file.read_text(encoding="utf-8").splitlines() if c.strip()] or prov["commands"]
    result = {
        "schema": "hoverslam.stage2-results/1",
        "provenance": prov,
        "precision": precision(out),
        "bounds_md": bmd.read_text(encoding="utf-8") if bmd.is_file() else None,
        "nav": nav(out),
        "crosscheck": crosscheck(out),
        "timing": timing(out),
        "faults": faults(out),
        "wind": wind(out),
        "figures": sorted(p.name for p in (out / "figures").glob("*") if p.suffix in (".svg", ".gif"))
        if (out / "figures").is_dir() else [],
    }
    (out / "results.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    (out / "results.md").write_text(render(result), encoding="utf-8")
    print(f"stage2_results: {out / 'results.md'}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
