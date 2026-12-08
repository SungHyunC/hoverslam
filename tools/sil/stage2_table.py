#!/usr/bin/env python3
"""Stage-2 results table: one markdown row per SIL campaign (docs/sil.md).

Reads the report.json that tools/sil/hs_sil.py (scripts/sil.sh) wrote for each
campaign and prints, per campaign: runs landed on the target pad, truth miss and
fsw-estimated miss (min / median / max), touchdown speeds, propellant from
LAND_AT to touchdown and fsw overruns. Below the table it lists the command that
flew each campaign and the command that generated the table, so the table can be
reproduced.

    tools/sil/stage2_table.py out/sil-precision out/sil-headwind out/sil-crosswind
    tools/sil/stage2_table.py "Calm=out/a" "Head wind 6 m/s=out/b" --per-seed --out table.md

Standard library only (Python >= 3.10).
"""

from __future__ import annotations

import argparse
import json
import shlex
import statistics
import sys
from pathlib import Path
from typing import Any, Iterable, Sequence


def load_report(path: Path) -> dict[str, Any]:
    """report.json of a campaign directory (or the file itself)."""
    f = path / "report.json" if path.is_dir() else path
    report = json.loads(f.read_text(encoding="utf-8"))
    if report.get("schema") != "hoverslam.sil-report/1":
        raise ValueError(f"{f}: not an hs_sil report (schema {report.get('schema')!r})")
    return report


def seed_ranges(seeds: Iterable[int]) -> str:
    """[1, 2, 3, 7, 9, 10] -> '1-3, 7, 9-10'."""
    out: list[str] = []
    ss = sorted(seeds)
    i = 0
    while i < len(ss):
        j = i
        while j + 1 < len(ss) and ss[j + 1] == ss[j] + 1:
            j += 1
        out.append(str(ss[i]) if i == j else f"{ss[i]}-{ss[j]}")
        i = j + 1
    return ", ".join(out)


def _values(runs: Sequence[dict[str, Any]], key: str) -> list[float]:
    return [r["metrics"][key] for r in runs if r["metrics"].get(key) is not None]


def _mmm(values: list[float], fmt: str = "{:.2f}") -> str:
    if not values:
        return "n/a"
    return " / ".join(fmt.format(v) for v in (min(values), statistics.median(values), max(values)))


def summarize(report: dict[str, Any]) -> dict[str, Any]:
    """The numbers of one table row."""
    runs = report["runs"]
    scored = [r for r in runs if r["metrics"]]
    landed = sum(1 for r in runs if r["metrics"].get("landed_on_target"))
    precise = sum(1 for r in runs if r["metrics"].get("landed_on_target") and r["metrics"].get("precision_ok"))
    pads = sorted({r["metrics"].get("target_pad_name") for r in scored if r["metrics"].get("target_pad_name")})
    overruns = _values(runs, "overruns")
    return {
        "runs": len(runs),
        "passed": sum(1 for r in runs if r["pass"]),
        "landed": landed,
        "precise": precise,
        "pads": pads,
        "truth_miss": _values(runs, "landing_miss_m"),
        "fsw_miss": _values(runs, "fsw_miss_m"),
        "vertical": _values(runs, "touchdown_vertical_mps"),
        "lateral": _values(runs, "touchdown_lateral_mps"),
        "propellant": _values(runs, "propellant_land_at_to_touchdown_kg"),
        "overruns_total": int(sum(overruns)),
        "runs_with_overruns": sum(1 for v in overruns if v > 0),
        "exec_max_us": max(_values(runs, "exec_max_us"), default=None),
        "failures": {r["seed"]: r["failures"] for r in runs if not r["pass"]},
    }


def render(campaigns: Sequence[tuple[str, dict[str, Any]]], command: str, per_seed: bool = False) -> str:
    lines = [
        "| Campaign | Seeds | Landed on target | Within 1.0 m | Passed | Truth miss min / med / max | "
        "fsw-estimated miss min / med / max | Touchdown down med / max | Touchdown lateral med / max | "
        "Propellant LAND_AT → touchdown min / med / max | Overruns (runs), longest cycle |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for label, report in campaigns:
        s = summarize(report)
        pad = "/".join(s["pads"]) or "n/a"
        vert, lat = s["vertical"], s["lateral"]
        lines.append(
            "| {label} | {seeds} | {landed}/{n} on {pad} | {precise}/{n} | {passed}/{n} | {tm} m | {gm} m | {vd} m/s | {ld} m/s | "
            "{prop} kg | {ov} ({ovr}), {ex} |".format(
                label=label,
                seeds=seed_ranges(report["config"]["seeds"]),
                landed=s["landed"],
                precise=s["precise"],
                n=s["runs"],
                pad=pad,
                passed=s["passed"],
                tm=_mmm(s["truth_miss"]),
                gm=_mmm(s["fsw_miss"]),
                vd=f"{statistics.median(vert):.2f} / {max(vert):.2f}" if vert else "n/a",
                ld=f"{statistics.median(lat):.2f} / {max(lat):.2f}" if lat else "n/a",
                prop=_mmm(s["propellant"], "{:.1f}"),
                ov=s["overruns_total"],
                ovr=s["runs_with_overruns"],
                ex=_fmt(None if s["exec_max_us"] is None else s["exec_max_us"] / 1000, "{:.1f} ms"),
            )
        )
    lines += [
        "",
        "Landed on target: intact, within the vehicle's touchdown limits and inside the target pad's 3 m "
        "landing zone. Within 1.0 m: also within the scenario's precision score (`[pass.landing]`, 1.0 m "
        "truth miss). Passed: every check of the campaign, regression bounds and mode gate included. "
        "Truth miss: base centre at touchdown to the target-pad centre (`summary.json` "
        "`landing.miss_distance_m`). fsw-estimated miss: fsw's own estimate of the base centre in its "
        "first LANDED telemetry packet to the target-pad centre, the miss as the flight software believes "
        "it (docs/fsw/guidance.md). Propellant from the last HOVER sample "
        "before DIVERT to the touchdown tick (`truth.csv`). Overruns are fsw cycles over the 10 ms "
        "budget, summed over the campaign (runs with any), and the longest cycle: in afap SIL they measure "
        "the host (a flight with overruns is bit-identical to one without), so they are reported, and the "
        "LOOP_OVERRUN fault they raise is the one fault the bounds allow.",
    ]
    failed = [(label, summarize(r)["failures"]) for label, r in campaigns]
    if any(f for _l, f in failed):
        lines += ["", "Failed runs:", ""]
        for label, fails in failed:
            for seed, why in fails.items():
                lines.append(f"* {label}, seed {seed}: " + "; ".join(why))
    if per_seed:
        for label, report in campaigns:
            lines += [
                "",
                f"### {label}",
                "",
                "| Seed | Result | GNSS bias | Truth miss | fsw-estimated miss | Touchdown down / lateral | "
                "Propellant LAND_AT → touchdown | Overruns, longest cycle |",
                "|---|---|---|---|---|---|---|---|",
            ]
            for r in report["runs"]:
                m = r["metrics"]
                lines.append(
                    "| {seed} | {res} | {b} | {tm} | {gm} | {td} | {p} | {ov}, {ex} |".format(
                        seed=r["seed"],
                        res="PASS" if r["pass"] else "FAIL: " + "; ".join(r["failures"]),
                        b=_fmt(m.get("gnss_bias_horizontal_m"), "{:.2f} m"),
                        tm=_fmt(m.get("landing_miss_m"), "{:.2f} m"),
                        gm=_fmt(m.get("fsw_miss_m"), "{:.2f} m"),
                        td=_fmt(m.get("touchdown_vertical_mps"), "{:.2f}")
                        + " / "
                        + _fmt(m.get("touchdown_lateral_mps"), "{:.2f} m/s"),
                        p=_fmt(m.get("propellant_land_at_to_touchdown_kg"), "{:.1f} kg"),
                        ov=_fmt(m.get("overruns"), "{:.0f}"),
                        ex=_fmt(None if m.get("exec_max_us") is None else m["exec_max_us"] / 1000, "{:.1f} ms"),
                    )
                )
    lines += ["", "Reproduce:", "", "```sh"]
    for label, report in campaigns:
        cmd = report["config"].get("command")
        lines.append(f"# {label}")
        lines.append(cmd if cmd else "# (campaign predates the recorded command; see its report.json config)")
    lines += ["# this table", command, "```", ""]
    return "\n".join(lines)


def _fmt(v: Any, fmt: str) -> str:
    return "n/a" if v is None else fmt.format(v)


def parse_campaign(arg: str) -> tuple[str, Path]:
    """'Label=dir' or 'dir' (label: the scenario name of the report)."""
    if "=" in arg:
        label, path = arg.split("=", 1)
        return label, Path(path)
    return "", Path(arg)


def main(argv: Iterable[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("campaigns", nargs="+", help="campaign directory (report.json), optionally 'Label=dir'")
    p.add_argument("--per-seed", action="store_true", help="add one table per campaign with every seed")
    p.add_argument("--out", type=Path, help="write the markdown here (default: stdout)")
    args = p.parse_args(argv_list)
    campaigns = []
    for arg in args.campaigns:
        label, path = parse_campaign(arg)
        try:
            report = load_report(path)
        except (OSError, ValueError) as e:
            print(f"stage2_table: {e}", file=sys.stderr)
            return 2
        if not label:
            names = {r["metrics"].get("scenario") for r in report["runs"] if r["metrics"].get("scenario")}
            label = "/".join(sorted(names)) or Path(report["config"]["scenario"]).stem
        campaigns.append((label, report))
    md = render(campaigns, shlex.join(["tools/sil/stage2_table.py", *argv_list]), per_seed=args.per_seed)
    if args.out:
        args.out.write_text(md, encoding="utf-8")
    else:
        sys.stdout.write(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
