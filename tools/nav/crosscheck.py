#!/usr/bin/env python3
"""Navigation cross-check: every filter implementation on the same sensor logs (docs/nav.md section 10.3).

For each sensor replay log, runs the Python reference (replay_ref.py), the
Rust filter (hs-nav-replay) and every replay tool given with --impl (the C++
filter of fsw), then applies the agreement test of section 8.3 with
hs-nav-compare to every pair: each implementation against the Python
reference, and the others against each other.

    scripts/nav-crosscheck.sh --vector --jobs 4 out/sil       # builds the Rust tools, then runs this
    python3 tools/nav/crosscheck.py --rust BIN/hs-nav-replay --compare BIN/hs-nav-compare --vector out/sil
    python3 tools/nav/crosscheck.py ... --impl "cpp=build/hs-fsw-nav-replay" out/sil

Inputs are .hssens files, or directories searched recursively for them (a
SIL run directory holds sim/sensors.hssens), so a new scenario only needs its
logs under an input directory. --vector adds the reference vector's sensor
stream (vector_log.py). An --impl command gets
`--vehicle V --site S --nav N LOG OUTPUT` appended, unless it contains
{log} and {output} (and optionally {vehicle}, {site}, {nav}) placeholders.

Results go to --out: per log, the nav output of each implementation and one
JSON report per comparison; over all logs, summary.md (also printed) and
summary.json.

Exit code 0: every pair agrees on every log; 1: a pair differs;
2: a tool failed, or usage error.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import navfiles  # noqa: E402
import vector_log  # noqa: E402

ROOT = HERE.parent.parent
VECTOR_CASE = "reference-vector"


@dataclass(frozen=True)
class Impl:
    """A replay tool: writes the .hsnav of one sensor log."""

    name: str  # file stem of its outputs
    label: str
    command: tuple  # argv prefix, or argv with {log} {output} {vehicle} {site} {nav} placeholders
    has_stats: bool  # takes --stats PATH and -q like replay_ref.py and hs-nav-replay

    def argv(self, log: Path, output: Path, stats: Path, config: dict) -> list[str]:
        if any("{log}" in a for a in self.command):
            values = {"log": str(log), "output": str(output), **{k: str(v) for k, v in config.items()}}
            return [a.format(**values) for a in self.command]
        argv = list(self.command)
        for k in ("vehicle", "site", "nav"):
            argv += [f"--{k}", str(config[k])]
        if self.has_stats:
            argv += ["--stats", str(stats), "-q"]
        return argv + [str(log), str(output)]


@dataclass(frozen=True)
class Case:
    name: str
    log: Path


def case_name(relative: Path) -> str:
    """seed-0001/sim/sensors.hssens -> seed-0001; flights/a.hssens -> flights/a."""
    parts = list(relative.parts)
    if parts[-2:] == ["sim", "sensors.hssens"]:
        parts = parts[:-2]
    else:
        parts[-1] = Path(parts[-1]).stem
    return "/".join(parts)


def find_logs(inputs: list[Path]) -> list[Case]:
    cases = []
    for p in inputs:
        if p.is_dir():
            found = sorted(p.rglob("*.hssens"))
            if not found:
                raise FileNotFoundError(f"no .hssens file under {p}")
            for f in found:
                name = case_name(f.relative_to(p)) or p.resolve().name
                cases.append(Case(name, f))
        elif p.is_file():
            run_dir = p.name == "sensors.hssens" and p.parent.name == "sim" and p.parent.parent.name
            cases.append(Case(run_dir or p.stem, p))
        else:
            raise FileNotFoundError(f"{p} does not exist")
    seen: dict[str, int] = {}
    unique = []
    for c in cases:
        n = seen.get(c.name, 0) + 1
        seen[c.name] = n
        unique.append(c if n == 1 else Case(f"{c.name}-{n}", c.log))
    return unique


def records_identical(a: Path, b: Path) -> bool:
    """The two nav outputs hold the same record bytes (their headers name different writers)."""
    return a.read_bytes()[navfiles.FILE_HEADER_SIZE :] == b.read_bytes()[navfiles.FILE_HEADER_SIZE :]


def tail(text: str, lines: int = 5) -> str:
    return "\n".join(text.strip().splitlines()[-lines:])


def run_case(case: Case, impls: list[Impl], compare: Path, out: Path, config: dict, tolerance: float) -> dict:
    d = out / case.name
    d.mkdir(parents=True, exist_ok=True)
    result = {"name": case.name, "log": str(case.log), "replays": {}, "pairs": [], "errors": [], "warnings": []}
    ok = []
    for impl in impls:
        output, stats = d / f"{impl.name}.hsnav", d / f"{impl.name}.stats.json"
        output.unlink(missing_ok=True)
        stats.unlink(missing_ok=True)
        argv = impl.argv(case.log, output, stats, config)
        t0 = time.perf_counter()
        p = subprocess.run(argv, capture_output=True, text=True)
        replay = {"command": argv, "exit": p.returncode, "wall_s": time.perf_counter() - t0}
        if stats.is_file():
            replay["stats"] = json.loads(stats.read_text(encoding="utf-8"))
        result["replays"][impl.name] = replay
        result["warnings"] += [f"{impl.label}: {line.strip()}" for line in p.stderr.splitlines()
                               if "warning" in line]
        if p.returncode != 0 or not output.is_file():
            result["errors"].append(f"{impl.label} replay failed (exit {p.returncode}): {tail(p.stderr)}")
        else:
            ok.append(impl)
    for i, ref in enumerate(ok):
        for cand in ok[i + 1 :]:
            report = d / f"{cand.name}-vs-{ref.name}.json"
            report.unlink(missing_ok=True)
            argv = [str(compare), "--json", str(report), "--tolerance", repr(tolerance), "-q",
                    str(d / f"{ref.name}.hsnav"), str(d / f"{cand.name}.hsnav")]
            p = subprocess.run(argv, capture_output=True, text=True)
            pair = {"reference": ref.name, "candidate": cand.name, "label": f"{cand.label} vs {ref.label}",
                    "exit": p.returncode, "verdict": {0: "AGREE", 1: "DIFFER"}.get(p.returncode, "ERROR"),
                    "bit_identical": records_identical(d / f"{ref.name}.hsnav", d / f"{cand.name}.hsnav")}
            if report.is_file():
                pair["report"] = json.loads(report.read_text(encoding="utf-8"))
            if pair["verdict"] == "ERROR":
                result["errors"].append(f"{pair['label']}: hs-nav-compare failed (exit {p.returncode}): "
                                        f"{tail(p.stderr)}")
            result["pairs"].append(pair)
    return result


def fmt(x) -> str:
    if isinstance(x, str):
        return x
    return "0" if x == 0 else f"{x:.2e}"


def summary_markdown(results: list[dict], impls: list[Impl], tolerance: float) -> str:
    pairs = [(r, p) for r in results for p in r["pairs"]]
    differ = sum(p["verdict"] == "DIFFER" for _, p in pairs)
    errors = sum(len(r["errors"]) for r in results)
    if errors:
        verdict = f"**{errors} tool failure(s)**" + (f", {differ} comparison(s) differ" if differ else "")
    elif differ:
        verdict = f"**{differ} of {len(pairs)} comparisons differ**"
    else:
        verdict = f"all {len(pairs)} comparisons agree"
    lines = [
        "## Navigation cross-check (docs/nav.md section 8.3)",
        "",
        f"Implementations: {', '.join(i.label for i in impls)}. Tolerance {tolerance:g}. "
        f"{len(results)} sensor logs: {verdict}.",
        "",
        "Largest normalized difference over all frames (0: equal values); bit-identical: every record byte equal.",
        "",
        "| Log | Frames | Comparison | Result | State | Quaternion | Covariance | Bit-identical |",
        "|---|---:|---|---|---:|---:|---:|---|",
    ]
    for r, p in pairs:
        rep = p.get("report", {})
        m = rep.get("max_normalized", {})
        frames = rep.get("frames_compared", "")
        lines.append(
            f"| {r['name']} | {frames} | {p['label']} | {p['verdict']} | {fmt(m.get('state', ''))} | "
            f"{fmt(m.get('quaternion', ''))} | {fmt(m.get('covariance', ''))} | "
            f"{'yes' if p['bit_identical'] else 'no'} |"
        )
    firsts = [(r, p) for r, p in pairs if p.get("report", {}).get("first_difference_text")]
    if firsts:
        lines += ["", "First differences:", ""]
        lines += [f"- {r['name']}, {p['label']}: {p['report']['first_difference_text']}" for r, p in firsts]
    lines += ["", "Filter time per frame (each tool's own measurement around its filter step):", "",
              "| Log | " + " | ".join(f"{i.label} mean [us]" for i in impls) + " |",
              "|---|" + "---:|" * len(impls)]
    for r in results:
        cells = []
        for i in impls:
            s = r["replays"].get(i.name, {}).get("stats", {})
            mean = s.get("step_us", {}).get("mean", s.get("step_us_mean"))
            cells.append(f"{mean:.1f}" if isinstance(mean, (int, float)) else "")
        lines.append(f"| {r['name']} | " + " | ".join(cells) + " |")
    problems = [(r["name"], e) for r in results for e in r["errors"]]
    problems += [(r["name"], w) for r in results for w in r["warnings"]]
    if problems:
        lines += ["", "Tool failures and warnings:", ""]
        lines += [f"- {name}: {text}" for name, text in problems]
    return "\n".join(lines) + "\n"


def parse_impl(spec: str) -> Impl:
    name, sep, command = spec.partition("=")
    if not sep or not name.isidentifier() or not command.strip():
        raise argparse.ArgumentTypeError(f"--impl {spec!r}: expected NAME=COMMAND")
    if name in ("python", "rust"):
        raise argparse.ArgumentTypeError(f"--impl {spec!r}: {name} is built in")
    return Impl(name, name, tuple(shlex.split(command)), False)


def main(argv=None) -> int:
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release"
    p = argparse.ArgumentParser(description="Cross-check the nav filter implementations on sensor logs.")
    p.add_argument("inputs", nargs="*", type=Path, help=".hssens files or directories holding them")
    p.add_argument("--vector", action="store_true", help="also check the reference vector's sensor stream")
    p.add_argument("--out", type=Path, default=Path("out/nav-crosscheck"), help="output directory")
    p.add_argument("--rust", type=Path, default=target / "hs-nav-replay", help="hs-nav-replay executable")
    p.add_argument("--compare", type=Path, default=None, help="hs-nav-compare (default: next to --rust)")
    p.add_argument("--impl", type=parse_impl, action="append", default=[], metavar="NAME=COMMAND",
                   help="another replay tool, e.g. cpp=PATH (repeatable)")
    p.add_argument("--vehicle", type=Path, default=ROOT / "config" / "vehicle.toml")
    p.add_argument("--site", type=Path, default=ROOT / "config" / "site.toml")
    p.add_argument("--nav", type=Path, default=ROOT / "config" / "nav.toml")
    p.add_argument("--tolerance", type=float, default=1e-9, help="section 8.3 tolerance (default: 1e-9)")
    p.add_argument("--jobs", type=int, default=1, help="logs checked in parallel (default: 1)")
    args = p.parse_args(argv)
    compare = args.compare or args.rust.with_name("hs-nav-compare")
    for exe in (args.rust, compare):
        if not exe.is_file():
            print(f"crosscheck: {exe} does not exist (build it: cargo build --release -p hs-nav-replay)",
                  file=sys.stderr)
            return 2
    if not args.inputs and not args.vector:
        p.error("give sensor logs, directories or --vector")
    try:
        cases = find_logs(args.inputs)
    except FileNotFoundError as e:
        print(f"crosscheck: {e}", file=sys.stderr)
        return 2
    args.out.mkdir(parents=True, exist_ok=True)
    if args.vector:
        log = args.out / VECTOR_CASE / f"{VECTOR_CASE}.hssens"
        log.parent.mkdir(parents=True, exist_ok=True)
        log.write_bytes(vector_log.vector_sensor_log(json.loads(vector_log.VECTOR.read_text(encoding="utf-8"))))
        cases.append(Case(VECTOR_CASE, log))
    impls = [
        Impl("python", "Python reference", (sys.executable, str(HERE / "replay_ref.py")), True),
        Impl("rust", "Rust", (str(args.rust),), True),
        *args.impl,
    ]
    config = {"vehicle": args.vehicle, "site": args.site, "nav": args.nav}
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        results = list(pool.map(lambda c: run_case(c, impls, compare, args.out, config, args.tolerance), cases))
    text = summary_markdown(results, impls, args.tolerance)
    (args.out / "summary.md").write_text(text, encoding="utf-8")
    agree = all(p["verdict"] == "AGREE" for r in results for p in r["pairs"])
    failed = any(r["errors"] for r in results)
    summary = {
        "tolerance": args.tolerance,
        "implementations": [{"name": i.name, "label": i.label} for i in impls],
        "agree": agree and not failed,
        "cases": results,
    }
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(text, end="")
    return 2 if failed else 0 if agree else 1


if __name__ == "__main__":
    sys.exit(main())
