#!/usr/bin/env python3
"""Navigation cross-check: every filter implementation on the same sensor logs (docs/nav.md section 10.3).

For each sensor replay log, runs the Python reference (replay_ref.py), the
Rust filter (hs-nav-replay) and every replay tool given with --impl (the C++
filter of fsw), then applies the agreement test of section 8.3 with
hs-nav-compare to every pair: each implementation against the Python
reference, and the others against each other.

    scripts/nav-crosscheck.sh --vector --conformance --jobs 4 out/sil   # builds the Rust tools, then runs this
    python3 tools/nav/crosscheck.py --rust BIN/hs-nav-replay --compare BIN/hs-nav-compare --vector out/sil
    python3 tools/nav/crosscheck.py ... --impl "cpp=build/hs-fsw-nav-replay" out/sil

Inputs are .hssens files, or directories searched recursively for them (a
SIL run directory holds sim/sensors.hssens), so a new scenario only needs its
logs under an input directory. --vector adds the reference vector's sensor
stream (vector_log.py). --conformance adds the committed logs of the section
10.1 reading rules (conformance_logs.py): every implementation must refuse
the ones under testdata/conformance/refuse and read the ones under
testdata/conformance/read.

An --impl command gets `--vehicle V --site S --nav N LOG OUTPUT` appended,
unless it contains {log} and {output} (and optionally {vehicle}, {site},
{nav}) placeholders. Like replay_ref.py and hs-nav-replay it must exit with 0
when it wrote the output, with 1 when it refused the log (section 10.1)
without leaving an output, and with 2 on a usage or configuration error; and
its output must carry an implementation code of its own (section 10.2: 1 for
fsw's C++ filter). The Python reference must write 3 and the Rust filter 2.

Results go to --out: per log, the nav output of each implementation and one
JSON report per comparison; over all logs, summary.md (also printed) and
summary.json.

Exit code 0: every implementation read every input log and refused every log
it must refuse, and every pair agrees; 1: a pair differs, some
implementations refused an input log that others read, or an implementation
read a log it must refuse; 2: a tool failed (another exit code, no output, or
a wrong or shared implementation code), every implementation refused an input
log, or usage error.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import re
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import conformance_logs  # noqa: E402
import navfiles  # noqa: E402
import vector_log  # noqa: E402

ROOT = HERE.parent.parent
VECTOR_CASE = "reference-vector"
PLACEHOLDER = re.compile(r"\{(log|output|vehicle|site|nav)\}")


@dataclass(frozen=True)
class Impl:
    """A replay tool: writes the .hsnav of one sensor log."""

    name: str  # file stem of its outputs
    label: str
    command: tuple  # argv prefix, or argv with {log} {output} {vehicle} {site} {nav} placeholders
    has_stats: bool  # takes --stats PATH and -q like replay_ref.py and hs-nav-replay
    code: int | None = None  # the implementation code its outputs must carry; None: one no other uses

    def argv(self, log: Path, output: Path, stats: Path, config: dict) -> list[str]:
        if any("{log}" in a for a in self.command):
            values = {"log": str(log), "output": str(output), **{k: str(v) for k, v in config.items()}}
            # One pass per argument: braces in the substituted paths stay as they are.
            return [PLACEHOLDER.sub(lambda m: values[m.group(1)], a) for a in self.command]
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
    must_refuse: bool = False  # a section 10.1 log that every implementation must refuse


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
    return unique_names(cases)


def unique_names(cases: list[Case]) -> list[Case]:
    seen: dict[str, int] = {}
    unique = []
    for c in cases:
        n = seen.get(c.name, 0) + 1
        seen[c.name] = n
        unique.append(c if n == 1 else Case(f"{c.name}-{n}", c.log, c.must_refuse))
    return unique


def conformance_cases() -> list[Case]:
    logs = conformance_logs.committed()
    if not logs:
        raise FileNotFoundError(f"no conformance log under {conformance_logs.DIRECTORY}")
    return [Case(f"conformance/{name}", path, expect == "refuse") for name, (expect, path) in logs.items()]


def records_identical(a: Path, b: Path) -> bool:
    """The two nav outputs hold the same record bytes (their headers name different writers)."""
    return a.read_bytes()[navfiles.FILE_HEADER_SIZE :] == b.read_bytes()[navfiles.FILE_HEADER_SIZE :]


def implementation_code(path: Path) -> int:
    with open(path, "rb") as f:
        return navfiles.NavOutputHeader.decode(f.read(navfiles.FILE_HEADER_SIZE)).implementation


def tail(text: str, lines: int = 5) -> str:
    return "\n".join(text.strip().splitlines()[-lines:])


def run_case(case: Case, impls: list[Impl], compare: Path, out: Path, config: dict, tolerance: float) -> dict:
    d = out / case.name
    d.mkdir(parents=True, exist_ok=True)
    result = {"name": case.name, "log": str(case.log), "expect": "refuse" if case.must_refuse else "read",
              "replays": {}, "pairs": [], "differences": [], "errors": [], "warnings": []}
    read, refused = [], []
    codes: dict[int, Impl] = {i.code: i for i in impls if i.code is not None}
    for impl in impls:
        output, stats = d / f"{impl.name}.hsnav", d / f"{impl.name}.stats.json"
        output.unlink(missing_ok=True)
        stats.unlink(missing_ok=True)
        argv = impl.argv(case.log, output, stats, config)
        t0 = time.perf_counter()
        p = subprocess.run(argv, capture_output=True, text=True)
        replay = {"command": argv, "exit": p.returncode, "wall_s": time.perf_counter() - t0, "outcome": "failed"}
        result["replays"][impl.name] = replay
        if stats.is_file():
            replay["stats"] = json.loads(stats.read_text(encoding="utf-8"))
        result["warnings"] += [f"{impl.label}: {line.strip()}" for line in p.stderr.splitlines()
                               if "warning" in line]
        if p.returncode == 1 and not output.exists():
            replay["outcome"] = "refused"
            refused.append(impl)
            continue
        if p.returncode != 0 or not output.is_file():
            what = f"exit {p.returncode}" + (", no output" if p.returncode == 0 else "")
            result["errors"].append(f"{impl.label} replay failed ({what}): {tail(p.stderr)}")
            continue
        try:
            code = implementation_code(output)
        except (OSError, navfiles.FormatError) as e:
            result["errors"].append(f"{impl.label} wrote no valid nav output: {e}")
            continue
        replay["implementation"] = code
        owner = codes.get(code)
        if impl.code is not None and code != impl.code:
            result["errors"].append(f"{impl.label} wrote implementation code {code}, not {impl.code}")
        elif impl.code is None and owner is not None:
            result["errors"].append(f"{impl.label} wrote implementation code {code}, the code of {owner.label}: "
                                    "an implementation compared with itself cross-checks nothing")
        else:
            codes[code] = impl
            replay["outcome"] = "read"
            read.append(impl)
    exits = ", ".join(f"{i.label} exit {result['replays'][i.name]['exit']}" for i in impls)
    if case.must_refuse:
        for impl in read:
            result["differences"].append(f"{impl.label} read a log that section 10.1 requires to be refused "
                                         f"({exits})")
        return result
    if refused and read:
        result["differences"].append(f"refused by {', '.join(i.label for i in refused)} but read by "
                                     f"{', '.join(i.label for i in read)} ({exits})")
    elif refused and not result["errors"]:
        result["errors"].append(f"every implementation refused the log, so nothing was compared ({exits})")
    for i, ref in enumerate(read):
        for cand in read[i + 1 :]:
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


def final_stats(result: dict, impls: list[Impl]) -> dict | None:
    """Final status and counters of the first implementation that read the log and wrote stats."""
    for i in impls:
        s = result["replays"].get(i.name, {}).get("stats")
        if s and s.get("final_counts") and len(s["final_counts"]) == navfiles.NAV_COUNTS:
            return {"label": i.label, "status": s.get("final_status"), "counts": s["final_counts"]}
    return None


def display_path(p: Path) -> str:
    try:
        return Path(os.path.relpath(Path(p).resolve(), ROOT)).as_posix()
    except ValueError:  # another drive
        return str(p)


def summary_markdown(results: list[dict], impls: list[Impl], tolerance: float, config: dict) -> str:
    pairs = [(r, p) for r in results for p in r["pairs"]]
    differ = sum(p["verdict"] == "DIFFER" for _, p in pairs)
    mismatches = sum(len(r["differences"]) for r in results)
    errors = sum(len(r["errors"]) for r in results)
    problems = []
    if errors:
        problems.append(f"**{errors} tool failure(s)**")
    if differ:
        problems.append(f"**{differ} of {len(pairs)} comparisons differ**")
    if mismatches:
        problems.append(f"**{mismatches} refusal mismatch(es)**")
    refusals = [r for r in results if r["expect"] == "refuse"]
    verdict = ", ".join(problems) or f"all {len(pairs)} comparisons agree" + (
        f", and every implementation refused the {len(refusals)} logs it must refuse" if refusals else "")
    lines = [
        "## Navigation cross-check (docs/nav.md section 8.3)",
        "",
        f"Implementations: {', '.join(i.label for i in impls)}. Configuration: "
        f"{', '.join(display_path(config[k]) for k in ('vehicle', 'site', 'nav'))}. Tolerance {tolerance:g}. "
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
    finals = [(r, final_stats(r, impls)) for r in results]
    finals = [(r, s) for r, s in finals if s]
    if finals:
        lines += ["", "Final status and counters (of the first implementation that read the log; accepted / "
                      "rejected per gate):",
                  "", "| Log | Status | GNSS position | GNSS velocity | Altimeter | ZUPT | Late GNSS, altimeter | "
                      "Resets |", "|---|---|---:|---:|---:|---:|---:|---:|"]
        for r, s in finals:
            c = s["counts"]
            lines.append(f"| {r['name']} | {s['status']} | {c[0]} / {c[1]} | {c[2]} / {c[3]} | {c[4]} / {c[5]} | "
                         f"{c[8]} / {c[9]} | {c[6]}, {c[7]} | {c[10]} |")
        total = [sum(s["counts"][k] for _, s in finals) for k in range(navfiles.NAV_COUNTS)]
        lines.append(f"| all | | {total[0]} / {total[1]} | {total[2]} / {total[3]} | {total[4]} / {total[5]} | "
                     f"{total[8]} / {total[9]} | {total[6]}, {total[7]} | {total[10]} |")
    if refusals:
        lines += ["", "Logs that section 10.1 requires every implementation to refuse (exit codes):", "",
                  "| Log | " + " | ".join(i.label for i in impls) + " | Result |",
                  "|---|" + "---:|" * len(impls) + "---|"]
        for r in refusals:
            cells = [str(r["replays"].get(i.name, {}).get("exit", "")) for i in impls]
            ok = not r["differences"] and not r["errors"]
            lines.append(f"| {r['name']} | " + " | ".join(cells) + f" | {'refused' if ok else '**FAIL**'} |")
    mismatched = [(r["name"], m) for r in results for m in r["differences"]]
    if mismatched:
        lines += ["", "Refusal mismatches (section 10.1):", ""]
        lines += [f"- {name}: {text}" for name, text in mismatched]
    timed = [r for r in results if any("stats" in r["replays"].get(i.name, {}) for i in impls)]
    if timed:
        lines += ["", "Filter time per frame (each tool's own measurement around its filter step):", "",
                  "| Log | " + " | ".join(f"{i.label} mean [us]" for i in impls) + " |",
                  "|---|" + "---:|" * len(impls)]
        for r in timed:
            cells = []
            for i in impls:
                s = r["replays"].get(i.name, {}).get("stats", {})
                mean = s.get("step_us", {}).get("mean", s.get("step_us_mean"))
                cells.append(f"{mean:.1f}" if isinstance(mean, (int, float)) else "")
            lines.append(f"| {r['name']} | " + " | ".join(cells) + " |")
    failures = [(r["name"], e) for r in results for e in r["errors"]]
    if failures:
        lines += ["", "Tool failures:", ""]
        lines += [f"- {name}: {text}" for name, text in failures]
    warnings: dict[str, list[str]] = {}
    for r in results:
        for w in r["warnings"]:
            warnings.setdefault(w, []).append(r["name"])
    if warnings:
        lines += ["", "Warnings:", ""]
        for w, names in warnings.items():
            where = f"all {len(names)} logs" if len(names) > 1 and len(names) == len(results) else ", ".join(names)
            lines.append(f"- {where}: {w}")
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
    p.add_argument("--conformance", action="store_true",
                   help="also check every implementation against the section 10.1 logs of testdata/conformance")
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
    if not args.inputs and not args.vector and not args.conformance:
        p.error("give sensor logs, directories, --vector or --conformance")
    try:
        cases = find_logs(args.inputs)
        if args.conformance:
            cases += conformance_cases()
    except FileNotFoundError as e:
        print(f"crosscheck: {e}", file=sys.stderr)
        return 2
    args.out.mkdir(parents=True, exist_ok=True)
    if args.vector:
        log = args.out / VECTOR_CASE / f"{VECTOR_CASE}.hssens"
        log.parent.mkdir(parents=True, exist_ok=True)
        log.write_bytes(vector_log.vector_sensor_log(json.loads(vector_log.VECTOR.read_text(encoding="utf-8"))))
        cases.append(Case(VECTOR_CASE, log))
    cases = unique_names(cases)
    impls = [
        Impl("python", "Python reference", (sys.executable, str(HERE / "replay_ref.py")), True,
             navfiles.PYTHON_REFERENCE),
        Impl("rust", "Rust", (str(args.rust),), True, navfiles.RUST),
        *args.impl,
    ]
    config = {"vehicle": args.vehicle, "site": args.site, "nav": args.nav}
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        results = list(pool.map(lambda c: run_case(c, impls, compare, args.out, config, args.tolerance), cases))
    text = summary_markdown(results, impls, args.tolerance, config)
    (args.out / "summary.md").write_text(text, encoding="utf-8")
    failed = any(r["errors"] for r in results)
    differ = any(r["differences"] for r in results) or any(p["verdict"] != "AGREE" for r in results
                                                            for p in r["pairs"])
    summary = {
        "tolerance": args.tolerance,
        "configuration": {k: str(v) for k, v in config.items()},
        "implementations": [{"name": i.name, "label": i.label, "code": i.code} for i in impls],
        "agree": not failed and not differ,
        "cases": results,
    }
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(text, end="")
    return 2 if failed else 1 if differ else 0


if __name__ == "__main__":
    sys.exit(main())
