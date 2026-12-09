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
stream (vector_log.py) and the five cases of the measurement-management
vector (section 12.9, interface/nav/reference_vector_mm.json) as sensor logs
of three units each, replayed with management on: each case's nav.toml is
the given one with management.enabled = true and the case's overrides. On
those the Python reference, the Rust filter and every --impl tool declared
with NAME+management=COMMAND also write their management records (section
12.9, one JSON line per frame), which must be identical record by record
(compared as parsed JSON values: section 12.9), and, when the given
configuration is the one the vector was generated with, identical to the
vector's. An --impl tool that refuses management on as not implemented
(exit 2 saying so) is reported as not ported, not as a failure, unless
--require-management names it: then that, like any implementation named
there writing no management records, is a failure (exit 2).
--conformance adds the committed logs of the section
10.1 reading rules (conformance_logs.py): every implementation must refuse
the ones under testdata/conformance/refuse and read the ones under
testdata/conformance/read.

An --impl command gets `--vehicle V --site S --nav N LOG OUTPUT` appended
(and `--management PATH` before them on the management vector's logs, if
declared with NAME+management=COMMAND), unless it contains {log} and
{output} (and optionally {vehicle}, {site}, {nav}, {management})
placeholders; a {management} placeholder declares management records too. Like replay_ref.py and hs-nav-replay it must exit with 0
when it wrote the output, with 1 when it refused the log (section 10.1)
without leaving an output, and with 2 on a usage or configuration error; and
its output must carry an implementation code of its own (section 10.2: 1 for
fsw's C++ filter). The Python reference must write 3 and the Rust filter 2.

Results go to --out: per log, the nav output of each implementation and one
JSON report per comparison; over all logs, summary.md (also printed) and
summary.json.

Exit code 0: every implementation read every input log and refused every log
it must refuse, and every pair agrees; 1: a pair differs (filter or
management records), some
implementations refused an input log that others read, or an implementation
read a log it must refuse; 2: a tool failed (another exit code, no output, or
a wrong or shared implementation code), every implementation refused an input
log, or usage error.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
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
import make_reference_vector_mm as mm_vector  # noqa: E402
import navfiles  # noqa: E402
import replay_ref  # noqa: E402
import vector_log  # noqa: E402

ROOT = HERE.parent.parent
VECTOR_CASE = "reference-vector"
MM_VECTOR_PREFIX = "reference-vector-mm"
NOT_IMPLEMENTED = "not implemented"  # in the stderr of a tool that refuses management on (exit 2)
PLACEHOLDER = re.compile(r"\{(log|output|vehicle|site|nav|management)\}")


@dataclass(frozen=True)
class Impl:
    """A replay tool: writes the .hsnav of one sensor log."""

    name: str  # file stem of its outputs
    label: str
    command: tuple  # argv prefix, or argv with {log} {output} {vehicle} {site} {nav} placeholders
    has_stats: bool  # takes --stats PATH and -q like replay_ref.py and hs-nav-replay
    code: int | None = None  # the implementation code its outputs must carry; None: one no other uses
    management: bool = False  # writes management records (section 12.9) to --management PATH

    def argv(self, log: Path, output: Path, stats: Path, config: dict, management: Path | None = None) -> list[str]:
        """The command line; management: where to write the management records (given for
        tools that declare them, on the management vector's logs)."""
        if any("{log}" in a for a in self.command):
            values = {"log": str(log), "output": str(output), "management": str(management or ""),
                      **{k: str(v) for k, v in config.items()}}
            # One pass per argument: braces in the substituted paths stay as they are.
            return [PLACEHOLDER.sub(lambda m: values[m.group(1)], a) for a in self.command]
        argv = list(self.command)
        for k in ("vehicle", "site", "nav"):
            argv += [f"--{k}", str(config[k])]
        if self.has_stats:
            argv += ["--stats", str(stats), "-q"]
        if self.management and management is not None:
            argv += ["--management", str(management)]
        return argv + [str(log), str(output)]


@dataclass(frozen=True)
class Case:
    name: str
    log: Path
    must_refuse: bool = False  # a section 10.1 log that every implementation must refuse
    config: dict | None = None  # this case's vehicle, site and nav files instead of the given ones
    managed: bool = False  # management on: compare the management records too
    expected: tuple | None = None  # the management records the vector expects (JSON values)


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
        unique.append(c if n == 1 else Case(f"{c.name}-{n}", c.log, c.must_refuse, c.config, c.managed,
                                            c.expected))
    return unique


def conformance_cases() -> list[Case]:
    logs = conformance_logs.committed()
    if not logs:
        raise FileNotFoundError(f"no conformance log under {conformance_logs.DIRECTORY}")
    return [Case(f"conformance/{name}", path, expect == "refuse") for name, (expect, path) in logs.items()]


def toml_value(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(toml_value(e) for e in v) + "]"
    if isinstance(v, (int, float)):
        return repr(v)
    raise ValueError(f"no TOML form for {v!r}")


def managed_nav_toml(text: str, overrides: dict) -> str:
    """text (a nav.toml) with management.enabled = true and each overridden key's line replaced:
    every other line, comment and key stays as it is."""
    want = {("management", "enabled"): True}
    for section, keys in overrides.items():
        for key, value in keys.items():
            want[(section, key)] = value
    done, out, section = set(), [], None
    for line in text.splitlines(keepends=True):
        stripped = line.strip()
        m = re.fullmatch(r"\[([A-Za-z0-9_]+)\]\s*(#.*)?", stripped)
        if m:
            section = m.group(1)
        else:
            k = re.match(r"([A-Za-z0-9_]+)\s*=", stripped)
            if k and (section, k.group(1)) in want:
                key = (section, k.group(1))
                eol = "\r\n" if line.endswith("\r\n") else "\n" if line.endswith("\n") else ""
                line = f"{k.group(1)} = {toml_value(want[key])}{eol}"
                done.add(key)
        out.append(line)
    missing = set(want) - done
    if missing:
        raise ValueError(f"nav.toml lacks {', '.join(f'{s}.{k}' for s, k in sorted(missing))}")
    return "".join(out)


def mm_vector_cases(out: Path, config: dict) -> list[Case]:
    """The cases of the measurement-management vector (section 12.9) as sensor logs, each with
    its own nav.toml (the given one, management on, the case's overrides). A case expects the
    vector's management records when the given configuration yields the vector's parameters."""
    raw = json.loads(mm_vector.OUT.read_text(encoding="utf-8"))  # "nan" strings, as the replays write
    vector = mm_vector.load()
    layout = navfiles.message_layout("SensorFrame")
    vehicle_bytes, site_bytes = config["vehicle"].read_bytes(), config["site"].read_bytes()
    nav_text = config["nav"].read_bytes().decode("utf-8")
    cases = []
    for c, c_raw in zip(vector["cases"], raw["cases"]):
        d = out / MM_VECTOR_PREFIX / c["name"]
        d.mkdir(parents=True, exist_ok=True)
        nav = d / "nav.toml"
        nav.write_bytes(managed_nav_toml(nav_text, c["nav_overrides"]).encode("utf-8"))
        loaded = replay_ref.load_config(config["vehicle"], config["site"], nav)
        header = navfiles.SensorLogHeader(
            protocol_version=navfiles.protocol_version(),
            schema_hash=navfiles.schema_hash(),
            vehicle_hash=navfiles.config_hash(vehicle_bytes),
            site_hash=navfiles.config_hash(site_bytes),
            physics_rate_hz=1_000_000 // mm_vector.FRAME_US,
            fsw_rate_divider=1,
        )
        log = d / "sensors.hssens"
        log.write_bytes(navfiles.encode_sensor_log(
            header, (navfiles.encode_packet(layout, f, seq) for seq, f in enumerate(c["frames"]))))
        same_config = (mm_vector.json_safe(loaded.params.to_dict()) == c_raw["params"]
                       and mm_vector.json_safe(loaded.mgmt.to_dict()) == c_raw["management"])
        expected = tuple(c_raw["expected"]["management"]) if same_config else None
        cases.append(Case(f"{MM_VECTOR_PREFIX}/{c['name']}", log, False,
                          {**config, "nav": nav}, True, expected))
    return cases


def same_json(a, b) -> bool:
    """Equal JSON values (section 12.9): numbers of the same type (an integer is not equal to
    the same float) and value, with the sign of zero; everything else exactly. Key order and
    number spelling are not significant."""
    if isinstance(a, (bool, int, float)) or isinstance(b, (bool, int, float)):
        return type(a) is type(b) and a == b and (
            type(a) is not float or math.copysign(1.0, a) == math.copysign(1.0, b))
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same_json(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same_json(a[k], b[k]) for k in a)
    return type(a) is type(b) and a == b


def first_json_difference(a, b, path: str = "") -> str:
    if isinstance(a, dict) and isinstance(b, dict) and a.keys() == b.keys():
        for k in a:
            if not same_json(a[k], b[k]):
                return first_json_difference(a[k], b[k], f"{path}.{k}" if path else k)
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        for i, (x, y) in enumerate(zip(a, b)):
            if not same_json(x, y):
                return first_json_difference(x, y, f"{path}[{i}]")
    return f"{path or 'record'}: {json.dumps(a)} against {json.dumps(b)}"


def compare_management(reference: list, candidate: list) -> dict:
    """Section 12.9: management records identical, record by record, as parsed values."""
    for k, (a, b) in enumerate(zip(reference, candidate)):
        if not same_json(a, b):
            return {"identical": False, "records": len(reference),
                    "first_difference": f"record {k}: {first_json_difference(a, b)}"}
    if len(reference) != len(candidate):
        return {"identical": False, "records": len(reference),
                "first_difference": f"{len(reference)} records against {len(candidate)}"}
    return {"identical": True, "records": len(reference)}


def read_management(path: Path) -> tuple[list, bytes]:
    """The records of a --management file, and its bytes."""
    data = path.read_bytes()
    return [json.loads(line) for line in data.decode("utf-8").splitlines() if line.strip()], data


def records_identical(a: Path, b: Path) -> bool:
    """The two nav outputs hold the same record bytes (their headers name different writers)."""
    return a.read_bytes()[navfiles.FILE_HEADER_SIZE :] == b.read_bytes()[navfiles.FILE_HEADER_SIZE :]


def implementation_code(path: Path) -> int:
    with open(path, "rb") as f:
        return navfiles.NavOutputHeader.decode(f.read(navfiles.FILE_HEADER_SIZE)).implementation


def tail(text: str, lines: int = 5) -> str:
    return "\n".join(text.strip().splitlines()[-lines:])


def run_case(case: Case, impls: list[Impl], compare: Path, out: Path, config: dict, tolerance: float,
             required: frozenset = frozenset()) -> dict:
    """Runs every implementation on one log and compares them; required: the implementations
    that must write management records on a managed log."""
    d = out / case.name
    d.mkdir(parents=True, exist_ok=True)
    config = case.config or config
    result = {"name": case.name, "log": str(case.log), "expect": "refuse" if case.must_refuse else "read",
              "managed": case.managed, "replays": {}, "pairs": [], "management": [], "not_ported": [],
              "differences": [], "errors": [], "warnings": []}
    read, refused = [], []
    codes: dict[int, Impl] = {i.code: i for i in impls if i.code is not None}
    for impl in impls:
        output, stats = d / f"{impl.name}.hsnav", d / f"{impl.name}.stats.json"
        management = d / f"{impl.name}.management.jsonl" if case.managed and impl.management else None
        output.unlink(missing_ok=True)
        stats.unlink(missing_ok=True)
        if management is not None:
            management.unlink(missing_ok=True)
        argv = impl.argv(case.log, output, stats, config, management)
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
        if case.managed and p.returncode == 2 and not output.exists() and NOT_IMPLEMENTED in p.stderr:
            replay["outcome"] = "not ported"
            if impl.name in required:
                result["errors"].append(f"{impl.label} refused management on as not implemented, but "
                                        f"--require-management names it: {tail(p.stderr)}")
            else:
                result["not_ported"].append(impl.label)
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
        elif management is not None and not management.is_file():
            result["errors"].append(f"{impl.label} wrote no management records")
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
    managed = [i for i in read if case.managed and i.management]
    records, raw = {}, {}
    for impl in managed:
        try:
            records[impl.name], raw[impl.name] = read_management(d / f"{impl.name}.management.jsonl")
        except (OSError, ValueError) as e:
            result["errors"].append(f"{impl.label}: unreadable management records: {e}")
    managed = [i for i in managed if i.name in records]
    if case.managed:
        for impl in impls:
            if impl.name in required and impl.name not in records and result["replays"][impl.name]["outcome"] == "read":
                result["errors"].append(f"{impl.label} wrote no management records, but --require-management names it")
    for i, ref in enumerate(managed):
        for cand in managed[i + 1 :]:
            m = compare_management(records[ref.name], records[cand.name])
            m["bytes_identical"] = raw[ref.name] == raw[cand.name]
            result["management"].append({"label": f"{cand.label} vs {ref.label}", **m})
    if case.expected is not None:
        for impl in managed:
            m = compare_management(list(case.expected), records[impl.name])
            result["management"].append({"label": f"{impl.label} vs the vector", **m})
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
    mm = [(r, m) for r in results for m in r["management"]]
    mm_differ = sum(not m["identical"] for _, m in mm)
    problems = []
    if errors:
        problems.append(f"**{errors} tool failure(s)**")
    if differ:
        problems.append(f"**{differ} of {len(pairs)} comparisons differ**")
    if mismatches:
        problems.append(f"**{mismatches} refusal mismatch(es)**")
    if mm_differ:
        problems.append(f"**{mm_differ} of {len(mm)} management comparisons differ**")
    refusals = [r for r in results if r["expect"] == "refuse"]
    verdict = ", ".join(problems) or f"all {len(pairs)} comparisons agree" + (
        f", all {len(mm)} management comparisons identical" if mm else "") + (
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
    if mm:
        lines += ["", "Measurement management (section 12.9 vector, management on): every management record "
                      "identical as parsed JSON values; byte-identical: the two files' bytes equal (the "
                      "vector is stored compactly, so not applicable there).", "",
                  "| Log | Comparison | Records | Result | Byte-identical |", "|---|---|---:|---|---|"]
        for r, m in mm:
            b = m.get("bytes_identical")
            lines.append(f"| {r['name']} | {m['label']} | {m['records']} | "
                         f"{'identical' if m['identical'] else '**DIFFER**'} | "
                         f"{'' if b is None else 'yes' if b else 'no'} |")
        mm_firsts = [(r, m) for r, m in mm if not m["identical"]]
        if mm_firsts:
            lines += ["", "First management differences:", ""]
            lines += [f"- {r['name']}, {m['label']}: {m['first_difference']}" for r, m in mm_firsts]
        configured = [r for r in results if r["managed"]]
        if configured and not any(m["label"].endswith("vs the vector") for _, m in mm):
            lines += ["", "The given configuration is not the vector's: the replays are compared with each "
                          "other only."]
    not_ported = sorted({label for r in results for label in r["not_ported"]})
    if not_ported:
        lines += ["", f"Not ported (refused management on as not implemented, section 12): "
                      f"{', '.join(not_ported)}, on {sum(bool(r['not_ported']) for r in results)} logs."]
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
    """NAME=COMMAND, or NAME+management=COMMAND for a tool that writes management records
    (section 12.9) to --management PATH; a {management} placeholder declares them too."""
    name, sep, command = spec.partition("=")
    name, plus, what = name.partition("+")
    if not sep or not name.isidentifier() or not command.strip() or (plus and what != "management"):
        raise argparse.ArgumentTypeError(f"--impl {spec!r}: expected NAME=COMMAND or NAME+management=COMMAND")
    if name in ("python", "rust"):
        raise argparse.ArgumentTypeError(f"--impl {spec!r}: {name} is built in")
    argv = tuple(shlex.split(command))
    management = bool(plus) or any("{management}" in a for a in argv)
    return Impl(name, name, argv, False, management=management)


def main(argv=None) -> int:
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release"
    p = argparse.ArgumentParser(description="Cross-check the nav filter implementations on sensor logs.")
    p.add_argument("inputs", nargs="*", type=Path, help=".hssens files or directories holding them")
    p.add_argument("--vector", action="store_true",
                   help="also check the reference vectors' sensor streams (section 11.1, and 12.9 management on)")
    p.add_argument("--conformance", action="store_true",
                   help="also check every implementation against the section 10.1 logs of testdata/conformance")
    p.add_argument("--out", type=Path, default=Path("out/nav-crosscheck"), help="output directory")
    p.add_argument("--rust", type=Path, default=target / "hs-nav-replay", help="hs-nav-replay executable")
    p.add_argument("--compare", type=Path, default=None, help="hs-nav-compare (default: next to --rust)")
    p.add_argument("--impl", type=parse_impl, action="append", default=[], metavar="NAME[+management]=COMMAND",
                   help="another replay tool, e.g. cpp=PATH, or cpp+management=PATH if it writes management "
                        "records with --management PATH (repeatable)")
    p.add_argument("--require-management", action="append", default=[], metavar="NAME",
                   help="on the management vector's logs NAME must write management records: not ported or "
                        "none written is a failure (repeatable; python, rust or an --impl NAME)")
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
    config = {"vehicle": args.vehicle, "site": args.site, "nav": args.nav}
    if args.vector:
        try:
            cases += mm_vector_cases(args.out, config)
        except (OSError, ValueError, replay_ref.ConfigError) as e:
            print(f"crosscheck: the management vector: {e}", file=sys.stderr)
            return 2
    cases = unique_names(cases)
    impls = [
        Impl("python", "Python reference", (sys.executable, str(HERE / "replay_ref.py")), True,
             navfiles.PYTHON_REFERENCE, management=True),
        Impl("rust", "Rust", (str(args.rust),), True, navfiles.RUST, management=True),
        *args.impl,
    ]
    declared = {i.name: i.management for i in impls}
    for name in args.require_management:
        if name not in declared:
            print(f"crosscheck: --require-management {name}: no such implementation", file=sys.stderr)
            return 2
        if not declared[name]:
            print(f"crosscheck: --require-management {name}: {name} does not declare management records "
                  f"(--impl {name}+management=COMMAND)", file=sys.stderr)
            return 2
    required = frozenset(args.require_management)
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        results = list(pool.map(lambda c: run_case(c, impls, compare, args.out, config, args.tolerance, required),
                                cases))
    text = summary_markdown(results, impls, args.tolerance, config)
    (args.out / "summary.md").write_text(text, encoding="utf-8")
    failed = any(r["errors"] for r in results)
    differ = (any(r["differences"] for r in results)
              or any(p["verdict"] != "AGREE" for r in results for p in r["pairs"])
              or any(not m["identical"] for r in results for m in r["management"]))
    summary = {
        "tolerance": args.tolerance,
        "configuration": {k: str(v) for k, v in config.items()},
        "implementations": [{"name": i.name, "label": i.label, "code": i.code, "management": i.management}
                            for i in impls],
        "require_management": sorted(required),
        "agree": not failed and not differ,
        "cases": results,
    }
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(text, end="")
    return 2 if failed else 1 if differ else 0


if __name__ == "__main__":
    sys.exit(main())
