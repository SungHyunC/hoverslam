"""Stage-3 outcome classes (docs/fdir.md section 7.2) and the measurement-management replay.

One class per flight, judged at every contact through the simulator's `touchdown_envelope`
(summary.json's `pass.touchdown_ok` reads it), and mapped onto the Monte Carlo runner's
classes (#26):

| Class          | #26 class    | Safe                     |
|----------------|--------------|--------------------------|
| ON_TARGET      | on_target    | yes                      |
| SAFE_ELSEWHERE | degraded     | yes                      |
| REFUSED        | degraded     | yes (pad cases only)     |
| HARD_LANDING   | crash        | no                       |
| LOST           | crash        | no                       |
| FALSE_LANDED   | crash        | no                       |
| TIMEOUT        | timeout      | no                       |
| INVALID_RUN    | tool_failure | flown again, not counted |

Used by tools/sil/sil_fdir.py (the per-push sample) and tools/sil/montecarlo.py (the weekly
campaigns). Standard library only.
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402  (the telemetry enums)

ON_TARGET, SAFE_ELSEWHERE, REFUSED = "ON_TARGET", "SAFE_ELSEWHERE", "REFUSED"
HARD_LANDING, LOST, FALSE_LANDED = "HARD_LANDING", "LOST", "FALSE_LANDED"
TIMEOUT, INVALID_RUN = "TIMEOUT", "INVALID_RUN"
CLASSES = (ON_TARGET, SAFE_ELSEWHERE, REFUSED, HARD_LANDING, LOST, FALSE_LANDED, TIMEOUT, INVALID_RUN)
MC_CLASS = {
    ON_TARGET: "on_target", SAFE_ELSEWHERE: "degraded", REFUSED: "degraded",
    HARD_LANDING: "crash", LOST: "crash", FALSE_LANDED: "crash",
    TIMEOUT: "timeout", INVALID_RUN: "tool_failure",
}
SAFE = (ON_TARGET, SAFE_ELSEWHERE)
IMPACT_INFO = ("HARD_IMPACT", "IMPACT_SINK_RATE", "IMPACT_HORIZONTAL_SPEED", "IMPACT_TILT", "IMPACT_TIP_OVER")
# fsw's LANDED earlier than the simulator's first contact by more than this is #18's signature:
# LANDED reported above the ground. A real touchdown is confirmed after the contact.
FALSE_LANDED_MARGIN_S = 0.05

# The faults stage 3 adds (interface/messages.toml FaultCode 11-18), for FDIR-4.
STAGE3_FAULTS = ("IMU_DISAGREE", "GNSS_DISAGREE", "ALTIMETER_DISAGREE", "SENSOR_REDUNDANCY_LOW", "NAV_MONITOR",
                 "LEG_SENSOR_FAULT", "TOUCHDOWN_DISAGREE", "CHANNEL_ISOLATED")
# Wall-clock faults: in afap SIL they measure the host (docs/sil.md), never the flight.
HOST_FAULTS = ("LOOP_OVERRUN",)


def info_name(e: dict[str, Any]) -> str:
    """The InfoCode name of an INFO event as hs_sil decodes it (its numeric `code`)."""
    return hs_sil._name(hs_sil.INFO_CODES, int(e.get("code", 0))) if e.get("kind") == "INFO" else ""


def first_mode_entry(events: Sequence[dict[str, Any]], mode: str) -> float | None:
    """MET [s] of fsw's first MODE_CHANGE into `mode`, None if it never entered it."""
    return next((e["met_s"] for e in events if e.get("kind") == "MODE_CHANGE" and e.get("mode_to") == mode), None)


def modes_entered(events: Sequence[dict[str, Any]]) -> list[str]:
    return [e["mode_to"] for e in events if e.get("kind") == "MODE_CHANGE"]


def faults_raised(events: Sequence[dict[str, Any]]) -> list[str]:
    seen: list[str] = []
    for e in events:
        if e.get("kind") == "FAULT_RAISED" and e.get("fault") and e["fault"] not in seen:
            seen.append(e["fault"])
    return seen


# hs-fsw's exit codes that are not a crash of the flight software: a clean exit, and
# LOCKSTEP_LOST (hs-sim silent for 2 s: in afap pacing a stalled host).
FSW_EXIT_NOT_A_CRASH = (0, hs_sil.FSW_EXIT_LOCKSTEP_TIMEOUT)


def fsw_crash(result: dict[str, Any], summary: dict[str, Any] | None) -> str | None:
    """Why fsw died during the flight, from hs_sil's result (`fsw_exit`), or None.

    In afap pacing hs-sim cannot tell a crashed fsw from a stalled host: either way a frame
    goes unanswered and the run ends as `host_stall` (`fsw_timeout` in real time). fsw's own
    exit status tells them apart: a process killed by a signal (a negative return code) or
    exiting with an error after the flight began is the flight software failing, a vehicle
    outcome (LOST), never a tool failure. A triplex replica's injected crash is the fault
    under test of the triplex campaign, judged there by the vehicle; this is the simplex fsw.
    """
    rc = result.get("fsw_exit")
    if rc is None or rc in FSW_EXIT_NOT_A_CRASH or summary is None:
        return None
    if (summary.get("end") or {}).get("kind") not in ("host_stall", "fsw_timeout"):
        return None  # fsw outlived the flight: hs-sim ended the run on its own terms
    return f"fsw_crash (hs-fsw killed by signal {-rc})" if rc < 0 else f"fsw_crash (hs-fsw exit {rc})"


def lost_events(result: dict[str, Any], events: Sequence[dict[str, Any]] | None) -> list[str]:
    """Tool failures of fsw's event stream, from hs_sil's result: events fsw sent that the
    runner did not receive (UDP on a loaded host), or that fsw dropped from its queue. hs_sil
    checks this only for a bounds file's event gates; a class judged on events needs it always:
    a lost LANDED would read as TIMEOUT."""
    if events is None:
        return []
    m = result.get("metrics") or {}
    sent, dropped = m.get("events_sent"), m.get("events_dropped")
    out = []
    got = len({e.get("event_id") for e in events})
    if sent is None:
        out.append("fsw events: hs-fsw did not report how many events it sent")
    elif got != int(sent):
        out.append(f"fsw events: received {got} of {sent} sent")
    if dropped:
        out.append(f"fsw events: {dropped} dropped from fsw's event queue")
    return out


def classify(summary: dict[str, Any] | None, events: Sequence[dict[str, Any]] | None,
             tool_failures: Sequence[str] = (), crash: str | None = None) -> tuple[str, list[str]]:
    """(class, reasons) of one flight from the simulator's summary.json and fsw's events.

    The vehicle classes are the simulator's verdict (docs/fdir.md 7.2): every contact is
    judged through its touchdown limits, and fsw's own touchdown report (HARD_IMPACT, LANDED)
    never sets a class; self_report() compares the two. A run that ends with the vehicle at
    rest on the ground and the engine off (hs-sim's `landed`, or `settled_on_pad` for a
    vehicle that never flew: an abort before or at liftoff, its contacts in `pad_contacts`
    judged by hs-sim) is safe; TIMEOUT is a vehicle still airborne, or still under thrust,
    at the end.

    tool_failures: what the runner already knows went wrong with the tools (no summary, lost
    telemetry events, a relay failure); they make the run INVALID_RUN unless the vehicle's
    own outcome is already decided by the simulator's truth (a loss or a hard contact).
    crash: fsw_crash()'s reason when fsw died mid-flight: LOST, whatever hs-sim's end says.
    """
    if summary is None:
        return INVALID_RUN, list(tool_failures) or ["no summary.json"]
    end = (summary.get("end") or {})
    kind = end.get("kind")
    if crash:
        return LOST, [crash, f"hs-sim end: {kind}"]
    if kind in ("host_stall", "sim_error", "operator"):
        return INVALID_RUN, [f"hs-sim end: {kind}", *tool_failures]
    verdict = summary.get("pass") or {}
    flight = summary.get("flight") or {}
    if kind == "vehicle_lost" or verdict.get("vehicle_intact") is False:
        loss = end.get("loss")
        cls = HARD_LANDING if loss == "hard_touchdown" else LOST
        return cls, [f"vehicle lost ({loss})" if loss else "vehicle not intact"]
    td = summary.get("touchdown")
    if td and verdict.get("touchdown_ok") is not True:
        return HARD_LANDING, ["a contact outside the touchdown limits (touchdown_envelope)"]
    if events is None:
        return INVALID_RUN, list(tool_failures) or ["no fsw events"]
    if tool_failures:
        return INVALID_RUN, list(tool_failures)
    if not td and kind == "settled_on_pad":
        top = flight.get("max_altitude_m")
        contacts = summary.get("pad_contacts") or []
        if flight.get("liftoff_met_s") is None:
            where = "the feet never left the pad"
        else:
            where = (f"the base rose at most {top:.3f} m" if top is not None else "lifted off") + (
                f", {len(contacts)} contact(s) after liftoff within the limits" if contacts else "")
        if first_mode_entry(events, "LANDED") is None:
            return TIMEOUT, [f"at rest on the pad with the engine off but fsw never reported LANDED ({where})"]
        return SAFE_ELSEWHERE, [f"abort ended on the launch pad ({where})"]
    if not td:
        if flight.get("liftoff_met_s") is None:
            nacks = [e for e in events if e.get("kind") == "CMD_NACK"]
            if nacks and "ASCENT" not in modes_entered(events):
                return REFUSED, [f"LAUNCH refused (CMD_NACK code {nacks[0].get('code')})"]
            return TIMEOUT, ["never lifted off, and no command was refused"]
        return TIMEOUT, [f"no touchdown (hs-sim end: {kind})"]
    landed = first_mode_entry(events, "LANDED")
    contacts = summary.get("touchdowns") or [td]
    first_contact = float(contacts[0]["met_s"])
    if landed is not None and landed < first_contact - FALSE_LANDED_MARGIN_S:
        return FALSE_LANDED, [f"fsw LANDED at MET {landed:.2f} s, first contact at {first_contact:.2f} s"]
    notes: list[str] = []
    if landed is None:
        if kind != "landed":
            return TIMEOUT, ["fsw never confirmed the touchdown (no LANDED)"]
        # At rest within the limits with the engine off: fsw cut it on its own impact judgement.
        impacts = [info_name(e) for e in events if info_name(e) in IMPACT_INFO]
        notes = ["fsw did not report LANDED" + (f" ({', '.join(impacts)})" if impacts else "")]
    if verdict.get("landing_position_ok") is True and verdict.get("precision_landing_ok") is True:
        return ON_TARGET, notes
    land = summary.get("landing") or {}
    return SAFE_ELSEWHERE, [f"landed {land.get('miss_distance_m', math.nan):.2f} m from "
                            f"{land.get('target_pad_name', 'the target')}", *notes]


def self_report(summary: dict[str, Any] | None, events: Sequence[dict[str, Any]] | None) -> dict[str, bool] | None:
    """fsw's touchdown report against the simulator's verdict (reported, never a gate):
    `fsw_hard_impact` fsw raised HARD_IMPACT; `truth_outside` a contact outside the touchdown
    limits by the simulator's truth. None without a summary or events."""
    if summary is None or events is None:
        return None
    end = summary.get("end") or {}
    td = summary.get("touchdown")
    truth_outside = end.get("loss") == "hard_touchdown" or bool(
        td and (summary.get("pass") or {}).get("touchdown_ok") is not True)
    return {"fsw_hard_impact": any(info_name(e) == "HARD_IMPACT" for e in events),
            "truth_outside": truth_outside}


# ---------------------------------------------------------------------------------------------
# Measurement management, from the flight's own sensor log

# SENSOR_ISOLATED value: reason x 100 + kind x 10 + unit (tools/nav/mm_ref.py).
KINDS = {1: "IMU", 2: "GNSS", 3: "ALTIMETER"}
REASONS = {1: "CROSS_COMPARE", 2: "IMPLAUSIBLE", 3: "TIE_BREAK", 4: "CALIBRATION"}
UNITS = "ABC"


def decode_isolation(value: float) -> dict[str, Any]:
    v = int(round(value))
    return {"reason": REASONS.get(v // 100, str(v // 100)), "kind": KINDS.get(v // 10 % 10, str(v // 10 % 10)),
            "unit": UNITS[v % 10] if v % 10 < 3 else str(v % 10)}


def replay_management(replay: Path, sensor_log: Path, nav: Path, out_dir: Path,
                      vehicle: Path | None = None) -> dict[str, Any]:
    """Runs fsw's nav replay (hs-fsw-nav-replay) with management on over the flight's sensor log.

    fsw flies the same management code on the same frames (FDIR-2: Python, Rust and C++ give
    bit-identical management records), so the replay's events are the flight's: its
    isolations with their MET, which fsw telemeters as SENSOR_ISOLATED once the fsw FDIR PR
    sends them. Returns {"isolations": [...], "monitor": [...], "hsnav": path, "error": str|None}.
    """
    hsnav = out_dir / "replay.hsnav"
    stats = out_dir / "replay.json"
    cmd = [str(replay), "--nav", str(nav), "--stats", str(stats)]
    if vehicle is not None:
        cmd += ["--vehicle", str(vehicle)]
    cmd += [str(sensor_log), str(hsnav)]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    except (OSError, subprocess.TimeoutExpired) as e:
        return {"isolations": [], "monitor": [], "hsnav": None, "error": f"nav replay: {e}"}
    if p.returncode != 0:
        tail = (p.stderr.strip().splitlines() or [""])[-1]
        return {"isolations": [], "monitor": [], "hsnav": None, "error": f"nav replay exit {p.returncode}: {tail}"}
    data = json.loads(stats.read_text(encoding="utf-8"))
    events = (data.get("management") or {}).get("events") or []
    isolations = [{"met_s": e["met_us"] / 1e6, **decode_isolation(e["value"])}
                  for e in events if e.get("event") == "SENSOR_ISOLATED"]
    monitor = [{"met_s": e["met_us"] / 1e6, "flags": int(e["value"])}
               for e in events if e.get("event") == "NAV_MONITOR_CHANGE"]
    return {"isolations": isolations, "monitor": monitor, "hsnav": hsnav, "error": None}
