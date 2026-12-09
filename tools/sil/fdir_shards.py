#!/usr/bin/env python3
"""The job matrices of the Monte Carlo workflow (.github/workflows/montecarlo.yml).

Reads CAMPAIGNS (comma-separated; empty: all) and FLIGHTS (a range flown in one shard per
campaign; empty: every flight, in shards of SHARD_FLIGHTS) from the environment and prints,
for $GITHUB_OUTPUT, `stage2=<json>` (the stage-2 campaigns of tools/sil/montecarlo.py, one job
each), `shards=<json>` (the stage-3 shards: campaign, shard, flights) and `campaigns=<json>`
(the stage-3 campaigns, one merge job each) and `voter=true|false` (the voter overhead in real
time, tools/sil/voter_overhead.py, on its own runner: selected as `voter_overhead`). A shard of the sensor-fault campaign flies 300
flights and their 300 fault-free reference flights: about 15 to 20 min on a 4-core runner.
"""

from __future__ import annotations

import json
import os
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import triplex_campaign  # noqa: E402

STAGE2 = ("precision_nominal", "precision_relay_faults")
SHARD_FLIGHTS = {
    "fdir_sensor_faults": 300,
    "fdir_second_fault": 150,
    "fdir_pad": 100,
    "fdir_common_drift": 50,
    "fdir_relay_faults": 250,
    "fdir_control": 250,
    "triplex": 125,
}
VOTER = "voter_overhead"


def total(campaign: str) -> int:
    if campaign == "triplex":
        return triplex_campaign.FLIGHTS
    data = tomllib.loads((HERE / "campaigns" / "stage3" / f"{campaign}.toml").read_text(encoding="utf-8"))
    return int(data["campaign"]["flights"])


def shards(campaigns: list[str], flights: str) -> list[dict[str, str]]:
    out = []
    for c in campaigns:
        if c not in SHARD_FLIGHTS:
            raise SystemExit(f"fdir_shards: unknown campaign {c!r}; known: {', '.join(STAGE2 + tuple(SHARD_FLIGHTS) + (VOTER,))}")
        if flights:
            out.append({"campaign": c, "shard": "1", "flights": flights})
            continue
        n, size = total(c), SHARD_FLIGHTS[c]
        for i, a in enumerate(range(1, n + 1, size), 1):
            out.append({"campaign": c, "shard": str(i), "flights": f"{a}-{min(n, a + size - 1)}"})
    return out


def main() -> int:
    sel = [c.strip() for c in os.environ.get("CAMPAIGNS", "").split(",") if c.strip()] or [*STAGE2, *SHARD_FLIGHTS, VOTER]
    flights = os.environ.get("FLIGHTS", "").strip()
    stage3 = [c for c in sel if c not in STAGE2 and c != VOTER]
    print("stage2=" + json.dumps([c for c in sel if c in STAGE2]))
    print("shards=" + json.dumps(shards(stage3, flights)))
    print("campaigns=" + json.dumps(stage3))
    print("voter=" + json.dumps(VOTER in sel))
    return 0


if __name__ == "__main__":
    sys.exit(main())
