# Stage-2 results

Commit `81f1890 + the uncommitted phase-1 tree (draft)`, AMD Ryzen 7 7800X3D 8-Core Processor, Linux-6.18.58.1-microsoft-standard-WSL2-x86_64-with-glibc2.39; rustc 1.100.1 (20ddd0171 2026-11-25); c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0; Python 3.12.3. Command: `scripts/stage2-results.sh`.

## Precision landing on TP-1 (under the bounds)

| Scenario | Seeds | Passed | Truth miss median / max | fsw-estimated miss median / max | Touchdown down median / max | Touchdown lateral median / max | Propellant LAND_AT → touchdown median (min-max) | Faults raised |
|---|---|---|---|---|---|---|---|---|
| Calm | 1-100 | 100/100 | 0.11 / 0.39 m | 0.06 / 0.20 m | 0.51 / 0.53 m/s | 0.03 / 0.11 m/s | 91.6 (90.1-98.2) kg | LOOP_OVERRUN |
| Headwind 6 m/s | 1-50 | 50/50 | 0.10 / 0.30 m | 0.06 / 0.18 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.4 (90.4-93.4) kg | none |
| Crosswind 6 m/s | 1-50 | 50/50 | 0.10 / 0.29 m | 0.06 / 0.14 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.5 (90.6-94.1) kg | none |

## Regression bounds

| Scenario (seeds) | Quantity | Worst in the campaign | Bound | Before |
|---|---|---|---|---|
| `precision_landing` (1-100) | truth miss | 0.394 m (seed 25) | 0.5 m | 0.95 m |
|  | fsw-estimated miss | 0.199 m (seed 25) | 0.25 m | ungated |
|  | touchdown down | 0.528 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.106 m/s (seed 94) | 0.15 m/s | 0.25 m/s |
| `precision_headwind` (1-50) | truth miss | 0.300 m (seed 36) | 0.45 m | 0.95 m |
|  | fsw-estimated miss | 0.185 m (seed 45) | 0.25 m | ungated |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.076 m/s (seed 45) | 0.1 m/s | 0.25 m/s |
| `precision_crosswind` (1-50) | truth miss | 0.285 m (seed 36) | 0.4 m | 1 m |
|  | fsw-estimated miss | 0.143 m (seed 12) | 0.2 m | ungated |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.077 m/s (seed 3) | 0.1 m/s | 0.25 m/s |

Margin rule (#15): fsw-estimated miss and touchdown speeds worst x 1.2, truth miss worst + 0.10 m, each rounded up to the next 0.05 (the truth miss capped at the scenario's 1.0 m limit). Campaigns:

* `precision_landing`, 100 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml --seeds 1-100 --jobs 8 --port-base 44000 --out out/stage2-draft/precision/precision_landing --record-sensors`
* `precision_headwind`, 50 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_headwind.toml --sequence config/sequences/precision_landing.toml --seeds 1-50 --jobs 8 --port-base 46000 --out out/stage2-draft/precision/precision_headwind --record-sensors`
* `precision_crosswind`, 50 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_crosswind.toml --sequence config/sequences/precision_landing.toml --seeds 1-50 --jobs 8 --port-base 48000 --out out/stage2-draft/precision/precision_crosswind --record-sensors`


## Navigation

Reference filter against truth on the 200 precision flights (200 pass the flight check): touchdown horizontal nav error median 0.083 m, max 0.287 m; mean NEES per flight 2.85 to 8.84 (9 states), pooled 5.70; at most 0.00 % of a flight's frames above the 99.9 % chi-square bound; RMS position error 0.032 to 0.201 m.

* Cross-check, default configuration: Python reference, Rust, cpp on 65 logs (233115 frames); 195 pairwise comparisons, 195 bit-identical (699345 frame comparisons); 5 malformed logs refused by all; all agree.
* Cross-check, variant configuration: Python reference, Rust, cpp on 64 logs (233108 frames); 192 pairwise comparisons, 192 bit-identical (699324 frame comparisons); 0 malformed logs refused by all; all agree.

## Real time

18 sil-precision runs one at a time: cycle p99 1263 to 4096 µs, mean 198 µs (median); worst cycle (the first divert plan) 25.82 ms (precision_landing seed 5) against the 10 ms budget; 87 overruns. Host load average (1 min) n/a before, n/a after: the cycle times are valid only on an idle host (below 1).
Stack: 33336 bytes per cycle on the LAND_AT flight, 33352 on the fault flight, 31288 for the filter step, against a 65536-byte budget.
Allocations, no-alloc: 0 in 10000 cycles.
Allocations, no-alloc LAND_AT: 0 in 5000 cycles.
Allocations, no-alloc off-nominal: 0 in 10000 cycles.
Allocations, no-alloc guidance: 0 in 1256 cycles.

## Sensor faults (7 cases x seeds 1-3)

| Case | Flights landed | Final mode | Faults raised | Touchdown down / lateral max | Abort start to touchdown | Fault start to touchdown |
|---|---|---|---|---|---|---|
| receiver-jump-3s | 3/3 | LANDED | NAV_INVALID | 0.52 / 0.03 m/s | 0.02-0.12 m | 0.06-0.15 m |
| receiver-jump-permanent | 3/3 | LANDED | NAV_INVALID | 0.52 / 0.03 m/s | 0.03-0.15 m | 0.09-0.19 m |
| altimeter-plus-8m | 3/3 | LANDED | NAV_INVALID | 0.54 / 0.03 m/s | 0.02-0.16 m | 0.05-0.20 m |
| receiver-ramp-20s | 3/3 | LANDED | NAV_INVALID | 0.53 / 0.04 m/s | 0.42-0.70 m | 0.41-0.57 m |
| receiver-ramp-60s | 3/3 | LANDED | NAV_INVALID | 0.50 / 0.07 m/s | 0.05-0.09 m | 0.79-1.02 m |
| gnss-outage-3s | 3/3 | LANDED | GNSS_LOST | 0.52 / 0.03 m/s | 0.04-0.17 m | 0.10-0.19 m |
| gnss-outage-8s | 3/3 | LANDED | GNSS_LOST | 0.52 / 0.06 m/s | 0.03-0.11 m | 0.10-0.22 m |

## Wind envelope

| Wind | headwind landed, truth miss median / max | crosswind landed, truth miss median / max |
|---|---|---|
| 0 m/s | 10/10, 0.09 / 0.16 m | 10/10, 0.09 / 0.16 m |
| 5 m/s | 10/10, 0.08 / 0.15 m | 10/10, 0.09 / 0.17 m |
| 10 m/s | 10/10, 0.10 / 0.17 m | 10/10, 0.10 / 0.21 m |
| 15 m/s | 10/10, 0.14 / 0.23 m | 10/10, 0.18 / 0.28 m |
| 20 m/s | 10/10, 0.21 / 0.32 m | 10/10, 0.25 / 0.39 m |
| 25 m/s | 10/10, 0.31 / 0.48 m | 10/10, 0.42 / 0.56 m |
| 30 m/s | 10/10, 0.50 / 0.80 m | 10/10, 0.61 / 0.77 m |
| 35 m/s | 7/10, 0.31 / 0.96 m (missed TP-1 by more than 1 m 3) | 7/10, 0.47 / 0.93 m (touchdown over the lateral limit 1, missed TP-1 by more than 1 m 2) |
| 40 m/s | 2/10, 0.67 / 0.98 m (missed TP-1 by more than 1 m 3, touchdown over the lateral limit 5) | 4/10, 0.44 / 0.97 m (touchdown over the lateral limit 4, missed TP-1 by more than 1 m 2) |

`tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs 8 --port-base 30000 --out out/stage2-draft/wind`

## Figures

* `divert.svg`
* `gnss-bias.svg`
* `nav-error.svg`
* `precision_landing.gif`
* `sweep-landed.svg`
* `sweep-miss.svg`
* `tracks.svg`
