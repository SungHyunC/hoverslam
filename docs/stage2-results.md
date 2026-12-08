# Stage-2 results

Commit `3c1bb7ab88c7`, AMD Ryzen 7 7800X3D 8-Core Processor, Linux-6.18.58.1-microsoft-standard-WSL2-x86_64-with-glibc2.39; rustc 1.100.1 (20ddd0171 2026-11-25); c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0; Python 3.12.3. Commands, in order: `scripts/stage2-results.sh --jobs 4 --out out/stage2 --port-base 20000 --write-bounds --publish`; then `scripts/stage2-results.sh --jobs 4 --out out/stage2 --port-base 20000 --publish --only timing,summary`.

## Precision landing on TP-1 (under the bounds)

| Scenario | Seeds | Passed | Truth miss median / max | fsw-estimated miss median / max | Touchdown down median / max | Touchdown lateral median / max | Propellant LAND_AT → touchdown median (min-max) | Faults raised |
|---|---|---|---|---|---|---|---|---|
| Nominal (2.2 m/s) | 1-100 | 100/100 | 0.11 / 0.28 m | 0.05 / 0.13 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.5 (90.1-93.2) kg | none |
| Headwind 6 m/s | 1-50 | 50/50 | 0.09 / 0.30 m | 0.05 / 0.11 m | 0.51 / 0.53 m/s | 0.03 / 0.07 m/s | 91.4 (90.4-93.0) kg | none |
| Crosswind 6 m/s | 1-50 | 50/50 | 0.10 / 0.29 m | 0.06 / 0.14 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.4 (90.6-92.8) kg | none |

Faults raised: LOOP_OVERRUN is a wall-clock fault, so whether a run raises it depends on the host's load during the campaign; the bounds allow it. Any other fault fails the run.

## Regression bounds

| Scenario (seeds) | Quantity | Worst in the campaign | Bound |
|---|---|---|---|
| `precision_landing` (1-100) | truth miss | 0.283 m (seed 36) | 0.4 m |
|  | fsw-estimated miss | 0.134 m (seed 12) | 0.2 m |
|  | touchdown down | 0.528 m/s (seed 48) | 0.65 m/s |
|  | touchdown lateral | 0.082 m/s (seed 3) | 0.1 m/s |
| `precision_headwind` (1-50) | truth miss | 0.300 m (seed 36) | 0.45 m |
|  | fsw-estimated miss | 0.107 m (seed 28) | 0.15 m |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s |
|  | touchdown lateral | 0.074 m/s (seed 36) | 0.1 m/s |
| `precision_crosswind` (1-50) | truth miss | 0.285 m (seed 36) | 0.4 m |
|  | fsw-estimated miss | 0.143 m (seed 12) | 0.2 m |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s |
|  | touchdown lateral | 0.077 m/s (seed 3) | 0.1 m/s |

Margin rule (#15): fsw-estimated miss and touchdown speeds worst x 1.2, truth miss worst + 0.10 m, each rounded up to the next 0.05 (the truth miss capped at the scenario's 1.0 m limit). Campaigns:

* `precision_landing`, 100 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml --seeds 1-100 --jobs 4 --port-base 20000 --out out/stage2/precision/precision_landing --record-sensors`
* `precision_headwind`, 50 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_headwind.toml --sequence config/sequences/precision_landing.toml --seeds 1-50 --jobs 4 --port-base 22000 --out out/stage2/precision/precision_headwind --record-sensors`
* `precision_crosswind`, 50 runs: `scripts/sil.sh --no-build --scenario sim/scenarios/precision_crosswind.toml --sequence config/sequences/precision_landing.toml --seeds 1-50 --jobs 4 --port-base 24000 --out out/stage2/precision/precision_crosswind --record-sensors`

| Scenario (seeds) | Median of | Campaign medians over the salts | Bound |
|---|---|---|---|
| `precision_landing` (1-10) | truth miss | 0.087-0.139 m (largest: salt 15) | 0.17 m |
|  | fsw-estimated miss | 0.039-0.060 m (largest: salt 15) | 0.08 m |
| `precision_headwind` (1,2,3,6) | truth miss | 0.076-0.204 m (largest: salt 15) | 0.25 m |
|  | fsw-estimated miss | 0.032-0.067 m (largest: salt 9) | 0.09 m |
| `precision_crosswind` (1,2,3,6) | truth miss | 0.062-0.206 m (largest: salt 15) | 0.25 m |
|  | fsw-estimated miss | 0.019-0.069 m (largest: salt 9) | 0.09 m |

Median rule: each scenario's CI seeds flown once per sensor-noise salt (0-15; salt 0 is the unchanged noise), the largest campaign median x 1.2, rounded up to the next 0.01 m. hs_sil checks it over a campaign of at least 4 runs.


## Navigation

Reference filter against truth on the 200 precision flights (200 pass the flight check): touchdown horizontal nav error median 0.086 m, max 0.287 m; mean NEES per flight 2.85 to 8.95 (9 states), pooled 5.70; at most 0.00 % of a flight's frames above the 99.9 % chi-square bound; RMS position error 0.032 to 0.201 m.

* Cross-check, default configuration: Python reference, Rust, cpp on 65 logs (233097 frames); 195 pairwise comparisons, 195 bit-identical (699291 frame comparisons); 5 malformed logs refused by all; all agree.
* Cross-check, variant configuration: Python reference, Rust, cpp on 64 logs (233090 frames); 192 pairwise comparisons, 192 bit-identical (699270 frame comparisons); 0 malformed logs refused by all; all agree.

## Real time

18 sil-precision runs one at a time: cycle p99 780 to 830 µs, mean 89 µs (median); worst cycle (the first divert plan) 3.40 ms (precision_headwind seed 3) against the 10 ms budget; 0 overruns. Host load average (1 min) 0.36 before, 0.69 after: the cycle times are valid only on an idle host (below 1).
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
| 5 m/s | 10/10, 0.08 / 0.15 m | 10/10, 0.08 / 0.17 m |
| 10 m/s | 10/10, 0.10 / 0.17 m | 10/10, 0.10 / 0.21 m |
| 15 m/s | 10/10, 0.14 / 0.23 m | 10/10, 0.17 / 0.28 m |
| 20 m/s | 10/10, 0.21 / 0.32 m | 10/10, 0.25 / 0.39 m |
| 25 m/s | 10/10, 0.31 / 0.48 m | 10/10, 0.38 / 0.56 m |
| 30 m/s | 10/10, 0.46 / 0.75 m | 10/10, 0.61 / 0.79 m |
| 35 m/s | 7/10, 0.31 / 0.96 m (missed TP-1 by more than 1 m 3) | 7/10, 0.47 / 0.93 m (touchdown over the lateral limit 1, missed TP-1 by more than 1 m 2) |
| 40 m/s | 2/10, 0.67 / 0.98 m (missed TP-1 by more than 1 m 3, touchdown over the lateral limit 5) | 4/10, 0.44 / 0.97 m (touchdown over the lateral limit 4, missed TP-1 by more than 1 m 2) |

`tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs 4 --port-base 30000 --out out/stage2/wind`

## Figures

* `divert.svg`
* `gnss-bias.svg`
* `nav-error.svg`
* `precision_landing.gif`
* `sweep-landed.svg`
* `sweep-miss.svg`
* `tracks.svg`
