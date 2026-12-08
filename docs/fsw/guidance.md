# Powered-descent guidance

Onboard fuel-optimal guidance for stage 2: from the current position, velocity and mass,
fly to a target point and arrive there at the target velocity (zero for a gate or a pad),
upright. Fsw re-plans in flight, and a tracking law turns the plan into the thrust
direction and throttle that the stage-1 attitude controller and engine already take.

| Part | Header | Role |
|---|---|---|
| Solver | `guidance/socp.hpp` | Fixed-size primal-dual interior-point SOCP solver, resumable one iteration at a time |
| Problem | `guidance/pdg.hpp` | Builds the convexified problem for one time of flight; extracts and checks the trajectory |
| Planner | `guidance/pdg_planner.hpp` | Time-of-flight search over solves; splits the work across cycles |
| Divert manager | `guidance/divert.hpp` | Hold, first plan, re-plans, the reference for the current time |
| Tracker | `guidance/tracker.hpp` | Reference to thrust direction and throttle |
| LAND_AT guidance | `guidance/land_at.hpp` | Acceptance check, DIVERT (hold, plan, gate), TERMINAL_DESCENT, abandon, telemetry |
| Offline reference | `tools/guidance-ref` | The same problem solved with Clarabel; writes `fsw/tests/data/guidance_reference.toml` |

Everything onboard is sized at compile time: no heap, no exceptions, bounded loops,
bit-identical results for the same inputs (`NoAllocation.GuidancePlanningReplanningAndTrackingAllocateNothing`,
`GuidancePdg.WorkPerStepIsBoundedAndResultsAreDeterministic`).

## Problem

State: CoM position r and velocity v in the world ENU frame, mass m. Thrust T, gravity g.

```
minimize    ∫ ||T|| dt                       (propellant: ṁ = -||T|| / (Isp g0))
subject to  r̈ = T/m + g
            r(0), v(0), m(0) given;  r(tf) = r_target,  v(tf) = v_target
            T_min ≤ ||T|| ≤ T_max                     thrust magnitude (engine running)
            T_z ≥ ||T|| cos θ_max                     thrust tilt
            r_z − t_z ≥ tan γ ||r_xy − t_xy||         glide slope over the target
            ||d/dt (T/m)_xy|| ≤ j_max                 thrust-direction rate
            T_xy = 0 on the last interval             upright at the target
            m(tf) ≥ m_dry + m_reserve
```

The thrust bounds come from `config/vehicle.toml` (`max_thrust_n` times `throttle_min`
and `throttle_max`); fsw flies with a narrower band so that the tracker keeps throttle
margin (below). The tilt, glide-slope and rate limits are mission settings.

The **rate limit** is a standard thrust-rate constraint: it keeps the plan's thrust
direction from changing faster than the attitude loop can turn the vehicle. Without it the
optimum is bang-bang in direction (full tilt one way, then the other), which the vehicle
cannot follow; the tracked flights then arrived several metres off. With 2 m/s³ the plan
needs about 1.5 s to swing from one tilt limit to the other.

### Lossless convexification

The lower thrust bound makes the problem non-convex. Following Açıkmeşe and Ploen (2007)
and Blackmore, Açıkmeşe and Scharf (2010), with u = T/m, a slack σ ≥ ||u|| and z = ln m:

* dynamics become linear: r̈ = u + g, ż = −α σ with α = 1/(Isp g0);
* the thrust bounds become ρ1 e^−z ≤ σ ≤ ρ2 e^−z. Around the reference
  z0(t) = ln(m0 − α ρ2 t), the upper bound is replaced by its first-order expansion
  σ ≤ μ2 (1 − (z − z0)) (linear) and the lower bound by its second-order expansion
  σ ≥ μ1 (1 − δ + δ²/2), δ = z − z0 (a rotated second-order cone). Both expansions are
  conservative, so a solution always meets the true bounds;
* tilt and glide slope are linear and second-order-cone constraints.

At the optimum ||u|| = σ. That equality is what makes the relaxation lossless, and the
planner checks it (below), because near infeasibility it can fail.

### Discretization

N = 20 intervals of dt = tf/N, with u and σ held constant on each interval (zero-order
hold) and the dynamics propagated exactly. The upper thrust bound is applied at the start
of each interval (the heaviest point) and the lower bound at its end (the lightest point),
so both hold over the whole interval. The states are eliminated (condensed): position,
velocity and log-mass at every node are affine in the controls, so the only variables are

| Variables | Count |
|---|---|
| u_k (3 each), intervals 0..N−2 | 57 |
| σ_k, intervals 0..N−1 (the last interval is vertical: u = (0, 0, σ)) | 20 |
| e_r, e_v: terminal position and velocity miss (L1, componentwise) | 6 |
| s_g: glide-slope violation, s_m: final-mass shortfall | 2 |
| **n** | **85** |

| Constraint rows | Rows | Cones |
|---|---|---|
| Terminal miss ±(r_N − t) ≤ e_r, ±(v_N − t_v) ≤ e_v | 12 | |
| s_g ≥ 0, s_m ≥ 0, z_N + s_m ≥ ln m_min | 3 | |
| Upper thrust bound (linear), per interval | 20 | |
| Tilt cos θ σ_k ≤ u_z,k, intervals 0..N−2 | 19 | |
| ‖u_k‖ ≤ σ_k | 76 | 19 of dim 4 |
| Lower thrust bound (rotated cone) | 60 | 20 of dim 3 |
| Glide slope at nodes 1..N−1 (with s_g) | 57 | 19 of dim 3 |
| Rate limit ‖u_xy,k − u_xy,k−1‖ ≤ j dt, from the current thrust into interval 0 and down to the vertical last interval | 60 | 20 of dim 3 |
| **m** | **307** (54 linear) | **78** |

The objective is dt Σ σ_k plus the slack penalties (50 per metre, 50 per m/s, 50 per
metre of glide slope, 10⁴ per unit of log mass). With the slacks the problem is always
strictly feasible, which the interior-point method relies on; the penalties exceed the
multipliers of the hard constraints, so a feasible problem has zero slack at the optimum
(exact penalty). A solution with non-zero slack is how infeasibility is detected and
classified:

| Reason bit | Meaning | Detected by |
|---|---|---|
| `kPdgUnreachable` | terminal position or velocity cannot be met | e_r > 0.05 m or e_v > 0.05 m/s |
| `kPdgGlideSlope` | the glide-slope cone cannot be respected | s_g > 0.05 m |
| `kPdgPropellant` | not enough propellant above the reserve | s_m > 0.1 kg, or m0 ≤ m_min before solving |
| `kPdgInvalidInput` | non-finite or out-of-range input or limits | before solving |
| `kPdgSolverFailure` | no solve of the search converged | solver status |
| `kPdgConstraintCheck` | the propagated trajectory breaks a true constraint | `check_pdg_trajectory` |

Every result, feasible or not, is finite and bounded: an infeasible plan carries the best
slack-minimizing trajectory for diagnosis, never NaN (`GuidancePdg.InfeasibleTargets…`,
`GuidancePdg.InvalidInputs…`, `GuidancePdg.RandomStates…`).

## Solver

`SocpSolver<MaxVars, MaxRows, MaxCones>` solves min cᵀx s.t. Gx + s = h, s in a product
of the nonnegative orthant and second-order cones. It is the infeasible-start primal-dual
method of the CVXOPT cone solvers (Vandenberghe 2010) without equality constraints:

* Nesterov-Todd scaling, Mehrotra predictor-corrector, step to 0.99 of the cone boundary;
* the reduced KKT system is solved with the normal equations (W⁻¹G)ᵀ(W⁻¹G) by a dense
  Cholesky factorization (85 × 85). The normal matrix is accumulated per block (one row
  or one cone) over that block's column pattern, computed once per problem; condensing
  makes G dense in places, so this is the dominant cost;
* two passes of iterative refinement on each solve. No static regularization: it stalled
  the dual residual at 1e-6 relative. Instead a pivot below 1e-15 of the largest diagonal
  is floored;
* rows are equilibrated (each linear row, and each cone as a whole, to unit norm);
* stopping: primal and dual residuals ≤ 1e-8 relative, gap ≤ 1e-8 absolute or relative;
  at most 40 iterations per solve. The planner also accepts an iterate that hit the
  iteration limit or a numerical error with residuals < 1e-6 and a relative gap < 1e-4.
  On a numerical error the last finite iterate is kept.

The solver is a state machine: `start()` and each `iterate()` are one unit of work each.
The cost of a unit depends only on the dimensions and the sparsity pattern, not on the
data. Tests: `GuidanceSocp.*` (LP, SOCP, mixed, invalid input, iteration limit).

## Time of flight and the work bound

For a fixed tf the problem is convex; tf itself is chosen by a golden-section search over
the propellant (penalized cost) of the solves. The bracket comes from an analytic estimate:
per channel (along-track, cross-track, vertical) the minimum time of a double integrator
with the available acceleration, t_est the largest. The search runs over
[0.7 t_est, 1.5 t_est + 2 s], clamped to [2, 60] s, with 10 evaluations. The reference tool
scans every case on a 0.1 s grid and finds one local minimum in each, so golden section
applies.

A solve whose propagated thrust leaves the true bounds by more than 2 N
(1e-4 of T_max) is a lossy relaxation and is discarded (cost +∞).

Work bound: 10 evaluations × (1 + 40) units = **410 units per plan**. The random set
(300 problems) needs at most 249, the reference cases at most 301.

### Time budget

The fsw cycle is 10 ms; a stage-1 cycle takes about 30 µs. The planner runs inside the
cycle with a fixed number of units per cycle, so it never adds more than that many units'
worth of time to any cycle: **12** (`first_plan_units_per_cycle`) for the first plan, while
DIVERT holds the hover and nothing else is being planned, and **4** (`units_per_cycle`)
for re-plans while a plan is flown. `GuidancePdg.WorkUnitAndPerCycleTimesAreBoundedAndReported`
times every unit of 116 complete plans (the 16 reference cases and 100 random ones). The
unit sequence is deterministic, so it runs three times and keeps each unit's fastest time,
which removes preemption by the host OS; the raw maximum is printed too.

| WSL2, g++ 13.3, RelWithDebInfo | Mean | p99 | Max |
|---|---|---|---|
| One unit (a problem build or one interior-point iteration) | 155 µs | 174 µs | 205 µs |
| Added to a cycle while a plan is in progress (4 units) | 613 µs | 653 µs | 685 µs |
| Whole guidance step per cycle in the closed-loop flights (divert manager + tracker, every cycle, planning or not; wall clock) | 42 µs | 640–680 µs | 720–860 µs |

The raw unit maximum, with preemption, was 2.3 ms in this run and up to 4.7 ms in others;
that is the host, not the code (the same unit's fastest of three runs is never above
0.25 ms). The test asserts the per-cycle maximum stays under 5 ms in release builds.

Planning latency follows from the work bound, not from how fast a given solve converges:
the first plan starts ⌈410/12⌉ + 1 = 36 cycles (**0.36 s**) after the divert begins (with
4 units per cycle it was 104 cycles, 1.04 s), and a re-plan (4 solves, 164 units) starts
42 cycles (0.42 s) after it is requested. The latency is fixed, so the plan start time is
known in advance and the state at that time can be predicted.

12 units at the worst measured unit time (0.29 ms in the latest run of the timing test:
mean 178 µs, p99 253 µs) add at most 3.5 ms to a cycle, for 0.36 s. That leaves more than
6 ms of the 10 ms cycle for the rest of the GNC step, the stage-2 navigation filter
included. Measured in the SIL flights (below; whole fsw cycle, SensorFrame in to
ActuatorCommand out): p99 ≤ 0.8–1.1 ms, maximum 3.0–3.8 ms per run with one 9.2 ms host
outlier in ten runs, no overrun. The 4-unit re-plan cycles stay under 1.1 ms.

The budget is met with a large margin, so the E-guidance fallback the design allowed for
was not needed and was not built.
If a slower processor needed one, the place for it is `DivertGuidance`: fly a closed-form
law while the first plan is computed.

## Divert manager

`DivertGuidance` runs a divert:

1. **Hold.** On `begin()` the vehicle holds its current point while the first plan is
   computed (0.36 s), and that plan starts from the hold point at rest, at the fixed latency,
   with the mass reduced by the hover propellant over the latency. The hover is held until
   the plan is ready: in the closed-loop flights the vehicle moves less than 0.03 m
   meanwhile (`LandAt.*`, "hold drift").
2. **Track.** The reference is the active plan sampled at the current time. Its horizontal
   thrust feedforward is sampled **0.7 s ahead** (`thrust_lead_s`): the attitude loop needs
   about that long to turn the vehicle, and without the lead the vehicle lagged the plan by
   2–3 m. Only the horizontal part leads; the throttle responds within 0.1 s, and leading it
   too pulled the arrival 0.5 m low.
3. **Re-plan.** Every 2 s, while more than 3 s are left, a re-plan starts from the state
   predicted at its start time (today's estimate carried along the active plan over the
   latency) with the active plan's thrust as the rate limit's starting point. It searches tf
   in [T, T + 2 s], T the active plan's time left, with 4 solves: a vehicle that lags its plan
   cannot always arrive on the original schedule, and a fixed-tf re-plan was rejected as
   unreachable in most flights. An infeasible re-plan is reported and the active plan is
   kept.
4. **Arrive.** Past the end of the plan, the reference is the plan's terminal point.

## Tracker

`PlanTracker` is a PD + integral law on top of the plan's feedforward:

```
a_cmd = u_ref + Kp (r_ref − r) + Kd (v_ref − v) + ∫     (horizontal Kp 0.6, Kd 1.4, Ki 0.05;
                                                           vertical   Kp 1.2, Kd 2.0, Ki 0.25)
```

with the correction limited to 4 m/s². The horizontal part is scaled down until a_cmd is
within 16° of vertical (the vertical channel has priority). The thrust direction goes to the
stage-1 attitude controller, and the throttle is T = m a_cmd,z / cos(current tilt) as in the
stage-1 vertical law, clamped to the engine range. The integrator freezes while the throttle
or tilt limit is pushing in the direction of the error. Stiffer horizontal gains (1.0/2.0 and
1.2/2.2) were tried and made tracking worse: the outer loop is limited by the attitude
loop's bandwidth.

## Flight configuration

`[divert]` in `fsw/config/fsw.toml`:

| Setting | Key | Value | Why |
|---|---|---|---|
| Plan thrust band | `plan_throttle_min`, `plan_throttle_max` | 0.45 – 0.85 of max thrust | throttle margin for the tracker (engine range 0.40 – 1.00) |
| Plan tilt | `plan_max_tilt_rad` | 10° | the tracker may tilt to 16°; at 12° the margin was too small to correct the lag (below) |
| Tracker tilt | `tracker_max_tilt_rad` | 16° | below the 20° ATTITUDE_LIMIT fault |
| Glide slope | `glide_slope_rad` | 10° | |
| Thrust-direction rate | `max_lateral_jerk_mps3` | 2 m/s³ | the attitude loop's turn rate (below) |
| Horizontal thrust lead | `thrust_lead_s` | 0.7 s | the attitude loop's lag (below) |
| Planner work | `units_per_cycle` | 4 units per cycle | re-plans; 0.7 ms mean added per cycle |
| First-plan work | `first_plan_units_per_cycle` | 12 units per cycle | 0.36 s latency; at most 3.5 ms added per cycle while the hover is held |
| Re-plan period | `replan_period_s` | 2 s | |
| Gate | `gate_height_m`, `gate_radius_m`, `gate_speed_mps` | 8 m above the pad; within 1 m and 0.5 m/s | DIVERT → TERMINAL_DESCENT |
| Gate timeout | `gate_timeout_s` | 10 s after the plan ends | else DIVERT_ABANDONED (4) |
| Launch-pad margin | `launch_pad_margin_m` | 1 m beyond the landing zone | LAUNCH position check (ICD §8.1) |

## Tracking: why each workaround is there

The plan is fuel-optimal for a point mass; the vehicle turns its thrust with an attitude
loop that needs about 0.7 s to follow a new direction. Three settings bridge the gap. Each
test below flies two divert scenarios (50 m east with noise and a 3.6 m/s wind against the
divert; diagonal, noise-free) with one workaround removed and compares them with the
shipped configuration (`fsw/tests/test_guidance_tracking.cpp`):

| Configuration | Max tracking error | Arrival speed at the gate | Hold error after arrival | Max tilt |
|---|---|---|---|---|
| Shipped (rate limit 2 m/s³, lead 0.7 s, plan tilt 10°) | 1.23 / 1.16 m | 0.09 / 0.09 m/s | 0.75 / 0.83 m | 14.5° / 13.6° |
| No rate limit | 3.08 / 2.95 m | 0.54 / 0.49 m/s | 1.17 / 1.36 m | 15.9° / 15.9° |
| No thrust lead | 1.30 / 1.30 m | 0.47 / 0.48 m/s | 1.41 / 1.52 m | 15.0° / 14.9° |
| Plan tilt 12° | 1.59 / 1.54 m | 0.30 / 0.26 m/s | 0.85 / 1.03 m | 15.2° / 14.7° |
| Plan tilt 16° (no margin) | 2.64 / 2.57 m | 0.52 / 0.52 m/s | 1.26 / 1.07 m | 17.8° / 17.2° |

* **Thrust-direction rate limit, 2 m/s³** (`WithoutTheJerkLimitThePlanCannotBeFollowed`):
  without it the optimum swings the thrust faster than the vehicle can turn; the tracking
  error more than doubles and the vehicle reaches the gate at the gate's capture speed.
* **0.7 s horizontal thrust lead** (`WithoutTheThrustLeadTheVehicleOvershootsTheGate`):
  without it the braking tilt comes late; the arrival speed is five times higher and the
  vehicle overshoots the gate by twice as much.
* **10° plan tilt under a 16° tracker tilt** (`ThePlanNeedsTiltMarginBelowTheTracker`): with
  less margin the tracker has no tilt left to correct the lag; at 16° the vehicle tilts past
  17°, 3° from the ATTITUDE_LIMIT fault.

## LAND_AT in the flight computer

`LandAtGuidance` (`guidance/land_at.hpp`) is what the flight computer flies in DIVERT and
TERMINAL_DESCENT. Mode rules and telemetry are in docs/icd.md §7–§9 and docs/fsw/README.md.

### Accepting LAND_AT

The command is acked or nacked in the cycle it arrives, but the first plan takes 0.36 s, so
the acceptance check (`check_target`) uses **necessary conditions only**: bounds that every
feasible trajectory satisfies, so it never refuses a target the full plan could reach.
A target it passes may still be infeasible; DIVERT then ends in DIVERT_ABANDONED (below).
With the plan's limits (thrust T_min…T_max, tilt θ, final mass m_min = dry + reserve) and
the current CoM state r0, v0, m0, target r_g = pad + (0, 0, gate height + CoM height), v_g = 0:

1. **Input.** Finite, in range (the planner's own input check): else `kPdgInvalidInput`.
   m0 ≤ m_min: `kPdgPropellant`.
2. **Time of flight.** Horizontally the thrust acceleration is at most
   A_h = T_max sin θ / m_min, so covering the horizontal distance D with the current
   horizontal speed v_h (counted as if it pointed at the target) takes at least
   t_h = (√(v_h² + 2 A_h D) − v_h) / A_h. Vertically the same with
   A_up = T_max / m_min − g upward and A_dn = g − T_min cos θ / m0 downward (no bound when
   it is not positive). t_min = max(t_h, t_v) above the search's longest time of flight
   (60 s): `kPdgUnreachable`.
3. **Propellant.** Over any tf ≥ t_min, ∫‖u‖ dt ≥ ∫u_z dt = (v_g,z − v0,z) + g tf, and
   ‖u‖ ≥ T_min / m0 since m ≤ m0. With L the larger of the two at t_min, the final mass
   is at most m0 exp(−L / (Isp g0)); below m_min: `kPdgPropellant`.

Every bound only gets looser from the current state to the state the plan actually starts
from (at rest after the hold, lighter by the hover propellant), so the check stays
necessary for that plan too. The glide slope is not checked: the start point is exempt from
the cone, and a sound bound for it would need the whole trajectory. That is the case the
fast check passes and the plan refuses: a pad 100 m away from a 20 m hover is below the
gate's 10° cone (`LandAt.PlanInfeasibleAfterTheFastCheckAbandonsAndDescendsWhereItIs`).
The nack's `value` carries the reason bits.

### DIVERT

1. Hold the hover while the first plan is computed (12 units per cycle, 0.36 s); status
   NONE, no plan id.
2. Fly the plan to the gate, 8 m above the pad at rest, re-planning every 2 s (above). The
   attitude controller's tilt limit is the tracker's 16° in DIVERT and TERMINAL_DESCENT.
3. Gate captured (plan ended, within 1 m horizontally of the gate, slower than 0.5 m/s):
   → TERMINAL_DESCENT.
4. Abandon → DESCENT with DIVERT_ABANDONED and the reason in the value: 1 the first plan
   is infeasible, 2 its solver failed or its input was invalid, 3 nav DEGRADED (decided by
   the flight computer), 4 the gate is not captured within 10 s of the plan's end. A
   rejected re-plan is not an abandon: the active plan is kept. DESCENT starts from the
   measured state, so the vehicle stops and lands where it is.

### TERMINAL_DESCENT

The reference descends vertically over the pad centre with the stage-1 DESCENT profile
(rate 0.5/s × height, at most 2 m/s, 0.5 m/s for the last metre, 1 m/s² rate limit) from the
height and sink rate at the gate. The same tracker follows it, so the horizontal error at
the gate (0.7–0.9 m in the flights below) is nulled on the way down, and its wind
integrator, carried over from DIVERT, keeps the vehicle over the pad. Integrators stop
below 0.2 m base height. Touchdown is assessed as in DESCENT, HARD_IMPACT included.

### Telemetry

`guidance_status` is the status of the latest completed solve (SOLVED when it converged,
SUBOPTIMAL when accepted near-converged, INFEASIBLE, or FAILED for a solver failure or
invalid input), NONE while the first plan is computed and outside the two modes.
`guidance_plan_id` increments with every plan adopted. `time_to_go_s` is the plan's time
left plus the terminal descent from the gate (11.6 s from 8 m), or the profile's time left
in TERMINAL_DESCENT. The predicted touchdown is the plan's end point over the pad.
`GuidancePlan` carries nodes 0, 2, …, 20 of the plan as base-centre positions and the
touchdown point on the pad at the end, 12 points; times are from the plan's start.

## Verification

**Against the reference.** `tools/guidance-ref` builds the same discretized problem with
explicit states and hard constraints and solves it with Clarabel, scans tf on a 0.1 s grid,
refines with golden section, and also solves an N = 100 discretization as an estimate of the
continuous-time optimum. `cargo run --release -p guidance-ref` regenerates the reference
after a change to the cases or the formulation; `cargo test -p guidance-ref` fails if the
committed file no longer matches. The cases (`fsw/tests/data/guidance_cases.toml`) use the
vehicle's full throttle range, a 12° tilt, a 10° glide slope and a 2 m/s³ rate limit.

* At the reference's tf the onboard solve matches its propellant to 1e-4 relative
  (`GuidancePdg.MatchesTheReferenceAtTheSameTimeOfFlight`).
* With its own tf search, the onboard plan is within **1 %** of the reference optimum
  (`GuidancePdg.TimeOfFlightSearchIsWithinOnePercentOfTheOptimum`), and every plan passes the
  true-constraint check:

| Case | Reference tf | Reference propellant | Onboard tf | Onboard propellant | Excess | Solves / iterations | N = 100 estimate |
|---|---|---|---|---|---|---|---|
| divert_50m_from_hover | 10.24 s | 44.96 kg | 10.28 s | 45.06 kg | +0.24 % | 10 / 147 | 44.65 kg, 10.17 s |
| divert_50m_diagonal | 10.20 s | 44.76 kg | 10.23 s | 44.86 kg | +0.22 % | 10 / 148 | 44.45 kg, 10.12 s |
| divert_drifting_in_wind | 10.14 s | 43.61 kg | 10.20 s | 43.80 kg | +0.44 % | 10 / 154 | 43.30 kg, 10.06 s |
| replan_mid_divert | 5.92 s | 26.13 kg | 5.93 s | 26.17 kg | +0.16 % | 10 / 167 | 25.75 kg, 5.83 s |
| short_hop | 5.43 s | 23.90 kg | 5.43 s | 23.91 kg | +0.03 % | 10 / 148 | 23.89 kg, 5.43 s |
| long_divert_120m | 15.13 s | 68.84 kg | 15.16 s | 68.94 kg | +0.16 % | 10 / 157 | 68.35 kg, 15.02 s |
| descending_fast | 9.11 s | 43.75 kg | 9.18 s | 43.98 kg | +0.53 % | 10 / 148 | 43.47 kg, 9.05 s |
| to_the_ground | 7.07 s | 31.15 kg | 7.09 s | 31.20 kg | +0.16 % | 10 / 154 | 30.96 kg, 7.03 s |
| gate_with_sink_rate | 10.23 s | 44.49 kg | 10.28 s | 44.63 kg | +0.31 % | 10 / 143 | 44.20 kg, 10.17 s |
| light_vehicle | 10.62 s | 38.08 kg | 10.69 s | 38.28 kg | +0.54 % | 10 / 151 | 37.87 kg, 10.56 s |
| heavy_vehicle | 8.80 s | 42.26 kg | 8.83 s | 42.37 kg | +0.24 % | 10 / 151 | 42.00 kg, 8.75 s |

The worst excess is 0.54 %; the gap is the golden-section search's resolution after 10
evaluations on a flat cost curve, not the solver.

N = 20 costs about 0.7 % propellant against N = 100 (the continuous-time estimate).

**Infeasible targets** (`GuidancePdg.InfeasibleTargetsAreDetectedAndReported`):

| Case | Built to break | Reported | Slack |
|---|---|---|---|
| too_far | reach (a target 2 km away) | UNREACHABLE, GLIDE_SLOPE | 71 m/s terminal velocity, 319 m glide slope |
| too_little_propellant | propellant (15 kg above the reserve, 50 m divert) | PROPELLANT | 0.026 in log mass |
| below_reserve | propellant (already below the reserve) | PROPELLANT | (pre-check, no solve) |
| below_glide_slope_light | glide slope (5 m below the gate, 50 m out, 60 kg above the reserve) | GLIDE_SLOPE, CONSTRAINT_CHECK | 11.9 m glide slope |
| falling_too_fast | stopping (falling at 35 m/s, 12 m above the gate) | GLIDE_SLOPE | 58 m glide slope |

In `below_glide_slope_light` every solve is lossy: with the glide-slope slack active the
relaxation leaves ‖u‖ < σ, the known limit of lossless convexification with active state
constraints. Those solves are never used as plans, but the least-cost one still tells
which constraint the target breaks, so the reason carries both bits.

**Random states.** 300 random problems across and beyond the envelope (positions ±150 m,
velocities to 20 m/s, 820–1200 kg so some start below the reserve, random initial thrust):
no NaN, every plan within the work bound, and every feasible plan meets every constraint.

**Closed loop** (`GuidanceTracking.*`, `fsw/tests/test_guidance_tracking.cpp`). The stage-1
flight computer flies ARM, LAUNCH to 20 m and 3 s of HOVER on the 6-DOF test plant. Then a
divert to a gate 8 m above a pad 50 m away runs with fsw's estimator, mass model and attitude
controller, `DivertGuidance` and `PlanTracker`:

| Flight | Plan tf / propellant | Flown propellant | Arrival miss (horizontal / vertical) | Arrival speed | Max tilt | Hold error, 3 s after | Re-plans (rejected) |
|---|---|---|---|---|---|---|---|
| Noise-free | 11.13 s / 49.9 kg | 54.9 kg | 0.78 m / 0.05 m | 0.08 m/s | 14.5° | 0.78 m | 4 (0) |
| Sensor noise, 3.6 m/s wind | 11.14 s / 49.9 kg | 55.0 kg | 0.74 m / 0.06 m | 0.09 m/s | 14.5° | 0.75 m | 4 (0) |
| Diagonal (−35, 35) m, thrust −3 %, Isp −2 %, wind | 11.05 s / 49.5 kg | 55.6 kg | 0.73 m / 0.11 m | 0.21 m/s | 13.4° | 0.76 m | 4 (0) |

The tests require less than 1 m horizontal and 0.5 m vertical miss, 0.5 m/s, 17° (the
ATTITUDE_LIMIT fault is at 20°), 1.5 m hold error, at least one re-plan, and propellant
within −10 %/+15 % of the first plan. No throttle saturation occurred.

**LAND_AT through the flight computer** (`LandAt.*`, `fsw/tests/test_land_at.cpp`): the
complete flight computer on the test plant, ARM, LAUNCH to 20 m, 3 s of HOVER, LAND_AT TP-1
(50 m away at E 40, N 30) until IDLE on the pad. Truth miss is the base centre to the pad
centre at touchdown.

| Flight | Miss | Gate miss | Touchdown down / lateral | Propellant (LAND_AT to touchdown) | First plan | Hover drift meanwhile | LAND_AT to touchdown | Max tilt |
|---|---|---|---|---|---|---|---|---|
| Noise-free | 0.05 m | 0.79 m | 0.51 / 0.10 m/s | 90.2 kg | 0.35 s | 0.00 m | 20.6 s | 13.8° |
| Noise, 3.0 m/s wind, thrust −3 %, Isp −2 % | 0.06 m | 0.86 m | 0.51 / 0.17 m/s | 91.7 kg | 0.35 s | 0.02 m | 20.6 s | 13.5° |
| Noise, 3.6 m/s wind, thrust +3 %, Isp +2 % | 0.15 m | 0.80 m | 0.53 / 0.06 m/s | 89.1 kg | 0.35 s | 0.01 m | 20.7 s | 14.0° |
| Noise, 4.0 m/s wind, thrust −3 %, Isp −2 % | 0.11 m | 0.81 m | 0.50 / 0.14 m/s | 91.6 kg | 0.35 s | 0.00 m | 20.5 s | 13.7° |
| Noise, 3.5 m/s wind, thrust +3 %, Isp +2 % | 0.05 m | 0.70 m | 0.54 / 0.11 m/s | 89.0 kg | 0.35 s | 0.01 m | 20.7 s | 14.0° |
| TP-1 back to LP-1, noise-free | 0.05 m | 0.75 m | 0.51 / 0.07 m/s | 80.1 kg | 0.35 s | 0.00 m | 21.0 s | 15.6° |

The tests require a landing on the pad without HARD_IMPACT through DIVERT and
TERMINAL_DESCENT, miss < 1 m each and median < 0.3 m, touchdown within the `vehicle.toml`
limits, tilt < 17°, the first plan within 0.5 s and less than 0.3 m of drift meanwhile.

**GNSS position bias.** A constant GNSS bias is invisible to the filter (docs/nav.md §7.4).
Guidance puts the *estimate* on the pad, so the vehicle lands off the pad by the bias. Two
numbers are therefore reported: the **guidance-relative miss** (truth base position plus the
GNSS bias, minus the pad: guidance's own error) and the **truth miss** (from the pad
centre), which navigation limits. `LandAt.GnssBiasMovesTheTouchdownAndNothingElse` flies
four biases of 0.6–0.7 m: truth miss 0.65–0.91 m, guidance-relative miss 0.03–0.20 m. It
bounds the guidance-relative miss at 0.3 m per flight and 0.2 m median, and the truth miss
at 1.2 m. A pad-survey correction of the GNSS fixes belongs to navigation and is not part
of guidance.

**SIL against hs-sim with turbulence and dispersions.** `hs-fsw --sequence
config/sequences/divert_demo.toml` against `hs-sim` with the stage-2 sim
(`SungHyunC/sim-stage2`, merged locally, not on main yet: light Dryden turbulence,
W20 = 7.7 m/s, steady wind (2, 1) m/s with 1 m/s gusts, and every per-seed dispersion:
mass, CoM, thrust bias and misalignment, throttle lag, sensor biases, **GNSS position bias
0.3 m per axis 1σ**), seeds 1–10, afap pacing, one run at a time. The scenario is the sim's
`hover_dispersed.toml` with the hover not scored and the landing scored against TP-1 from
the sim's truth. All 10 runs land on TP-1 through DIVERT and TERMINAL_DESCENT:

| Seed | Truth miss (GNSS bias limited) | Guidance-relative miss | GNSS horizontal bias | Touchdown down / lateral | Tilt | Propellant LAND_AT to touchdown / whole flight | Cycle p99 / max |
|---|---|---|---|---|---|---|---|
| 1 | 0.58 m | 0.04 m | 0.61 m | 0.51 / 0.14 m/s | 0.09° | 94.0 / 158.7 kg | 1.10 / 9.22 ms |
| 2 | 0.17 m | 0.09 m | 0.19 m | 0.52 / 0.13 m/s | 0.06° | 88.9 / 152.7 kg | 0.87 / 3.00 ms |
| 3 | 0.08 m | 0.12 m | 0.15 m | 0.52 / 0.22 m/s | 0.58° | 94.9 / 160.0 kg | 1.00 / 3.17 ms |
| 4 | 0.13 m | 0.05 m | 0.16 m | 0.52 / 0.10 m/s | 0.79° | 90.1 / 155.1 kg | 0.83 / 3.76 ms |
| 5 | 0.34 m | 0.07 m | 0.41 m | 0.51 / 0.14 m/s | 0.33° | 97.1 / 161.7 kg | 1.00 / 3.29 ms |
| 6 | 0.87 m | 0.20 m | 0.72 m | 0.51 / 0.13 m/s | 0.70° | 98.7 / 163.9 kg | 0.93 / 3.11 ms |
| 7 | 0.38 m | 0.16 m | 0.51 m | 0.51 / 0.12 m/s | 0.51° | 98.9 / 163.8 kg | 0.98 / 3.12 ms |
| 8 | 0.54 m | 0.13 m | 0.64 m | 0.52 / 0.17 m/s | 0.13° | 98.4 / 163.4 kg | 1.01 / 3.27 ms |
| 9 | 0.57 m | 0.18 m | 0.74 m | 0.52 / 0.09 m/s | 0.66° | 89.5 / 154.1 kg | 0.95 / 3.03 ms |
| 10 | 0.25 m | 0.23 m | 0.07 m | 0.52 / 0.03 m/s | 0.78° | 90.9 / 156.0 kg | 1.05 / 3.23 ms |
| **Median / max** | **0.36 / 0.87 m** | **0.12 / 0.23 m** | 0.46 / 0.74 m | 0.52 / 0.22 m/s (max) | | 94.4 / 163.9 kg (max) | |

The truth miss follows the GNSS bias seed by seed; what guidance controls, the
guidance-relative miss, is 0.12 m median and 0.23 m worst. Touchdown is at 0.51–0.52 m/s
(limit 2.0) and at most 0.22 m/s lateral (limit 0.5). The first plan starts 0.36 s after
LAND_AT; LAND_AT to touchdown takes 20.5–22.6 s. The divert climbs to a 27.3–27.8 m apex:
the fuel-optimal path with the 0.45 minimum throttle lofts before it descends to the gate.
The same 10 seeds with `sim/scenarios/hover.toml` and `hover_demo.toml` (the CI `sil-hover`
job) give numbers identical to main's.

## Limits

* **Discretization.** 20 intervals; the last is vertical. Constraints hold at the nodes
  (glide slope) or over each interval (thrust, tilt), not between nodes for the glide slope.
* **Fixed latency.** The first plan starts 0.36 s after the divert begins, whatever the
  problem; the vehicle hovers meanwhile.
* **Necessary-only acceptance.** LAND_AT is acked on necessary conditions; a target below
  the glide-slope cone is found infeasible only by the full plan, and ends in
  DIVERT_ABANDONED.
* **GNSS bias.** The landing is as accurate as the position estimate: a constant GNSS
  offset moves the touchdown by the offset. The truth miss in the SIL is the dispersion's
  0.3 m per axis, not guidance.
* **Re-plans cost propellant.** A re-plan that has to arrive later than the plan it replaces
  flies longer: the flown propellant is 10–12 % above the first plan in the closed-loop tests.
* **The lead and gains are tuned** to this vehicle's attitude loop (inertia, gimbal limits
  and rates). A different vehicle needs them re-tuned.
* **Timing is measured on a non-real-time host** (WSL2); the bound per cycle is in units, and
  the unit time on the flight processor has to be measured there.
* **No altitude-dependent terrain.** The glide slope is a cone over the target point only.
