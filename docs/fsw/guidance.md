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
cycle, at most `units_per_cycle` = 4 units per cycle, so it never adds more than four
units' worth of time to any cycle. `GuidancePdg.WorkUnitAndPerCycleTimesAreBoundedAndReported`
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
the first plan starts ⌈410/4⌉ + 1 = 104 cycles (1.04 s) after the divert begins, and a
re-plan (4 solves, 164 units) starts 42 cycles (0.42 s) after it is requested. The
latency is fixed, so the plan start time is known in advance and the state at that time
can be predicted.

The budget is met with a large margin (under 10 % of the cycle in the worst measured
cycle), so the E-guidance fallback the design allowed for was not needed and was not built.
If a slower processor needed one, the place for it is `DivertGuidance`: fly a closed-form
law while the first plan is computed.

## Divert manager

`DivertGuidance` runs a divert:

1. **Hold.** On `begin()` the vehicle holds its current point while the first plan is
   computed, and that plan starts from the hold point at rest, at the fixed latency, with the
   mass reduced by the hover propellant over the latency.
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

| Setting | Value | Why |
|---|---|---|
| Plan thrust band | 0.45 – 0.85 of max thrust | throttle margin for the tracker (engine range 0.40 – 1.00) |
| Plan tilt | 10° | the tracker may tilt to 16°; at 12° the margin was too small to correct the lag |
| Tracker tilt | 16° | below the 20° ATTITUDE_LIMIT fault |
| Glide slope | 10° | |
| Thrust-direction rate | 2 m/s³ | the attitude loop's turn rate |
| Planner work | 4 units per cycle | 0.6 ms mean added per cycle while planning |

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

## Limits

* **Discretization.** 20 intervals; the last is vertical. Constraints hold at the nodes
  (glide slope) or over each interval (thrust, tilt), not between nodes for the glide slope.
* **Fixed latency.** The first plan starts 1.04 s after the divert begins, whatever the
  problem; the vehicle hovers meanwhile.
* **Re-plans cost propellant.** A re-plan that has to arrive later than the plan it replaces
  flies longer: the flown propellant is 10–12 % above the first plan in the closed-loop tests.
* **The lead and gains are tuned** to this vehicle's attitude loop (inertia, gimbal limits
  and rates). A different vehicle needs them re-tuned.
* **Timing is measured on a non-real-time host** (WSL2); the bound per cycle is in units, and
  the unit time on the flight processor has to be measured there.
* **No altitude-dependent terrain.** The glide slope is a cone over the target point only.
