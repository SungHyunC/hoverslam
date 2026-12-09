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
            r_z ≤ z_max                               ceiling (LAUNCH's highest target)
            m(tf) ≥ m_min
```

m_min is not only dry + reserve: the plan ends at the gate, and the terminal descent from the
gate still has to be paid for. Fsw sets m_min = (m_dry + m_reserve) / (1 − t_term / Isp),
with t_term the terminal-descent profile's own time from the gate (7.76 s from 8 m at rest,
`descent_profile_time_s`) plus a 2.2 s margin, 9.96 s; that is 840 / 0.960 = **875 kg** for
this vehicle (hover flow m / Isp at the final mass). PROPELLANT_LOW in DIVERT and
TERMINAL_DESCENT counts the same profile time (below), so a plan that ends at the floor
lands with the reserve and without the fault. The ceiling z_max is the highest
point LAUNCH may reach, 50 m plus the CoM height (53 m CoM), or the start or target height
if either is higher; without it the fuel-optimal path from a low hover lofts well above the
pad (`GuidanceSearch.ThePlanStaysBelowTheLaunchCeiling`: a 34.8 m apex free, 24.0 m under a
24 m ceiling).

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
| s_g: glide-slope violation, s_c: ceiling violation, s_m: final-mass shortfall | 3 |
| **n** | **86** |

| Constraint rows | Rows | Cones |
|---|---|---|
| Terminal miss ±(r_N − t) ≤ e_r, ±(v_N − t_v) ≤ e_v | 12 | |
| s_g ≥ 0, s_c ≥ 0, s_m ≥ 0, z_N + s_m ≥ ln m_min | 4 | |
| Ceiling r_z,k − s_c ≤ z_max at nodes 1..N | 20 | |
| Upper thrust bound (linear), per interval | 20 | |
| Tilt cos θ σ_k ≤ u_z,k, intervals 0..N−2 | 19 | |
| ‖u_k‖ ≤ σ_k | 76 | 19 of dim 4 |
| Lower thrust bound (rotated cone) | 60 | 20 of dim 3 |
| Glide slope at nodes 1..N−1 (with s_g; a node before `glide_slope_from_s` gets a trivially met cone) | 57 | 19 of dim 3 |
| Rate limit ‖u_xy,k − u_xy,k−1‖ ≤ j dt, from the current thrust into interval 0 and down to the vertical last interval | 60 | 20 of dim 3 |
| **m** | **328** (75 linear) | **78** |

The objective is dt Σ σ_k plus the slack penalties (50 per metre, 50 per m/s, 50 per
metre of glide slope or ceiling, 10⁴ per unit of log mass). With the slacks the problem is
always strictly feasible, which the interior-point method relies on. The penalties are
meant to exceed the multipliers of the hard constraints, but that is not guaranteed for
every problem: near the feasibility edge, where the fuel optimum usually sits, the
glide-slope slack of a problem that Clarabel solves feasibly was measured at 1e-5 to
2.7e-2 m. The slacks are therefore not exactly zero at a feasible optimum, and the 0.05 m
tolerances below are what separate feasible from infeasible. A slack above its tolerance is how
infeasibility is detected and classified:

| Reason bit | Meaning | Detected by |
|---|---|---|
| `kPdgUnreachable` | terminal position or velocity cannot be met | e_r > 0.05 m or e_v > 0.05 m/s |
| `kPdgGlideSlope` | the glide-slope cone cannot be respected | s_g > 0.05 m |
| `kPdgPropellant` | not enough propellant above the reserve | s_m > 0.1 kg, or m0 ≤ m_min before solving |
| `kPdgInvalidInput` | non-finite or out-of-range input or limits | before solving |
| `kPdgSolverFailure` | no solve of the search converged | solver status |
| `kPdgConstraintCheck` | the propagated trajectory breaks a true constraint | `check_pdg_trajectory` |
| `kPdgCeiling` | the path cannot stay below the ceiling | s_c > 0.05 m |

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
  iteration limit or a numerical error with a primal residual < 1e-6, a dual residual
  < 1e-5 and a relative gap < 1e-4. The dual residual only measures optimality (every plan's
  constraints are checked on the trajectory itself), and next to the optimum it can stall
  just above 1e-6 while the primal residual and the gap are at 1e-11 and below;
* a step that multiplies the primal or dual residual by more than 100 (`kBlowUp`) has lost
  accuracy (in exact arithmetic a step never increases them): it is undone and the solve
  stops with a numerical error, so the last accurate iterate is kept. Before this, such a
  step next to the optimum left an iterate with a primal residual of 1e123, and a solve that
  had converged was thrown away (Re-plan sensitivity, below). Kept steps grow a residual by
  0.95x at the median and 15x at the 99th percentile. The limit was 1000 at first; then
  1000 × `feas_tol` (1e-8) equalled the 1e-5 dual acceptance, so a kept step could take a
  converging solve past it, and the solve was lost when the next step failed. At 100 a
  `static_assert` in `pdg_planner.cpp` keeps `kBlowUp` × `feas_tol` below the acceptance.

The solver is a state machine: `start()` and each `iterate()` are one unit of work each.
The cost of a unit depends only on the dimensions and the sparsity pattern, not on the
data. Tests: `GuidanceSocp.*` (LP, SOCP, mixed, invalid input, iteration limit, the undone
step and a kept one).

## Time of flight and the work bound

For a fixed tf the problem is convex; tf itself is chosen by a golden-section search. The
bracket comes from an analytic estimate: per channel (along-track, cross-track, vertical) the
minimum time of a double integrator with the available acceleration, t_est the largest. The
search runs over [0.7 t_est, 1.5 t_est + 2 s], clamped to [2, 60] s and to the longest
flight the propellant allows, with 10 evaluations. The reference tool scans every case on a
0.1 s grid and finds one local minimum in each, so golden section applies.

Each converged solve is classified: **valid** when the relaxation is lossless (propagated
thrust within 2 N, 1e-4 of T_max, of the true bounds), every slack is within its tolerance
and the true-constraint check passes; otherwise it carries the reason bits above.

* The golden search follows the **penalised cost of every converged solve**, valid or not,
  so the slack penalties steer it out of an infeasible region instead of treating it as a
  wall of +∞.
* Only a valid solve can become the plan: the cheapest valid one of the search wins.
* Next to the short end of the feasible tf range the relaxation is lossy over a band of tf,
  and the search can end with no valid solve although a longer flight has one. The planner
  then **probes upward** from the least-cost solve, at +0.25, +0.5, +1, +2 and +4 s (within
  the bracket's cap), and takes the first valid probe.
* With no valid solve at all, the plan is infeasible with the reasons of the least-cost
  solve.

`GuidanceSearch.FindsAValidPlanWheneverAScanOfTheTimeOfFlightDoes` checks this against a
brute-force scan: for each start (rest and moving, inside the cone, near the short end of the
range included) it scans tf on a 0.5 s grid with the same classification; whenever the scan
finds a valid tf, the planner must return a valid plan, and its propellant may exceed the
scan's best by at most 2 %. The committed set includes three moving starts from a review
(far from the pad, moving fast, one climbing) that the search before its upward probes
refused (0x22, 0x22, 0x20): with them the test fails on that search. The scan finds a valid
plan for 13 of 13 starts and the planner for all 13 (worst excess 0.55 %). The disabled survey
`GuidanceSearchSurvey.DISABLED_MovingStartsAgainstAScan` (0.2 s scan) runs 90 moving starts (two
masses, 10–50 m out, 10–35 m high, five velocities): 70 are inside the cone, the scan finds
a valid plan for all 70, the planner for 68, worst excess 13.3 %. The two it misses sink at
3 m/s 10 m above the gate and 10 m out; the scan's only valid flights there are 14–21 s
long, beyond what the search and its probes reach.

Work bound: (10 evaluations + 5 probes) × (1 + 40) units = **615 units per plan**. The
random set (300 problems) needs at most 249 without probes, the reference cases at most 301.

### Time budget

The numbers in this section are **measurements on one development host** (WSL2 on a
16-core x86-64 desktop, g++ 13.3, RelWithDebInfo), not bounds; on the flight processor the
unit time has to be measured again. What is bounded is the work: units per cycle and units
per plan.

The fsw cycle is 10 ms; a stage-1 cycle takes about 30 µs. The planner does not run in the
cycle: it has its own thread (Planner thread and handoff, below), and the loop only posts a
request and later takes the result, each in a few µs. What sizes the handoff is the time a
plan can take, which is bounded through the work: units per plan and the time per unit.
`GuidancePdg.WorkUnitAndPerCycleTimesAreBoundedAndReported` times every unit of 116 complete
plans (the 16 reference cases and 100 random ones). The unit sequence is deterministic, so it
runs three times and keeps each unit's fastest time, which removes preemption by the host
OS; the raw maximum is printed too.

| Measured on the development host | Mean | Median | p99 | Max |
|---|---|---|---|---|
| One unit (a problem build or one interior-point iteration) | 179 µs | 179 µs | 195 µs | 279 µs |
| One start unit (problem build and the solver's initial point; 965 of 20,499) | | 193 µs | 209 µs | 257 µs |
| One iteration unit (19,534) | | 179 µs | 192 µs | 279 µs |
| 4 units back to back (the in-loop re-plan rate before the planner thread) | 708 µs | | 748 µs | 849 µs |

The unit times vary by about 5 % between runs on this host (171–179 µs median). The raw
unit maximum, with preemption, was 0.7–1.4 ms in these runs and up to 5.7 ms in others;
that is the host, not the code (the same unit's fastest of three runs is never above
0.3 ms). The test asserts the work, which does not depend on the host: a `step(n)` does at
most n units (unit by unit and in groups of 4), a plan at most 615, and the unit sequence is
the same on every repeat. The time is bounded only through the **median** fastest-of-three
time of each kind of unit, start and iteration, in release builds, against the 400 µs unit
the config check assumes (`kPlannerUnitBoundUs`, below): a unit's work depends only on the
problem's dimensions, so the median is its compute time (193 and 179 µs here, about 2 times
below), and a shared runner that preempts a few units does not move it. The median is per
kind because only about 1 unit in 21 starts a solve: the overall median is an iteration's,
and a start unit made 3 times slower (531 µs) passed it; it fails the per-kind bound.

The 400 µs is a design value, not a measured bound: the worst fastest-of-three unit here was
0.29 ms on a quiet host, while an independent run on the same kind of host under a load
average of 17–30 measured a 238 µs mean and up to 0.4–0.87 ms per unit. A shared,
non-real-time host cannot bound it; the flight processor's unit time has to be measured
there, and the handoff cycles revisited with it.

The slowest cycle of each SIL run is reported with its MET, mode and planner units in the
exit summary (`CycleStats`), and the planner thread's own numbers in the line after it
(plans, abandoned requests, overruns, the longest first plan and re-plan from post to
completion, handoff waits, the stack's high-water mark).

### Planner thread and handoff

The planner (`PlanWorker`, `guidance/plan_worker.hpp`) runs in its own thread, created at
init with its own stack (`planner_stack_kib`, 256 KiB, allocated and painted there) and a
lower priority than the loop (niceness +`planner_nice`, 1; why 1, below). After init nothing allocates,
in either thread (`NoAllocation.ThePlannerThreadAllocatesNothingAfterInit`). The rules below
are the contract between the loop and the planner; a replicated flight computer whose
replicas are voted by exact match can rely on them.

1. **Cycle grid.** A cycle's index is n = round(MET / 10 ms) of the `SensorFrame` it
   processes. The handoff is defined on n only, never on wall time.
2. **Post at cycle N.** The divert manager builds a request only from cycle N's inputs (the
   hold point and mass at `begin()`, or the state predicted K cycles ahead along the active
   plan for a re-plan) and posts it. The plan's start time is fixed at posting:
   t0 = MET(N) + K × 10 ms. Posting abandons any request still outstanding.
3. **Take at cycle N + K.** In cycle N + K, before the reference is computed, the loop takes
   the result; a feasible plan becomes active in that cycle, an infeasible first plan ends the
   divert, an infeasible re-plan is rejected and the active plan kept. K = 25 for the first
   plan (`first_plan_handoff_cycles`, 0.25 s) and K = 10 for a re-plan (`replan_handoff_cycles`,
   0.10 s). A request is taken at most once. A request cancelled first (LAND_AT abandoned,
   ABORT, the plan's end) is never taken.
4. **The result depends only on the request.** The planner is deterministic and keeps no state
   from one request to the next (no warm start; the solver starts from its initial point
   every solve). The thread decides only when the work is done, never what it computes: the
   threaded plan is the inline plan bit for bit
   (`PlanWorker.TheThreadGivesTheInlinePlansBitForBit`,
   `PlanWorker.ADivertFliesTheSameThreadedAndInline`), also when a request was abandoned
   mid-solve before it (`PlanWorker.OnlyTheLastRequestIsTaken`). A plan carries no count of
   completed solves (`PdgPlan` has no id): such a count would depend on whether an abandoned
   request was cancelled before or after the thread finished it, in either pacing, and a
   replica's digest of its active plan would then differ for no fault. The adopted plan is
   the same either way (`PlanWorker.AnAdoptedPlanDoesNotDependOnWhenTheRequestBeforeWasCancelled`);
   the plan id fsw reports is LAND_AT's own count of adopted plans, which changes only at a
   handoff.
5. **As fast as possible: wait.** With `SimHello` pacing `AS_FAST_AS_POSSIBLE` the take
   blocks until the result is there. The flight is then the same on every host and every
   run, whatever the solve time. The wait is reported for the cycle that took the plan and
   no other (`DivertStatus::wait_ns`, `PlanWorker.TheWaitIsReportedOnlyInTheCycleThatTakes`),
   and the executive subtracts it from that cycle's execution time only (no LOOP_OVERRUN from
   the wait; the cycle's own work still counts). fsw does not bound the wait; the sim keeps
   retransmitting the frame for up to about 2 s (icd.md §6.3) and then gives up, and a
   voter's as-fast-as-possible omission timeout (planned at about 5 s for the triplex flight
   computer) would end it too. So a build's solve times must stay well under the smaller of
   the two: the sanitizer builds are the slowest (a first plan takes about 0.6 s under TSan
   here, 0.3 of the sim's 2 s; a re-plan 0.24 s). Pacing is set once, from `SimHello` (`set_wait_for_plans`). A replica that
   replays frames to catch up with its peers must take the as-fast-as-possible wait whatever
   the pacing, or its late plan would be an overrun its peers did not have; a replica mode
   will have to set it per frame.
6. **Real time: never wait.** With `REALTIME` pacing a result not there at N + K is a
   **planner overrun**: the request is abandoned (the thread stops within one unit of work),
   PLANNER_OVERRUN (fault 10, WARNING, value 1 for the first plan and 2 for a re-plan) is
   raised in the next cycle and clears 1 s after the last one. A first plan's overrun ends
   DIVERT with DIVERT_ABANDONED reason 5 and the vehicle descends where it is (DESCENT); a
   re-plan's keeps the active plan, and the next re-plan is posted on its usual schedule
   (`LandAt.AFirstPlanNotReadyAtItsHandoffAbandonsTheDivert`,
   `LandAt.AReplanNotReadyAtItsHandoffKeepsTheActivePlan`, `PlanWorker.OverrunsInRealTime`;
   with the thread stopped mid-solve, so the cancel lands while it is busy, under TSan in CI:
   `PlanWorker.AThreadedPlanOverrunsMidSolveInBothPhases`). An overrun is never a failed
   solve: a first plan's is reason 5, not reason 2. This rule and the `PLANNER_OVERRUN` and
   `DIVERT_ABANDONED` rows of docs/icd.md section 7.1 are the one definition of the fault
   (name, value, response); other documents cite them.

   This is the one place where the host's speed can change an output. Replicas voted by
   exact match can disagree here only because one of them overran, and then they take
   different branches. Without more design, the voter isolates the replica that overran; if
   two of three overrun, the one on time is the minority and is isolated, so every real-time
   overrun costs a channel. The design under way for the triplex computer avoids that by
   making "late at N + K" one decision, stamped by the voter, so every replica takes the same
   branch whatever its own planner did.
7. **No wall clock in a decision.** The worker reads the clock only for statistics (solve and
   wait times).

**Choosing K.** The startup check (`check_fsw_against_vehicle`, `FswConfig.DivertCrossChecks`)
requires K ≥ ⌈units × 400 µs / 10 ms⌉ for the worst-case work: 615 units (246 ms) for a first
plan, K ≥ 25; 4 solves × 41 units = 164 (65.6 ms) for a re-plan, K ≥ 7. The shipped K are 25
and 10. The time from post to completion, measured (release builds):

| Where | First plan | Re-plan | Units (most) |
|---|---|---|---|
| Development host: 18 `sil-precision` runs one at a time, afap, load average ≈ 3 | 32–46 ms | 16–25 ms | 187 |
| Development host: the same 18, 4 at a time, afap, load average ≈ 15 | 44–165 ms | 20–33 ms | 187 |
| Development host: 4 real-time flights, load average ≈ 21 from other work, niceness 1 | 135–148 ms | 47–55 ms | 184 |
| CI's runner: the 18 `sil-precision` runs, 4 at a time, afap (run 48201149137) | 23–72 ms | 12–35 ms | 187 |
| CI's runner: the same, another run (48206744057) | 41–127 ms | 22–62 ms | 187 |

**Which margin K relies on.** The 400 µs per unit (`kPlannerUnitBoundUs`) bounds a unit's
compute time: the per-kind medians are 193 and 179 µs here, and the unit-timing test fails if
either kind's median passes 400 µs, also on CI's runner, where it passes. It does not bound
the time from post to completion, which adds the thread's wake-up and preemption by the loop
and by everything else on the host. On CI's runner, where 4 flights, each a loop and a planner
thread, share the runner's processors, the slowest first plan took 72.45 ms for 184 units in
one run (0.39 ms per unit) and 126.54 ms for 184 units in another (0.69 ms per unit), at and
above the 400 µs. So the K check is sound only as a check of compute: the first plan's K = 25
has no margin in the work bound itself (615 × 400 µs = 246 ms of 250 ms). What K = 25
relies on is the unit count: real first plans use about 180 of the 615 bounded units (30 %).
At 0.69 ms per unit those take 127 ms, 2.0 times under 250 ms; a plan that used its whole
bound at that rate would take 424 ms and overrun in real time. The re-plan's K = 10 adds a
margin over the work bound (164 units need 7): with K = 7 a re-plan left 15 ms over the
slowest one measured here, and in real time on the loaded host one re-plan of 4 flights
overran (a dropped re-plan, the active plan kept); K = 10 leaves 45 ms here, and 1.6 to 2.8
times the runner's slowest (62 and 35 ms). As fast as possible none of this matters (the loop
waits); in real time on a host as shared as CI's runner an overrun is possible, and is the
fault rule 6 defines. A flight processor needs its own unit time and K. The longer
lookahead costs little: the state is predicted 0.10 s ahead along the active plan instead of
0.07 s. Before any real-time triplex campaign K has to be measured again with three planner
threads solving the same plan at once on one host, as the replicas would.

The thread's stack high-water mark is 10,376 of 262,144 bytes in the development host's runs
and 10,560 to 10,592 bytes on CI's runner.

**Why niceness 1.** The thread runs below the loop, but under the ordinary time-sharing
scheduler (SCHED_OTHER) niceness +1 only lowers its share: it keeps about 80 % of the loop's
weight, so on a shared core a solve can still delay a cycle. The cycle timing below measures
that. On a shared host the thread competes with every other process too. At niceness +10, with other
work holding the load average near 15, all 4 real-time flights abandoned the first plan
(PLANNER_OVERRUN, DIVERT_ABANDONED reason 5): the thread did not finish 0.25 s of work in
0.25 s while the processes at niceness 0 ran. At +1 the same 4 flights at a load average of
about 21 had no overrun (first plan at most 148 ms, re-plan 55 ms); at 0, no overrun either
(44 and 22 ms). A flight computer with a real-time scheduler gives the thread a fixed
priority below the loop instead; the niceness is the host's approximation. The exit summary
reports the niceness the thread applied; a failed `setpriority` is reported there and at
startup, and leaves the thread at the loop's priority (the handoff does not depend on it).

Before the thread the planner ran inside the loop at 12 units per cycle for the first plan
and 4 for re-plans, with latencies of 53 cycles (0.53 s) and 42 cycles (0.42 s). The thread
gives the first plan the whole processor between cycles instead of 12 units per cycle, so
its latency drops to 0.25 s and the re-plans start from a state 0.10 s ahead instead of
0.42 s; the cycle no longer carries planner work. On the 18 `sil-precision` runs flown one
at a time (load average 3.4–3.8) the slowest cycle went from 2.22–3.88 ms (median 2.71 ms,
the first-plan cycle in DIVERT in all 18) to 0.19–1.95 ms (median 0.27 ms; in DIVERT in 7
of 18, the thread's solves sharing the processor with the loop, and in ASCENT, TERMINAL_DESCENT,
LANDED or HOVER in the others), the mean from 81–102 µs to 60–75 µs and p99 from
0.74–0.96 ms to 101–168 µs (docs/fsw/README.md). On CI's runner the median slowest cycle
went from 6.94 ms (main, run 48205507217) to 3.52 ms (run 48206744057); there the thread's
solves and the loops of 4 flights share the runner, and 2 of the 18 runs had one cycle over
the 10 ms budget in DIVERT (11.4 and 12.2 ms; afap, reported, not scored), as 2 of main's
had.

On this host the budget is met with a large margin, so the E-guidance fallback the design
allowed for was not needed and was not built.
If a slower processor needed one, the place for it is `DivertGuidance`: fly a closed-form
law while the first plan is computed.

## Divert manager

`DivertGuidance` runs a divert:

1. **Hold.** On `begin()` the vehicle holds its current point while the first plan is
   computed in the planner thread (0.25 s, the first plan's handoff, below), and that plan
   starts from the hold point at rest, at the fixed latency,
   with the mass reduced by the hover propellant over the latency and with the hover's
   horizontal thrust as the rate limit's starting point (the thrust that holds the point
   against the wind). The hover is held until the plan is ready: in the closed-loop flights
   the vehicle moves less than 0.03 m meanwhile (`LandAt.*`, "hold drift").
2. **Track.** The reference is the active plan sampled at the current time. Its horizontal
   thrust feedforward is sampled **0.7 s ahead** (`thrust_lead_s`): the attitude loop needs
   about that long to turn the vehicle, and without the lead the vehicle lagged the plan by
   2–3 m. Only the horizontal part leads; the throttle responds within 0.1 s, and leading it
   too pulled the arrival 0.5 m low.
3. **Re-plan.** Every 2 s, while more than 3 s are left, a re-plan starts from the state
   predicted at its start time (today's estimate carried along the active plan over the
   latency) with the active plan's thrust as the rate limit's starting point. It searches tf
   in [T, T + 2 s], T the active plan's time left, with 4 solves, and keeps the best valid
   one: a vehicle that lags its plan cannot always arrive on the original schedule, and a
   fixed-tf re-plan was rejected as unreachable in most flights. An infeasible re-plan is
   reported and the active plan is kept. The predicted gate arrival therefore only moves
   later: over the closed-loop flights below it moves **+1.17 s over 4 re-plans** in every
   one (`LandAt.*`, "gate arrival moved").

   *The rule for a failed solve.* In the window search a solve that fails (no iterate
   accurate enough to use) at the shorter of the two interior points keeps the bracket on
   the shorter side: the failure is no evidence that arriving later is cheaper. Before, the
   search read it as an infinite cost and moved to later arrivals (in the study below, one
   draw arrived 0.47 s later for that alone).

   *Re-plan sensitivity.* On `main` the arrival a re-plan chose could flip with a few cm/s
   of start state: in the diagonal case (`GuidanceTracking.DiagonalDivert…`, below) 3 cm/s
   moved the last re-plan's arrival 1.06 s later instead of 0.29 s, to a brake-coast-brake
   plan, at 0.56 m/s and 58.7 kg against a 49.3 kg first plan. The cost is not the cause:
   over a re-plan's window it grows smoothly with the arrival time (about 10 m/s of Δv per
   second), so the search walks to the window's short end every time. The cause is a solve
   that fails one step from convergence: the interior-point step lost accuracy and left a
   blown-up iterate (above, Solver), or the dual residual stalled at 1.0–1.2e-6, just over
   the old 1e-6 acceptance. The failed solve was then treated as infinitely expensive, and
   the search either took a longer point (+0.18 s) or moved its bracket to later arrivals
   (+0.47 to +0.76 s). Whether a solve fails at that knife edge is what a few cm/s changes.
   With the three fixes (the undone step, the 1e-5 dual acceptance and the failed-solve
   rule) no draw measured so far leaves the family. The study
   (`GuidanceTracking.DISABLED_ReplanPerturbationStudy`) flies the diagonal case with an
   independent N(0, 3 cm/s) error per axis on the velocity the divert manager sees, every
   cycle, so every re-plan starts from a different state. On today's tree (the SIL and these
   tests are bit-identical across hosts), draws 1000–1099:

   | Diagonal case, 100 draws, 3 cm/s per axis | Gate arrival moved over 4 re-plans | Flown propellant | Arrival speed |
   |---|---|---|---|
   | `main` | +1.17 s in 94, +1.64 s in 1, +1.93 s in 4, +2.11 s in 1 | 55.5–59.7 kg | 0.15–0.57 m/s |
   | This change | +1.17 s in 100 | 55.5–55.6 kg | 0.15–0.31 m/s |

   Off the family, out of the draws flown (`HS_REPLAN_SCENARIO`, `HS_REPLAN_DRAWS`,
   `HS_REPLAN_FIRST`; 3 cm/s, draws from 1000):

   | Scenario | This change | `main` |
   |---|---|---|
   | Diagonal case, 300 draws | 0 | 24 (up to +2.40 s, 61.1 kg, 0.57 m/s) |
   | TP-1 (40, 30) m, 6 m/s wind across the divert, 200 draws | 0 | 12 (up to +1.93 s, 58.2 kg) |
   | TP-1, 5 m/s headwind, 200 draws | 0 | 16 (up to +1.93 s, 57.9 kg) |

   Each fix was also measured alone, before #22 (sqrt instead of hypot) and with the undo limit at
   1000: the undone step alone left 2 of 100 diagonal draws outside the family, with the
   failed-solve rule 1, and with the 1e-5 dual acceptance none (also without the rule,
   which stays as the defence for a solve that fails for another reason). An independent
   review at that limit found 2 of 1,200 draws off the family (a kept 822–913x step left a
   dual residual of 1.9–2.7e-5 for the next step's failure to restore), and none on today's
   tree; the limit is now 100 (Solver). A tf hysteresis (keep the earlier arrival unless a later
   one saves more than 0.5 kg) was tried first and changed nothing: the flips were never a
   near-tie of two costs. `GuidanceTracking.ReplanChoiceIgnoresCmPerSecondStateErrors` flies
   the first ten draws in CI (one of which, 1004, leaves the family on `main`). Ten draws
   catch a return to `main`'s behaviour only about 60 % of the time, so each of the three
   mechanisms also has a deterministic test on a case built for it, which fails when the
   rule is broken: the undone step (`GuidanceSocp.AStepThatBlowsUpAResidualIsUndone`, a test
   hook scales one step 1e4-fold), the acceptance of an early stop at its edges and for each
   solver status (`GuidancePlannerRules.*`, on `usable_solve_cost`) and the failed-solve rule
   with fc = ∞ and fd finite, in and out of a re-plan's window (`keep_shorter_side`). The ten
   draws stay as the end-to-end check.

   *Evaluating tf = T itself* (`replan_solve_at_time_left`: the first solve at T, the
   search over the rest) and a window reaching below T ([T − 0.5, T + 1.5 s],
   `replan_tf_back_s` = 0.5) were both flown and neither is better on average, so neither is
   the default. On main's sim, `precision_landing.toml` with the `precision_landing`
   sequence, seeds 1–10, gate speed and miss at TERMINAL_DESCENT entry (from truth):

   | Re-plan window | Propellant LAND_AT → touchdown, mean (range) | LAND_AT → touchdown, mean (range) | Gate speed, mean | Gate miss, mean (max) | Guidance-relative miss, max |
   |---|---|---|---|---|---|
   | [T, T + 2 s] (shipped) | 92.0 (90.6–95.0) kg | 20.82 (20.59–21.50) s | 0.21 m/s | 0.92 (1.61) m | 0.27 m |
   | First solve at T | 93.4 (89.9–95.5) kg | 21.12 (20.22–21.72) s | 0.27 m/s | 0.88 (1.70) m | 0.42 m |
   | [T − 0.5, T + 1.5 s] | 92.1 (85.6–111.7) kg, median 88.8 | 20.80 (19.36–25.36) s | 0.29 m/s | 0.79 (1.35) m | 0.33 m |

   These three rows were flown before the re-plan fix below; with it the shipped window flies
   90.8–92.6 kg (median 91.4 kg) from LAND_AT to touchdown on the same seeds and today's sim
   (`sil-precision`). Solving at T costs about 1.4 kg and 0.3 s on average. The window below T saves about
   3 kg at the median, but an earlier tf asks a lagging vehicle to catch up harder, and in
   2 of 10 seeds the tracker cannot: those flights take 23.0 and 25.4 s and burn 101.8 and
   111.7 kg.
   The variants are compile-time `DivertConfig` settings: set the field in
   `fsw/include/hoverslam/guidance/divert.hpp`, build `hs-fsw`, and run
   `python3 tools/sil/hs_sil.py --fsw <hs-fsw> --sim <hs-sim> --seeds 1-10 --scenario
   sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml`.

   *Below the cone.* A re-plan can start slightly below the glide-slope cone: the vehicle
   lags its plan, or wind pushes it down. Refusing that re-plan would keep a plan the vehicle
   is already off, so a re-plan whose start is below the cone (by more than the 0.05 m
   tolerance) exempts the nodes of its first **1 s** (`replan_glide_recovery_s`) from the cone
   and must be back inside it after that
   (`GuidanceDivert.AReplanStartingBelowTheConeRecoversInsideIt`). Re-plans that start inside
   the cone keep the cone from the first node: applying the exemption to every re-plan
   degraded tracking (0.82 m gate miss, 0.18 m/s arrival).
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
| Plan thrust band | `plan_throttle_min`, `plan_throttle_max` | 0.42 – 0.85 of max thrust | throttle margin for the tracker: 0.02 (400 N, 0.4 m/s² at 1000 kg) below the plan and 0.15 above it, inside the engine's 0.40 – 1.00 |
| Plan tilt | `plan_max_tilt_rad` | 10° | the tracker may tilt to 16°; at 12° the margin was too small to correct the lag (below) |
| Tracker tilt | `tracker_max_tilt_rad` | 16° | below the 20° ATTITUDE_LIMIT fault |
| Glide slope | `glide_slope_rad` | 10° | |
| Thrust-direction rate | `max_lateral_jerk_mps3` | 2 m/s³ | the attitude loop's turn rate (below) |
| Horizontal thrust lead | `thrust_lead_s` | 0.7 s | the attitude loop's lag (below) |
| First-plan handoff | `first_plan_handoff_cycles` | 25 cycles | K for the first plan: 0.25 s latency; covers its 615-unit work bound at 400 µs per unit (Planner thread and handoff, below) |
| Re-plan handoff | `replan_handoff_cycles` | 10 cycles | K for a re-plan: 0.10 s lookahead; its 164-unit bound at 400 µs per unit needs 7, the rest is margin for a loaded host |
| Planner thread | `planner_stack_kib`, `planner_nice` | 256 KiB, +1 | the thread's own stack (allocated and painted at init) and its niceness above the loop's |
| Re-plan period | `replan_period_s` | 2 s | |
| Gate | `gate_height_m`, `gate_radius_m`, `gate_speed_mps` | 8 m above the pad; within 1 m and 0.5 m/s | DIVERT → TERMINAL_DESCENT |
| Gate timeout | `gate_timeout_s` | 10 s after the plan ends | else DIVERT_ABANDONED (4) |
| Launch-pad margin | `launch_pad_margin_m` | 1 m beyond the landing zone | LAUNCH position check (ICD §8.1) |
| Re-plan window | `replan_tf_back_s`, `replan_tf_window_s` | [T − 0, T + 2 s] | re-plans arrive no earlier than the active plan (Divert manager, above) |
| Re-plan first solve at T | `replan_solve_at_time_left` | false | flown and rejected (above) |
| Re-plan cone recovery | `replan_glide_recovery_s` | 1 s | only for a re-plan starting below the cone |

The configuration is checked against the vehicle at startup and refused otherwise
(`check_fsw_against_vehicle`, `FswConfig.DivertCrossChecks`, `FswConfig.ThePlanThrustBandMustFitTheEngine`):
the plan's throttle band inside the engine's, `plan_max_tilt_rad` < `tracker_max_tilt_rad` <
the 0.35 rad (20°) ATTITUDE_LIMIT fault, and each handoff's K × 10 ms at least its work
bound × 400 µs (615 units for the first plan, 164 for a re-plan).

**Why 0.42.** The lowest plan thrust sets how light a vehicle can still descend: a plan
can only accelerate downward while T_min cos θ < m g. At 0.45 (9000 N) that stops at
903 kg, close to the 875 kg final-mass floor, so a divert from a light vehicle had almost
no descent authority and rest starts at 950 kg were refused. At 0.42 (8400 N) the limit is
843 kg, below the floor. The tracker keeps 0.02 of throttle below the plan; the tracking
ablations (`GuidanceTracking.*`) and every closed-loop flight below pass with it, and no
flight saturated the throttle at the bottom.

## Tracking: why each workaround is there

The plan is fuel-optimal for a point mass; the vehicle turns its thrust with an attitude
loop that needs about 0.7 s to follow a new direction. Three settings bridge the gap. Each
test below flies two divert scenarios (50 m east with noise and a 3.6 m/s wind against the
divert; diagonal, noise-free) with one workaround removed and compares them with the
shipped configuration (`fsw/tests/test_guidance_tracking.cpp`, with the flight's own plan
limits from `land_at_config`: the 0.42–0.85 plan band and the 875 kg floor), on fsw's
19-state navigation filter:

| Configuration | Max tracking error | Arrival speed at the gate | Hold error after arrival | Max tilt |
|---|---|---|---|---|
| Shipped (rate limit 2 m/s³, lead 0.7 s, plan tilt 10°) | 1.27 / 1.17 m | 0.18 / 0.16 m/s | 0.25 / 0.26 m | 15.4° / 14.4° |
| No rate limit | 2.67 / 2.52 m | 0.51 / 0.51 m/s | 0.43 / 0.49 m | 15.7° / 15.7° |
| No thrust lead | 1.28 / 1.23 m | 0.41 / 0.38 m/s | 0.72 / 0.73 m | 15.5° / 14.6° |
| Plan tilt 12° | 1.61 / 1.51 m | 0.11 / 0.03 m/s | 0.17 / 0.14 m | 15.6° / 14.9° |
| Plan tilt 16° (no margin) | 2.32 / 2.20 m | 1.01 / 0.78 m/s | 0.60 / 0.76 m | 19.6° / 16.0° |

These are flown with the planner thread's handoff (first plan 0.25 s, re-plans 0.10 s after
their state; before it 0.53 s and 0.42 s). With the fresher re-plans the 12° plan no longer
overshoots the gate (hold error 0.80–0.90 m before), and the 16° plan's re-plans are no
longer rejected (one per flight before); what still shows the missing margin there is the
arrival speed and, in the noisy flight, a 19.6° tilt.

* **Thrust-direction rate limit, 2 m/s³** (`WithoutTheJerkLimitThePlanCannotBeFollowed`):
  without it the optimum swings the thrust faster than the vehicle can turn; the tracking
  error doubles and the vehicle reaches the gate 2.8–3.2 times as fast.
* **0.7 s horizontal thrust lead** (`WithoutTheThrustLeadTheVehicleOvershootsTheGate`):
  without it the braking tilt comes late; the arrival speed is 2.3–2.4 times as high and the
  vehicle overshoots the gate by about 3 times as much.
* **10° plan tilt under a 16° tracker tilt** (`ThePlanNeedsTiltMarginBelowTheTracker`): with
  less margin the tracker has no tilt left to correct the lag; at 16° the tracking error
  grows by 1.8–1.9 times and the vehicle reaches the gate 4.9–5.6 times as fast (the test
  requires 1.5 and 3 times).

**What the filter changed.** These numbers were first measured on the stage-1 estimator,
which flew stage 2 until the navigation filter replaced it (docs/fsw/README.md,
Estimation). On the filter the shipped configuration holds the gate better (hold error
0.23–0.24 m, was 0.58 m) and arrives slightly faster (0.18–0.21 m/s, was 0.12–0.13 m/s).
The workarounds still matter, but less: without the rate limit or the lead the arrival is
1.8–3.0 times as fast rather than three to four times (the tests now require 1.5 times),
and the 16° plan peaked at 16.0–16.2° instead of 17.8–18.5°, so that test checked a
rejected re-plan instead of the tilt beyond 17° (with the planner thread, the arrival speed;
above). From the 15-state filter to the 19-state
one, the shipped and no-lead rows moved by at most 0.03 m and 0.01 m/s; the ablated plans
are more sensitive (a no-rate-limit flight now arrives at 0.64 m/s against 0.45 m/s, a 12°
flight at 0.15 m/s against 0.50 m/s).

## LAND_AT in the flight computer

`LandAtGuidance` (`guidance/land_at.hpp`) is what the flight computer flies in DIVERT and
TERMINAL_DESCENT. Mode rules and telemetry are in docs/icd.md §7–§9 and docs/fsw/README.md.

### Accepting LAND_AT

The command is acked or nacked in the cycle it arrives, but the first plan takes 0.25 s, so
the acceptance check (`check_target`) uses **necessary conditions only** (bounds that every
feasible trajectory satisfies, so it never refuses a target the full plan could reach), plus
one policy rule that the planner applies identically. A target it passes may still be
infeasible; DIVERT then ends in DIVERT_ABANDONED (below). With the plan's limits (thrust
T_min…T_max, tilt θ, final mass m_min = 875 kg, above) and the current CoM state r0, v0, m0,
target r_g = pad + (0, 0, gate height + CoM height), v_g = 0:

1. **Input.** Finite, in range (the planner's own input check): else `kPdgInvalidInput`.
   m0 ≤ m_min: `kPdgPropellant`, together with `kPdgGlideSlope` when the start is also
   below the cone (2); the planner reports the same bits without a solve
   (`GuidanceSearch.AStartBelowTheConeAtTheFloorReportsBothReasons`).
2. **Glide slope (policy).** A first plan must start inside the glide-slope cone over the gate:
   r0,z − r_g,z ≥ tan γ ‖r0,xy − r_g,xy‖ − 0.05 m. A start below it is refused with
   `kPdgGlideSlope`, here and by the planner (which refuses it without a solve,
   `GuidanceSearch.AStartBelowTheConeIsRefusedWithoutASolve`). Before, the start node was
   exempt from the cone and such a start was found infeasible only after the hold, or not
   at all; refusing it at the ack is consistent and tells the operator why (`LandAt.AStartBelowTheGlideConeIsRefusedAtTheAck`). The rule is
   for the first plan only; re-plans below the cone recover (Divert manager).
3. **Time of flight.** Horizontally the thrust acceleration is at most
   A_h = T_max sin θ / m_min, so covering the horizontal distance D with the current
   horizontal speed v_h (counted as if it pointed at the target) takes at least
   t_h = (√(v_h² + 2 A_h D) − v_h) / A_h. Vertically the same with
   A_up = T_max / m_min − g upward and A_dn = g − T_min cos θ / m0 downward (no bound when
   it is not positive). t_min = max(t_h, t_v) above the search's longest time of flight
   (60 s): `kPdgUnreachable`.
4. **Thrust floor.** If T_min cos θ ≥ m0 g, no thrust the plan may use accelerates the
   vehicle downward, and the mass only falls; it can then descend only as far as its sink
   rate carries it under a braking T_min cos θ / m0 − g. A target lower than that:
   `kPdgUnreachable`. With 0.42 this only bites below 843 kg, under the floor.
5. **Propellant.** Over any tf ≥ t_min, ∫‖u‖ dt ≥ ∫u_z dt = (v_g,z − v0,z) + g tf, and
   ‖u‖ ≥ T_min / m0 since m ≤ m0. With L the larger of the two at t_min, the final mass
   is at most m0 exp(−L / (Isp g0)); below m_min: `kPdgPropellant`.

Every bound only gets looser from the current state to the state the plan actually starts
from (at rest after the hold, lighter by the hover propellant), so the check stays
necessary for that plan too. A target that passes and that the plan then refuses ends in
DIVERT_ABANDONED (1): `LandAt.PlanInfeasibleAfterTheFastCheckAbandonsAndDescendsWhereItIs`
flies one with 160 kg of propellant, enough for the bound in 5 and not for the plan.
The nack's `value` carries the reason bits.

**Lowest mass at which a divert can start.** `GuidanceSearchSurvey.DISABLED_RestStartsAgainstAScan`
plans from rest at 99 points (2–45 m above the pad, 0–70 m from it; 64 are inside the cone)
at five masses, and scans tf on a 0.2 s grid as the reference:

| Start mass | Plan throttle min 0.45: valid in the scan / planned | 0.42 (shipped): valid in the scan / planned | Worst excess over the scan (0.42) |
|---|---|---|---|
| 1180 kg | 64 / 64 | 64 / 64 | 0.8 % |
| 1050 kg | 64 / 64 | 64 / 64 | 1.3 % |
| 950 kg | 28 / 26 | **64 / 64** | 5.8 % |
| 920 kg | 0 / 0 | 53 / 50 | 8.2 % |
| 900 kg | 0 / 0 | 7 / 7 | 4.0 % |

With 0.42 a divert from rest can start anywhere inside the cone down to **950 kg** (150 kg of
propellant, 110 kg above the reserve); between 950 and 920 kg most starts still plan; below
about 900 kg few do; at or below the 875 kg floor `check_target` refuses with
`kPdgPropellant`. A full vehicle (1200 kg) is about 1135 kg at LAND_AT after the climb to 20 m. The
three starts the planner misses at 920 kg (45 m high, 0–10 m out) have valid flights only in
a 0.2–0.4 s band around 12.2 s, between two of the upward probes; the planner then reports
`kPdgConstraintCheck` and DIVERT ends in DIVERT_ABANDONED, never in an unsafe plan.

### DIVERT

1. Hold the hover while the first plan is computed (in the planner thread, taken at the
   handoff 25 cycles on: 0.25 s); status NONE, no plan id. `time_to_go_s` counts down to the plan's start plus its flight.
2. Fly the plan to the gate, 8 m above the pad at rest, re-planning every 2 s (above). The
   attitude controller's tilt limit is the tracker's 16° in DIVERT and TERMINAL_DESCENT.
3. Gate captured (plan ended, within 1 m horizontally of the gate, slower than 0.5 m/s):
   → TERMINAL_DESCENT.
4. Abandon → DESCENT with DIVERT_ABANDONED and the reason in the value: 1 the first plan
   is infeasible, 2 its solver failed or its input was invalid, 3 nav DEGRADED (decided by
   the flight computer), 4 the gate is not captured within 10 s of the plan's end, 5 the
   first plan was not ready at its handoff cycle (real-time pacing; PLANNER_OVERRUN). A
   rejected re-plan, or one not ready at its handoff, is not an abandon: the active plan is
   kept. DESCENT starts from the measured state and, the vehicle moving at divert speed,
   arrests it first (The arrest, below): the vehicle lands where it stops, not back where it
   gave up.
5. **PROPELLANT_LOW** ends DIVERT in DESCENT (icd.md §9). In DIVERT it is evaluated against
   what the divert still needs: reserve + the active plan's propellant left (from its mass
   profile at the current time) + hover flow × (the terminal profile's time from the gate,
   7.76 s, + 1.0 s). The plan's own floor keeps 2.2 s beyond the profile, so the check leaves
   1.2 s of hover flow (about 4 kg) for burning more than the plan between re-plans; past
   that, the plan can no longer be flown to the gate with the reserve intact. During the
   hold, before a plan exists, it is the stage-1 requirement from the current height with a
   4 s margin. `LandAt.PropellantLowInDivertEndsItInDescent` flies an engine 25 % weak with
   300 kg of propellant: the fault monitor raises PROPELLANT_LOW in DIVERT, the flight
   computer goes to DESCENT with 74.1 kg left, and the vehicle lands 0.2 m from TP-1.

### TERMINAL_DESCENT

The reference descends vertically over the pad centre with the stage-1 DESCENT profile
(rate 0.5/s × height, at most 2 m/s, 0.5 m/s for the last metre, 1 m/s² rate limit) from the
height and sink rate at the gate. The same tracker follows it, so the horizontal error at
the gate (0.5–1.0 m in the flights below) is nulled on the way down, and its wind
integrator, carried over from DIVERT, keeps the vehicle over the pad. Integrators stop
below 0.2 m base height. Touchdown is assessed as in DESCENT, HARD_IMPACT included.
PROPELLANT_LOW is evaluated against reserve + hover flow × (the profile's time to go from the
current height and sink rate + 1.0 s): the same profile time the plan's floor pays for, so
the requirement falls as the descent burns and a plan that ended at the floor lands without
the fault. A late divert that keeps the reserve therefore raises nothing and leaves nothing
latched to refuse the next LAUNCH (`LandAt.ALateDivertThatKeepsTheReserveRaisesNoPropellantLow`:
LAND_AT at 935, 930 and 925 kg lands 0.16, 0.15 and 0.14 m from TP-1 with 59.7, 55.5 and
51.0 kg left, and ARM and LAUNCH are acked after it). When the fault is raised it changes
nothing: the vehicle is already descending onto the pad, and DESCENT from here would land it
off the pad (`LandAt.PropellantLowInTerminalDescentChangesNothing`).

### The arrest

Every way out of DIVERT or TERMINAL_DESCENT that is not a landing on the pad lands where the
vehicle is: DESCENT on an abandon or PROPELLANT_LOW, ABORT on the ABORT command or an
abort-class fault (NAV_INVALID, GNSS_LOST, IMU_INVALID, ENGINE_PRESSURE, ATTITUDE_LIMIT).
Both modes held the position where they began, on the hover hold's position loop (8.6° of
tilt). From a divert at up to 7.6 m/s that loop overshot the hold point by up to 27 m and
pulled the vehicle back while it descended; in the stage-3 relay-fault trials 52 flights
touched down on that swing back at 0.5 to 2.3 m/s lateral, over the 0.5 m/s limit.

DESCENT and ABORT now stop the vehicle first when they begin with it moving
(`AbortArrest`, `[abort]` of fsw.toml, icd.md §9). It applies on entry into either mode, and
on the ABORT restart when the fallback descent begins (icd.md §9.1), whenever the estimated
horizontal speed is over `arrest_enter_speed_mps` (0.5 m/s), so a hover that ends on its
timer, at rest, is not arrested and nominal flights are unchanged.

* **Horizontal.** A velocity null: a = −`arrest_gain_per_s` (1/s) × v_h, limited in
  magnitude to `arrest_accel_limit_mps2` (2.5 m/s²), in place of the position loop. The
  attitude controller's tilt limit is `arrest_max_tilt_rad` (0.28 rad, 16°, the tracker's)
  instead of the hover hold's 8.6°: 2.5 m/s² needs 14.3° of tilt at 1 g. fsw refuses a
  configuration in which it is below the hover hold's limit or reaches the `ATTITUDE_LIMIT`
  threshold (0.35 rad).
* **Limited.** With the IMU lost (the attitude is not measured, only dead-reckoned), or
  ENGINE_PRESSURE or ATTITUDE_LIMIT active (an engine or an attitude that cannot be trusted
  with a larger demand), the arrest asks no more than the stage-1 ABORT: the hover hold's
  tilt limit, the lateral acceleration within g0·tan of it (1.5 m/s²), and the descent
  reference changed at the mode's own 1 m/s². Once limited it stays so until it ends
  (docs/fsw/README.md, "Limits of stage 2").
* **Vertical.** The descent is limited to `arrest_descent_speed_mps` (1 m/s), approached at
  `arrest_descent_accel_mps2` (2 m/s²), so the vehicle does not reach the ground while still
  moving sideways. The hold point follows the vehicle.
* **End.** Below `arrest_exit_speed_mps` (0.2 m/s), or after `arrest_timeout_s` (10 s), or
  on touchdown. On DESCENT → ABORT, or the ABORT restart, it is decided again: over the
  entry speed it restarts; between the exit and the entry speed a running arrest goes on
  with its start time kept. The velocity it nulls is the flown estimate's: after a GNSS
  fault the backup's, which lags by up to 0.5 m/s while manoeuvring. The hold point stays where the arrest ended; the mode's own
  profile (2 or 3 m/s, 0.5 m/s for the last metre) and the position hold take over.

From 7.6 m/s, the largest divert speed, the velocity null alone needs at most 2 s at the
acceleration limit and then ln(2.5 / 0.2) ≈ 2.5 s of exponential decay (time constant
1/gain), plus the attitude loop's lag; the test bounds it at 5.5 s. Measured
(`ClosedLoop.ArrestFromTheLargestDivertSpeedStaysInLimits`, the vehicle pushed to 7.6 m/s in
a 20 m hover, then the ABORT command): stopped in 3.36 s, 3.2 m of height lost, peak tilt
14.2°, 58 kg of propellant from the abort to touchdown with 276 kg left, touchdown 0.52 m/s
down and 0.00 m/s lateral 14.3 m beyond the abort point. Sinking 5.1 m/s at entry it loses
7.6 m of height (`…WhileSinkingStaysInLimits`); limited, after ENGINE_PRESSURE or
ATTITUDE_LIMIT, it takes 4.6 to 5.1 s, 4.1 to 4.3 m of height, at an 8.6 to 8.7° peak. The distance covered is about
(v0² − v1²)/(2 a_max) + v1/gain with v1 = min(v0, a_max/gain) (8.1 m from the 5.9 m/s of
`LandAt.NavDegradedInDivertAbandonsTheTarget`), plus the attitude loop's lag.

### Telemetry

`guidance_status` is the status of the latest completed solve (SOLVED when it converged,
SUBOPTIMAL when accepted near-converged, INFEASIBLE, or FAILED for a solver failure or
invalid input), NONE while the first plan is computed and outside the two modes.
`guidance_plan_id` increments with every plan adopted. `time_to_go_s` is the plan's time
left plus the terminal descent from the gate (7.8 s from 8 m), or the profile's time left
in TERMINAL_DESCENT. During the hold it is the time to the first plan's start (begin +
latency − now) plus the terminal descent, then, once the plan is computed, also its flight. The predicted touchdown is the plan's end point over the pad.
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

**Closed loop** (`GuidanceTracking.*`, `fsw/tests/test_guidance_tracking.cpp`). The flight
computer flies ARM, LAUNCH to 20 m and 3 s of HOVER on the 6-DOF test plant. Then a divert to
a gate 8 m above a pad 50 m away runs with fsw's estimator (the 19-state navigation filter, a
copy stepped on the same frames), mass model and attitude controller (the flight computer's,
carried on with the gimbal trim it learned in stage 1 and its observer running),
`DivertGuidance` and `PlanTracker`:

| Flight | Plan tf / propellant | Flown propellant | Arrival miss (horizontal / vertical) | Arrival speed | Max tilt | Hold error, 3 s after | Re-plans (rejected) | Throttle-saturated cycles |
|---|---|---|---|---|---|---|---|---|
| Noise-free | 11.07 s / 49.8 kg | 54.9 kg | 0.23 m / 0.14 m | 0.16 m/s | 15.3° | 0.27 m | 4 (0) | 222 |
| Sensor noise, 3.6 m/s wind | 11.08 s / 49.8 kg | 54.9 kg | 0.20 m / 0.15 m | 0.18 m/s | 15.4° | 0.25 m | 4 (0) | 223 |
| Diagonal (−35, 35) m, thrust −3 %, Isp −2 %, wind | 11.01 s / 49.4 kg | 55.6 kg | 0.13 m / 0.06 m | 0.15 m/s | 14.3° | 0.14 m | 4 (0) | 94 |
| 200 kg loaded (935 kg at the divert), 50 m east, noise, wind | 11.44 s / 42.8 kg | 47.0 kg | 0.32 m / 0.05 m | 0.15 m/s | 15.5° | 0.33 m | 4 (0) | 22 |
| The same to TP-1 (40, 30) m | 11.44 s / 42.8 kg | 47.0 kg | 0.25 m / 0.05 m | 0.16 m/s | 15.0° | 0.25 m | 4 (0) | 22 |

The table is flown with the planner thread's handoff. Before it (first plan 0.53 s, re-plans
0.42 s after their state) the misses were 0.03–0.32 m / 0.02–0.09 m, the arrival speed
0.16–0.24 m/s and the throttle-saturated cycles 17–163; the plans themselves moved by at
most 0.1 kg.

The tests require less than 1 m horizontal and 0.5 m vertical miss, 0.5 m/s, 17° (the
ATTITUDE_LIMIT fault is at 20°), 1.5 m hold error, at least one re-plan, and propellant
within −10 %/+15 % of the first plan, the diagonal case included. Every flight moves its
gate arrival +1.17 s over four re-plans. The gimbal trim runs through these flights (up to
0.4–0.8 mrad learned from noise and wind; there is no CoM offset). On `main` it was off
here: which re-plan sequence a flight took was sensitive to differences far below anything
the trim learns (a 0.003 mrad trim moved the diagonal flight from 55.5 to 57.5 kg), the
re-plan sensitivity described under Re-plan. With that fixed the trim changes no number in
the table by more than 0.01 m or 0.1°. On the stage-1 estimator, which these tests flew before the navigation filter replaced it, the horizontal
arrival miss was 0.49–0.75 m and the arrival speed 0.13–0.21 m/s; on the 19-state filter the
miss is 0.13–0.32 m and the hold error after arrival 0.14–0.33 m (was 0.51–0.75 m). **The throttle
saturates**, every cycle of it at the
engine's 0.40 minimum and none at the top: the plan's 0.42 floor leaves only 0.02 (400 N)
for the tracker, so when the plan sits at its floor (the start of the plan, braking the
climb) a small correction downward reaches the engine's. The tracker freezes its vertical
integrator while the throttle is at a limit (conditional integration), so it does not wind
up; the gate is captured in every flight (`GuidanceTracking.LightVehicleDivertsCountTheThrottleFloor`
flies the light cases).

**The diagonal case and re-plan sensitivity.** On `main`, with the 15-state filter, the
fourth re-plan of the diagonal case settled on an arrival 1.06 s later instead of 0.29 s
(a plan that brakes, coasts at the throttle floor and brakes again) for a start state
0.15 m and 0.19 m/s off the one the stage-1 estimator flew; the vehicle reached the gate at
0.56 m/s and flew 58.7 kg against the first plan's 49.3 kg (+19 %), and the test was bounded
at 0.6 m/s and +20 %. The cause was a solve failing at a knife edge, not the cost (Re-plan,
"Re-plan sensitivity", with the 100-draw study). The diagonal case is now bounded like the
others, at 0.5 m/s and +15 %: it arrives at 0.15 m/s with 55.6 kg (+13 %), and the
test's 10 perturbed draws at 0.15–0.17 m/s with 55.6 kg (before the planner thread all 100
draws of the study arrived within 0.15–0.31 m/s and 55.5–55.6 kg).

**LAND_AT through the flight computer** (`LandAt.*`, `fsw/tests/test_land_at.cpp`): the
complete flight computer on the test plant, ARM, LAUNCH to 20 m, 3 s of HOVER, LAND_AT TP-1
(50 m away at E 40, N 30) until IDLE on the pad, on the navigation filter. Truth miss is the
base centre to the pad centre at touchdown.

| Flight | Miss | Gate miss | Touchdown down / lateral | Propellant (LAND_AT to touchdown) | First plan | Hover drift meanwhile | LAND_AT to touchdown | Max tilt | Gate arrival moved (re-plans) |
|---|---|---|---|---|---|---|---|---|---|
| Noise-free | 0.03 m | 0.23 m | 0.52 / 0.03 m/s | 90.2 kg | 0.24 s | 0.00 m | 20.6 s | 14.5° | +1.17 s (4) |
| Noise, 3.0 m/s wind, thrust −3 %, Isp −2 % | 0.15 m | 0.27 m | 0.50 / 0.05 m/s | 91.3 kg | 0.24 s | 0.01 m | 20.5 s | 14.4° | +1.17 s (4) |
| Noise, 3.6 m/s wind, thrust +3 %, Isp +2 % | 0.04 m | 0.25 m | 0.53 / 0.04 m/s | 89.2 kg | 0.24 s | 0.01 m | 20.7 s | 14.6° | +1.17 s (4) |
| Noise, 4.0 m/s wind, thrust −3 %, Isp −2 % | 0.05 m | 0.25 m | 0.50 / 0.05 m/s | 91.0 kg | 0.24 s | 0.00 m | 20.4 s | 14.5° | +1.17 s (4) |
| Noise, 3.5 m/s wind, thrust +3 %, Isp +2 % | 0.14 m | 0.23 m | 0.53 / 0.05 m/s | 89.3 kg | 0.24 s | 0.01 m | 20.8 s | 14.6° | +1.17 s (4) |
| TP-1 back to LP-1, noise-free | 0.02 m | 0.36 m | 0.51 / 0.04 m/s | 79.1 kg | 0.24 s | 0.00 m | 20.8 s | 13.4° | +1.17 s (4) |

These flights use the planner thread's handoff (the first plan 0.25 s after LAND_AT, counted
here from the ack's cycle, so 0.24 s; re-plans 0.10 s after their state). Before it the first
plan took 0.52 s, the flights 20.7–21.1 s and 80.4–92.4 kg (now 20.4–20.8 s and
79.1–91.3 kg), with touchdown misses of 0.03–0.16 m and gate misses of 0.15–0.37 m.

The tests require a landing on the pad without HARD_IMPACT through DIVERT and
TERMINAL_DESCENT, miss < 1 m each and median < 0.3 m, touchdown within the `vehicle.toml`
limits, tilt < 17°, the first plan within 0.6 s and less than 0.3 m of drift meanwhile.
These flights run with the gimbal trim on, on the 19-state filter. The gate miss is
0.23–0.36 m (on the stage-1 estimator 0.52–1.03 m), the touchdown miss 0.02–0.15 m
(0.01–0.12 m) and the touchdown's lateral speed 0.03–0.05 m/s (0.05–0.14 m/s). Every
flight's re-plans move the arrival +1.17 s over four. On `main` the 3.6 m/s flight settled
on a later arrival (+1.93 s; Re-plan, "Re-plan sensitivity"): 0.10 m, gate 0.38 m,
0.09 m/s lateral, 91.1 kg and 21.2 s against 0.03 m, 0.24 m, 0.06 m/s, 90.3 kg and 21.0 s
now. On the 15-state filter the gate miss was 0.14–0.38 m, the touchdown miss 0.03–0.17 m
and the lateral speed 0.03–0.15 m/s.

**GNSS position bias.** The filter estimates a constant GNSS bias `b_p` on the launch pad
(docs/nav.md §7.5): before launch the pad prior and the ZUPTs hold the position, so the fixes
estimate the bias. Guidance puts the *estimate* on the pad, and the estimate is the truth
plus the bias minus `b_p`, so the vehicle lands off the pad by `b_p`'s error, not by the
bias. Two numbers are reported: the **guidance-relative miss** (truth base position plus
the GNSS bias minus `b_p`, minus the pad: guidance's own error) and the **truth miss**
(from the pad centre), which navigation limits. `LandAt.GnssBiasIsEstimatedOnTheLaunchPad`
flies four biases of 0.61–0.72 m and reads `b_p` when fsw enters LANDED: `b_p` error
0.09–0.16 m, truth miss 0.06–0.25 m, guidance-relative miss 0.07–0.16 m. It bounds `b_p`'s
error at 0.3 m, the guidance-relative miss at 0.3 m per flight and 0.2 m median, and the
truth miss at 0.4 m. The same formula without `b_p`, right for the 15-state filter, which
did not estimate the bias, gives 0.43–0.65 m on these flights; on that filter the test's
truth miss was 0.61–0.82 m and its guidance-relative miss 0.01–0.13 m. A bias and an error
in the pad's survey are not separable (docs/nav.md §7.5).

**SIL against hs-sim with turbulence and dispersions.** `hs-fsw` against main's `hs-sim`
(stage-2 sim: Dryden turbulence, steady wind and every per-seed dispersion: mass, CoM, thrust
bias and misalignment, throttle lag, sensor biases, **GNSS position bias 0.3 m per axis
1σ**), afap pacing, 3 runs in parallel on the development host. Truth miss is the base
centre at touchdown to the TP-1 centre (from the sim's truth, matching `summary.json`
`landing.miss_distance_m` within 0.03 m). The guidance-relative miss is |touchdown + GNSS
bias − pad|, the part guidance controls while the estimate carries the whole bias (the
stage-1 estimator and the 15-state filter). The 19-state filter estimates the bias, so its
rows give |touchdown + GNSS bias − `b_p` − pad|, with `b_p` at the touchdown tick from
replaying the recorded sensors through `hs-fsw-nav-replay`, and the first form in brackets.
Neither form is gated. Since stage 2's final gate `sil-precision` bounds the **fsw-estimated
miss** instead: the distance from fsw's own estimate of the base centre in its first LANDED
telemetry packet (CoM estimate minus the body axis times the CoM height, `vehicle.toml`) to
the pad. That is the miss as fsw believes it, so it is guidance's and the touchdown logic's
error on fsw's own picture, with no bias formula and no replay. The truth miss, which adds
the navigation error, is bounded beside it (docs/sil.md, "Precision-landing bounds"). Both
are also bounded as a median over each CI campaign, which catches a systematic aiming error
of 0.05 m on CI's seeds (docs/sil.md, "Median bounds"). The
rows on the filter were
flown on this branch; the rows marked *stage-1 estimator* were flown on `main` before the
filter replaced it.

| Campaign | Landed on TP-1 | Truth miss median / max | Guidance-relative median / max | Touchdown down / lateral (max) | Propellant LAND_AT → touchdown |
|---|---|---|---|---|---|
| **After** the trim, on the **19-state filter**: `precision_landing.toml` + `precision_landing` sequence (LAND_AT at 14 s), seeds 1–20 | 20/20 | 0.11 / 0.17 m | 0.08 / 0.25 m (0.42 / 0.76 m) | 0.52 / 0.08 m/s | 90.5–95.1 kg |
| **After** the trim, on the 15-state filter: the same | 20/20 | 0.24 / 0.82 m | 0.11 / 0.19 m | 0.52 / 0.10 m/s | 90.6–95.3 kg |
| **Before** the trim, on the 15-state filter: the same | 20/20 | 0.28 / 0.83 m | 0.09 / 0.27 m | 0.52 / 0.11 m/s | 90.5–94.8 kg |
| *Stage-1 estimator*, **after** the trim: the same | 20/20 | 0.29 / 0.85 m | 0.11 / 0.23 m | 0.53 / 0.17 m/s | 90.6–93.2 kg |
| *Stage-1 estimator*, **before** the trim: the same | 20/20 | 0.28 / 0.85 m | 0.13 / 0.27 m | 0.53 / 0.21 m/s | 90.5–95.5 kg |
| *Stage-1 estimator*, **before** the trim: the same with a 6 m/s headwind against the divert, gusts 1.5 m/s, Dryden W20 15.4 m/s, seeds 1–10 | 10/10 | 0.36 / 0.86 m | 0.14 / 0.33 m | 0.54 / 0.18 m/s | 90.2–95.6 kg |
| **After** the trim, on the **19-state filter**: the same with a 6 m/s crosswind, seeds 1–10 | 10/10 | 0.11 / 0.18 m | 0.11 / 0.25 m (0.44 / 0.73 m) | 0.53 / 0.09 m/s | 90.7–92.6 kg |
| **After** the trim, on the 15-state filter: the same crosswind | 10/10 | 0.36 / 0.76 m | 0.11 / 0.24 m | 0.53 / 0.12 m/s | 90.6–92.5 kg |
| *Stage-1 estimator*, **after** the trim: the same crosswind | 10/10 | 0.30 / 0.81 m | 0.15 / 0.23 m | 0.53 / 0.14 m/s | 90.5–93.8 kg |
| *Stage-1 estimator*, **before** the trim: the same crosswind | 10/10 | 0.33 / 0.85 m | 0.12 / 0.25 m | 0.54 / 0.17 m/s | 90.5–95.4 kg |
| **After** the trim, on the **19-state filter**: `hover_dispersed.toml` + `divert_demo` (LAND_AT at 16 s), seeds 1–10 | 10/10 | 0.11 / 0.19 m | 0.08 / 0.21 m (0.45 / 0.80 m) | 0.52 / 0.06 m/s | 89.9–93.9 kg |
| **After** the trim, on the 15-state filter: the same | 10/10 | 0.36 / 0.74 m | 0.09 / 0.23 m | 0.52 / 0.06 m/s | 89.9–91.8 kg |
| **Before** the trim, on the 15-state filter: the same | 10/10 | 0.30 / 0.80 m | 0.14 / 0.24 m | 0.52 / 0.06 m/s | 89.8–91.3 kg |
| *Stage-1 estimator*, **before** the trim: the same | 10/10 | 0.42 / 0.86 m | 0.16 / 0.24 m | 0.52 / 0.13 m/s | 89.9–97.4 kg |
| *Stage-1 estimator*, **before** the trim: late divert, `precision_landing` with a 60 s hover and LAND_AT at T+55 s (958–979 kg), seeds 1–3 | 3/3 | 0.20 / 0.50 m | 0.10 / 0.13 m | 0.53 / 0.14 m/s | 77.2–80.8 kg (80–98 kg left) |
| *Stage-1 estimator*, **before** the trim: the same, LAND_AT at T+60 s (939–960 kg) | 3/3 | 0.35 / 0.53 m | 0.10 / 0.19 m | 0.60 / 0.19 m/s | 75.1–80.6 kg (64–79 kg left) |
| *Stage-1 estimator*, **before** the trim: the same, LAND_AT at T+63 s (927–948 kg) | 3/3 | 0.37 / 0.56 m | 0.12 / 0.20 m | 0.69 / 0.14 m/s | 74.2–77.6 kg (53–71 kg left) |

Each row says which estimator flew it and whether the gimbal trim was in (docs/fsw/README.md,
"Gimbal trim", PR #14). The *stage-1 estimator* rows are `main` before the navigation
filter: **after** the trim at `3aefc69`, **before** it at `2d43dc9`. The rows on the
15-state filter are this branch before #16: **after** the trim since its rebase onto
`3aefc69`, **before** it at the commit before that rebase. The rows on the 19-state filter
are this branch since its rebase onto `0e856d5` (#16). The headwind and late-divert rows were flown on the
stage-1 estimator before the trim only. On the 15-state filter the trim changes these
campaigns within the seed-to-seed spread (the truth miss follows the GNSS bias; the
guidance-relative maximum is 0.19–0.24 m after against 0.24–0.27 m before). The 19-state
filter takes the largest truth miss from 0.74–0.82 m to 0.17–0.19 m: the miss follows
`b_p`'s error (at most 0.24 m) instead of the bias (up to 0.79 m). Its guidance-relative
maximum, 0.21–0.25 m, is about the 15-state filter's.
`LandAt.TrimStaysAtTheCoMOffsetAngleThroughTheDivert` checks the trim through a divert's
throttle range on the test plant (4.0 mrad needed, 3.5–4.2 mrad held at 8–18 kN). Every run
flies ASCENT, HOVER, DIVERT, TERMINAL_DESCENT and lands on TP-1 within the `vehicle.toml`
touchdown limits (2.0 / 0.5 m/s); the divert's apex is 29.3–30.8 m (the 53 m ceiling is not
reached). On the stage-1 estimator and the 15-state filter the truth miss follows the GNSS
bias seed by seed.
(`hover_dispersed.toml` scores a landing on the launch pad, so the sim marks the
`divert_demo` runs FAIL; they are scored here from truth.) The late diverts reach the
reserve-intact landing without PROPELLANT_LOW; two of them touch down harder (Limits). The
40 runs on the 19-state filter (before the planner thread) were flown 4 at a time (the crosswind on an otherwise idle
host, the others while other work kept the host at a load average of 5–6): no run had an
overrun, and the slowest cycle was the first-plan cycle right after LAND_AT (DIVERT, 12
planner units, 2.4–3.7 ms) in 39 of them and an ASCENT cycle of 9.0 ms, a host stall, in
the other. The cycle budget with the planner is measured
on an idle host in docs/fsw/README.md. The 40 runs on the 15-state filter after the trim
were flown while other work loaded the host (load
average 10–25): 18 of them had 1–6 overruns, with slowest cycles of 3.2–30.1 ms, the
first-plan cycle right after LAND_AT (DIVERT, 11–12 planner units) in 25 of the 40; those
timings measure the host. In the 30 runs on the 15-state filter before the trim (host load
average 7–14) no run had an overrun; the
slowest cycle was the first-plan cycle in 28 of them, 2.2–5.0 ms, and a LANDED cycle in the
other two (2.9 and 6.2 ms). On the stage-1 estimator, on an idle development host, no run had an
overrun and the slowest cycle of every divert run was that first-plan cycle, 2.1–3.7 ms;
the table was first flown under a load average of about 21 from other work, and 34 of its
59 runs had 1–31 overruns, with slowest cycles of 4.8–34.5 ms in HOVER, IDLE and LANDED as
well as DIVERT, so these timings measure the host, not fsw (overruns are reported, not
scored, in afap SIL). The stage-1 `sil-hover`
campaign (`hover.toml` + `hover_demo`, seeds 1–10) passes 10/10 with the flight metrics of
docs/fsw/README.md.

## Limits

* **Discretization.** 20 intervals; the last is vertical. Constraints hold at the nodes
  (glide slope) or over each interval (thrust, tilt), not between nodes for the glide slope.
* **Fixed latency.** The first plan starts 0.25 s after the divert begins, whatever the
  problem; the vehicle hovers meanwhile. K is sized for the work bound at 400 µs per unit,
  not for the typical plan (Planner thread and handoff).
* **In real time an overrun is possible, and it ends the divert.** If the planner thread
  does not finish by the handoff (a processor slower than 400 µs per unit, or starved by
  something else), the first plan's overrun abandons the target and lands where the vehicle
  is, and a re-plan's leaves the active plan in place. Replicas that vote on exact outputs
  then disagree in that cycle; K is what keeps it from happening on a healthy processor.
* **Necessary-only acceptance.** LAND_AT is acked on necessary conditions and the
  below-cone rule; a target that passes can still be found infeasible by the full plan, and
  then ends in DIVERT_ABANDONED.
* **Below-cone starts are refused.** A first plan from below the 10° cone over the gate is
  not attempted, even where a steep climb could reach the gate: from a 20 m hover the cone
  limits LAND_AT to pads within about 68 m.
* **Re-plans arrive later.** A re-plan's time of flight is never shorter than the active
  plan's time left, so the predicted arrival only moves later (+1.17 s over a divert in
  every closed-loop flight, above).
* **A re-plan solve can still fail.** The sensitivity to the start state came from solves
  failing next to the optimum (Re-plan); those are now kept, and a failure no longer moves
  the search to later arrivals. A solve that fails for another reason at the window's short
  end still makes the re-plan take its next-shortest valid point (0.18 s later).
* **A light terminal descent lags its profile at the throttle floor.** From a gate near the
  875 kg floor the engine's 0.40 minimum gives only about 0.5–0.7 m/s² downward against the
  profile's 1 m/s² ramp, so the tracker sits at the floor for 2–4 s at the start of
  TERMINAL_DESCENT, lags, and catches up near the ground. Late diverts on main's sim
  (LAND_AT at T+55/60/63 s, seeds 1–3, below, flown on the stage-1 estimator) touch down at
  0.51–0.53 m/s in 7 of 9 runs and at 0.60 and 0.69 m/s in 2, against 0.51–0.54 m/s in
  every nominal run; the limit is 2 m/s. Capping the profile's downward acceleration at what the floor allows at the current
  mass was tried and not kept: with a 0.1 m/s² margin it gave 0.56 and 0.60 m/s; with
  0.3 m/s², 0.53 and 0.55 m/s, but the slower descent costs about 5 kg, so the final-mass
  floor would rise to about 880 kg and LAND_AT at 925 kg would no longer reach TP-1 with
  the reserve.
* **Starts at or above the ceiling while climbing are refused.** The ceiling is the higher
  of 53 m CoM and the start height, applied from node 1, so a start at 52.5–58 m climbing
  at 1.5–2.8 m/s must stop below it by the first node, which only a long time of flight
  allows; the search does not reach it and reports CEILING | CONSTRAINT_CHECK. LAUNCH
  (at most 50 m) does not produce such states; LAND_AT at 52.5 m climbing at 1.0 m/s, or
  at 52.9 m climbing at 0.48 m/s, plans and lands on TP-1 (peak 53.2 m).
* **GNSS bias.** The landing is as accurate as the position estimate. The filter estimates a
  constant GNSS bias on the launch pad (docs/nav.md §7.5), so the touchdown moves by that
  estimate's error, 0.23 m at most in the SIL campaigns above, which is most of the truth
  miss there. The estimate is no better than the pad's survey. In flight nothing else
  measures horizontal position: part of a slow receiver drift goes into the position
  estimate, and a horizontal jump is confirmed by a reset and goes into it whole
  (docs/nav.md §7.4). The touchdown moves with the estimate.
* **Re-plans cost propellant.** A re-plan that has to arrive later than the plan it replaces
  flies longer: the flown propellant is 10 % above the first plan in the closed-loop tests,
  and 19 % in the diagonal case above.
* **The lead and gains are tuned** to this vehicle's attitude loop (inertia, gimbal limits
  and rates). A different vehicle needs them re-tuned.
* **Timing is measured on a non-real-time host** (WSL2 on a 16-core desktop); the bound per
  plan is in units, and the unit time on the flight processor has to be measured there.
  The configuration assumes 400 µs per unit, and the handoff cycles K follow from it.
* **No altitude-dependent terrain.** The glide slope is a cone over the target point only.
