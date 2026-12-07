# hs-sim models

Reference for the physics, actuator, environment and sensor models in
[`sim/`](../../sim). Parameters come from
[`config/vehicle.toml`](../../config/vehicle.toml) (the vehicle, shared with
fsw) and the scenario file (everything else, see
[`sim/scenarios/hover.toml`](../../sim/scenarios/hover.toml)). Frames and units
follow [docs/icd.md](../icd.md) section 1: world ENU with z up and the origin at
the pad center, body +z toward the nose, quaternions scalar-first Hamilton
body-to-world.

## Time stepping

One physics tick is 1 ms (`PHYSICS_RATE_HZ = 1000`). Each tick:

1. Apply any actuator command due at this tick (zero-order hold; an optional
   transport delay in whole ticks, default 0).
2. Advance the engine and gimbal actuator models by 1 ms (exact discrete
   first-order lags, limits).
3. Integrate the rigid body with classical RK4 over 1 ms, with thrust, gimbal
   and wind held constant over the step. Renormalize the quaternion, clamp the
   mass at the dry mass.
4. Post-step: leg loads, IMU accumulation, GNSS epoch, wind gust and turbulence step, phase
   monitor.

Every 10th tick (100 Hz) the sensors are sampled and the flight computer
(fsw over the lockstep link, or a standalone controller) returns the command
for the next 10 ticks.

Why RK4 at 1 kHz: the stiffest dynamics are the leg contacts (vertical mode
about 32 rad/s, horizontal friction decay about 300 1/s), so `h λ` stays below
0.3, far inside RK4's stability region, while free-flight dynamics are
integrated to rounding error (the analytic tests below hold to 1e-9 or better).

## Rigid body

State `x = (r, v, q, ω, m)`: CoM position and velocity (world), attitude, body
rate (body axes), total mass.

```
ṙ = v
v̇ = (F_thrust + F_drag + F_legs) / m − g0 ẑ
q̇ = ½ q ⊗ (0, ω)
ω̇ = I⁻¹ (τ − ω × I ω)          principal axes, I = diag(Ixx, Iyy, Izz)
ṁ = −T / (Isp g0)               while m > m_dry
```

* **Inertia follows mass**: each principal moment is linear in mass between
  `inertia.dry_kg_m2` (800 kg) and `inertia.full_kg_m2` (1200 kg). The
  variable-mass `İ ω` term and jet damping are neglected (propellant drains
  slowly along the axis; at most 8 kg/s against 1200 kg).
* **Gravity**: uniform `g0 = 9.80665 m/s²`, flat non-rotating Earth.

## Engine and gimbal

| Item | Model | Parameters |
|---|---|---|
| Ignition | `engine_on` starts a timer; thrust starts rising after the delay. `engine_on = false` shuts down at once and thrust decays through the lag. | `ignition_delay_s` = 0.2 |
| Throttle | Running: command clamped to `[throttle_min, throttle_max]`; actual throttle `τ` follows `τ̇ = (τ_cmd − τ)/T` (exact discretization). Thrust `T = τ · max_thrust_n`. | 0.4 .. 1.0, `T` = 0.1 s, 20 kN |
| Flameout | Propellant at 0: thrust 0 immediately. | |
| Gimbal | Each axis: command clamped to ±limit, first-order servo lag, per-tick motion limited by the rate limit, then the angle limit. | ±7°, 20 °/s, 0.02 s |
| Thrust direction | `d = (sin δy cos δx, −sin δx, cos δy cos δx)` in body axes (ICD §1). | |
| Thrust moment | Force acts at the gimbal point `r_g`, so `τ = r_g × T d`. For small angles `τx = −L T δx`, `τy = −L T δy` with `L = 2.5 m`. | `gimbal_point_body_m` |
| Clamping | Out-of-range or non-finite commands are clamped, never rejected, and counted (`clamped_*_commands` in the summary). | |

## Aerodynamics and wind

* Drag at the CoM: `F = −½ ρ Cd A |v_rel| v_rel`, `v_rel = v − w`, with the
  same `Cd A` axially and laterally (`aero.*`). No aerodynamic moment.
* Wind `w = w_steady + g(t) + u_turb(t)`; each world axis carries an
  independent first-order Gauss-Markov gust `g[k+1] = a g[k] + σ √(1 − a²) n[k]`,
  `a = exp(−Δt/τ)`, started in its stationary distribution (`[wind]`).
* The wind is evaluated at the CoM and held over each RK4 step; it acts only
  through drag (there is no aerodynamic moment, so turbulence moves the
  vehicle but does not torque it directly).

### Continuous turbulence (Dryden, low altitude)

`[wind.turbulence] model = "dryden"` adds continuous turbulence; the default
`"none"` adds nothing, so the hover scenario is unchanged. The model is the
Dryden form of MIL-F-8785C §3.7.2 (Flying Qualities of Piloted Airplanes,
1980) with the low-altitude scale lengths and intensities of MIL-HDBK-1797
(1997), the same form as the common Dryden wind-turbulence blocks of
simulation toolboxes. With `h` the CoM height above the pad in feet,
clamped to the model's range 10 ft ≤ h ≤ 1000 ft:

| Quantity | Value |
|---|---|
| Vertical scale length | `L_w = h` |
| Horizontal scale lengths | `L_u = L_v = h / (0.177 + 0.000823 h)^1.2` |
| Vertical intensity | `σ_w = 0.1 W20` |
| Horizontal intensities | `σ_u = σ_v = σ_w / (0.177 + 0.000823 h)^0.4` |
| Longitudinal spectrum | `Φ_u(Ω) = σ_u² (2 L_u/π) / (1 + (L_u Ω)²)` |
| Lateral and vertical spectra | `Φ_v(Ω) = σ_v² (L_v/π) (1 + 3 (L_v Ω)²) / (1 + (L_v Ω)²)²`, `Φ_w` alike |

* `W20` (`w20_mps`) is the mean wind speed 20 ft (6.1 m) above ground and
  sets the intensity. MIL-F-8785C gives 15 kt (7.7 m/s) for light, 30 kt
  (15.4 m/s) for moderate and 45 kt (23.2 m/s) for severe turbulence; the
  default is light. At 20 m and light turbulence `σ_u ≈ 1.4 m/s`,
  `σ_w = 0.77 m/s`, `L_u ≈ 116 m`, `L_w = 20 m`.
* Axes: u along the horizontal steady-wind direction (world +x if it is
  calm), v horizontal to its left, w up.
* Spatial to temporal frequency by Taylor's frozen-turbulence hypothesis,
  `ω = Ω V`, with `V = max(|v − w_steady|, min_airspeed_mps)`: the speed of
  the vehicle through the mean air mass. The floor (default 1 m/s) keeps the
  correlation times finite for a vehicle hovering in calm air; there the
  hypothesis is only an approximation, which is the usual compromise for
  hovering vehicles.
* Realization, per axis, driven by unit white noise on the `TURBULENCE`
  stream: u is a unit-variance Gauss-Markov process `z₁` with time constant
  `T_u = L_u / V` (exact discretization), scaled by `σ_u`; v and w pass
  `z₁` (time constant `T = L/V`) through a second lag `z₂ = z₁ / (1 + T s)`
  (zero-order hold) and output `(σ/√2)(√3 z₁ + (1 − √3) z₂)`, whose spectrum
  is exactly the Dryden `(1 + √3 T s)/(1 + T s)²` form with variance σ². The
  states start in their stationary joint distribution; `σ`, `L` and `T` are
  re-evaluated every tick from the current height and speed.
* Tested (`wind.rs` unit tests): scale lengths and intensities against the
  formulas, standard deviation of each axis against σ (8 % for u, 4 % for w
  over 6000 s), the autocorrelation at one time constant against `e⁻¹` (u)
  and `½ e⁻¹` (w), and seeding.

## Per-seed dispersions

`[dispersions] enabled = true` perturbs the vehicle, engine and sensors by a
draw that depends only on the seed. The flight software keeps reading the
nominal `vehicle.toml`; only the simulator's copy changes, which is what makes
the dispersions a test of the GNC's robustness. Off (the default), nothing is
drawn and the run is bit-identical to a run without the section.

Each quantity is an additive offset in the unit of its key, with one of two
distributions:

| Spec | Distribution |
|---|---|
| `{ sigma = s, bound = b }` | normal `N(0, s²)` truncated to `[−b, b]` by redrawing (`bound` defaults to `3 s`; at 3σ the standard deviation is 0.986 s) |
| `{ dist = "uniform", bound = b }` | uniform on `[−b, b]` (standard deviation `b/√3`) |

An omitted key is not dispersed (draws exactly 0). Vector quantities draw
each axis independently from the same spec.

| Key | Unit | Applied as |
|---|---|---|
| `dry_mass_kg` | kg | dry mass `+ d`; dry inertia scaled by the dry-mass ratio |
| `propellant_kg` | kg | propellant load `+ d` (the full load, or `initial.propellant_kg` if given); full inertia scaled by the wet-mass ratio |
| `com_offset_lateral_m` | m | CoM moved off the axis along body x and y: legs, gimbal point, base, nose, GNSS antenna and altimeter mount move by `−d` in body axes. A thrust through the gimbal then has the moment `r_g × F`, about `T d` for a centered gimbal |
| `com_offset_axial_m` | m | CoM moved up along body +z (gimbal arm and CoM height above the base grow by `d`) |
| `thrust_bias_fraction` | – | actual thrust `× (1 + d)`. Mass flow follows the actual thrust (same Isp); chamber pressure reads the actual thrust. Bound must be < 0.5 |
| `thrust_misalignment_rad` | rad | fixed angles added to the gimbal angles inside the thrust direction (about body x, then y); the resolver still reads the gimbal itself |
| `throttle_time_constant_fraction` | – | throttle lag `× (1 + d)`. Bound must be < 0.5 |
| `gnss_position_bias_horizontal_m`, `gnss_position_bias_vertical_m` | m | constant offset of every GNSS position fix (E, N; U) |
| `altimeter_bias_m` | m | constant offset of the altimeter range (before the clamp at 0) |
| `chamber_pressure_bias_pa` | Pa | constant offset of the chamber-pressure reading |
| `gimbal_resolver_bias_rad` | rad | constant offset of each resolver axis |

* IMU turn-on biases are already a per-seed draw (`N(0, bias instability)` per
  axis on the IMU stream, scaled by `noise_scale`), so they are not repeated
  here.
* Inertia about the shifted CoM is not corrected (`m d²` ≤ 1 kg m² for a few
  centimetres against 2500 kg m²), and the IMU stays modelled at the CoM.
* **Seeding.** Each quantity draws from its own stream
  `DISPERSION_BASE + index` (`dispersion::Quantity`, indices never
  renumbered), separate from the wind and noise streams. Seed N therefore
  gives the same draw for a quantity whatever else is dispersed, turning
  dispersions on does not change the noise, and new quantities can be added
  without moving existing draws.
* **Recorded.** `summary.json` carries the draw under `dispersions`
  (`null` when off).

[`sim/scenarios/hover_dispersed.toml`](../../sim/scenarios/hover_dispersed.toml)
flies the stage-1 mission with light turbulence and every dispersion at
plausible 1σ levels (1 % mass, 1 cm lateral CoM, 1 % thrust, 0.1°
misalignment, ±20 % throttle lag, 0.3 / 0.5 m GNSS bias, ...).

## Ground contact (landing legs)

`leg_count` legs (default 4, at 45° azimuth offsets so none lies on a gimbal
axis) sit on a circle of radius `leg_footprint_radius_m` = 1.5 m at the base,
`com_height_above_base_m` = 3 m below the CoM. For each leg tip below z = 0
with penetration `d` and tip velocity `v_tip = v + R (ω × r_leg)`:

```
N  = k d − c v_tip,z           (only if N > 0: no adhesion)
Ft = −c_f (v_tip,x, v_tip,y)   capped at |Ft| ≤ μ N
```

applied at the leg tip (force in world, moment `r_leg × Rᵀ F` in body).
Defaults (`[contact]`): `k` = 3e5 N/m per leg (9.8 mm static compression at
1200 kg), `c` = 1.5e4 N s/m (damping ratio about 0.8), `c_f` = 2e4 N s/m,
`μ` = 0.8. The vehicle starts in exact static equilibrium on the pad, so it
does not bounce at t = 0 (tested: velocity stays below 1e-9 m/s for 5 s).

### Touchdown, crash and settling

| Event | Rule |
|---|---|
| Liftoff | 50 consecutive ticks with no leg in contact. |
| Touchdown | Every leg contact after a flight: the first one after liftoff, and every later one after the vehicle has been off the ground for 10 ticks (bounce, hop, touch-and-go). Each is assessed with the velocity and tilt of the last tick *before* contact: vertical speed, lateral speed, tilt, horizontal distance of the base center from the pad center. The summary reports the latest assessment and the count. |
| Hard touchdown | Any touchdown with vertical speed > `max_touchdown_speed_mps` (2 m/s), lateral > `max_touchdown_lateral_mps` (0.5 m/s), tilt > `max_touchdown_tilt_rad` (10°). Ends the run: `VEHICLE_LOST`. |
| Tip-over | Any leg in contact and tilt > `tip_over_tilt_rad` (25°): `VEHICLE_LOST`. |
| Gear failure | Leg compression > `max_compression_m` (0.15 m): `VEHICLE_LOST`. |
| Body strike | Nose tip below z = 0: `VEHICLE_LOST`. |
| Out of bounds | Horizontal distance > `max_horizontal_distance_m` or altitude > `max_altitude_m`: `VEHICLE_LOST`. |
| Landed and settled | After touchdown: in contact, speed < 0.05 m/s, body rate < 0.02 rad/s, throttle < 1 % for `settle_time_s` (2 s): `COMPLETE`. |

"Altitude" everywhere (truth log, summary, hover target) is the height of the
base center above the pad, which is what the altimeter measures (it reads
about −1 cm on the pad because of the leg compression).

## Sensors

Every noise source has its own seeded xoshiro256++ stream derived from the
run seed and a fixed stream id, so changing one model never perturbs the
random numbers of another. `[sensors] noise_scale` scales every noise and bias
term (0 gives perfect sensors).

| Sensor | Model | Parameters |
|---|---|---|
| IMU (at the CoM) | Truth specific force `Rᵀ (F_non-grav / m)` and body rate, averaged over the 10 ticks before the frame (ICD §6.2), plus white noise `σ = N/√T` (`T` = 10 ms), a turn-on bias drawn once from `N(0, bias_instability)` per axis, and a bias random walk `b += N(0, q √T)` per frame. On the pad it reads `(0, 0, +9.81)`. | `[sensors.imu]` in vehicle.toml (N, bias instability); random walk `q` in the scenario |
| GNSS | Antenna position `r + R r_ant` and velocity `v + R (ω × r_ant)` measured at `rate_hz` (10 Hz) on ticks that are multiples of 100, plus white noise; delivered `latency_s` later (default 50 ms). `gnss_fix_count` increments per delivered fix; `gnss_valid` is false until the first one. | `[sensors.gnss]`; `latency_s`, `first_fix_s` in the scenario |
| Altimeter | Slant range along body −z from the mount to the plane z = 0: `h_mount / cos(tilt)` plus white noise, clamped at 0. Invalid (`altimeter_valid = false`, range = max) beyond `max_range_m` or when the beam does not hit the ground. | `[sensors.altimeter]` |
| Chamber pressure | `p_max · T / T_max` plus white noise (not clamped: reads noise around 0 with the engine off). | `chamber_pressure_max_pa`, `[sensors.chamber_pressure]` |
| Gimbal resolver | Actual gimbal angles plus white noise. | `[sensors.gimbal_resolver] sigma_rad` (scenario, default 1e-4 rad) |

## Built-in standalone controller

`hs-sim --standalone` with `[standalone] controller = "builtin"` flies the
`[mission]` with a simple truth-feedback controller, so the simulator can be
exercised without fsw. It is a test harness, not the flight software's GNC:

* modes IDLE → ARMED (at `arm_met_s`) → ASCENT (at `launch_met_s`) → HOVER
  (within 0.3 m of the target) → DESCENT (after `hover_duration_s`) → LANDED
  (first leg contact; engine off);
* vertical: altitude error → velocity command (rate-limited to the climb and
  descent rates, with a slower final descent below `final_descent_height_m`)
  → acceleration via a P loop, plus an integrator active only in HOVER;
  thrust `m a·ẑ_body` from the true mass;
* horizontal: PD to the pad center, tilt limited to 0.12 rad;
* attitude: PD on the thrust-axis error (ωn 4 rad/s, ζ 0.9), torque mapped to
  gimbal angles with `δ = −τ / (L T)`.

`controller = "script"` instead plays `[[standalone.script]]` steps
(piecewise-constant `engine_on`, `throttle`, `gimbal_rad`) open loop.
