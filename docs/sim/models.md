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
4. Post-step: leg loads, IMU accumulation, GNSS epoch, wind gust step, phase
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
* Wind `w = w_steady + g(t)`; each world axis carries an independent
  first-order Gauss-Markov gust `g[k+1] = a g[k] + σ √(1 − a²) n[k]`,
  `a = exp(−Δt/τ)`, started in its stationary distribution (`[wind]`).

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
