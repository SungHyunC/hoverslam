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
Dryden low-altitude model of MIL-F-8785C §3.7.2 (Flying Qualities of
Piloted Airplanes, 1980), scale lengths and intensities included, the same
form as the common Dryden wind-turbulence blocks of simulation toolboxes.
MIL-HDBK-1797 (1997) writes the same spectra in another convention
(`2 L_w = h`, `L_u = 2 L_v`, with the factors moved into the spectra);
the table below is the 8785C convention throughout, so `L_w = h` is not a
mistake for `h/2`. With `h` the CoM height above the pad in feet,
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
* The bundled dispersed scenarios use light turbulence (`w20_mps = 7.7`) on
  a 2.24 m/s steady wind. That is a deliberate stress level: 8785C ties
  light turbulence to a 7.7 m/s wind at 20 ft, so `σ_u ≈ 1.4 m/s` is harsher
  than the mean wind alone implies. They turn the Gauss-Markov gusts off
  (`gust_sigma_mps = 0`) so only one gust model acts. The precision-landing
  wind variants (`precision_headwind.toml`, `precision_crosswind.toml`) and the
  wind-envelope sweep (`tools/sil/wind_sweep.py`) set W20 to the mean wind
  instead ([docs/sil.md](../sil.md)).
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
  (zero-order hold, accurate while `dt/T ≪ 1`: at the 10 ft clamp
  `T_w = 3.05 m / V`, so `dt/T_w ≤ 0.01` for `V ≤ 30 m/s`, where the hold
  adds about 0.3 % to the w variance) and output `(σ/√2)(√3 z₁ + (1 − √3) z₂)`, whose spectrum
  is exactly the Dryden `(1 + √3 T s)/(1 + T s)²` form with variance σ². The
  states start in the stationary joint distribution of the continuous-time
  filter (`var z₂ = ½`, `cov(z₁, z₂) = ½`; the discrete chain's own
  stationary moments differ by O(dt/T)); `σ`, `L` and `T` are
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
| `com_offset_lateral_m` | m | CoM moved off the axis along body x and y: legs, gimbal point, base, nose, every IMU mount, GNSS antenna and altimeter mount move by `−d` in body axes. A thrust through the gimbal then has the moment `r_g × F`, about `T d` for a centered gimbal |
| `com_offset_axial_m` | m | CoM moved up along body +z (gimbal arm and CoM height above the base grow by `d`) |
| `thrust_bias_fraction` | – | actual thrust `× (1 + d)`. Mass flow follows the actual thrust (same Isp); chamber pressure reads the actual thrust. Bound must be < 0.5 |
| `thrust_misalignment_rad` | rad | fixed angles added to the gimbal angles inside the thrust direction (about body x, then y); the resolver still reads the gimbal itself |
| `throttle_time_constant_fraction` | – | throttle lag `× (1 + d)`. Bound must be < 0.5 |
| `gnss_position_bias_horizontal_m`, `gnss_position_bias_vertical_m` | m | constant offset of each receiver's position fixes (E, N; U), drawn per receiver |
| `altimeter_bias_m` | m | constant offset of each altimeter's range (before the clamp at 0), drawn per altimeter |
| `imu_misalignment_rad` | rad | residual misalignment of IMUs B and C after calibration: a rotation vector added to the unit's calibrated `misalignment_rad` (per axis); the unit reads `R(Exp(m))ᵀ v` with the sum `m`. Unit A is the body reference and draws none |
| `chamber_pressure_bias_pa` | Pa | constant offset of the chamber-pressure reading |
| `gimbal_resolver_bias_rad` | rad | constant offset of each resolver axis |

* IMU turn-on biases are already a per-seed draw (`N(0, bias instability)` per
  axis on each unit's IMU stream, scaled by `noise_scale`), so they are not
  repeated here.
* **Per unit.** The sensor biases and the IMU misalignment are drawn for
  each unit (docs/fdir.md section 3.2). Unit A keeps the stage-2 draw
  (the quantity's own stream), so a flight that reads unit A only is
  unchanged; units B and C draw the same spec from streams of their own
  (`dispersion::Quantity` 12–19). In the dispersed scenarios the bounds
  keep any two receivers within 2 × 0.9 m per horizontal axis and 2 × 1.5 m
  vertically, and any two IMUs within the 2 mrad calibration residual of
  docs/fdir.md section 3.3 (at most 2 × 0.5 × √3 = 1.7 mrad).
* Inertia about the shifted CoM is not corrected (`m d²` ≤ 1 kg m² for a few
  centimetres against 2500 kg m²).
* Each IMU stays at its structural mount like every other sensor: with a
  CoM offset `c`, unit `u` sits at `r_u − c` from the CoM (unit A, nominally
  at the CoM, at `−c`) and reads the CoM specific force plus
  `ω̇ × r + ω × (ω × r)` (see Sensors). The rate gyros are unaffected (a
  rigid body has one ω).
* **Seeding.** Each quantity draws from its own stream
  `DISPERSION_BASE + index` (`dispersion::Quantity`, indices never
  renumbered), separate from the wind and noise streams. Seed N therefore
  gives the same draw for a quantity whatever else is dispersed, turning
  dispersions on does not change the noise, and new quantities can be added
  without moving existing draws.
* **Recorded.** `summary.json` carries the draw under `dispersions`
  (`null` when off).

[`sim/scenarios/hover_dispersed.toml`](../../sim/scenarios/hover_dispersed.toml)
flies the stage-1 mission with light turbulence (Gauss-Markov gusts off) and every dispersion at
plausible 1σ levels (1 % mass, 1 cm lateral CoM, 1 % thrust, 0.1°
misalignment, ±20 % throttle lag, 0.3 / 0.5 m GNSS bias, 0.3 mrad IMU
misalignment of units B and C, ...).

## Ground contact (landing legs)

`leg_count` legs (`vehicle.toml` `[geometry]`: 4, the first at
`first_leg_azimuth_rad` = 45° so none lies on a gimbal axis; fsw judges contact on the same
layout) sit on a circle of radius `leg_footprint_radius_m` = 1.5 m at the base,
`com_height_above_base_m` = 3 m below the CoM. For each leg tip below z = 0
with penetration `d` and tip velocity `v_tip = v + R (ω × r_leg)`:

```
N  = k d − c v_tip,z           (only if N > 0: no adhesion)
Ft = −c_f (v_tip,x, v_tip,y)   capped at |Ft| ≤ μ N
```

applied at the leg tip (force in world, moment `r_leg × Rᵀ F` in body).
Defaults (`[contact]`): `k` = 3e5 N/m per leg (9.8 mm static compression at
1200 kg), `c` = 1.5e4 N s/m (damping ratio about 0.8), `c_f` = 2e4 N s/m,
`μ` = 0.8. The vehicle starts in static equilibrium on the pad (exact for
the nominal, axisymmetric vehicle), so it does not bounce at t = 0 (tested:
velocity stays below 1e-9 m/s for 5 s). With a lateral CoM offset the legs
share the weight unevenly and the start is only nearly balanced: the on-pad
yaw drifts by up to 1.2e-6 rad (2.7e-10 rad nominal), which is negligible.

### Touchdown, crash and settling

| Event | Rule |
|---|---|
| Liftoff | 50 consecutive ticks with no leg in contact. The first touchdown is armed only once the base has also clearly left the pad: base height above `[contact] max_compression_m` + 0.15 m. A leg that scuffs the pad while the vehicle climbs out slowly (Monte Carlo nominal flight 531: off the pad for 50 ms, a scuff at 2.81 s) is then not a touchdown. A run that starts in the air counts as flown from the first tick. |
| Touchdown | Every leg contact after a flight: the first one after liftoff (once armed, above), and every later one after the vehicle has been off the ground for 10 ticks (bounce, hop, touch-and-go). Each is assessed with the velocity and tilt of the last tick *before* contact: vertical speed, lateral speed, tilt, base-center horizontal position and its distance from the target pad center (the launch pad unless `[mission] target_pad_id` names another pad). Every touchdown is judged against the `[landing]` limits, and any one outside them ends the run (`hard_touchdown`). The summary reports each assessment in order (`touchdowns`), the latest (`touchdown`, where the vehicle came to rest), their count (`touchdown_count`) and `touchdown_envelope`: the largest vertical speed, the largest lateral speed and the largest tilt over every touchdown. These per-field maxima may come from different contacts; since each limit bounds one quantity, the envelope within the limits is the same as every contact within every limit. |
| Pad contact | A leg contact after liftoff but before the base has risen the 0.15 m that arms the touchdown: a scuff while the thrust builds, or the vehicle coming back down after an abort at liftoff. Not a touchdown (the vehicle has not flown), but each such contact, again after 10 contact-free ticks, is assessed like one and judged against the same limits; one outside them ends the run (`hard_touchdown`). The summary lists them as `pad_contacts` (absent when there were none). |
| Hard touchdown | Any touchdown with vertical speed > `max_touchdown_speed_mps` (2 m/s), lateral > `max_touchdown_lateral_mps` (0.5 m/s), tilt > `max_touchdown_tilt_rad` (10°). Ends the run: `VEHICLE_LOST`. |
| Tip-over | Any leg in contact and tilt > `tip_over_tilt_rad` (25°): `VEHICLE_LOST`. |
| Gear failure | Leg compression > `max_compression_m` (0.15 m): `VEHICLE_LOST`. |
| Body strike | Nose tip below z = 0: `VEHICLE_LOST`. |
| Out of bounds | Horizontal CoM distance from the launch pad > `max_horizontal_distance_m` or altitude > `max_altitude_m`: `VEHICLE_LOST`. |
| Landed and settled | After touchdown: in contact, speed < 0.05 m/s, body rate < 0.02 rad/s, throttle < 1 % for `settle_time_s` (2 s): `COMPLETE`. |
| Settled on the pad | The engine has been lit (thrust at 1 % or more) but the vehicle never flew, and it is at rest as above for `settle_time_s`: an abort before or at liftoff. Ends the run, end kind `settled_on_pad`, `COMPLETE`; no touchdown. |

"Altitude" everywhere (truth log, summary, hover target) is the height of the
base center above the pad, which is what the altimeter measures (it reads
about −1 cm on the pad because of the leg compression).

## Sensors

The vehicle carries three IMUs, three GNSS receivers and three altimeters
(units A, B, C; docs/fdir.md section 3.2), and a touchdown switch per leg.
Every unit is simulated on its own: its own noise streams, turn-on bias and
bias random walk; its own mount, calibrated misalignment, antenna lever arm
and latency (`vehicle.toml` `[sensors.*]`, one entry per unit). SensorFrame
carries each unit's fields (docs/icd.md section 6.2). Unit A draws from the
streams the single sensor of stage 2 drew from and sits where it sat, so a
flight that reads unit A only (FDIR-1) is the stage-2 flight: its unit-A
fields are pinned by `sim/tests/unit_a.rs`. Units B and C draw from
streams `rng::stream::unit(s, u)` of their own.

Every noise source has its own seeded xoshiro256++ stream derived from the
run seed and a fixed stream id, so changing one model never perturbs the
random numbers of another. `[sensors] noise_scale` scales every noise term and
the IMU turn-on biases and bias random walk (0 gives perfect sensors). The
constant sensor biases of `[dispersions]` are not scaled: they are part of
the draw, applied whatever `noise_scale` is. `[sensors] noise_salt` (or `hs-sim
--sensor-noise-salt`) re-seeds the IMU, GNSS, altimeter (and its dropouts),
chamber-pressure and resolver streams with the run seed mixed with the salt,
and leaves the dispersion draw and the wind alone; 0, the default, changes
nothing. It flies the same seed under other noise, which is how the
precision-landing median bounds are derived (docs/sil.md, "Median bounds").

| Sensor | Model | Parameters |
|---|---|---|
| IMU (per unit, at its structural mount) | Truth specific force `Rᵀ (F_non-grav / m)` at the CoM plus the lever-arm terms `ω̇ × r + ω × (ω × r)` of the unit's mount `r` (`mount_body_m`; unit A at the CoM; each moved by `−c` with a CoM-offset dispersion `c`), and body rate, both rotated into the unit's axes (`v_unit = R(Exp(m))ᵀ v_body`, `m` the calibrated `misalignment_rad` plus the dispersed residual), averaged over the 10 ticks before the frame (ICD §6.2; each RK4 stage uses its own ω and ω̇, so the mean stays exact), plus white noise `σ = N/√T` (`T` = 10 ms), a turn-on bias drawn once from `N(0, bias_instability)` per axis, and a bias random walk `b += N(0, q √T)` per frame. On the pad it reads `(0, 0, +9.81)`. | `[sensors.imu]` in vehicle.toml (N, bias instability); random walk `q` in the scenario |
| GNSS (per receiver) | Antenna position `r + R r_ant` and velocity `v + R (ω × r_ant)` of the receiver's antenna (`antenna_body_m`) measured at `rate_hz` (10 Hz) on ticks that are multiples of 100, plus white noise and the receiver's dispersed bias; delivered the receiver's `latency_s` later (vehicle.toml, 50 ms each; a scenario `[sensors.gnss] latency_s` applies to every receiver). `gnss_fix_count` increments per delivered fix; `gnss_valid` is false until the first one, and while the latest epoch brought no fix. | `[sensors.gnss]`; `first_fix_s` (and optionally `latency_s`) in the scenario |
| Altimeter (per unit) | Sampled at `rate_hz` (100 Hz: every frame, `altimeter_time_met_us` = the frame's MET) on ticks that are multiples of `1000 / rate_hz`; `altimeter_count` increments per sample. Slant range along body −z from the unit's mount (`mount_body_m`) to the plane z = 0 (every pad is on it): `h_mount / cos(tilt)` plus white noise and the dispersed bias, clamped at 0. Invalid (`altimeter_valid = false`, range = `max_range_m`) beyond `max_range_m`, when the beam is more than `max_incidence_rad` (30°) from vertical or points up, or on a dropout (probability `dropout_probability` per sample in range, own seeded stream). Validity is decided on the true range, before noise and bias, so a reading just inside `max_range_m` can come out slightly above it. | `[sensors.altimeter]` |
| Chamber pressure | `p_max · T / T_max` plus white noise (not clamped: reads noise around 0 with the engine off). | `chamber_pressure_max_pa`, `[sensors.chamber_pressure]` |
| Gimbal resolver | Actual gimbal angles plus white noise. | `[sensors.gimbal_resolver] sigma_rad` (scenario, default 1e-4 rad) |
| Leg switches | One per leg, in the order of the leg layout: closed while the leg is compressed by more than `closure_compression_m` (2 mm; about 10 mm on the pad). | `[sensors.legs]` |

## Sensor faults

The scenario's `[[faults]]` table (or `hs-sim --faults <file>`, repeatable,
which appends a table to the scenario and to its hash) injects the faults of
docs/fdir.md section 6: the per-unit faults of 6.1, the leg-switch faults of
6.2 and the common GNSS drift of 6.4. The module documentation of
[`sim/src/faults.rs`](../../sim/src/faults.rs) is the reference for the keys;
in short:

| `kind` | The faulty sample | Keys |
|---|---|---|
| `value` | each selected component replaced by `value`: the out-of-range and non-finite words (`1e300`, `nan`, `inf`, a negative range) | `value` |
| `stuck` | frozen at the unit's output of the first faulty sample | |
| `bias` | plus a constant step | `magnitude` |
| `ramp` | plus `magnitude × min(t / ramp_s, 1)`, `t` since onset (slow drift to a final offset) | `magnitude`, `ramp_s` |
| `drift` | plus `rate × t`, without end | `rate` |
| `noise` | plus white noise of `magnitude` (1σ), from the fault's own stream (noise growth) | `magnitude` |
| `dropout` | no sample: valid off, count frozen (an IMU or altimeter holds its last values, a receiver delivers no fix); with `probability`, each sample is lost with that probability | `probability` |
| `closed`, `open` | a leg switch held closed or open (stuck; a short `duration_s` gives a spurious closure) | |

* **Where.** `sensor` (`imu`, `gnss`, `altimeter`, `leg`), `unit` (`"A"`,
  `"B"`, `"C"` or a leg index; `"all"` for every unit), `quantity` (`gyro`,
  `accel`; `position`, `velocity`; `range`; absent: all of the sensor's),
  `axis` (one component; absent: all three). Vectors are world E, N, U for a
  receiver and the unit's own axes for an IMU.
* **When.** `after` = `"start"` (default), `"liftoff"`, a flight mode as fsw
  commands it (`"HOVER"`, `"DIVERT"`, `"TERMINAL_DESCENT"`, ...) or
  `"below_height"` (the base descending through `height_m`); the onset is
  that event plus `onset_s`, and the fault lasts `duration_s` (absent: to
  the end). An event that never comes leaves the fault unarmed.
* **What it touches.** A fault acts on its unit's sample alone, after the
  unit's model. The unit's noise streams are drawn as if there were no
  fault, so the trajectory under the built-in controller, every other unit
  and the unit itself after the fault ends are bit-identical to the
  fault-free flight (`sim/tests/faults.rs` checks this for every kind on
  every unit). A receiver's fault acts on the fixes measured from its onset,
  which arrive one latency later. An altimeter under a physical fault stays
  clamped at 0; a `value` is reported as given. A leg index beyond the
  vehicle's `leg_count` is refused.
* **`unit = "all"`** gives every unit the same fault law, each with its own
  draws: a `drift` or `bias` on every receiver is common-mode (C1); a
  `noise` or an intermittent `dropout` is independent from unit to unit.
* **Several faults on one unit.** The additive kinds (`bias`, `ramp`,
  `drift`, `noise`) stack: their offsets add, in table order. A `value`,
  `stuck` or `dropout` decides the sample alone, so a table in which one of
  them can act on a component of a unit's sample together with any other
  fault is refused at load time, and so is `closed` with `open` on one leg.
  Two windows from the same event (`after`, and `height_m`) are compared;
  from different events they are taken to overlap, since which comes first
  is known only in flight. Ids, when given, must be unique.
* **Seeding.** Fault `i` of the table draws (noise, intermittent dropout)
  for unit `u` from its own stream `rng::stream::fault(i, u)` of the
  sensor-noise seed. No fault's draws depend on another fault or on another
  unit, and appending a fault (as `--faults` does) moves no other draw;
  inserting one before a `noise` or intermittent `dropout` entry moves that
  entry's draws.
* **Recorded.** `summary.json` lists each fault under `faults` (id, sensor,
  unit, kind, quantity, trigger, `onset_met_s` and `end_met_s`, `null` when
  it never armed or never ended); a run without faults has no `faults` key.

The named cases of docs/fdir.md section 6 are tables in
[`sim/scenarios/faults/`](../../sim/scenarios/faults), one file per case
(S1–S14, L1–L5, C1); `cases.toml` lists each with the scenario, the fsw
sequence and the mission it flies on, and marks the named cases of section
6.5. A case runs by appending its table to the scenario: `hs-sim --faults`,
or a Monte Carlo `scenario_toml`. Two need an fsw sequence the SIL campaign
provides: S3 (an abort after the fault) and C1 (a 60 s hover, flown with
`--duration-s 120`).

## Built-in standalone controller

`hs-sim --standalone` with `[standalone] controller = "builtin"` flies the
`[mission]` with a simple truth-feedback controller, so the simulator can be
exercised without fsw. It is a test harness, not the flight software's GNC.
It reads the true state, the true (dispersed) mass and the actual thrust,
never the sensor frame, so sensor noise and the sensor-bias dispersions
(GNSS, altimeter, chamber pressure, resolver) have no effect on built-in
runs; the plant dispersions (mass, CoM, thrust, misalignment, throttle lag)
and the wind do. `summary.json` marks such runs with `"controller":
"builtin-truth-feedback"` (`"fsw-sensor-feedback"` with fsw), and the console
summary prints the mode.

* modes IDLE → ARMED (at `arm_met_s`) → ASCENT (at `launch_met_s`) → HOVER
  (within 0.3 m of the target) → DESCENT (after `hover_duration_s`) → LANDED
  (first leg contact; engine off);
* with `land_at_met_s ≥ 0` (the MET of the sequence file's `LAND_AT`): at
  that time ASCENT or HOVER → DIVERT (the hover timer is cancelled, as in
  ICD section 9) → TERMINAL_DESCENT once within `terminal_gate_radius_m`
  of the target pad center and slower than 0.2 m/s horizontally → LANDED;
* vertical: altitude error → velocity command (rate-limited to the climb and
  descent rates, with a slower final descent below `final_descent_height_m`)
  → acceleration via a P loop, plus an integrator active only in HOVER and
  DIVERT; DIVERT holds the target altitude, TERMINAL_DESCENT descends like
  DESCENT;
  thrust `m a·ẑ_body` from the true mass;
* horizontal: PD to the launch pad center; in DIVERT a velocity command
  toward the target pad, `min(0.5 d, √(a_max d), divert_speed_mps)` along the
  line to it (`a_max` the tilt-limited acceleration, so it can always brake),
  tracked with gain 1.2 /s; in TERMINAL_DESCENT the same PD as above about
  the target pad. In both a slow position integrator (0.05 /s³, running
  only within 3 m of the pad, at most 0.5 m/s²) trims out the steady wind.
  Tilt limited to 0.12 rad;
* attitude: PD on the thrust-axis error (ωn 4 rad/s, ζ 0.9), torque mapped to
  gimbal angles with `δ = −τ / (L T)`.

`controller = "script"` instead plays `[[standalone.script]]` steps
(piecewise-constant `engine_on`, `throttle`, `gimbal_rad`) open loop.

## Precision-landing score

Every run's `summary.json` has a `landing` block that scores the touchdown
against the mission's target pad (`[mission] target_pad_id`, a pad
of `config/site.toml`; 0 or absent is the launch pad). The pad is resolved
from the site file the run uses (`hs-sim --site`), so the sim, fsw and ground
agree on where it is.

| Field | Meaning |
|---|---|
| `target_pad_id`, `target_pad_name`, `target_pad_position_m`, `landing_zone_radius_m` | The target pad from the site file |
| `touchdown_position_m` | Base-center horizontal position at the latest touchdown (where the vehicle came to rest), world [m] |
| `miss_distance_m` | Horizontal distance of the base center from the pad center [m] |
| `in_landing_zone` | Miss distance within the pad's `landing_zone_radius_m` |
| `vertical_speed_mps`, `lateral_speed_mps`, `tilt_rad` | Touchdown state (last tick before contact), as in the touchdown assessment: the largest of each over every touchdown (`touchdown_envelope`, per-field maxima, possibly of different contacts), so a hop cannot hide a harder first contact behind a softer last one |
| `propellant_remaining_kg` | Propellant left at the end of the run. The engine is commanded off at touchdown but its thrust takes up to about 1 s to decay, so this is 0.4 to 0.8 kg below the value at the contact tick (immaterial against the 20 kg limit) |
| `limits` | `[pass.landing]` with the defaults filled in: `max_miss_distance_m` 1.0 m; vertical speed, lateral speed and tilt from `vehicle.toml` `[landing]`; `min_propellant_remaining_kg` 0 |
| `miss_ok`, `vertical_ok`, `lateral_ok`, `tilt_ok`, `propellant_ok`, `ok` | Each check, and all of them with a touchdown |
| `scored` | The scenario has `[pass.landing]` |

Only a scenario with `[pass.landing]` puts the score in the verdict
(`pass.precision_landing_ok`, part of `pass.pass`); without it the block is
informational and `precision_landing_ok` is true. The stage-1 flags still
apply: `landing_position_ok` uses `[pass] max_landing_position_error_m`
(default: the target pad's `landing_zone_radius_m`) against the same target
pad, and `hover_ok` checks only the hover altitude
error when the mission has a `LAND_AT` (it ends the hover early by design).

### GNSS bias against an absolute target pad

The horizontal GNSS bias dispersion (`gnss_position_bias_horizontal_m`,
σ 0.3 m per axis, bound 0.9 m) is a constant offset of every fix. fsw sets
its position from GNSS at start-up and holds the launch point, so on a
return-to-launch mission the bias cancels. In the review's isolation runs
(fsw SIL, `hover_dispersed` seeds 1 to 10, before the gusts were turned off)
the misses were 0.27 / 0.64 / 1.11 m with every dispersion, the same
without the GNSS bias, 0.05 / 0.62 / 0.94 m with the lateral CoM offset
alone and 0.08 / 0.11 / 0.38 m with the GNSS bias alone (the nominal
hover's): they come from the lateral CoM offset, which fsw does not trim out. TP-1 is given in
absolute coordinates, where the bias does not cancel and adds directly to
the miss. Over 100 000 draws of the bias magnitude `|b_h|`:

| `|b_h|` above | Share of seeds |
|---|---|
| 0.5 m | 24.5 % |
| 0.7 m | 6.1 % |
| 1.0 m | 0.11 % (99th percentile 0.87 m, largest 1.27 m) |

So a quarter of fsw precision-landing runs spend half the 1.0 m miss limit
on the bias alone. `precision_landing.toml` keeps σ 0.3 m for now; how
navigation handles the bias (a pad-survey correction, bias states, or a
differential-grade bias in the scenario) is decided separately. Built-in
runs do not see the bias at all (truth feedback).
