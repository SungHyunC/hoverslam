# hoverslam Navigation Filter Specification

| | |
|---|---|
| Status | Stage 2 baseline, with the stage-3 measurement-management specification (section 12). Specification, Python reference, the Rust implementation ([`crates/hs-nav`](../crates/hs-nav)) and the C++ implementation in fsw ([`fsw/src/nav`](../fsw/src/nav), the flight estimator), both cross-checked against the reference in CI (section 10.3). |
| Implementations | C++ in fsw (flight), Rust (replay and cross-check), Python reference [`tools/nav/hs_nav_ref.py`](../tools/nav/hs_nav_ref.py) (normative where this text is ambiguous; report the ambiguity) |
| Reference vector | [`interface/nav/reference_vector.json`](../interface/nav/reference_vector.json) (section 11.1); measurement management: [`interface/nav/reference_vector_mm.json`](../interface/nav/reference_vector_mm.json) (section 12.9) |
| Stage 3 | Measurement management of the redundant sensors (section 12), specified and implemented in the Python reference ([`tools/nav/mm_ref.py`](../tools/nav/mm_ref.py)); off in the repository's nav.toml, so the flight filter is the stage-2 one on unit A. Design: [fdir.md](fdir.md). |
| Flight check | [`tools/nav/check_flight.py`](../tools/nav/check_flight.py), run in CI on recorded hs-sim flights (section 11.2) |
| Configuration | [`config/nav.toml`](../config/nav.toml) (tuning), [`config/vehicle.toml`](../config/vehicle.toml) (sensor specifications), [`config/site.toml`](../config/site.toml) (launch pad) |
| Interface | [icd.md](icd.md): frames (section 1), `SensorFrame` timing (section 6.2), `TelemetryState` navigation fields (section 7), fsw's response to `nav_status` (section 9.1) |

This document specifies the stage-2 navigation filter: a 19-state error-state
extended Kalman filter that fuses the IMU, GNSS position and velocity, the
laser altimeter and a zero-velocity pseudo-measurement on the ground, and
estimates the biases of the GNSS position and of the altimeter range. It is
written so that two independent implementations, the C++ one in fsw and a
Rust one for replay, produce the same output to about 1e-9 (section 8) from
the same sensor replay log (section 10). Everything that affects the numbers
is fixed here: state layout, order of operations and of every sum,
discretization, timing, gating, the error reset, initialization, divergence
handling and every tuning value.

The key words MUST, SHOULD and MAY are used as in RFC 2119.

## 1. Conventions and notation

Frames, units and the quaternion convention are those of icd.md section 1:
world ENU with the origin at the launch-pad center, body frame at the CoM with
+z toward the nose, quaternions scalar first, Hamilton, rotating body vectors
into the world frame.

| Symbol | Meaning |
|---|---|
| `p`, `v` | CoM position and velocity in the world frame [m, m/s] |
| `q`, `R = R(q)` | attitude, body → world, and its rotation matrix; `R₃₃` is its bottom-right element |
| `b_a`, `b_g` | accelerometer and gyro biases, body axes [m/s², rad/s] |
| `b_p`, `b_h` | GNSS position bias, world axes [m], and altimeter range bias [m] |
| `f̄`, `ω̄` | IMU specific force and angular rate of a `SensorFrame` (body) |
| `g0` | `environment.g0_mps2` (vehicle.toml) |
| `[a]×` | skew matrix: `[a]× = [[0, −a_z, a_y], [a_z, 0, −a_x], [−a_y, a_x, 0]]`, so `[a]× b = a × b` |
| `a × b` | `(a_y b_z − a_z b_y, a_z b_x − a_x b_z, a_x b_y − a_y b_x)`, each component evaluated as written |
| `‖a‖` | `√(a_x² + a_y² + a_z²)`, the sum as in section 8.1 |
| `⊗` | Hamilton quaternion product (section 3.2) |
| `e_z` | `(0, 0, 1)` |
| `T` | the frame period, 10 000 µs (`fsw_rate_divider / physics_rate_hz`, icd.md section 3) |
| `L` | `fusion.lag_frames` (section 4.1) |

**Time.** Every time is an integer number of microseconds of MET (`met_us`,
`gnss_time_met_us`, `altimeter_time_met_us`) and is compared and subtracted
as an integer. A time interval in seconds is
`Δt(t₁, t₀) = double(t₁ − t₀) × 1e−6`: the integer subtraction (exact, and
positive wherever the filter uses it), the conversion to binary64 (exact below
2⁵³ µs), then one multiplication by the binary64 constant nearest to 1e−6.
Not a division by 1e6, and not a subtraction of times already converted to
seconds. A configured duration in seconds `s` is converted to microseconds as
`us(s) = round(s × 1e6)`, the product evaluated in binary64 and rounded to
the nearest integer with halves away from zero (`std::round`, Rust
`f64::round`).

`R(q)` for `q = (w, x, y, z)`:

```
| 1 − 2(y² + z²)   2(xy − wz)       2(xz + wy)     |
| 2(xy + wz)       1 − 2(x² + z²)   2(yz − wx)     |
| 2(xz − wy)       2(yz + wx)       1 − 2(x² + y²) |
```

Each element is evaluated as written: for example `1.0 − 2.0 · ((y·y) + (z·z))`
and `2.0 · ((x·y) − (w·z))`.

## 2. State, error state and covariance

The **nominal state** has 20 numbers, in this order (also the order of
`NavRecord.state`, section 10.2):

| Index | Quantity |
|---|---|
| 0–2 | `p` |
| 3–5 | `v` |
| 6–9 | `q = (w, x, y, z)`, unit norm |
| 10–12 | `b_a` |
| 13–15 | `b_g` |
| 16–18 | `b_p`: GNSS position bias, world E N U |
| 19 | `b_h`: altimeter range bias |

The **error state** `δx` has 19 components; the truth is the estimate
"plus" the error:

| Index | Quantity | Definition |
|---|---|---|
| 0–2 | `δp` | `p_true = p + δp` |
| 3–5 | `δv` | `v_true = v + δv` |
| 6–8 | `δθ` | `q_true = q ⊗ Exp(δθ)`: a rotation vector in **body** axes (local error) |
| 9–11 | `δb_a` | `b_a,true = b_a + δb_a` |
| 12–14 | `δb_g` | `b_g,true = b_g + δb_g` |
| 15–17 | `δb_p` | `b_p,true = b_p + δb_p` |
| 18 | `δb_h` | `b_h,true = b_h + δb_h` |

`P` is the 19 × 19 covariance of `δx`, in that order. The 1-sigma values in
`TelemetryState` are `√P_ii` of the output covariance (section 4.5):
`position_sigma_m` from 0–2, `velocity_sigma_mps` from 3–5,
`attitude_sigma_rad` from 6–8 (body x, y, z). `accel_bias_est_mps2` and
`gyro_bias_est_radps` are `b_a` and `b_g`. fsw reports the output estimate,
cast to f32. `b_p` and `b_h` are not in `TelemetryState` (they are in the
nav output file, section 10.2). Section 7.5 says which of these numbers mean
something.

**Why the biases are states.** A single-frequency receiver's position is off
by a bias of decimetres that changes slowly (atmospheric delays, satellite
geometry), and a laser altimeter's range carries a calibration offset.
Without these states the filter takes the first GNSS fixes as truth: on the
pad the zero-velocity updates make it confident in a position that is off by
the bias, and every later error is reported at many sigma (section 11.2). The
biases are modelled as random walks (section 3.4) that start at 0 with the
sigmas of section 7.2.

## 3. Propagation

### 3.1 Mechanization

One step takes the state from the time `t₀` of one epoch to the time `t₁` of
the next, using the IMU sample of the later epoch (the mean over that
interval, icd.md section 6.2). With `f̄`, `ω̄` that sample and
`Δt = Δt(t₁, t₀)` (section 1), in this order:

1. `f = f̄ − b_a`, `ω = ω̄ − b_g`, per component
2. `Δq = Exp((ω_x·Δt, ω_y·Δt, ω_z·Δt))` (section 3.2)
3. `q₁ = normalize(q₀ ⊗ Δq)`
4. `R₀ = R(q₀)`, `R₁ = R(q₁)`, `R̄_ij = 0.5 · (R₀_ij + R₁_ij)`
5. `a = R̄ f` (matrix-vector product, section 8.1), then `a_z ← a_z − g0`;
   `a_x`, `a_y` unchanged
6. `p₁_i = (p₀_i + v₀_i·Δt) + ((0.5·a_i)·Δt)·Δt`
7. `v₁_i = v₀_i + a_i·Δt`
8. `b_a`, `b_g`, `b_p`, `b_h` unchanged

**IMU validity.** A frame's IMU sample is **usable** if `imu_valid` is true
and all six values are finite. An epoch whose frame has no usable sample is
**held**: it carries the last usable sample (zero-order hold of the raw `f̄`,
`ω̄`) and is propagated with it and the normal process noise. A long hold
makes the filter `INVALID` (section 7.4). What fsw's control does without an
IMU is in icd.md section 9.1.

### 3.2 Quaternion operations

* **Product** `a ⊗ b`, with `a = (a_w, a_x, a_y, a_z)` and each line evaluated
  left to right:
  ```
  w = a_w b_w − a_x b_x − a_y b_y − a_z b_z
  x = a_w b_x + a_x b_w + a_y b_z − a_z b_y
  y = a_w b_y − a_x b_z + a_y b_w + a_z b_x
  z = a_w b_z + a_x b_y − a_y b_x + a_z b_w
  ```
* **Exp map** of a rotation vector `φ`: `θ = ‖φ‖`. If `θ < 1e−6`:
  `Exp(φ) = normalize((1, 0.5·φ_x, 0.5·φ_y, 0.5·φ_z))`. Otherwise
  `s = sin(0.5·θ) / θ` and `Exp(φ) = (cos(0.5·θ), s·φ_x, s·φ_y, s·φ_z)`.
* **normalize**`(q) = (w / n, x / n, y / n, z / n)` with
  `n = √(((w·w + x·x) + y·y) + z·z)`: four divisions, not a multiplication by
  `1 / n`. The quaternion is normalized after every product: in step 3
  above, after error injection (section 6.3) and at initialization.
* No sign convention is imposed on `w`; implementations MUST NOT flip the sign
  of `q`.

### 3.3 Error-state transition

`F = I₁₉` plus these blocks (rows, columns as in section 2), with `f`, `R̄`
and `Δq` from section 3.1:

| Block | Value, per element |
|---|---|
| `F[δp, δv]` | `Δt` on the diagonal |
| `F[δv, δθ]` | `−(R̄ [f]×)_ij · Δt`, with `R̄ [f]×` a matrix product |
| `F[δv, δb_a]` | `−R̄_ij · Δt` |
| `F[δθ, δθ]` | `R(Δq)ᵀ` (replaces the identity block) |
| `F[δθ, δb_g]` | `−Δt` on the diagonal |

All other off-diagonal blocks are zero; the bias blocks (`δb_a`, `δb_g`,
`δb_p`, `δb_h`) stay identity. This is
a first-order discretization: `F[δp, δθ]` and `F[δp, δb_a]` are deliberately
zero. The omitted second-order terms are `−½ R̄ [f]× Δt²` and `−½ R̄ Δt²`;
with `|f|` at most 25 m/s² (maximum thrust over dry mass) and `Δt` = 10 ms
they are at most 1.25e−3 m per rad of attitude error (about 4.9e−4 in hover)
and 5e−5 m per m/s² of bias error per step. The same error enters the
position one step later through `F[δp, δv]`; the flight check of section 11.2
shows the covariance stays consistent without them.

### 3.4 Process noise

`Q` is diagonal:

| Error states | Variance |
|---|---|
| `δp` | 0 |
| `δv` | `(N_a·N_a)·Δt`, `N_a = sensors.imu.accel_noise_density_mps2_rthz` |
| `δθ` | `(N_g·N_g)·Δt`, `N_g = sensors.imu.gyro_noise_density_radps_rthz` |
| `δb_a` | `(σ_ba·σ_ba)·Δt`, `σ_ba = process.accel_bias_random_walk_mps2_rts` (nav.toml) |
| `δb_g` | `(σ_bg·σ_bg)·Δt`, `σ_bg = process.gyro_bias_random_walk_radps_rts` (nav.toml) |
| `δb_p` | `(σ_bp·σ_bp)·Δt`, `σ_bp = process.gnss_bias_random_walk_m_rts` (nav.toml) |
| `δb_h` | `(σ_bh·σ_bh)·Δt`, `σ_bh = process.altimeter_bias_random_walk_m_rts` (nav.toml) |

A GNSS or altimeter random walk of 0 is allowed and makes that bias a random
constant. The repository's values are chosen from a drift the filter must
follow, not from the sim, whose biases are constant during a flight: a
receiver's bias drifts. `σ_bp = 0.025 m/√s` lets the GNSS bias estimate
follow an east drift of 0.02 m/s (the bias moving by its 1-sigma of 0.3 m in
15 s): under that drift all 90 flights of 30 seeds each of
`hover_dispersed.toml`, its 30 s pad hold and `precision_landing.toml` pass
the flight check, and with `σ_bp = 0` 1, 30 and 22 of them fail (section
11.2, whose drift test pins this in CI). The same walk also takes a slow
receiver fault into `b_p` instead of detecting it: a ramp of 0.25 m/s may be
caught only after touchdown, or not in flight at all (section 7.4,
trade-offs). `σ_bh = 0.003 m/√s` is chosen the same way for an altimeter
drift of 1.3 mm/s (its 1-sigma of 0.02 m in 15 s): it is the smallest of 0,
0.0016, 0.003, 0.005 and 0.01 m/√s with which all 60 flights of
`hover_dispersed.toml` and `precision_landing.toml` (30 seeds each) pass
under that drift; with 0, 7 fail, with 0.0016, 1. On constant biases the
walks cost a little precision.

CI does not guard `σ_bh`. With `σ_bh = 0` the CI flights still pass every
bound (section 11.2, the table of what the lower bounds catch), and no rate
of altimeter drift tried on the pad hold, the drift test's flight, separates
0.003 from 0 on every seed, as the GNSS drift does for its walk. The
altimeter walk works through the covariance, not through the estimate. On
the pad the altimeter reads below its range and is skipped, so a drift
grows unseen until lift-off. In flight the GNSS height cannot separate the
drift from the height, because the receiver's vertical bias walks faster
(0.025 against 0.003 m/√s). So most of the drift goes into the height
whatever `σ_bh` is: under 1.3 mm/s the RMS position error of each of the 30
pad-hold seeds is the same to within 0.006 m with 0.003 and with 0. What
`σ_bh` changes is the height sigma (0.028 m against 0.019 m at the end of
each of those runs), and whether the error then crosses the 99.9 % bound
depends on the seed. Under 1.3 mm/s all 30 seeds pass with 0.003 and 16
fail with 0. Under 2.6 mm/s, 28 of 30 already fail with 0.003. A drift test
on one seed would fail with 0 only by that seed's chance, so a change to the
flight could turn it red without any change to the filter.

### 3.5 Covariance step

`P ← sym((F P) Fᵀ + Q)`: the two matrix products (section 8.1), then `Q_ii`
added to each diagonal element, then the symmetrization `sym` of section 8.1.

## 4. Fixed-lag fusion

GNSS fixes arrive tens of milliseconds after they are measured (icd.md
section 6.2). Instead of fusing them against a later state, the filter keeps
its **fused state** a fixed number of epochs behind the newest frame and
fuses every measurement at its own epoch.

### 4.1 Epoch buffer and the latency rule

* The filter keeps the fused state `(x_f, P_f)` at time `t_f` (the **fused
  epoch**) and a FIFO buffer of later **epochs**, one per processed
  `SensorFrame` after `t_f`. An epoch holds the frame's `met_us`, its IMU
  sample after the hold rule of section 3.1, its `held` flag (section 3.1),
  its `zupt` flag (section 5.4), and at most one GNSS fix and one altimeter
  sample attached to it.
* After each frame the buffer holds at most `L` epochs. The lag is counted in
  epochs: across a frame gap the buffer spans more than `L × T`.
* **Latency rule.** A measurement can only be fused at an epoch still in the
  buffer. While the frame that first carries a measurement is attached
  (section 4.2, step 5), the buffer holds the epochs of the `L + 1` newest
  processed frames (fewer just after initialization), so without frame gaps a
  measurement delivered up to `L × T` after its time is fused at its own
  epoch. Every reader of nav.toml
  MUST check at startup, in integer microseconds, that
  `(L − 1) × T ≥ us(fusion.max_gnss_latency_s)` (section 9.2), which leaves
  one frame of margin for a fix that arrives one frame later than its nominal
  latency. hs-sim MUST refuse a scenario whose GNSS latency
  (`us(sensors.gnss.latency_s)`) exceeds `us(fusion.max_gnss_latency_s)`. A
  measurement that does not fit is not fused late or approximately: it counts
  as **late** (section 4.3), separately from gate rejections, so a latency
  that breaks the rule shows up in telemetry (`gnss_late`) instead of in the
  estimate.

With the defaults (`L` = 7, 60 ms allowed, 50 ms in the scenarios), a fix
measured at `t` arrives in the frame at `t` + 50 ms and is fused, at its own
epoch, in the frame at `t` + 70 ms. An altimeter sample is measured at the
time of the frame that carries it and is fused `L` frames later.

### 4.2 Processing one SensorFrame

Frames are processed in arrival order. For each frame:

1. **Ignored frames.** If a frame has already been processed and this
   frame's `met_us` is not greater than the last processed frame's, the frame
   is ignored: no step below runs and nothing changes (not the previous
   counts of section 4.3, the stationary run or the hold count). Its output
   record repeats the previous record (status, `fused_met_us`, state,
   covariance and counts) with this frame's `tick` and `met_us`. fsw's
   executive drops a stale frame before it reaches the filter (icd.md section
   6.3), so in flight this rule only matters for replayed logs.
2. **IMU checks**, on the raw sample, on every processed frame (also during
   alignment):
   * usable or not (section 3.1);
   * **stationary run**: if the sample is usable and stationary (section 5.4)
     the run increments, otherwise it becomes 0;
   * **hold count**: 0 if the sample is usable, otherwise it increments.
3. **Before initialization**: alignment (section 7.1). Steps 4 to 8 do not
   run; the frame's IMU sample is not buffered.
4. If the sample is usable it becomes the last usable sample. Append an epoch
   with the frame's `met_us`, the last usable sample, `held` = not usable, and
   `zupt` = (stationary run ≥ `zupt.window_frames`).
5. Attach the frame's new measurements (section 4.3).
6. While the buffer holds more than `L` epochs: fuse the oldest (section 4.4).
7. If the hold count ≥ `recovery.max_imu_hold_frames`: the filter becomes
   invalid (section 7.4).
8. Evaluate `nav_status` (section 7.3).
9. Remember this frame's `gnss_fix_count`, `altimeter_count` and `met_us` as
   the previous ones (also before initialization).
10. Compute the output (section 4.5) and the record (section 10.2).

### 4.3 Attaching measurements

A **new GNSS fix** is a frame whose `gnss_fix_count` differs from the
previous processed frame's (0 before the first frame) and whose `gnss_valid`
is true. Its measurement time is `τ = gnss_time_met_us`. A **new altimeter
sample** is a frame whose `altimeter_count` differs from the previous
processed frame's and whose `altimeter_valid` is true;
`τ = altimeter_time_met_us`.

A new measurement is **skipped** (dropped, not counted) if:

* `τ ≤ t_init`, the initialization epoch (section 7.2);
* GNSS: any of the six position and velocity values is not finite;
* altimeter: `altimeter_range_m` is not finite, or outside
  `[altimeter.min_range_m (nav.toml), sensors.altimeter.max_range_m (vehicle.toml)]`
  (both limits included).

Otherwise it attaches to the buffered epoch (the frame's own epoch included)
whose `met_us` **equals** `τ`:

* If there is none, it is **late** and counts in `gnss_late` or
  `altimeter_late`. This covers a measurement older than every buffered
  epoch (latency above the rule of section 4.1), a `τ` that is not the
  `met_us` of any frame (off the frame grid, or in a frame gap) and a `τ`
  after the newest frame. A `τ` is never rounded, snapped or interpolated to
  a nearby epoch.
* If that epoch already holds a measurement of the same sensor, the new one
  replaces it and the replaced one counts as late.

A late GNSS fix touches neither the position nor the velocity counters, nor
the divergence detection of section 7.4.

A receiver whose measurement epochs are not on the frame grid is therefore
not supported in stage 2: every one of its fixes would be late. Flight
hardware needs either a receiver time-aligned to the frame clock or a change
to this specification (propagating to `τ` between epochs), made in every
implementation at once, never as a local fix in one of them.

### 4.4 Fusing the oldest epoch

Remove the oldest epoch `e` from the buffer, then, in this order:

1. Propagate `(x_f, P_f)` to `e.met_us` with `e`'s IMU sample (section 3),
   `Δt = Δt(e.met_us, t_f)`; set `t_f = e.met_us`.
2. If `e` holds a GNSS fix: the GNSS updates as given by section 7.4
   (normally the position update of section 5.1, then the velocity update of
   section 5.2).
3. If `e` holds an altimeter sample: the altimeter update (section 5.3), or
   its skip.
4. If `e.zupt`: the zero-velocity update (section 5.4), or its skip.

Each update linearizes at the state and covariance left by the previous one,
after its injection and reset (section 6.3), or after a GNSS reset (section
7.4).

### 4.5 Output

The **output** estimate, the one fsw uses for guidance and control, reports in
`TelemetryState` and writes to the nav output file, is a copy of `(x_f, P_f)`
propagated through every epoch still in the buffer, oldest first, with each
epoch's IMU sample and no measurement updates (state and covariance, section
3). It is valid at the newest processed frame's `met_us`. Propagating the copy
never changes `(x_f, P_f)`.

## 5. Measurement models

Each model gives the predicted measurement `h(x)` and its Jacobian `H` with
respect to `δx` (`m × 19`, zero where not listed), evaluated at the current
fused state. The noise covariance `R_m` is diagonal; its diagonal is `r`.

### 5.1 GNSS position

The fix is the antenna position plus the receiver's bias. With
`r_a = sensors.gnss.antenna_body_m`:

* `z = gnss_position_m`
* `h_i = (p_i + (R r_a)_i) + b_p,i`
* `H[δp] = I₃`, `H[δθ] = −(R [r_a]×)` (a matrix product, then negated),
  `H[δb_p] = I₃`
* `r = (σ_x·σ_x, σ_y·σ_y, σ_z·σ_z)`, `σ = sensors.gnss.position_sigma_m`
* gate: `gating.gnss_position_chi2`

### 5.2 GNSS velocity

The fix is the antenna velocity. With `ω = ω̄_e − b_g`, where `ω̄_e` is the IMU
angular rate of the fused epoch (after the hold rule) and `b_g` the current
estimate (after the position update):

* `z = gnss_velocity_mps`
* `h = v + R (ω × r_a)`
* `H[δv] = I₃`, `H[δθ] = −(R [ω × r_a]×)`, `H[δb_g] = R [r_a]×`
* `r = σ_v·σ_v` on each axis, `σ_v = sensors.gnss.velocity_sigma_mps`
* gate: `gating.gnss_velocity_chi2`

### 5.3 Laser altimeter

The altimeter measures the slant range along body −z from its mount
`r_m = sensors.altimeter.mount_body_m` to the ground plane z = 0 (icd.md
section 1), plus its bias. With `c = R₃₃` (the world-z component of body z,
the cosine of the tilt) and `ρ` the third row of `R` as a vector
(`ρ = Rᵀ e_z`):

* `z = altimeter_range_m`
* `s = (p_z + ρ · r_m) / c`, the slant range, with `ρ · r_m` a dot product
  (section 8.1), and `h = s + b_h`
* `H[δp_z] = 1.0 / c`, `H[δθ]_j = (ρ × (−r_m,x, −r_m,y, s − r_m,z))_j / c`
  (with `s`, not `h`), `H[δb_h] = 1`
* `r = σ_alt·σ_alt`, `σ_alt = sensors.altimeter.sigma_m`
* gate: `gating.altimeter_chi2`

"`/ c`" is an IEEE division by `c` each time, not a multiplication by a
precomputed `1 / c`.

**Validity at fusion time.** The update is **skipped** (not counted) unless
`c ≥ cos(altimeter.max_tilt_rad)` (nav.toml), evaluated at the state the
update would linearize at. A predicted range `h ≤ 0` (or `s ≤ 0`) is not a
skip: the
sample is in range (section 4.3), so an estimate at or below the ground
disagrees with it, and the gate and the divergence logic of section 7.4
decide. The ground is the plane z = 0 everywhere; pads are on it (icd.md
section 11).

Derivation of `H[δθ]`: with `R_true = R (I + [δθ]×)`, the numerator gains
`−(ρ × r_m)·δθ` and `c` gains `−(ρ × e_z)·δθ`; to first order
`δs = (1/c)(−ρ × r_m + s ρ × e_z)·δθ = (1/c)(ρ × (s e_z − r_m))·δθ`.
`tools/nav/test_nav_ref.py` checks every `H` of this section, and `F`,
against finite differences.

### 5.4 Zero-velocity update (ZUPT)

On the ground the vehicle stands still on its landing gear, and a
zero-velocity pseudo-measurement keeps the velocity, tilt and accelerometer
bias from drifting on the pad before launch and after touchdown.

**Stationary sample** (section 4.2, step 2): a usable IMU sample with
`|‖f̄‖ − g0| ≤ zupt.max_specific_force_error_mps2` and
`‖ω̄‖ ≤ zupt.max_rate_radps`, on the raw sample (biases not removed). An
epoch's `zupt` flag is set when the stationary run, including that frame, is
at least `zupt.window_frames`. A held frame ends the run.

**At fusion time** (section 4.4, step 4) the update is **skipped** (not
counted) unless both hold at the state it would linearize at:

* the base-center height `p_z − R₃₃ · com_height_above_base_m`
  (vehicle.toml `geometry`) is at most `zupt.max_base_height_m`, and
* `‖v‖ ≤ zupt.max_speed_mps`.

The IMU cannot tell rest from flight at constant velocity, so the height
check restricts the ZUPT to the ground and the speed check excludes a steady
descent through the last decimetres. The speed check is deliberately on the
CoM velocity `v`, not on the base-center velocity that the update measures
(below): while the vehicle rocks on its legs the CoM moves at up to 3 cm/s,
well inside `max_speed_mps` (0.1 m/s), so the check passes either way, and on
`v` it needs no rate. The height check trusts the estimated
height: after a vertically wrong GNSS reset (section 7.4) that puts the
estimate near the ground, ZUPTs can be accepted in flight, for example in a
calm hover. Then:

* `z = (0, 0, 0)`
* `h = v + R (ω × r_b)`, the velocity of the base center, with
  `r_b = (0, 0, −com_height_above_base_m)` the base center relative to the
  CoM in body axes and `ω = ω̄_e − b_g` as in section 5.2
* `H[δv] = I₃`, `H[δθ] = −(R [ω × r_b]×)`, `H[δb_g] = R [r_b]×`
* `r = σ_z·σ_z` on each axis, `σ_z = zupt.sigma_mps`
* gate: `gating.zupt_chi2`

The point at rest is the base center, not the CoM. A vehicle rocking on its
landing gear after touchdown passes the stationary test with body rates up to
`zupt.max_rate_radps`, while its CoM, `com_height_above_base_m` above the
base, moves at up to `max_rate_radps × com_height_above_base_m` (3 cm/s with
the repository's values, 3 `σ_z`). A ZUPT on the CoM velocity would hold the
CoM at rest against the IMU, and the velocity error after touchdown would grow
to several sigma; at the base center the model holds while the vehicle rocks.
At rest, `ω` is the gyro noise (about 1e−3 rad/s per frame), which adds about
3 mm/s to `h` per horizontal axis, inside `σ_z`.

A rejected ZUPT means the IMU looked stationary while the estimate disagrees
with rest by more than the gate allows; the filter then relies on GNSS
velocity until the two agree again (the reference vector has such a run,
section 11.1).

## 6. Measurement update

### 6.1 Innovation and gating

For a measurement with `z`, `h`, `H`, `r` (`m` values) and gate `γ`:

1. `y_i = z_i − h_i`
2. `U = P Hᵀ` (19 × m), `S = H U` (m × m), then `S_ii ← S_ii + r_i`
3. Cholesky factorization `S = L Lᵀ` (section 8.2). If a pivot is not
   positive (or not finite), the measurement is **rejected**.
4. `w` = the solution of `L w = y` (forward substitution, section 8.2);
   `d² = Σ_i w_i·w_i`.
5. If not `d² ≤ γ` (this includes `d²` = NaN), the measurement is **rejected**.

The gates in nav.toml are the 99.9 % chi-square quantiles for 3 and 1 degrees of
freedom.

### 6.2 Gain and Joseph form

1. `K = P Hᵀ S⁻¹`, row by row: `K_r` (row `r`, `m` values) is the solution of
   `L u = U_r` by forward substitution, then of `Lᵀ K_r = u` by backward
   substitution (section 8.2).
2. `δx = K y` (matrix-vector product).
3. `A_ij = δ_ij − (K H)_ij`, with `K H` a matrix product and `δ_ij` 1.0 on
   the diagonal, 0.0 elsewhere.
4. `B_ij = Σ_l (K_il · r_l) · K_jl` for every `i, j`, the sum over
   `l = 0 … m−1` (section 8.1). This is `K R_m Kᵀ`; it MUST be evaluated in
   exactly this form.
5. `P ← sym((A P) Aᵀ + B)`: the two matrix products, then `B_ij` added to
   every element, then the symmetrization of section 8.1.

### 6.3 Injection and reset

1. `p_i ← p_i + δp_i`, `v_i ← v_i + δv_i`, `b_a,i ← b_a,i + δb_a,i`,
   `b_g,i ← b_g,i + δb_g,i`, `b_p,i ← b_p,i + δb_p,i`, `b_h ← b_h + δb_h`
2. `q ← normalize(q ⊗ Exp(δθ))`
3. Reset: `G = I₁₉` except `G[δθ, δθ]_ij = δ_ij − ([0.5·δθ]×)_ij`;
   `P ← sym((G P) Gᵀ)`.
4. The measurement counts as **accepted**.

Updates are sequential: the next update of section 4.4 (or the GNSS logic of
section 7.4) linearizes at the injected state and the reset covariance left
by this one, never at the state before it.

### 6.4 Counts

Eleven counters, reported in `TelemetryState` and `NavRecord.counts` in this
order, start at 0 at boot and never reset:

| Index | Counter | Incremented when |
|---|---|---|
| 0 | `gnss_pos_accepted` | a GNSS position update is applied |
| 1 | `gnss_pos_rejected` | a GNSS position update fails its gate or its factorization |
| 2 | `gnss_vel_accepted` | a GNSS velocity update is applied |
| 3 | `gnss_vel_rejected` | a GNSS velocity update fails its gate or its factorization |
| 4 | `altimeter_accepted` | an altimeter update is applied |
| 5 | `altimeter_rejected` | an altimeter update fails its gate or its factorization |
| 6 | `gnss_late` | a GNSS fix is late or replaced (section 4.3) |
| 7 | `altimeter_late` | an altimeter sample is late or replaced (section 4.3) |
| 8 | `zupt_accepted` | a zero-velocity update is applied |
| 9 | `zupt_rejected` | a zero-velocity update fails its gate or its factorization |
| 10 | `nav_resets` | a GNSS reset is applied (section 7.4) |

A **rejection** means the filter had the measurement and did not believe it;
**late** means it came at a time the filter could not use; a **skip** means
there was nothing to use, and is not counted: section 4.3 (invalid, not new,
before initialization, non-finite, out of range), section 5.3 (too tilted),
section 5.4 (not on the ground or not slow)
and section 7.4 (GNSS while waiting for a reset).

## 7. Initialization, status and divergence

### 7.1 Alignment

The filter starts aligning at the first frame with a usable IMU sample
(section 3.1). It sums the specific force `f̄` of consecutive frames with a
usable sample, component by component in frame order, each sum starting at
0.0. A frame without a usable sample sets the sums and the count back to 0.
When `N = alignment.frames` samples have been summed, at frame `a`, with
`m_i = sum_i / double(N)` and `u_i = m_i / ‖m‖`:

* roll `φ = atan2(u_y, u_z)`
* pitch `θ = atan2(−u_x, √(u_y·u_y + u_z·u_z))`
* yaw `ψ = alignment.initial_yaw_rad`
* `q₀ = normalize((q_z(ψ) ⊗ q_y(θ)) ⊗ q_x(φ))`, the products in that order,
  with `q_x(φ) = (cos(0.5·φ), sin(0.5·φ), 0, 0)`,
  `q_y(θ) = (cos(0.5·θ), 0, sin(0.5·θ), 0)`,
  `q_z(ψ) = (cos(0.5·ψ), 0, 0, sin(0.5·ψ))`.

The gyro is not averaged: its bias is far below what one second on the pad
could resolve. The vehicle MUST be at rest on the launch pad during alignment;
the hover sequence arms at 1 s and launches at 2 s, after the default 100
frames, and fsw refuses `LAUNCH` until the filter is `NOMINAL` (icd.md
section 8.1).

### 7.2 Initial state and covariance

At frame `a`, `t_init = t_f = t_pos = met_us` of frame `a`, the buffer is
empty, the filter is valid (section 7.4), and:

| Quantity | Value |
|---|---|
| `p` | `pad_i + (R(q₀) (0, 0, com_height_above_base_m))_i`, with `pad` the launch pad's `position_m` (site.toml) |
| `v`, `b_a`, `b_g`, `b_p`, `b_h` | 0 |
| `q` | `q₀` |
| `P` | diagonal, each entry `σ·σ`: `alignment.position_sigma_m` (E, N, U), `alignment.velocity_sigma_mps` ×3, `alignment.tilt_sigma_rad` ×2 (body x, y), `alignment.yaw_sigma_rad` (body z), `sensors.imu.accel_bias_instability_mps2` ×3, `sensors.imu.gyro_bias_instability_radps` ×3, `alignment.gnss_bias_sigma_m` (E, N, U), `alignment.altimeter_bias_sigma_m` |

Frame `a` itself is not propagated: its IMU sample is the last usable sample
for the hold rule, and its status is `NOMINAL`. Processing per section 4.2,
steps 4 to 10, starts with the next processed frame.

### 7.3 NavStatus

| Status | When |
|---|---|
| `UNINITIALIZED` (0) | no usable IMU sample yet |
| `ALIGNING` (1) | after the first usable IMU sample, until alignment completes (also after a restart) |
| `NOMINAL` (2) | initialized, valid (section 7.4), and `met_us − t_pos ≤ us(fusion.gnss_outage_degraded_s)` |
| `DEGRADED` (3) | initialized, valid, and `met_us − t_pos > us(fusion.gnss_outage_degraded_s)` |
| `INVALID` (4) | initialized and invalid (section 7.4) |

The comparison is in integer microseconds (section 1); `met_us` is the
current frame's. `t_pos` is the measurement time `τ` of the last accepted
GNSS position, or of the last GNSS reset, or `t_init` before either. The
status is evaluated after the fusion step (section 4.2, step 8) and goes back
to `NOMINAL` with the next accepted position. `INVALID` takes precedence over
`DEGRADED`.

`DEGRADED` means the estimate is drifting on the IMU, the altimeter and the
ZUPT and its covariance says by how much; it is still the best estimate.
`INVALID` means it MUST NOT be used for guidance or control. fsw's response to
each status is in icd.md section 9.1.

### 7.4 Divergence detection and recovery

The filter keeps four variables, all cleared at initialization: `invalid`
(bool), `confirm` (none, or a count), `reject_run` and `alt_reject_run`
(counts).

**Detection.** The filter **becomes invalid** (`invalid ← true`,
`confirm ← none`, `alt_reject_run ← 0`) when any of these happens:

* the hold count reaches `recovery.max_imu_hold_frames` (section 4.2, step
  7): the attitude has been propagated on a stale rate for that long. The
  default, 10 frames, equals fsw's `IMU_INVALID` persistence (the same
  usability test, counted over the same frames), so both fire in the same
  frame;
* `recovery.gnss_reject_limit` consecutive GNSS positions are rejected by the
  gate (below): the estimate and the receiver disagree persistently. The
  filter resets from that fix, or, if the IMU is held at its epoch or a newer
  one, becomes invalid without a reset;
* `recovery.altimeter_reject_limit` consecutive altimeter updates are rejected
  while the filter is valid (below): the estimate and the altimeter disagree
  persistently. There is no reset; the next usable fix decides.

Late fixes, skips and velocity rejections do not count toward `reject_run`;
late samples and skips do not count toward `alt_reject_run`. An estimate that
diverges without GNSS (for example during an outage) is otherwise not
detected: it is `DEGRADED` and its covariance grows. The altimeter keeps the
vertical channel bounded during an outage only while its samples are
accepted; their rejections are then the only symptom, and the altimeter rule
turns a persistent run of them into `INVALID`.

**GNSS fusion with recovery.** Section 4.4, step 2, is, for an epoch `e`
holding a fix `(τ, z_p, z_v)`:

```
if invalid and confirm is none:                 # waiting for a reset
    if e is not held and no epoch left in the buffer is held:
        GNSS reset from e
    return                                      # the fix is used up, not counted
position update (section 5.1)
if accepted:
    gnss_pos_accepted += 1;  t_pos = τ;  reject_run = 0
    if confirm is not none:
        confirm += 1
        if confirm ≥ recovery.confirm_fixes:  confirm = none;  invalid = false
else:
    gnss_pos_rejected += 1;  reject_run += 1
    if confirm is not none:                     # the reset was not confirmed
        confirm = none;  reject_run = 0
        return                                  # invalid stays true: wait for the next reset
    if reject_run ≥ recovery.gnss_reject_limit:
        if e is not held and no epoch left in the buffer is held:
            GNSS reset from e
        else:
            become invalid                      # the next usable fix resets (first branch)
        return
velocity update (section 5.2), counted as accepted or rejected
```

A reset needs a usable IMU sample at its own epoch and at every newer epoch,
so that the attitude the reset trusts is not propagated on a held rate; while
the IMU is out, fixes are used up without a reset. Both branches that reset
apply this check.

**Altimeter with recovery.** Section 4.4, step 3, after an altimeter update
that is not skipped (in range, section 4.3; tilt, section 5.3):

```
if accepted:
    alt_reject_run = 0
else if confirm is not none:                    # the altimeter refuses the reset
    confirm = none                              # invalid stays true: the next usable fix resets
else if not invalid:
    alt_reject_run += 1
    if alt_reject_run ≥ recovery.altimeter_reject_limit:
        become invalid                          # no reset
```

A rejection while invalid and waiting for a reset is counted but changes
nothing else.

**GNSS reset** from `e`, at the fused state after step 1 of section 4.4,
with `R = R(q)`, `ω = ω̄_e − b_g` and `r_a` as in section 5.2:

1. `p_i ← (z_p,i − (R r_a)_i) − b_p,i`, `v_i ← z_v,i − (R (ω × r_a))_i`;
   `q`, `b_a`, `b_g`, `b_p`, `b_h` unchanged.
2. Every element of rows 0–5 and columns 0–5 of `P` ← 0 (the block of rows
   and columns 6–18 among themselves, attitude and biases, is kept).
3. The position takes the bias's uncertainty. The fix is `z_p = p + R r_a +
   b_p + n`, so the new position error is `δp = −δb_p − n`: for `i` = 0–2 and
   every `j` = 6–18, `P_ij ← −P_(15+i)j` and then `P_ji ← P_ij`; for `i`,
   `j` = 0–2, `P_ij ← P_(15+i)(15+j)`, and then `P_ii ← P_(15+i)(15+i) +
   σ_i·σ_i` (`sensors.gnss.position_sigma_m`). In particular
   `P[δp, δb_p] = −P[δb_p, δb_p]`. The antenna lever arm's term of `δp`,
   `(R [r_a]×) δθ`, is left out, as in the velocity: it is the tilt error
   times the 2.8 m arm, about 1 mm at a flight's tilt sigma.
4. `P_ii ← σ_v·σ_v` for `i` = 3–5 (`sensors.gnss.velocity_sigma_mps`).
5. For `i` = 6–8: if `P_ii < σ_r·σ_r`, `P_ii ← σ_r·σ_r`, with
   `σ_r = recovery.reset_attitude_sigma_rad`. Off-diagonal elements unchanged.
6. `nav_resets += 1`, `t_pos ← τ`, `invalid ← true`, `confirm ← 0`,
   `reject_run ← 0`, `alt_reject_run ← 0`.

The fix that triggered the reset is not also fused (its position and
velocity are now the state), and the next update of section 4.4 linearizes at
the reset state and covariance. After a reset the filter stays `INVALID` until
`recovery.confirm_fixes` consecutive later positions pass the gate with no
altimeter rejection in between; a GNSS or altimeter rejection before that
drops the confirmation, and the next usable fix resets again. A receiver that
stays offset is therefore never confirmed while the altimeter sees the
ground if the offset has a vertical component larger than the altimeter
gate: the filter stays `INVALID` and resets at every fix (and `nav_resets`
counts each one). A horizontal-only offset is confirmed after
`confirm_fixes` fixes, and nothing in stage 2 detects it (single receiver).
The attitude floor of step 5 keeps the gate from rejecting the confirming fixes when the attitude was the cause of the divergence. fsw sends
INFO `NAV_RESET` when `nav_resets` increments, at most once per second within
an `INVALID` episode (icd.md section 7.1).

**Trade-offs.**

* The altimeter rule cannot tell which sensor is wrong. An altimeter fault
  with a healthy receiver also ends in `INVALID`, after
  `altimeter_reject_limit` samples, and stays there until the altimeter
  agrees again (every reset is refused by it), so fsw flies the fallback
  descent (icd.md section 9.1). Telling a bad altimeter from a bad receiver
  is fault-isolation work for stage 3.
* `altimeter_reject_limit` = 20 (200 ms): over the 10 `sil-hover` seeds every
  altimeter rejection is isolated (the longest run is 1), so 20 leaves a wide
  margin for wind, turbulence and dispersions, which the precision-landing
  campaign checks again.
* The altimeter sees height only. A horizontal-only receiver offset (for
  example multipath) is confirmed after `confirm_fixes` fixes and the filter
  reports `NOMINAL` with it for as long as it lasts; with a single receiver
  nothing in stage 2 detects it, and guidance flies on it.
* On the ground the altimeter reads below `altimeter.min_range_m`, so its
  samples are skipped (section 4.3) and it cannot refuse a reset. A receiver
  offset that persists after touchdown is confirmed from GNSS alone; in
  flight the vehicle has aborted on `INVALID` by then. An offset already
  present on the pad is confirmed there, before launch, and `LAUNCH` is
  accepted (icd.md section 8.1 checks only for `NOMINAL`). With a vertical
  offset the altimeter refuses once it is in range after lift-off and the
  filter becomes `INVALID`, about 1.7 s after lift-off for a 20 m offset, so
  fsw aborts; until then ascent guidance flies on the offset estimate. A
  horizontal-only offset is never caught.
* A receiver drift that `b_p` can follow is not detected in flight. The GNSS
  bias walk (section 3.4) lets `b_p` follow a drift of 0.02 m/s, and it
  follows faster ones too: a fix that ramps to an offset of (15, 0, 8) m over
  60 s (0.25 m/s horizontally, 0.13 m/s vertically) is taken into `b_p`. The
  filter stays `NOMINAL` with a position error of at most 1.08 m
  horizontally and 0.02 m vertically. It may become `INVALID` only after
  touchdown, or not in flight at all: on seeds 1–3 it first did 19.8–21.1 s
  after the onset, 0.7–2.0 s before touchdown (observations, not a bound), but
  on seed 7 only 0.16 s after `LANDED`. At touchdown `b_p` is 2.2–2.6 m east and
  1.2–1.4 m up, 7 to 9 times its prior sigma east.
  Without the bias states the filter detected that ramp after 10.8–12.7 s,
  but its reset was confirmed and it flew on, `NOMINAL`, with the offset in
  its position: about 3 m at the reset, up to 4.2–5.9 m by touchdown. So the
  outcome is better, but detection is weaker. The faster ramp (0.75 m/s,
  over 20 s) and the other faults are detected as before.
  Seeds 1–3 of the hover demo, the fault injected 2 s into `HOVER` between
  hs-sim and fsw, and the frames fsw received replayed through both filters;
  times from the onset, errors from the onset to touchdown:

  | Fault | First rejection [s], 15 → 19 states | First `INVALID` [s] | Resets | Largest position error, horizontal / vertical [m] |
  |---|---|---|---|---|
  | receiver jump of (15, 0, 8) m for 3 s | 0.09–0.10, same | 0.49–0.50, same | 27, same | 15.9–16.0 / 9.0–10.9 → 15.8–16.0 / 9.0–10.8 |
  | the same jump, permanent | 0.09–0.10, same | 0.49–0.50, same | 211–212, same | 16.2–16.5 / 10.2–11.9 → 16.1–16.4 / 10.1–11.8 |
  | altimeter 8 m long, permanent | 0.07, same | 0.26, same | 748, same | 1.5–1.6 / 2.4–3.1 → 1.5–1.6 / 2.5–3.0 |
  | receiver ramp to (15, 0, 8) m over 20 s | 2.2–2.6 → 2.2–2.9 | 3.2–3.8 → 3.2–4.2 | 109–112 → 80–88 | 15.6–16.1 / 9.9–11.5 → 15.2–15.8 / 8.3–9.8 |
  | the same ramp over 60 s | 3.0–5.3 → 5.2–6.7 | 10.8–12.7 → 19.8–21.1 | 1–8 → 1–2 | 4.2–5.9 / up to 3.7 → 3.1–3.7 / 0.03 |
  | no GNSS for 3 s | none (`DEGRADED` at 0.93–0.94, `NOMINAL` at 3.1), same | none | 0 | 0.08–0.11 / 0.00 → 0.10–0.13 / 0.01 |
  | no GNSS for 8 s | none (`DEGRADED` at 0.93–0.94, `NOMINAL` at 8.1), same | none | 0 | 0.18–0.26 / 0.00 → 0.15–0.27 / 0.01 |

  The first rejection is of a GNSS position, of an altimeter sample for the
  altimeter fault. The largest errors of the 60 s ramp come after the first
  reset. A plausibility check of the estimated bias, `|b_p,i|` against a
  multiple (about 5) of `alignment.gnss_bias_sigma_m`, counted toward
  `reject_run`, would detect the slow ramp again without changing the model;
  it is planned for stage 3.

The reference vector (section 11.1) exercises every detection, a reset
deferred by a held IMU, a reset refused by the altimeter, a confirmed reset
after each, and a fix used up while the IMU is held.

### 7.5 Observability

The sensors do not determine every state, and the covariance says so:

* **Yaw and the gyro bias about body z are not observable** in this mission.
  Yaw enters the measurements only through horizontal specific force
  (`F[δv, δθ]`) and the GNSS lever arm; in a near-vertical hover the specific
  force is along body z and the lever-arm terms are below the GNSS noise. The
  heading is `alignment.initial_yaw_rad` with the 1-sigma
  `alignment.yaw_sigma_rad`, and `attitude_sigma_rad[2]` stays near that
  value for the whole flight. Guidance and FDIR MUST NOT gate on
  `attitude_sigma_rad[2]` or on the yaw estimate's accuracy. hs-sim refuses a
  scenario that starts on the pad with a yaw different from
  `alignment.initial_yaw_rad` (more than 1e−9 rad apart), since nothing in
  flight would correct it.
* **Tilt and the horizontal accelerometer biases are not separable** while
  the specific force is along body z: a tilt error `δθ_x` and a bias error
  `δb_a,y` produce the same horizontal acceleration error. The filter
  estimates their combination; `attitude_sigma_rad[0..1]` and
  `accel_bias_est_mps2[0..1]` are individually only as good as the alignment
  prior, and the tilt is good to about `alignment.tilt_sigma_rad`.
* **The GNSS bias is observed against the launch pad, and only there.** On
  the pad the pad prior (`alignment.position_sigma_m`) and the ZUPTs hold the
  position, so the fixes estimate `b_p` against it: on the 30 s pad hold
  (seed 1) the sigma of `b_p` east and north falls from 0.3 m to 0.119 m in
  5 s and stays at 0.114 m from 10 s on, against the pad prior's 0.1 m; the
  vertical one, from 0.5 m, reaches 0.118 m at 10 s and 0.103 m at 29 s,
  against 0.05 m (the receiver's vertical sigma is 1 m). A bias and an error
  in the pad's surveyed position are not separable. In flight nothing else
  measures horizontal position, so the bias estimate is carried by the IMU
  and grows uncertain with its random walk, and the position sigma grows with
  it. The GNSS bias does not make
  the receiver more accurate than the pad survey; it makes the filter report
  how good it is.
* **The altimeter bias is barely observable.** On the pad the altimeter reads
  below `altimeter.min_range_m` and is skipped; in flight `b_h` is seen only
  against the pad height carried through lift-off by the IMU and against the
  GNSS height, whose own bias walks. Neither is better than the prior, so
  `b_h`'s sigma stays near `alignment.altimeter_bias_sigma_m` plus its random
  walk, and the height sigma includes it.
* Position, velocity, `b_a,z` and the horizontal gyro biases are observable
  from GNSS and the altimeter, to the accuracy of the two items above.

The flight check (section 11.2) bounds the tilt by RMS and the yaw by
3 × `yaw_sigma_rad` for this reason.

## 8. Numerics and agreement

### 8.1 Arithmetic

* IEEE-754 binary64 for every quantity, including the IMU samples (the wire
  carries f64). Constants (`0.5`, `2.0`, `1e−6`, …) are the nearest binary64
  values.
* No fused multiply-add contraction: C++ is built with `-ffp-contract=off`
  (fsw/CMakeLists.txt); Rust does not contract by default; neither may call
  `mul_add`/`std::fma` in the filter. No `-ffast-math` or equivalent.
* **Sums.** Every sum over an index (matrix and matrix-vector products, dot
  products, norms, the alignment sums, `d²`, the `B` of section 6.2) starts
  at 0.0 and adds the terms in ascending index order, one at a time, without
  compensation or reordering. A matrix product is
  `(XY)_ij = Σ_k X_ik·Y_kj`; a product with a transpose reads the other
  matrix's elements, it does not change the order of the sum. An
  implementation MAY skip a term that is a structural zero of `F`, `H` or a
  skew matrix. With a finite other factor the term is `±0`, and adding `±0`
  to a sum that starts at 0.0 changes nothing. With an infinity or a NaN
  there the term is NaN, and skipping it can leave a finite value where the
  full sum is NaN. The Python reference skips the structural zeros of `F`,
  `H`, `A` (section 6.2) and `G` (section 6.3) only when both factors are
  finite, so each of its products is the full sum bit for bit.
* Expressions are evaluated as written in this document, left to right, with
  the grouping shown; a division is a division (`/ c`, `/ n`, `/ L_ii`), never a
  multiplication by a precomputed reciprocal.
* **Symmetrization** `sym(M)` builds a **new** matrix with
  `sym(M)_ij = 0.5 · (M_ij + M_ji)`, every element read from `M`. Updating `M`
  in place while reading it gives different numbers and is not allowed.
* `sqrt`, `sin`, `cos` and `atan2` come from the platform's math library.
  `sqrt` is exact in IEEE-754; the others may differ in the last bit between
  platforms, which is why agreement is defined by tolerance, not bit equality.

### 8.2 Cholesky and triangular solves

* **Cholesky** of an `m × m` matrix `S`: for `j = 0 … m−1`:
  `d = S_jj`, then `d ← d − L_jk·L_jk` for `k = 0 … j−1`; if not `d > 0`,
  fail; `L_jj = √d`; for `i = j+1 … m−1`: `t = S_ij`, then
  `t ← t − L_ik·L_jk` for `k = 0 … j−1`, and `L_ij = t / L_jj`.
* **Forward**, `L w = b`: for `i = 0 … m−1`: `t = b_i`, then
  `t ← t − L_ik·w_k` for `k = 0 … i−1`, and `w_i = t / L_ii`.
* **Backward**, `Lᵀ x = w`: for `i = m−1 … 0`: `t = w_i`, then
  `t ← t − L_ki·x_k` for `k = i+1 … m−1`, and `x_i = t / L_ii`.

With positive `R_m` a factorization failure is not expected (it needs a
covariance that has lost positive definiteness); implementations MUST still
handle it as a rejection. The reference vector does not exercise it.

### 8.3 Agreement

Two implementations agree on a sensor log if, for every frame, the records
(section 10.2) have the same `tick`, `met_us`, `nav_status`, `fused_met_us`
and `counts`, and, with `a` the implementation under test, `b` the reference
and `σ_i = √P_ii` of `b` (mapped from the error state: `p` and `v` use 0–5,
`b_a`, `b_g`, `b_p` and `b_h` use 9–18):

| Quantity | Condition |
|---|---|
| state except `q` | `|a_i − b_i| ≤ 1e−9 · (|b_i| + σ_i)` |
| `q` | `|a_i − b_i| ≤ 1e−9` per component |
| covariance | `|a_ij − b_ij| ≤ 1e−9 · √(b_ii b_jj)` |

Before initialization the state and covariance are all zero (section 10.2) and
compare exactly. Equal values always agree (infinities included). A NaN
agrees with nothing, another NaN included, and its sign does not matter.
If the scale (`|b_i| + σ_i` or `√(b_ii b_jj)`) is not finite, the values
agree only if they are equal. A
different `nav_status`, `fused_met_us` or count is a failure regardless of the
numbers: it means a decision differed. Test data MUST NOT sit on a decision
boundary: every gate `d²`, tilt, range, height, speed and stationarity test of
the reference vector is at least 1e−6 (relative) from its limit, which
`make_reference_vector.py` checks.

## 9. Configuration

### 9.1 Files

Every value comes from a configuration file. Implementations MUST read the
files strictly (unknown, missing or mistyped keys are errors) and MUST NOT
hard-code any value below.

**config/nav.toml** (schema 3): the filter tuning.

| Key | Used in | Default |
|---|---|---|
| `nav.schema_version` | | 3 |
| `alignment.frames` | 7.1 | 100 |
| `alignment.initial_yaw_rad` | 7.1, 7.5 | 0.0 |
| `alignment.position_sigma_m` | 7.2 | [0.1, 0.1, 0.05] |
| `alignment.velocity_sigma_mps` | 7.2 | 0.02 |
| `alignment.tilt_sigma_rad` | 7.2 | 5e−4 |
| `alignment.yaw_sigma_rad` | 7.2 | 0.05 |
| `alignment.gnss_bias_sigma_m` | 7.2 | [0.3, 0.3, 0.5] |
| `alignment.altimeter_bias_sigma_m` | 7.2 | 0.02 |
| `process.accel_bias_random_walk_mps2_rts` | 3.4 | 1e−5 |
| `process.gyro_bias_random_walk_radps_rts` | 3.4 | 1e−6 |
| `process.gnss_bias_random_walk_m_rts` | 3.4 | 0.025 |
| `process.altimeter_bias_random_walk_m_rts` | 3.4 | 0.003 |
| `fusion.lag_frames` | 4.1 | 7 |
| `fusion.max_gnss_latency_s` | 4.1 | 0.06 |
| `fusion.gnss_outage_degraded_s` | 7.3 | 1.0 |
| `gating.gnss_position_chi2` | 5.1 | 16.266236196238129 |
| `gating.gnss_velocity_chi2` | 5.2 | 16.266236196238129 |
| `gating.altimeter_chi2` | 5.3 | 10.827566170662733 |
| `gating.zupt_chi2` | 5.4 | 16.266236196238129 |
| `altimeter.min_range_m` | 4.3 | 0.2 |
| `altimeter.max_tilt_rad` | 5.3 | 0.5235987755982988 |
| `zupt.window_frames` | 5.4 | 10 |
| `zupt.max_specific_force_error_mps2` | 5.4 | 0.05 |
| `zupt.max_rate_radps` | 5.4 | 0.01 |
| `zupt.max_base_height_m` | 5.4 | 0.2 |
| `zupt.max_speed_mps` | 5.4 | 0.1 |
| `zupt.sigma_mps` | 5.4 | 0.01 |
| `recovery.gnss_reject_limit` | 7.4 | 5 |
| `recovery.altimeter_reject_limit` | 7.4 | 20 |
| `recovery.confirm_fixes` | 7.4 | 3 |
| `recovery.max_imu_hold_frames` | 7.4 | 10 |
| `recovery.reset_attitude_sigma_rad` | 7.4 | 0.05 |
| `management.enabled` | 12 | false |
| `imu_management.window_frames` | 12.3 | 10 |
| `imu_management.accel_threshold_mps2` | 12.3 | 0.08 |
| `imu_management.gyro_threshold_radps` | 12.3 | 0.005 |
| `imu_management.isolate_frames` | 12.4 | 5 |
| `imu_management.implausible_isolate_frames` | 12.2 | 3 |
| `imu_management.set_change_misalignment_rad` | 12.7 | 0.002 |
| `gnss_management.window_fixes` | 12.5 | 5 |
| `gnss_management.position_threshold_m` | 12.5 | [3.0, 3.0, 6.0] |
| `gnss_management.velocity_threshold_mps` | 12.5 | 0.3 |
| `gnss_management.isolate_fixes` | 12.4 | 3 |
| `gnss_management.implausible_isolate_fixes` | 12.2 | 3 |
| `gnss_management.calibration_fixes` | 12.5 | 20 |
| `gnss_management.calibration_limit_m` | 12.5 | [2.0, 2.0, 3.5] |
| `gnss_management.set_change_sigma_m` | 12.7 | [0.1, 0.1, 0.2] |
| `gnss_management.tie_break_separation` | 12.11 | 0.25 |
| `altimeter_management.window_samples` | 12.6 | 10 |
| `altimeter_management.threshold_m` | 12.6 | 0.25 |
| `altimeter_management.isolate_samples` | 12.4 | 5 |
| `altimeter_management.implausible_isolate_samples` | 12.2 | 3 |
| `altimeter_management.set_change_sigma_m` | 12.7 | 0.02 |
| `altimeter_management.tie_break_separation` | 12.11 | 0.25 |
| `monitor.gnss_bias_limit_sigmas` | 12.8 | 5.0 |
| `monitor.altimeter_bias_limit_sigmas` | 12.8 | 5.0 |
| `monitor.nis_window` | 12.8 | 20 |
| `monitor.gnss_nis_limit` | 12.8 | 8.0 |
| `monitor.altimeter_nis_limit` | 12.8 | 4.0 |

Schema 3 added the management and monitor sections; fdir.md section 3.4
derives the thresholds from the sensor specifications. The review of stage 3
added `set_change_misalignment_rad` and the two `tie_break_separation` keys
before any reader implemented management, within schema 3.

`alignment.tilt_sigma_rad` is the levelling accuracy with margin: averaging
100 samples with the accelerometer noise of vehicle.toml levels to about
1e−4 rad (1-sigma), the accelerometer bias instability over g0 adds 1e−5 rad,
and 5e−4 rad is about five times their sum.

`alignment.gnss_bias_sigma_m` and `alignment.altimeter_bias_sigma_m` are the
bias sigmas of a single-frequency receiver and of the laser altimeter, the
same values `sim/scenarios/hover_dispersed.toml` and `precision_landing.toml`
draw from. Schema 2 added them and the two bias random walks (section 3.4);
schema 1 had neither.

**config/vehicle.toml** (schema 4, three units of each sensor kind; the
per-unit keys are lists with unit A first): `environment.g0_mps2`,
`geometry.com_height_above_base_m`, `sensors.imu.*` (noise densities and bias
instabilities), `sensors.gnss.position_sigma_m`, `velocity_sigma_mps`,
`antenna_body_m[A]`, `sensors.altimeter.max_range_m`, `sigma_m`,
`mount_body_m[A]`. Measurement management (section 12) also reads
`sensors.imu.mount_body_m`, `misalignment_rad`, `gyro_range_radps`,
`accel_range_mps2`, every unit's `sensors.gnss.antenna_body_m`,
`position_range_m`, `velocity_range_mps` and every unit's
`sensors.altimeter.mount_body_m`, and for its plausible ranges (section 12.2)
the IMU noise densities and bias instabilities, `sensors.gnss.position_sigma_m`,
`position_bias_sigma_m`, `velocity_sigma_mps`, `sensors.altimeter.sigma_m`
and `bias_sigma_m`.

**config/site.toml**: the launch pad's `position_m`.

Nothing else: the filter does not use the sensor rates or the GNSS latency
(measurement times come from the frame, icd.md section 6.2), and no fsw
tuning.

### 9.2 Checks

Every reader of nav.toml (fsw's `load_nav_config`, the Rust crate
[`hs-navcfg`](../crates/hs-navcfg/src/lib.rs) used by hs-sim and the replay
tools, and `hs_nav_ref.validate_nav`) applies all of these at startup and
refuses to run (exit code 2) if one fails:

1. Every key of section 9.1 is present with the right type (integer keys are
   TOML integers), and there are no others. `schema_version` is 3.
2. `alignment.frames` is in [1, 10000]; `|alignment.initial_yaw_rad| ≤ π`.
3. Every sigma (each component of the vector ones), the two IMU bias random
   walks, every gate, `gnss_outage_degraded_s` and the ZUPT thresholds are
   finite and > 0; `gnss_outage_degraded_s` is at most 3600. The GNSS and
   altimeter bias random walks are finite and ≥ 0 (0 makes the bias a random
   constant).
4. `fusion.lag_frames` is in [1, 64]; `fusion.max_gnss_latency_s` is in
   [0, 3600]; and the **latency rule** of section 4.1 holds:
   `(lag_frames − 1) × 10 000 ≥ us(max_gnss_latency_s)`, in integers. The
   3600 s bounds come before any `us()`, so that both conversions fit a
   64-bit integer.
5. `altimeter.min_range_m` is finite and ≥ 0; `altimeter.max_tilt_rad` is in
   (0, π/2).
6. `zupt.window_frames`, `recovery.gnss_reject_limit`,
   `recovery.altimeter_reject_limit`, `recovery.confirm_fixes` and
   `recovery.max_imu_hold_frames` are ≥ 1.
7. `management.enabled` is a boolean. Every window, persistence count,
   `calibration_fixes` and `monitor.nis_window` is in [1, 1000]; every
   threshold, calibration limit, sigma multiple and NIS limit (each
   component) is finite and > 0; the set-change sigmas and
   `set_change_misalignment_rad` are finite and ≥ 0; each
   `tie_break_separation` is in (0, 1].
   hs-navcfg and fsw accept `management.enabled = true`: hs-nav and fsw
   implement section 12. A reader that does not would refuse it (exit 2,
   "not implemented in this build").

hs-sim additionally checks the scenario against nav.toml (section 4.1: the
GNSS latency; section 7.5: the initial yaw) and refuses a scenario that does
not fit.

## 10. Replay files

The cross-check runs both filters on the same recorded sensor stream and
compares their outputs. Both file formats are implemented in
[`crates/hs-sensorlog`](../crates/hs-sensorlog/src/lib.rs). All integers and
floats are big-endian, like the wire format.

### 10.1 Sensor replay log (`.hssens`)

Written by `hs-sim --record-sensors <path>`: every `SensorFrame` packet the sim
sends, once per frame, exactly the bytes fsw receives (retransmissions are not
repeated). A 64-byte header, then records.

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | magic `HSSNS\0\r\n` |
| 8 | 2 | format version, 2 (1: the single-unit `SensorFrame` of protocol 3) |
| 10 | 2 | `protocol_version` of the packets |
| 12 | 4 | reserved, 0 |
| 16 | 8 | `SCHEMA_HASH` of the packets |
| 24 | 8 | config hash of `vehicle.toml` (icd.md section 11.3) |
| 32 | 8 | config hash of `site.toml` |
| 40 | 8 | sim seed |
| 48 | 4 | `physics_rate_hz` |
| 52 | 4 | `fsw_rate_divider` |
| 56 | 8 | config hash of the scenario file |

Each record is a `u16` length followed by that many bytes: one complete
`SensorFrame` packet (header, payload, CRC). A reader MUST decode each packet
with the generated codec, reject a record of length 0 or above 1024, and treat
a truncated last record as the end of the file (the recorder was stopped). A
record the codec rejects (size, header, CRC, bool range) is an error that stops
the replay, never a skipped frame, so every implementation sees the same
frames. A reader SHOULD warn if the hashes in the header differ from the
configuration it was given.

### 10.2 Nav output (`.hsnav`)

Written by each navigation replay tool: one record per `SensorFrame` of the
input log, in order (ignored frames included, section 4.2). A 64-byte header,
then fixed-size records.

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | magic `HSNAV\0\r\n` |
| 8 | 2 | format version, 2 (1 was the 15-state filter) |
| 10 | 2 | implementation: 1 = fsw C++, 2 = Rust, 3 = Python reference, 0 = unspecified |
| 12 | 4 | reserved, 0 |
| 16 | 8 | FNV-1a 64 of the whole input sensor-log file (raw bytes) |
| 24 | 8 | config hash of `vehicle.toml` |
| 32 | 8 | config hash of `site.toml` |
| 40 | 8 | config hash of `nav.toml` |
| 48 | 8 | `SCHEMA_HASH` of the writer |
| 56 | 8 | reserved, 0 |

Record, 1749 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | `tick` (u64) of the frame |
| 8 | 8 | `met_us` (u64) of the frame |
| 16 | 1 | `nav_status` (u8, `NavStatus`) |
| 17 | 8 | `fused_met_us` (u64): `t_f` after this frame; 0 before initialization |
| 25 | 160 | output state, 20 × f64, section 2 order |
| 185 | 1520 | output covariance, 190 × f64: the upper triangle with the diagonal, by rows (`P_00 … P_0,18, P_11 … P_18,18`) |
| 1705 | 44 | counts, 11 × u32, section 6.4 order |

Before initialization the state and covariance are all zero. A partial record
is an error (the tool failed). A reader MUST refuse a file of another format
version: the record layout depends on it.

### 10.3 Replay tools

Each replay tool takes a sensor log and the three configuration files and
writes a nav output file; the comparison tool applies section 8.3 to two nav
output files and reports the first frame and quantity that differ.

| Tool | Writes implementation |
|---|---|
| `python3 tools/nav/replay_ref.py LOG OUTPUT` ([`tools/nav`](../tools/nav/replay_ref.py)) | 3, the reference filter |
| `hs-nav-replay LOG OUTPUT` ([`tools/nav-replay`](../tools/nav-replay), filter in [`crates/hs-nav`](../crates/hs-nav)) | 2, Rust |
| `hs-fsw-nav-replay LOG OUTPUT` (built with fsw, [`fsw/src/nav`](../fsw/src/nav), the filter fsw flies) | 1, fsw C++ |
| `hs-nav-compare REFERENCE CANDIDATE` ([`tools/nav-replay`](../tools/nav-replay)) | (compares) |

The replay tools take `--vehicle`, `--site` and `--nav` (default
`config/*.toml`) and `--stats PATH` (timing and final state as JSON);
`replay_ref.py`, `hs-nav-replay` and `hs-fsw-nav-replay` also take
`--management PATH`, the management record of every frame as JSON lines (section 12.9; empty with
management off). Exit
code 0: written; 1: the log could not be read (a record section 10.1
refuses) or the output could not be written; 2: usage or configuration error
(section 9.2); `replay_ref.py` and `hs-fsw-nav-replay` exit with 3 on an
unexpected exception (a bug, never a refusal). The output and the stats appear together, only when
the replay is complete. `hs-nav-compare` uses its first file as `b` of
section 8.3. It refuses (exit 2) two files whose headers name different
sensor logs or configuration files, or the same implementation (an
implementation compared with itself cross-checks nothing;
`--same-implementation` compares them anyway, as a regression test), warns
if only their schema hashes differ, and treats a different record count as a
difference. It prints the first differing frame and quantity and the largest
normalized difference of each state number and of the covariance (`--json
PATH` writes them), and exits 0 if the files agree, 1 if not.

The cross-check runs every implementation on the same logs and compares
every pair, each against the reference and the others against each other:

```
scripts/sil.sh --seeds 1-10 --jobs 4 --out out/sil --record-sensors
scripts/fsw.sh release   # builds hs-fsw-nav-replay in $HS_BUILD_ROOT/fsw-release
fsw="${HS_BUILD_ROOT:-$HOME/.cache/hoverslam}/fsw-release/hs-fsw-nav-replay"   # scripts/env.sh's default
scripts/nav-crosscheck.sh --vector --conformance --jobs 4 --impl "cpp=$fsw" out/sil
scripts/nav-crosscheck.sh --no-build --vector --jobs 4 --out out/nav-crosscheck-variant --impl "cpp=$fsw" \
  --vehicle tools/nav/testdata/variant/vehicle.toml --nav tools/nav/testdata/variant/nav.toml out/sil
```

[`scripts/nav-crosscheck.sh`](../scripts/nav-crosscheck.sh) builds the Rust
tools and runs [`tools/nav/crosscheck.py`](../tools/nav/crosscheck.py) on every
`.hssens` under the given files or directories. `--vector` adds the reference
vector's sensor stream ([`tools/nav/vector_log.py`](../tools/nav/vector_log.py))
and the five cases of the management vector (section 12.9) as sensor logs of
three units each, `reference-vector-mm/*`, replayed with management on: each
case's `nav.toml` is the given one with `management.enabled = true` and the
case's overrides. On those the Python reference, Rust and every `--impl`
tool declared as writing management records (`--impl
NAME+management=COMMAND`, which then gets `--management PATH`, or a
`{management}` placeholder) must also write identical management records
(section 12.9; and, when the given configuration is the vector's, the
vector's). A tool that refuses management on as not implemented (exit 2
saying so) is reported as not ported, unless
`--require-management NAME` names it: then that, or no management records
from it, is a tool failure (exit 2). CI's nav-crosscheck cells declare
fsw's tool (`cpp+management=...`) and add `--require-management rust
--require-management cpp`, so that no implementation's records can go
unchecked;
`--conformance` adds the committed logs of the section 10.1 rules
([`tools/nav/conformance_logs.py`](../tools/nav/conformance_logs.py)), which
every implementation must refuse (`testdata/conformance/refuse`: a bad CRC, a
bool byte of 2, record lengths 0 and 1025, another APID) or read
(`testdata/conformance/read`: a truncated last record); `--impl NAME=COMMAND`
adds another replay tool. The committed logs of `tools/nav/testdata/synthetic`
([`tools/nav/synthetic_logs.py`](../tools/nav/synthetic_logs.py)) reach filter
paths that neither the flights nor the vector reach, such as the IMU-hold term
of the section 7.4 reset precondition; pass the directory as an input. Such a tool must use the exit codes above and write
an implementation code of its own: the cross-check requires 3 from the
reference, 2 from Rust and a different code from every other tool. It writes
`out/nav-crosscheck/summary.md`, `summary.json` and one comparison report per
log and pair. Exit code 0: every implementation read every input log and
refused every log it must refuse, and every pair agrees; 1: a pair differs
(filter or management records), some implementations refused a log that others read, or one read a log it
must refuse; 2: a tool failed (another exit code, no output, or a wrong or
shared implementation code), every implementation refused an input log, or a
usage error.

**Two configurations.** The cross-check compares the implementations with each
other, not with the truth, so it can replay a log with any valid
configuration, and one configuration cannot exercise everything: in
`config/vehicle.toml` both lever arms lie on the body z axis, so every
Jacobian term that multiplies their x or y component is exactly zero, and
several values are shared by more than one key (the three 3-degree-of-freedom
gates, for one), so a key read in place of another changes nothing. CI
therefore replays every log twice: with the repository's configuration, and
with [`tools/nav/testdata/variant`](../tools/nav/testdata/variant)'s
`vehicle.toml` and `nav.toml`, which put both lever arms off the z axis, give
every value the filter reads a value of its own and different from the
repository's (`test_replay_tools.py` checks both), start with a non-zero yaw,
and tighten the gates so that each one rejects updates in a nominal hover.
The replay tools warn that the logs were recorded with another
`vehicle.toml`; that is expected.

**What each tool accepts.** All three read `nav.toml` with the checks of
section 9.2, but they read `vehicle.toml` and `site.toml` differently:
`replay_ref.py` takes the keys of section 9.1 and checks nothing else,
`hs-nav-replay` uses hs-sim's and hs-site's readers, and `hs-fsw-nav-replay`
uses fsw's own loaders, so that it refuses (exit 2) exactly the files hs-fsw
would refuse to fly with. Those check keys the filter does not read: for
example `engine.gimbal_limit_rad = 65` or `aero.air_density_kgpm3 = inf`
stops the C++ tool and not the other two. A refusal is loud, never a silent
difference, and every configuration the cross-check uses is accepted by all
three.

CI's `nav cross-check` job runs both passes on the logs of the SIL jobs
(artifacts named `sensor-logs-<scenario>`) as a matrix of the two passes and
five log groups, each checked for its expected number of logs: `hover` (10),
`dispersed` (13: 10 of `hover_dispersed.toml` and 3 with a 30 s pad hold,
whose receiver and altimeter carry biases), `precision` (18), `faults` (25:
the 24 flights of fsw's sensor-fault campaign, as fsw received them, and the
synthetic log of `tools/nav/testdata/synthetic`) and `fdir` (28: the flights
of `sil-fdir`, as fsw received them, but S2, whose IMU A returns 1e300 and
takes all three filters, replaying unit A with management off, to NaN on the
same frame). The hover
cells also replay the reference vector, the first pass with `--vector
--conformance` and the second with `--vector`, and the first pass's hover
cell runs the cross-check's end-to-end tests (`CrosscheckEndToEndTest` in
[`tools/nav/test_replay_tools.py`](../tools/nav/test_replay_tools.py)) on the
built tools first.

## 11. Tests

### 11.1 Reference test vector

[`interface/nav/reference_vector.json`](../interface/nav/reference_vector.json)
is the conformance test for any implementation. It is generated by
[`tools/nav/make_reference_vector.py`](../tools/nav/make_reference_vector.py)
from a synthetic 10.5 s scenario and the Python reference filter, and checked by
`python3 -m unittest discover -s tools/nav` in CI. Its inputs are synthesized
from an analytic trajectory at 1 kHz with a fixed xorshift noise generator, so
they regenerate within 1e−12 on any platform; IMU, GNSS and altimeter
biases and noise are applied.

Events, by frame `n` (`met_us = n × T`); "fused" is `L` = 7 frames later:

| Frame | Input | Exercises |
|---|---|---|
| all | GNSS position bias (0.3, −0.2, 0.4) m in every fix, altimeter bias 0.015 m in every range | `b_p` estimated against the pad, `b_h` in flight (section 7.5) |
| 0, 20 | IMU invalid | `UNINITIALIZED` at 0, `ALIGNING` from 1; alignment restarts at 20 and completes at 120 (`NOMINAL`) |
| 120–200 | on the pad, unknown yaw 0.01 rad | ZUPTs accepted |
| 122–139 | rocking about the base center: body rate `0.005 sin(2π (t − 1.21 s) / 0.18 s)` rad/s about body (0.8, −0.6, 0) | the CoM moves at up to 15 mm/s while the base center rests; the ZUPTs (section 5.4) are accepted |
| 140 | one-frame 8 m/s² east IMU spike | the stationary run restarts; the velocity error it leaves makes the ZUPTs fused at 157–207 fail their gate |
| 130 | altimeter range 150 m | skipped (above `max_range_m`) |
| 200 | lift-off: constant acceleration and body rate | ZUPT ends (height and speed checks) |
| 230 | GNSS velocity +1 m/s | velocity rejected (fused at 237) |
| 250 | altimeter +5 m | rejected (fused at 257) |
| 280 | GNSS position +15 m east | position rejected (fused at 287) |
| 300 | altimeter time stamp 80 ms old | `altimeter_late` |
| 302 | altimeter with frame 301's time stamp | replaces frame 301's sample: `altimeter_late` |
| 300 (fix) | GNSS fix with 80 ms latency | `gnss_late` at 308 |
| 310 (fix) | GNSS time stamp 5 ms off the frame grid | `gnss_late` at 315 |
| 320 (fix) | the same fix delivered at 30 and 50 ms | the first is replaced: `gnss_late` at 325 |
| 330–490 | tilt manoeuvre beyond 30° (0.8 rad/s about body x, then back) | altimeter skipped while too tilted; a velocity rejection at its start (337) |
| 350–352 | altimeter dropouts | not new samples: skipped |
| 350–470 (fixes) | GNSS outage | `DEGRADED` at 441, `NOMINAL` again at 487 |
| 510, 511 | frames never sent (frame gap) | a 20 ms propagation; the fix measured at 510 has no epoch: `gnss_late` at 515 |
| after 515 | a copy of frame 514 | ignored (section 4.2) |
| 530–570 (fixes) | GNSS jump of (15, 0, 0) m | 5 position rejections (537–577) |
| 574–576 | IMU invalid (3 frames) | held epochs in the buffer at the 5th rejection: `INVALID` at 577 without a reset; the next fix resets (587), confirmed at 617 (`NOMINAL`) |
| 650–700 (fixes) | GNSS jump of (15, 0, 8) m, altimeter in range | 5 position rejections (657–697) and a reset to the jumped fix at 697 (`INVALID`); the altimeter rejects it in the same epoch, dropping the confirmation; the next (jumped) fix resets again (707) and is refused again; the first good fix resets at 717, confirmed at 747 (`NOMINAL`) |
| 770–829 | altimeter +8 m, receiver healthy | 20 consecutive rejections (777–796): `INVALID` at 796 without a reset; every reset (797–827) is refused by the altimeter; the reset at 837, after the fault, is confirmed at 867 |
| 870–881 | IMU invalid | held epochs; `INVALID` at 879 (hold count 10); the fix fused at 887 is used up without a reset (held epoch); reset at 897, confirmed at 927 |
| 950 on (fixes) | GNSS jump of (15, 0, 8) m to the end | 5 position rejections (957–997), then a reset at every fix (997, 1007, …), each refused by the altimeter: `INVALID` to the end |

Every `NavStatus` value, every counter and every skip path occurs; the final
counts are `[45, 16, 56, 2, 602, 134, 4, 2, 19, 51, 16]`. The unit tests check
that each of these paths is exercised.

```json
{
  "format": "hoverslam-nav-reference", "version": 1,
  "spec": "docs/nav.md", "generator": "tools/nav/make_reference_vector.py", "description": "…",
  "config_hashes": { "vehicle": "0x…", "site": "0x…", "nav": "0x…" },
  "tolerance": { "state_relative": 1e-9, "quaternion_absolute": 1e-9, "covariance_relative": 1e-9 },
  "params": { "g0_mps2": 9.80665, "lag_frames": 7, … },
  "frames": [ { "tick": 0, "met_us": 0, "imu_valid": false,
                "imu_specific_force_mps2": [x, y, z], "imu_angular_rate_radps": [x, y, z],
                "gnss_position_m": [...], "gnss_velocity_mps": [...], "gnss_valid": false,
                "gnss_fix_count": 0, "gnss_time_met_us": 0,
                "altimeter_range_m": r, "altimeter_valid": true,
                "altimeter_count": 1, "altimeter_time_met_us": 0 }, … ],
  "expected": [ { "tick": 0, "met_us": 0, "nav_status": 0, "fused_met_us": 0,
                  "state": [20 numbers], "counts": [11 numbers],
                  "covariance": [190 numbers] }, … ]
}
```

* `params` holds every value of section 9.1 under the names of
  `hs_nav_ref.Params`; an implementation's test MUST run with these values,
  not with the repository's configuration files (which may change later).
  `config_hashes` records the files they were taken from.
* `frames` hold the `SensorFrame` fields the filter reads, under their wire
  names, in arrival order (1049 frames: the gap and the stale copy included).
  Floats are written with Python's shortest round-trip repr, so they parse to
  the exact doubles the reference used.
* `expected` has one record per frame, each with the full covariance.
* An implementation passes if its output for every frame agrees with
  `expected` per section 8.3, using `tolerance`.

When the specification changes, regenerate the vector with the script and
commit it with the change; the unit tests fail if the committed vector no
longer matches the reference filter or the repository configuration.

### 11.2 Flight check

The reference vector proves that implementations agree; the flight check
shows that the filter they agree on is right on the real sensor stream. CI
flies two campaigns with `--record-sensors`:

* `sil-hover`: seeds 1–10 of the hover scenario, whose sensors have noise
  but no biases (the **nominal** campaign);
* `sil-dispersed`: seeds 1–10 of `hover_dispersed.toml`, whose dispersion
  draw gives the receiver a position bias (sigma 0.3, 0.3, 0.5 m) and the
  altimeter a range bias (sigma 0.02 m) besides the plant dispersions and
  turbulence, and seeds 1–3 of the same scenario flown with
  [`config/sequences/hover_hold30.toml`](../config/sequences/hover_hold30.toml),
  which holds 30 s on the pad before `LAUNCH` (the **dispersed** campaign, 13
  runs).

Then [`tools/nav/check_flight.py`](../tools/nav/check_flight.py) checks each
run: it reads the sensor log, runs the reference filter over it and compares
the output with the simulator truth (`sim/truth.csv`) at every frame from the
first `NOMINAL` record (the end of alignment) through touchdown to the end of
the run. Errors are truth minus estimate, in the error-state convention of
section 2. The filter knows only the nominal geometry, so its `p` and `v` are
those of the structure point where the CoM nominally is; truth.csv logs the
true CoM. When the run's dispersion draw moves the CoM by `c` (body frame,
`summary.json` `dispersions.com_offset_m`), the check first moves truth to
that point: `p − R c`, `v − R (ω × c)`. The largest position error and the
horizontal position error at touchdown are reported but not bounded. A run
fails if any bound is exceeded:

| Metric | Bound | Nominal, 10 seeds (worst) | Dispersed, 13 runs (worst) |
|---|---|---|---|
| mean NEES of position, velocity and attitude (9 states) | in [2, 18] | 2.6 – 5.3 | 3.6 – 8.2 |
| fraction of frames with NEES above the 99.9 % chi-square quantile (27.88) | ≤ 1 % | 0 | 0 |
| RMS position error | ≤ 0.25 m | 0.098 m | 0.123 m |
| RMS velocity error | ≤ 0.05 m/s | 0.014 m/s | 0.014 m/s |
| RMS tilt error (body x, y) | ≤ 2e−3 rad | 4.1e−4 rad | 6.2e−4 rad |
| largest yaw error | ≤ 0.15 rad (3 × `yaw_sigma_rad`, section 7.5) | 0.054 rad | 0.075 rad |
| frames not `NOMINAL` | 0 | 0 | 0 |
| late measurements (`gnss_late` + `altimeter_late`) | 0 | 0 | 0 |
| altimeter updates accepted / (accepted + rejected) | ≥ 0.95 | 0.998 | 0.998 |
| altimeter updates accepted | ≥ 100 | about 3 280 | about 3 280 |
| ZUPTs accepted | ≥ 10 | 318 | 289 |
| GNSS positions accepted / new fixes the filter could fuse (measured after initialization, fused before the log ends) | ≥ 0.95 | 0.997 | 0.995 |
| median `d²` of the accepted GNSS position updates (section 6.1) | in [1.5, 3.5] | 2.24 – 2.55 | 2.22 – 2.54 |

The counter bounds fail a filter that skips a sensor path, which the NEES and
RMS bounds cannot see on this profile.

**Pooled NEES.** A campaign also fails if its **pooled mean NEES**, the mean
of the per-run means, is outside its bounds: [3.0, 9.0] for the nominal
campaign (4.29 for seeds 1–10) and [3.5, 9.0] for the dispersed one
(5.46). Samples within a run are strongly correlated, so the per-run means
spread widely (the table above) and their lower bound, 2, is loose; the
pooled mean spreads much less and takes a tighter one. The pooled bounds
apply to campaigns of at least 10 runs. A consistent filter pools
near the dimension, 9; this one pools lower by design, because two of its
errors stay far below their sigmas in the simulator: the yaw, which starts
at exactly `alignment.initial_yaw_rad` (section 7.5), and the position, whose
sigma includes the pad prior (`alignment.position_sigma_m`) and the bias
sigmas while the simulator sets the vehicle exactly on the pad. On five
flights of each campaign the yaw adds 0.10 (nominal) and 0.29 (dispersed)
to the mean NEES instead of 1, and the position 0.35 and 1.26 instead of 3.
The upper bound is the dimension: above it the covariance is optimistic on
average, whatever the tuning. The lower bounds sit 16 % and 18 % below the
lowest campaigns that 30 seeds give: 20 000 campaigns drawn from them pool
to 3.57–4.79 (nominal, 10 runs) and 4.28–5.75 (dispersed, 10 + 3 runs)
between their 0.1 % and 99.9 % quantiles.

**What the lower bounds catch.** Since the campaigns pool at about half the
dimension, little room is left below them, and the lower bounds have little
power. The 23 CI flights replayed with pessimistic tunings, and with a
random-constant altimeter bias for section 3.4:

| Tuning | Nominal pooled (≥ 3.0) | Dispersed pooled (≥ 3.5) | Bounds that fail |
|---|---|---|---|
| the repository's | 4.29 | 5.46 | none |
| `process.gnss_bias_random_walk_m_rts` × 4 | 4.32 | 5.43 | none |
| `alignment.gnss_bias_sigma_m` × 3 | 4.29 | 5.23 | none |
| `alignment.position_sigma_m` × 3 | 4.17 | 6.25 | RMS position, 5 dispersed runs |
| the three together | 4.09 | 5.09 | none |
| `sensors.imu.accel_noise_density_mps2_rthz` × 3 | 3.20 | 4.18 | mean NEES, 1 nominal run |
| `sensors.imu.gyro_noise_density_radps_rthz` × 3 | 2.75 | 3.72 | nominal pooled; mean NEES, 3 nominal runs |
| `process.altimeter_bias_random_walk_m_rts` = 0 | 4.52 | 5.84 | none |

Only a gross inflation of the IMU noise fails a NEES lower bound. No CI
bound catches a pessimistic position or bias covariance: the position error
already stays far below its sigma, so a larger sigma hardly moves the NEES.
The pad prior × 3 fails the RMS position bound because it also moves the
estimate: the pad prior is what separates the position from the receiver
bias on the pad (section 7.5), and a looser one lets part of the bias into
the position. With the bias prior widened as well, the split is back where
it was and every bound passes. This is acceptable. A pessimistic
covariance is the safe direction: the filter does not grow confident in a
wrong estimate or reject good measurements, it only gates a fault somewhat
later. And these tunings change the result little: with all three together
the largest RMS position error is 0.135 m (nominal) and 0.160 m (dispersed),
against 0.098 and 0.123 m.

**Innovation bound.** The median `d²` of the accepted GNSS position updates
of a run is 2.37 (the median of chi-square with 3 degrees of freedom) when
the GNSS sigma of vehicle.toml is right; on 30 seeds each of the nominal
hover, `hover_dispersed.toml`, its pad hold and `precision_landing.toml` it is
2.05 to 2.71. On the same 120 flights, with the sigma doubled the median
falls to 0.52–0.68 and with it halved it rises to 6.1–7.7: both fail every
run. Nothing else catches the doubled sigma: the NEES does not move (pooled
4.17 against 4.19 on the nominal hover), because the position sigma is the
pad prior's and the biases', not the receiver's. The halved one also fails
the GNSS acceptance ratio on every run, as the gate rejects fixes. The
median, not the mean, so that the rare large `d²` of a turbulent second does
not move it.

**What the bounds catch.** The filter without the bias states (15 error
states, the one this section first checked) fails every biased flight, 30
seeds each of `hover_dispersed.toml`, its pad hold and
`precision_landing.toml`, on the mean NEES and the 99.9 % fraction, and about
60 % of them on the RMS position; its dispersed campaigns pool to 118–260
against 9. Its innovations look normal (the median `d²` is outside its bound
on 2 of those 90 flights): it takes the bias into its position instead of
seeing it in the innovations. On the nominal campaign nothing catches it,
since those flights have no biases (pooled 6.9–7.2, inside the bounds): the
dispersed campaign is the one that needs the bias states. The pad hold is
there for the long-hold failure. On the pad the altimeter is below its range,
and in 30 s the 15-state filter pulled its height toward the receiver's
biased height and grew confident in it; after lift-off the altimeter
rejected that height 20 times in a row and the filter went `INVALID`
(section 7.4) 1.6–1.9 s after `LAUNCH` on 13 of 30 seeds. The 19-state
filter passes all 30.

**Drift test.** `check_flight.py --drift-test RUN` replays a run with an
east ramp of 0.02 m/s added to every GNSS position fix (by its measurement
time) and requires the check to pass with the repository's nav.toml and to
fail with `process.gnss_bias_random_walk_m_rts = 0`, a random-constant bias.
`sil-dispersed` runs it on seed 1 of the pad hold, so a change that loses
the drift tolerance of section 3.4 fails CI. Under that drift all 30
seeds of the pad hold pass with the repository's value and fail with 0. On
seed 1 the first gives no frame above the 99.9 % quantile and an RMS
position error of 0.15 m, the second 28 % of the frames and 0.32 m. The
test does not cover the altimeter walk, which a drift test on one seed
cannot guard reliably (section 3.4).

**Which flights the check can pass.** Every bound holds on 30 seeds each of
the nominal hover, `hover_dispersed.toml` and its 30 s pad hold, flown by
hs-fsw as in CI, and of `precision_landing.toml`, flown by hs-sim's own
controller (`--standalone`): pooled NEES 4.19, 5.17, 4.44 and 5.34, no run
failing. They also hold on 30 seeds of `precision_landing.toml` flown by
hs-fsw's `LAND_AT` (pooled NEES 5.46). Before the bias
states every biased flight failed (pooled NEES 217, 206 and 229), and the
ZUPT at the CoM point failed 10 more runs (9 of the 90 flights replayed
without their biases, 1 of the 30 nominal ones) on frames after touchdown,
while the vehicle rocks on its legs; the base-center ZUPT of section 5.4
removed those.

The CoM offset itself is handled: the IMU, like every sensor, stays at its
structural mount in the simulator (docs/sim/models.md), so after the shift
above the filter and truth refer to the same point.

The NEES upper bounds test that the covariance of the 9 navigation states is
not optimistic; the lower bounds catch only a gross pessimism (the table
above). The flight check does not test the Jacobians: on a hover, the terms
of `F` and `H` that lever-arm rotation, tilt and the bias couplings excite
are below the noise. The cross-check (section 10.3) covers them instead, by comparing the
implementations: the reference vector excites tilt and the bias couplings,
and the second pass, with the variant configuration, the terms that multiply
the x and y components of the lever arms, which `config/vehicle.toml` sets to
zero in the flights and in the vector alike. The reports (`nav_check.json`
with the pooled value, and `nav_drift.json`) are uploaded with the SIL
artifacts.

## 12. Measurement management

Since protocol 4 the `SensorFrame` carries three units, A, B and C, of the
IMU, the GNSS receiver and the laser altimeter (icd.md section 4, the
redundancy design in [fdir.md](fdir.md) section 3). Measurement management
checks each unit's samples, compares the units, isolates a failed one and
fuses the rest into the single-unit frame that sections 3 to 7 consume,
referred to **unit A's** mount, antenna and altimeter. The filter itself is
unchanged: management is a front end, and the filter's `b_a`, `b_g`, `b_p`
and `b_h` are the biases of the fused measurement.

`nav.toml` `management.enabled` selects it:

* **false** (the repository's setting): the filter reads unit A only, the
  units' fields at index 0 (section 11.1 names them), and nothing below
  applies. This is the stage-2 filter bit for bit; fsw, hs-nav and the Python
  reference all run it, and the cross-check of section 10.3 compares them.
  Two regression guards keep it so: the cross-check of
  `reference_vector.json` (section 11.1) and `test_mm_ref.py`'s
  management-off identity, which feeds the same frames through the managed
  filter and requires the stage-2 records bit for bit. The ports of this
  section (fdir.md section 9) run the management-off vector too.
* **true**: everything below. The Python reference
  ([`tools/nav/mm_ref.py`](../tools/nav/mm_ref.py), normative where this text
  is ambiguous), hs-nav ([`crates/hs-nav/src/management.rs`](../crates/hs-nav/src/management.rs),
  `ManagedNavFilter`, run by hs-nav-replay) and fsw
  ([`fsw/src/nav/management.cpp`](../fsw/src/nav/management.cpp),
  `ManagedFilter`, run by hs-fsw-nav-replay) implement it. Each replays every
  case of `reference_vector_mm.json` with every management record identical
  and bit-identical filter records (FDIR-2), and the cross-check of section
  10.3 requires the three to write the same management records.
  In fsw the flight computer's own checks (`IMU_INVALID`, `GNSS_LOST`,
  `ALTIMETER_INVALID`, the tip-over evidence) read the fused frame too, so a
  fault that management isolates raises none of them (fdir.md section 4.1).

Vectors in the frame are unit-major: unit `u` (A = 0), axis `i` at index
`3u + i`. Units are always visited in the order A, B, C, and the pairs in the
order (A, B), (A, C), (B, C). Every sum below starts from 0.0 and adds its
terms in the order written (oldest window entry first); a square is `e·e`,
never a power function. Section 12.12 lists every carried value with its
initial value.

### 12.1 Per-frame order

For each frame that section 4.2 does not ignore:

1. IMUs (12.3), then receivers (12.5), then altimeters (12.6). Each kind
   records its set of live (not isolated) units before step 1.
2. For each kind whose live set changed in step 1, and for GNSS also when the
   relative calibration completed in this frame, the bias inflation of 12.7,
   once, on the fused-epoch covariance.
3. The filter step (section 4.2) on the fused frame.
4. The monitors (12.8).

The **estimate** used by step 1 (lever arms, the tilt skip) is the record
of the previous frame (section 4.5): its `p`, `q`. Before the filter is
initialized there is none: the lever-arm rotation is then `R(q_yaw)` with
`q_yaw = [cos(ψ0/2), 0, 0, sin(ψ0/2)]`, ψ0 = `alignment.initial_yaw_rad` (the
vehicle stands upright on the pad). The tie-break (12.11) uses the filter's
state at the epoch's measurement time instead.

A frame that section 4.2 ignores leaves all management state unchanged; its
management record repeats the previous one with no events, the fused frame
included: the fused frame is the previous fused frame with this frame's
`tick` and `met_us`, and it is what the filter is given (and ignores).

A live unit is **usable** while it took part in at least one of its kind's
last `W` epochs (`W` the kind's window; its `absent_run < W`, 12.4). The
**set status** of a kind (`SensorHealth.set_status`) is TRIPLEX, DUPLEX,
SIMPLEX or NONE by the number of usable units, so that a unit that is live
but never takes part (a receiver whose fixes always arrive late, 12.10)
does not count as redundancy; DUPLEX_DISAGREE while two live units
miscompared at the latest epoch and neither was isolated.

### 12.2 Validity of one sample

A unit's sample is **new** if its `*_valid` is true and its count differs
from the count in the previous processed frame (any difference: counts
wrap). A frame without a new sample of a unit is not a sample of it; whether
the unit takes part in its kind's epoch is decided by the epoch (12.4,
12.10), never here. An isolated unit is never classified again: isolation
lasts for the flight.

A new sample of a live unit is **implausible** if a component is not finite,
or is beyond its plausible range, or (receivers and altimeters) it is out
of sequence:

* **Range.** One rule for every range check: a finite component is
  implausible only beyond the part's range by more than
  `K = 6` × (its noise sigma + its bias sigma), from vehicle.toml:

  | Check | Limit |
  |---|---|
  | IMU, `|f_i|` | `accel_range_mps2 + K (accel_noise_density_mps2_rthz · √100 + accel_bias_instability_mps2)` |
  | IMU, `|ω_i|` | `gyro_range_radps + K (gyro_noise_density_radps_rthz · √100 + gyro_bias_instability_radps)` |
  | GNSS, `|p_i|` | `position_range_m + K (position_sigma_m[i] + position_bias_sigma_m[i])` |
  | GNSS, `|v_i|` | `velocity_range_mps + K velocity_sigma_mps` |
  | Altimeter, `r` | `−m ≤ r ≤ max_range_m + m`, `m = K (sigma_m + bias_sigma_m)` |

  (√100: the per-sample noise at the 100 Hz frame rate.) The reason: a
  healthy unit at the edge of its range, its noise and bias added, must
  never count towards isolation (a 6-sigma excursion of one sample is
  about 2e−9, and isolation needs `implausible_isolate_*` in a row), while
  a gross value (a stuck word, 1e300) still does. With the repository's
  values the altimeter accepts −0.24 m to 100.24 m.
* **Sequence** (receivers, altimeters): the sample's measurement time `t`
  is after the frame's `met_us`, or not after the unit's last plausible
  sample's time. A unit's first plausible sample has no predecessor: any
  `t ≤ met_us` is in sequence, `t = 0` included.

An implausible sample increments the unit's `implausible_run` and sets its
health IMPLAUSIBLE (until its next plausible sample); at
`implausible_isolate_*` consecutive implausible samples the unit is
**isolated** with reason IMPLAUSIBLE. A plausible sample resets
`implausible_run` to 0 and sets health OK; receivers and altimeters then
offer it to their epoch (12.10), the IMUs use it in this frame's epoch.

Isolating a unit sets its health ISOLATED, its statistic and `odd_run` to 0,
clears the windows of the pairs it belongs to and the tie-break state of its
kind (12.11), and raises `SENSOR_ISOLATED` with value `reason × 100 + kind ×
10 + unit` (kind 1 IMU, 2 GNSS, 3 altimeter).

Neither the filter nor fsw's backup estimator ever sees an implausible or
isolated unit's sample: only the fused frame reaches them.

### 12.3 IMUs

Each processed frame is an IMU epoch. Let `ω̂ₙ₋₁` and `ω̂ₙ₋₂` be the carried
fused angular rates (12.12) and `T` = 0.01 s the frame period (section 1).
For each unit with a new plausible sample, with `M_u =
R(Exp(misalignment_rad[u]))` and `d_u = mount_body_m[A] − mount_body_m[u]`:

```
f_b = M_u f_u              ω_b = M_u ω_u
α̂   = (ω̂ₙ₋₁ − ω̂ₙ₋₂) / T     (per component)
x_u = [ f_b + α̂ × d_u + ω̂ₙ₋₁ × (ω̂ₙ₋₁ × d_u) ,  ω_b ]      (6 components)
```

`x_u` is unit `u`'s sample as unit A would have measured it; the gyro needs
no lever-arm term. Then 12.4 with these units as `S`, the thresholds
`accel_threshold_mps2` (×3) and `gyro_threshold_radps` (×3), window
`window_frames`, persistence `isolate_frames` and no tie-break: the IMUs
have no independent reference, so two disagreeing units are averaged and
`IMU_DISAGREE` is fsw's (fdir.md section 3.4). The fused `x` gives the
frame's `imu_specific_force_mps2` and `imu_angular_rate_radps`, `imu_valid`
= true; with no unit taking part `imu_valid` = false (section 3.1 holds the
last sample).

**The ω̂ shift** runs at every processed frame, after the fusion, whether or
not a sample was fused: `ω̂ₙ₋₂ ← ω̂ₙ₋₁`; then `ω̂ₙ₋₁ ←` the fused rate if
there is one, else `ω̂ₙ₋₁` keeps its value. After a frame without a fused
sample `α̂` is therefore 0 for one frame.

### 12.4 Comparison, isolation and fusion

One epoch of a kind, with the live units `L`, the participating units `S ⊆
L` (those whose plausible sample is at the epoch's time) and their vectors
`x_u` of `m` components with thresholds `θ_k` and window `W`:

1. **Participation.** For each `u` in `L`: in `S`, `absent_run_u ← 0`;
   otherwise its health becomes NO_SAMPLE (unless it is IMPLAUSIBLE),
   `excluded_u` increments and `absent_run_u ← min(absent_run_u + 1, W)`.
2. For each pair `(a, b)` with both in `S`: append `x_a − x_b` to the pair's
   window; drop the oldest beyond `W` entries. A pair not both in `S` keeps
   its window unchanged.
3. For each pair with both in `S` and a full window (`W` entries): the mean
   `μ_k = (Σ entries, oldest first) / W` per component; the pair
   **miscompares** if any `|μ_k| > θ_k` (strictly: `|μ_k| = θ_k` does not);
   its statistic is `max_k |μ_k| / θ_k`. Other pairs: no miscompare,
   statistic 0. Each live unit's statistic is the largest of its two pairs'.
4. **Three live.** If `|S|` = 3: unit `u` is the **odd one out** if both
   pairs containing it miscompare and the third does not; its `odd_run`
   increments (health SUSPECT), each other unit's resets to 0; then each
   unit, in order, with `odd_run ≥ isolate_*` is isolated with reason
   CROSS_COMPARE. If all three pairs miscompare nobody is singled out: there
   is no majority, and the median (step 6) bounds the error. If `|S|` < 3
   with three live, every `odd_run` **holds**: a unit missing from one epoch
   neither clears nor advances a pending isolation. With fewer than three
   live, every `odd_run` is 0.
5. **Two live.** With exactly two live units, both in `S`, receivers and
   altimeters run the tie-break (12.11) at every epoch: it names the unit to
   isolate (reason TIE_BREAK) or declines. If their pair miscompares and
   nobody was isolated the kind is DUPLEX_DISAGREE. IMUs have no tie-break:
   a miscompare makes them DUPLEX_DISAGREE. With other than two live units
   the tie-break state is cleared.
6. **Fusion** of the participants still live, per component: three, the
   median `max(min(a, b), min(max(a, b), c))`; two, `(a + b) / 2`; one,
   itself; none, no fused sample. Receivers and altimeters fuse nothing
   this epoch when DUPLEX_DISAGREE (neither is trusted) or when two of three
   live units take part and their pair miscompares (no majority this
   epoch); the IMUs fuse the mean of two disagreeing units.

Two units can isolate one of themselves only through the tie-break; one unit
is trusted alone (fdir.md section 3.6 argues why).

### 12.5 Receivers

Receivers deliver at their own rate and latency: their epochs are assembled
by measurement time (12.10) with the timeout `fusion.max_gnss_latency_s`.
For an epoch at `τ` with its fixes, the estimate's `R` (12.1), the fused rate
`ω̂` of this frame (the carried `ω̂ₙ₋₁` if none), `d_u = antenna_body_m[A] −
antenna_body_m[u]` and the calibration `c_u`:

```
x_u = [ p_u + R d_u − c_u ,  v_u + R (ω̂ × d_u) ]     (6 components)
```

**Calibration.** The receivers' biases differ by up to about 1 m; the
comparison removes their relative part. Until it completes, `c_u = 0`. In
each epoch with all three receivers in `S`, the filter initialized and its
stationary test holding (section 5.4: `still_run ≥ window_frames`; both
read as the previous frame's filter step left them), add `x_u[0..3] −
median(x[0..3])` to a per-unit sum. After `calibration_fixes` such epochs
`c_u` = sum / count and the calibration is complete: the event
`GNSS_CALIBRATED` (value the largest `|c_u,i|`) comes first, then any
receiver with `|c_u,i| > calibration_limit_m[i]` is isolated with reason
CALIBRATION (one `SENSOR_ISOLATED` each, in unit order) and dropped from this
epoch's participants, and the others' `x_u` are recomputed with `c_u`.
Calibration happens once per flight; it is part of the epoch, before step 1
of 12.4.

Then 12.4 with thresholds `position_threshold_m` and
`velocity_threshold_mps` (×3), window `window_fixes`, persistence
`isolate_fixes`, and the tie-break of 12.11 on the position with
`h_gnss_position` (section 5.1), `R = diag(gnss.position_sigma_m²)` and the
gate `gating.gnss_position_chi2`.

The fused vector is the frame's fix: `gnss_position_m`, `gnss_velocity_mps`,
`gnss_time_met_us = τ`, `gnss_valid` = true, and `gnss_fix_count` = a
management counter incremented per fused epoch, modulo 2³² (so section 4.3
attaches it once). A frame without a fused epoch repeats the previous fused
fix with an unchanged count.

### 12.6 Altimeters

As 12.5, with the timeout 0: the altimeters are sampled with the frame
(their measurement time is the frame's), so an epoch runs in the frame its
samples arrive and a sample older than the last epoch is late. When an
epoch is due, with the estimate's `R`, `c = R₃₃` (the element in row 3,
column 3, counting from 1) and `z_u = (row 3 of R) · mount_body_m[u]`: if
**not** `c ≥ cos(altimeter.max_tilt_rad)` the epoch is consumed and skipped
(no comparison, no participation change, no fused sample: the filter
ignores the altimeter at that tilt, section 5.3, which uses the same `≥`);
otherwise

```
x_u = r_u + (z_A − z_u) / c       (1 component: the range unit A would read)
```

Then 12.4 with `threshold_m`, `window_samples` and `isolate_samples`, and
the tie-break of 12.11 with `h_altimeter` (section 5.3), `R =
altimeter.sigma_m²` and the gate `gating.altimeter_chi2`. The fused range is
the frame's `altimeter_range_m`, with its time `τ`, `altimeter_valid` = true
and a management count as 12.5.

### 12.7 Bias states when the set changes

The fused measurement's bias changes when its set of units does: the median
of three and the mean of the two survivors carry different unit biases. The
filter's bias states are kept, and their variance widened, on the
fused-epoch covariance `P` (section 4.4) before the frame's filter step:

| Kind | Added to the diagonal |
|---|---|
| IMU | `accel_bias_instability_mps2² + (set_change_misalignment_rad · g0)²` on each `b_a`, `gyro_bias_instability_radps²` on each `b_g` |
| GNSS | `gnss_management.set_change_sigma_m[i]²` on `b_p,i` |
| Altimeter | `altimeter_management.set_change_sigma_m²` on `b_h` |

The IMU's second term is the residual misalignment between two units after
the mount correction (`imu_management.set_change_misalignment_rad`, 2 mrad):
it tilts the fused specific force by up to that angle, `g0` times it in the
hover (0.02 m/s²), which the accelerometer bias absorbs. The sim PR's
sil-fdir acceptance adds a NEES check over the 2 s after an IMU isolation
(fdir.md section 7.1) to confirm the widening covers the step.

Nothing is reset: a set change is a step in the measured bias of at most a
few sigma of the parts' bias spread, which the widened variance absorbs in a
few updates. The epochs already in the buffer are fused with the widened `P`.
Before initialization there is nothing to widen.

### 12.8 Monitors

After the filter step, as `SensorHealth.monitor_flags` (warnings: they
change no estimate):

| Bit | Set while |
|---|---|
| 0 | some `|b_p,i| > gnss_bias_limit_sigmas × alignment.gnss_bias_sigma_m[i]` |
| 1 | `|b_h| > altimeter_bias_limit_sigmas × alignment.altimeter_bias_sigma_m` |
| 2 | the mean `d²` of the latest `nis_window` gated GNSS position updates (accepted or not) exceeds `gnss_nis_limit` |
| 3 | the same for the altimeter updates and `altimeter_nis_limit` |

The means are a loop over the window from 0.0, oldest first, then divided by
`nis_window` (no library sum). `NAV_MONITOR_CHANGE` reports each change of
the flags. fdir.md section 3.7 explains why the `b_p` monitor stays a
warning, and what it does and does not catch.

### 12.9 Reference vector and replay

[`interface/nav/reference_vector_mm.json`](../interface/nav/reference_vector_mm.json),
generated by
[`tools/nav/make_reference_vector_mm.py`](../tools/nav/make_reference_vector_mm.py),
is the conformance test of this section: five synthetic cases with three
units of each kind, run through `mm_ref.ManagedNavFilter` with the
repository's configuration and `management.enabled = true` (one case lowers
the receivers' position thresholds, and stores its parameters). Together
they take every branch: an ignored frame; an IMU unit without a sample; a
frame with no IMU sample (the ω̂ shift); out-of-sequence and implausible
fixes, a first fix in the future; IMPLAUSIBLE isolations of an IMU and an
altimeter; units missing from an epoch (`S ⊂ L`); a receiver whose fixes
arrive 10 ms late (the epoch waits) and then 100 ms late (late: live but not
usable, the set SIMPLEX); a CALIBRATION isolation; IMU steps at 0.9 θ (no
miscompare) and 1.5 θ (isolated) and 1.1 θ in the gyro (two disagreeing
IMUs, their mean); an altimeter pair whose window mean equals the threshold
exactly (no miscompare); cross-comparison isolations of each kind;
tie-break isolations of a receiver and an altimeter; declined tie-breaks
(the far unit within the gate, then the near unit not near enough); the
tilt skip; SIMPLEX and NONE; and `NAV_MONITOR_CHANGE`. The fifth case,
`duplex`, adds: an IMU implausible, plausible and implausible again (the
implausible run resets); a common ±1.7 m jitter on every receiver that
raises the GNSS NIS flag (bit 2); a receiver out for 1 s while another steps
5 m, so that two of three live receivers take part and miscompare and
nothing is fused (12.4 step 6) until the third returns and the stepped one
is isolated by cross-comparison; then, with two receivers left, one offset 0.9 m east and
0.84 m north with a ±3 m spike pattern of zero window mean (a single fix is
far from the filter, the window mean is not) and the other stepped 5.5 m:
the tie-break isolates the stepped one with the near unit's `d̄²` at 3.99
against the limit 4.07, which `S = R` would exceed.

It stores each case's frames (every wire field), its parameters, the
**management record of every frame** (`SensorHealth`'s fields, the events
and the fused frame given to the filter), and the filter's record every 25th
frame and at every event. A port agrees if every management record is
identical and the filter records agree as section 8.3 says. Every threshold
decision of the vector is at least 1e−6 (relative) from its limit, which the
generator checks, except the altimeter pair at exactly `threshold_m`, whose
operands and arithmetic are exact (the values are 3.0 and 3.25, the
attitude the pad's) so that every port reaches the same side.

[`tools/nav/test_mm_ref.py`](../tools/nav/test_mm_ref.py) checks the vector is
current and replays it, unit-tests the epochs, the tie-break and the ranges,
and checks that with management off the managed filter is the stage-2 filter
bit for bit on `reference_vector.json`. The mutants of the part-1 review
(a newest-first window sum, `>` as `≥` in the miscompare, either threshold
×1.2, the ω̂ shift only when fused, the tie-break without its near
condition, a first fix accepted unchecked, no `excluded` count for a missing
sample, no tilt skip, the altimeter NIS limit ×2, the statistic kept on
isolation, one of two disagreeing IMUs fused; then the tie-break on a single
fix instead of the window mean, `S = R`, `tie_break_separation` ×0.5, no
withholding on a 2-of-3 miscompare, the GNSS NIS limit ×2, an implausible
run that never resets) each fail the vector replay.

hs-nav replays the vector in
[`crates/hs-nav/tests/reference_vector_mm.rs`](../crates/hs-nav/tests/reference_vector_mm.rs):
every management record and event identical, the filter records with a
largest normalized difference of 0; and the management-off vector bit for
bit through `ManagedNavFilter` (with unit A's fields at index 0 and garbage
in units B and C). Its unit tests (`crates/hs-nav/src/management/tests.rs`)
take each branch of this section one by one, and re-create the review's
mutants in Rust (`cfg(test)` hooks, compiled out of every other build): each
of the second list above, and the newest-first window sum, `≥` in the
miscompare, the ω̂ shift only when fused, no tilt skip, the statistic kept
and no `excluded` count of the first, fails the vector replay. The unit
tests also pin what the vector cannot, since its decisions stay 1e−6 from
their limits: each limit's own side (`within`, both altimeter range ends,
the bias monitors, the tie-break gate and near limit); the stated order of
`squared_norm` and of the IMU widening, with operands that round
differently in another order; the filter at `τ` (a buffered frame at `τ`,
this frame's sample against the held one, `τ` before the fused epoch); the
calibration gate on the frame the still run reaches the window; a count
first seen invalid; the tie-break persistence restarting on an epoch
without a miscompare; and an ignored frame after an event frame.

`replay_ref.py`, `hs-nav-replay` and `hs-fsw-nav-replay` apply management
when the nav.toml asks for it, list the management events in their `--stats`, and with
`--management PATH` write every frame's management record as one JSON line
(an empty file with management off); the nav output stays format 2 (the
filter's records).

**The management record** is one JSON object per frame, ignored frames
included, with these keys in this order (kinds in the order IMU, GNSS,
altimeter; units A, B, C):

| Key | Value |
|---|---|
| `set_status` | 3 integers, `SensorSetStatus` |
| `health` | 3 × 3 integers, `SensorHealth` |
| `isolation` | 3 × 3 integers, `IsolationReason` |
| `statistic` | 3 × 3 floats |
| `excluded` | 3 × 3 integers |
| `gnss_calibrated` | boolean |
| `gnss_calibration_m` | 3 × 3 floats, per receiver E N U |
| `monitor_flags` | integer |
| `events` | this frame's events, each `[name, value]`: `["SENSOR_ISOLATED", integer]`, `["GNSS_CALIBRATED", float]`, `["NAV_MONITOR_CHANGE", float]` (the flags as a float) |
| `fused` | the fused frame given to the filter, without `tick` and `met_us`: `imu_specific_force_mps2` (3 floats), `imu_angular_rate_radps` (3 floats), `imu_valid` (boolean), `gnss_position_m`, `gnss_velocity_mps` (3 floats each), `gnss_valid` (boolean), `gnss_fix_count`, `gnss_time_met_us` (integers), `altimeter_range_m` (float), `altimeter_valid` (boolean), `altimeter_count`, `altimeter_time_met_us` (integers) |

A non-finite float is the string `"nan"`, `"inf"` or `"-inf"`. **Records
are compared as parsed JSON values**: an integer equals only the same
integer (a counter written as a float differs), a float only a float of the
same value and the same sign of zero, a string, boolean or list only its
equal; key order, whitespace and number spelling are not significant. The
three replay tools nevertheless write the same bytes, `json.dumps` of
`MgmtRecord.to_json` (separators `", "` and `": "`, floats as Python's
`repr`), and the cross-check reports whether they do.

The cross-check's `--vector` (section 10.3) replays the vector's five cases
as sensor logs with management on and requires the management records of
every implementation that writes them identical, to each other and, with
the repository's configuration, to the vector's. The alternative, a **recorded selection** (fsw logs which
units it fused and the replay tools replay that choice), would keep the
replay tools simple but leave the selection logic itself without a
cross-check; this specification takes the full route so that the Python,
Rust and C++ management agree bit for bit like the filter does.

### 12.10 Epochs by measurement time

Receivers and altimeters sample on their own clocks and deliver with
latencies that differ between units; an epoch compares samples **measured
at the same time** `τ`, whatever frame they arrived in. Per kind, with the
timeout `D` (receivers `us(fusion.max_gnss_latency_s)`, altimeters 0), each
live unit holds at most one **pending** sample, and the kind remembers the
time `τ_last` of its last epoch (none at first):

1. **Offer.** A new plausible sample of unit `u` measured at `t` (12.2):
   its `t` becomes the unit's last plausible time. If `τ_last` exists and
   `t ≤ τ_last`, the sample is **late**: its epoch ran without it; the
   unit's health is NO_SAMPLE and nothing else changes (its absence was
   counted by that epoch). Otherwise it becomes the unit's pending sample,
   replacing an older one if any (the older one never takes part; its
   absence is counted by its epoch).
2. **Due.** Pending samples of units no longer live are dropped. With
   `τ` the oldest pending time among live units: the epoch at `τ` is due if
   every usable unit (12.1) has a pending sample, or if `met_us − τ ≥ D`.
   Otherwise nothing happens this frame.
3. **Take.** The participants `S` are the live units whose pending sample
   is at `τ`; those samples are consumed, later ones stay pending, and
   `τ_last ← τ`. The epoch runs (12.5 or 12.6, then 12.4).

At most one epoch per kind per frame. A unit that is live but whose samples
arrive later than `D` after their measurement time is late at every epoch:
it never takes part, its `absent_run` reaches `W` and it stops being usable,
so the set status no longer counts it, and nobody waits for it. With the
repository's values a receiver 10 ms later than the others still takes part
(the epoch waits up to 60 ms); one 100 ms later does not.

### 12.11 Tie-break

Two live units that miscompare cannot outvote each other; the filter, which
fuses neither of them alone, is the third opinion. At every epoch of a
receiver or altimeter kind with exactly two live units, both participating:

1. **The filter at `τ`.** `(x, P)` is the fused epoch's state and covariance
   (section 4.4) propagated (section 3) through the buffered frames at or
   before `τ`, in order; then, if the time `t` reached so far (the last of
   those frames, or the fused epoch if there is none) is before `τ`, one
   more propagation from `t` to `τ` with this frame's fused IMU sample (the
   held one, section 3.1, if none). That covers both a `τ` after the newest
   buffered frame and a `τ` between two frames. (The filter of this stage
   attaches GNSS only at frame times, section 4.3, so the vector's fixes are
   on the frame grid; a port must still implement the second case.)
   If the filter is not initialized, or `τ` is before the fused epoch, the
   tie-break **declines** and its state is cleared.
2. **Residuals.** With `h(x)` and `H` of the kind's measurement model (12.5,
   12.6), `S` as in section 6.2 (`U = P Hᵀ`, `S = H U`, then `S_ii ← S_ii +
   r_i` with `R = diag(r)`) and its Cholesky factor `L` (section 8.2; a
   failed factorization declines as in step 1), each unit's residual
   `r_u = x_u − h(x)` (position components for receivers) is appended to
   its residual window, the oldest dropped beyond `W` entries.
3. **Verdict.** If the pair does not miscompare at this epoch, or the
   residual windows are not yet full, there is none (the persistence run
   resets). Otherwise, per unit, the window mean `r̄_u` (per component, sum
   from 0.0 oldest first, divided by `W`) and `d̄²_u = |L⁻¹ r̄_u|²` (forward
   substitution, then `e·e` summed). With `near` the unit with the smaller
   `d̄²` (unit order on a tie) and `far` the other: the verdict is `far` if
   `d̄²_far > gate` **and** `d̄²_near ≤ tie_break_separation × gate`;
   otherwise there is none.
4. **Persistence.** The run counts consecutive epochs with the same verdict
   (a different verdict restarts it at 1, none resets it to 0). At
   `isolate_*` the far unit is isolated with reason TIE_BREAK.

Without a verdict a miscomparing pair is DUPLEX_DISAGREE and fuses nothing
(12.4): the safe side, which ends in the stage-2 outage response if it
lasts.

**Decision time.** The miscompare and the verdict both read window means,
so a step offset is wholly in the far unit's window mean at most `W − 1`
epochs after the pair first miscompares, and the run reaches `isolate_*`
`isolate_* − 1` epochs after that: the tie-break decides a step within
`W + isolate_* − 2` epochs of the first DUPLEX_DISAGREE epoch. FDIR waits
one epoch more, for the epochs' timing against the frames (12.10), before it
raises `GNSS_DISAGREE` or `ALTIMETER_DISAGREE` (fdir.md FDIR-7): (`W` +
`isolate_*` − 1) epochs, 0.7 s for the receivers (5 + 3 − 1 fixes at 10 Hz,
under the 0.9 s of `GNSS_LOST` on the fused frame) and 0.14 s for the
altimeters (10 + 5 − 1 samples at 100 Hz). A pair the tie-break settles in
that time is an isolation and no fault. In the fsw tests a 6 m step and a
0.5 m/s ramp on receiver B are both decided 0.2 s after the first
DUPLEX_DISAGREE epoch: the far unit's residual mean passes the gate at once,
and only the run remains. The full `S` makes a unit's distance honest when the filter itself is
uncertain; the window mean keeps one noisy fix from deciding; the
separation demands that one unit agree clearly with the filter, so that a
filter that has followed the mean of the two (a slow drift it absorbed)
declines instead of picking a side.

**Study** ([`tools/nav/study_tie_break.py`](../tools/nav/study_tie_break.py)):
the part-1 review's slow second fault — receiver C isolated by a 15 m jump
at 7 s, then receiver B ramping east at 0.1 m/s from 9 s, the specification's
fix noise N(0, [0.5, 0.5, 1.0]) m, a 60 s hover flight — isolated receiver
A, the healthy one, in 4 of 20 seeds with the earlier single-fix,
noise-only rule. With this rule it is **0 of 20**: receiver B is isolated by the
tie-break in all 20, 33 to 50 s after its ramp began (42 to 60 s into the
flight), after 3 to 19 s of DUPLEX_DISAGREE while the filter could not yet
tell the two apart.

### 12.12 Carried state and initial values

Everything management carries from frame to frame, per kind where it says
so, with its value before the first frame. Nothing else is carried; every
other quantity is computed afresh in its frame.

| State | Initial value | Changed by |
|---|---|---|
| `isolated[u]`, `reason[u]` | false, NONE | 12.2, 12.4, 12.5, 12.11; never cleared |
| `health[u]` | OK | 12.2, 12.4, 12.10 |
| `statistic[u]` | 0.0 | 12.4 (live units), 12.2 (0 on isolation) |
| `excluded[u]` | 0 | 12.4 step 1 (u32, wraps) |
| `implausible_run[u]` | 0 | 12.2 |
| `odd_run[u]` | 0 | 12.4 step 4, 12.2 |
| `absent_run[u]` | 0 (every unit usable) | 12.4 step 1, at most `W` |
| pair windows (3 per kind) | empty | 12.4 step 2, 12.2 |
| `disagree` | false | 12.4 step 5, each epoch |
| tie-break residual windows, verdict, run | empty, none, 0 | 12.11, cleared per 12.2 and 12.4 step 5 |
| previous count per unit and kind | none (any first count is new) | 12.2, every processed frame |
| last plausible time per unit (GNSS, altimeter) | none | 12.2, 12.10 |
| pending sample per unit (GNSS, altimeter) | none | 12.10 |
| `τ_last` (GNSS, altimeter) | none | 12.10 |
| `ω̂ₙ₋₁`, `ω̂ₙ₋₂` | [0, 0, 0], [0, 0, 0] | 12.3, every processed frame |
| fused GNSS fix: valid, count, time, p, v | false, 0, 0, zeros | 12.5; count u32, wraps |
| fused altimeter sample: valid, count, time, range | false, 0, 0, 0.0 | 12.6; count u32, wraps |
| calibration: complete, sums, epoch count, `c_u` | false, zeros, 0, zeros | 12.5 |
| GNSS and altimeter NIS windows | empty | 12.8, the latest `nis_window` `d²` |
| `monitor_flags` | 0 | 12.8 |

## 13. Out of scope

* fsw's response to `nav_status` (refusing `LAUNCH` and `LAND_AT`, the
  `NAV_INVALID` fault and its descent) is part of the interface, icd.md
  sections 8.1 and 9.1, not of the filter.
* The stage-1 cascaded estimator stays in fsw as the filter's backup, for the
  fallback descent of icd.md section 9.1; the navigation fields of
  `TelemetryState` are always the filter's (icd.md section 7).
* `b_p`, `b_h` and their sigmas are not in `TelemetryState`; since protocol 4
  fsw sends them in `SensorHealth` (icd.md section 7), and the nav output file
  (section 10.2) has them too.
* No magnetometer, no terrain model (the ground is the plane z = 0), no Earth
  rotation or curvature.
