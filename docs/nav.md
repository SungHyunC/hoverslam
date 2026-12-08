# hoverslam Navigation Filter Specification

| | |
|---|---|
| Status | Stage 2 baseline. Specification only: no implementation in fsw or Rust yet. |
| Implementations | C++ in fsw (flight), Rust (replay and cross-check), Python reference [`tools/nav/hs_nav_ref.py`](../tools/nav/hs_nav_ref.py) (normative where this text is ambiguous) |
| Reference vector | [`interface/nav/reference_vector.json`](../interface/nav/reference_vector.json) (section 11) |
| Configuration | [`config/nav.toml`](../config/nav.toml) (tuning), [`config/vehicle.toml`](../config/vehicle.toml) (sensor specifications), [`config/site.toml`](../config/site.toml) (launch pad) |
| Interface | [icd.md](icd.md): frames, `SensorFrame` timing (section 6.2), `TelemetryState` navigation fields (section 7) |

This document specifies the stage-2 navigation filter: a 15-state error-state
extended Kalman filter that fuses the IMU, GNSS position and velocity and the
laser altimeter. It is written so that two independent implementations, the
C++ one in fsw and a Rust one for replay, produce the same output to about
1e-9 (section 8) from the same sensor replay log (section 10). Everything that
affects the numbers is fixed here: state layout, order of operations,
discretization, gating, the error reset, initialization and every tuning value.

The key words MUST, SHOULD and MAY are used as in RFC 2119.

## 1. Conventions and notation

Frames, units and the quaternion convention are those of icd.md section 1:
world ENU with the origin at the launch-pad center, body frame at the CoM with
+z toward the nose, quaternions scalar first, Hamilton, rotating body vectors
into the world frame.

| Symbol | Meaning |
|---|---|
| `p`, `v` | CoM position and velocity in the world frame [m, m/s] |
| `q`, `R = R(q)` | attitude, body → world, and its rotation matrix |
| `b_a`, `b_g` | accelerometer and gyro biases, body axes [m/s², rad/s] |
| `f̄`, `ω̄` | IMU specific force and angular rate of a `SensorFrame` (body) |
| `g` | gravity, `(0, 0, −g0)` with `g0 = environment.g0_mps2` |
| `[a]×` | skew matrix: `[a]× b = a × b`, `[a]× = [[0, −a_z, a_y], [a_z, 0, −a_x], [−a_y, a_x, 0]]` |
| `⊗` | Hamilton quaternion product |
| `e_z` | `(0, 0, 1)` |
| `Δt` | time between two consecutive `SensorFrame`s, `(met_n − met_{n−1}) × 1e−6` s |

`R(q)` for `q = (w, x, y, z)`:

```
| 1 − 2(y² + z²)   2(xy − wz)       2(xz + wy)     |
| 2(xy + wz)       1 − 2(x² + z²)   2(yz − wx)     |
| 2(xz − wy)       2(yz + wx)       1 − 2(x² + y²) |
```

## 2. State, error state and covariance

The **nominal state** has 16 numbers, in this order (also the order of
`NavRecord.state`, section 10.2):

| Index | Quantity |
|---|---|
| 0–2 | `p` |
| 3–5 | `v` |
| 6–9 | `q = (w, x, y, z)`, unit norm |
| 10–12 | `b_a` |
| 13–15 | `b_g` |

The **error state** `δx` has 15 components:

| Index | Quantity | Definition |
|---|---|---|
| 0–2 | `δp` | `p_true = p + δp` |
| 3–5 | `δv` | `v_true = v + δv` |
| 6–8 | `δθ` | `q_true = q ⊗ Exp(δθ)`: a rotation vector in **body** axes (local error) |
| 9–11 | `δb_a` | `b_a,true = b_a + δb_a` |
| 12–14 | `δb_g` | `b_g,true = b_g + δb_g` |

`P` is the 15 × 15 covariance of `δx`, in that order. The 1-sigma values in
`TelemetryState` are `√P_ii`: `position_sigma_m` from 0–2, `velocity_sigma_mps`
from 3–5, `attitude_sigma_rad` from 6–8 (body x, y, z).
`accel_bias_est_mps2` and `gyro_bias_est_radps` are `b_a` and `b_g`. fsw
reports the output estimate of section 4.4, cast to f32.

## 3. Propagation

### 3.1 Mechanization

One step takes the state from the time of one buffered epoch to the next,
using the IMU sample of the later epoch (the mean over that interval, icd.md
section 6.2). With `f̄`, `ω̄` that sample and `Δt` the interval, in this order:

1. `f = f̄ − b_a`, `ω = ω̄ − b_g`
2. `Δq = Exp(ω Δt)` (section 3.2)
3. `q₁ = normalize(q₀ ⊗ Δq)`
4. `R₀ = R(q₀)`, `R₁ = R(q₁)`, `R̄ = ½ (R₀ + R₁)` element by element
5. `a = R̄ f + g`
6. `p₁ = p₀ + v₀ Δt + ½ a Δt²`, evaluated per axis as `((p₀ + v₀·Δt) + ((0.5·a)·Δt)·Δt)`
7. `v₁ = v₀ + a Δt`
8. `b_a`, `b_g` unchanged

**IMU validity.** A frame's IMU sample is usable if `imu_valid` is true and
all six values are finite. A frame without a usable sample is propagated with
the last usable sample (zero-order hold of the raw `f̄`, `ω̄`) and the normal
process noise. fsw's stage-1 IMU-loss behaviour (centred gimbal, actuator-model
descent) is a control decision outside this specification; the filter itself
behaves only as described here.

### 3.2 Quaternion operations

* **Exp map** of a rotation vector `φ`: `θ = √(φ_x² + φ_y² + φ_z²)`.
  If `θ < 1e−6`: `Exp(φ) = normalize((1, φ_x/2, φ_y/2, φ_z/2))`. Otherwise
  `s = sin(θ/2) / θ` and `Exp(φ) = (cos(θ/2), s φ_x, s φ_y, s φ_z)`.
* **normalize**`(q) = q / √(w² + x² + y² + z²)`, the sum taken in the order
  w, x, y, z. The quaternion is normalized after every product: in step 3
  above, after error injection (section 6.3) and at initialization.
* No sign convention is imposed on `w`; implementations MUST NOT flip the sign
  of `q`.

### 3.3 Error-state transition

`F = I₁₅` plus these blocks (rows, columns as in section 2), with `f`, `R̄`
and `Δq` from section 3.1:

| Block | Value |
|---|---|
| `F[δp, δv]` | `I₃ Δt` |
| `F[δv, δθ]` | `−R̄ [f]× Δt` |
| `F[δv, δb_a]` | `−R̄ Δt` |
| `F[δθ, δθ]` | `R(Δq)ᵀ` (replaces the identity block) |
| `F[δθ, δb_g]` | `−I₃ Δt` |

All other off-diagonal blocks are zero; the bias blocks stay identity. This is
a first-order discretization: `F[δp, δθ]` and `F[δp, δb_a]` are deliberately
zero.

### 3.4 Process noise

`Q` is diagonal:

| Error states | Variance |
|---|---|
| `δp` | 0 |
| `δv` | `N_a² Δt`, `N_a = sensors.imu.accel_noise_density_mps2_rthz` |
| `δθ` | `N_g² Δt`, `N_g = sensors.imu.gyro_noise_density_radps_rthz` |
| `δb_a` | `σ_ba² Δt`, `σ_ba = process.accel_bias_random_walk_mps2_rts` (nav.toml) |
| `δb_g` | `σ_bg² Δt`, `σ_bg = process.gyro_bias_random_walk_radps_rts` (nav.toml) |

Each variance is evaluated as `(σ · σ) · Δt`.

### 3.5 Covariance step

`P ← F P Fᵀ + Q`, computed as `(F P) Fᵀ`, then `Q` added to the diagonal,
then symmetrized: `P_ij ← ½ (P_ij + P_ji)` for every `i, j`.

## 4. Fixed-lag fusion

GNSS fixes arrive 50 ms after they are measured (icd.md section 6.2). Instead
of fusing them against a later state, the filter keeps its **fused state** a
fixed number of frames behind the newest frame and fuses every measurement at
its own epoch.

### 4.1 Epoch buffer

* The filter keeps the fused state `(x_f, P_f)` at time `t_f` (the **fused
  epoch**) and a FIFO buffer of later **epochs**, one per `SensorFrame`
  received after `t_f`. An epoch holds the frame's `met_us`, its IMU sample
  after the hold rule of section 3.1, and at most one GNSS fix and one
  altimeter sample attached to it.
* `L = fusion.lag_frames` (nav.toml, 5). After each frame the buffer holds at
  most `L` epochs, so the fused epoch is the frame `L` frames before the
  newest one. `L × 10 ms` MUST be at least the GNSS latency; with the default
  50 ms both are 5 frames.

### 4.2 Processing one SensorFrame (after initialization)

In this order:

1. Append an epoch for the frame (`met_us`, IMU sample).
2. Attach the frame's new measurements (section 4.3).
3. While the buffer holds more than `L` epochs: fuse the oldest (section 4.4).
4. Compute the output (section 4.5) and `nav_status` (section 7.3).

### 4.3 Attaching measurements

A **new GNSS fix** is a frame whose `gnss_fix_count` differs from the
previous frame's (0 before the first frame) and whose `gnss_valid` is true.
Its measurement time is `τ = gnss_time_met_us`. A **new altimeter sample** is a
frame whose `altimeter_count` differs from the previous frame's and whose
`altimeter_valid` is true; `τ = altimeter_time_met_us`. The previous counts
are tracked from the first frame, including during alignment.

A new measurement is **skipped** (dropped, not counted) if:

* `τ ≤ t_init`, the initialization epoch (section 7.2);
* GNSS: any of the six position and velocity values is not finite;
* altimeter: `altimeter_range_m` is not finite, or outside
  `[altimeter.min_range_m (nav.toml), sensors.altimeter.max_range_m (vehicle.toml)]`.

Otherwise it attaches to the **latest buffered epoch with `met_us ≤ τ`**:

* If there is none (the measurement is older than every unfused epoch), it is
  **late**: it counts as rejected (for a GNSS fix, both the position and the
  velocity counter).
* If that epoch already holds a measurement of the same sensor, the new one
  replaces it and the replaced one counts as rejected.

With 10 Hz GNSS on 100 ms boundaries, a 50 ms latency and `L = 5`, a fix
measured at `t` attaches exactly to the epoch at `t`, which is fused in the
same frame. An altimeter sample attaches to the newest epoch and is fused
`L` frames later.

### 4.4 Fusing the oldest epoch

Remove the oldest epoch `e` from the buffer, then:

1. Propagate `(x_f, P_f)` to `e.met_us` with `e`'s IMU sample (section 3),
   `Δt = (e.met_us − t_f) × 1e−6`; set `t_f = e.met_us`.
2. If `e` holds a GNSS fix: the GNSS position update (section 5.1), then the
   GNSS velocity update (section 5.2) linearized at the state after the
   position update. Both are always attempted; each is gated on its own.
3. If `e` holds an altimeter sample: the altimeter update (section 5.3), at
   the state after step 2.

### 4.5 Output

The **output** estimate, the one fsw uses for guidance and control, reports in
`TelemetryState` and writes to the nav output file, is a copy of `(x_f, P_f)`
propagated through every epoch still in the buffer, oldest first, with each
epoch's IMU sample and no measurement updates (state and covariance, section 3).
It is valid at the newest frame's `met_us`. Propagating the copy never changes
`(x_f, P_f)`.

## 5. Measurement models

Each model gives the predicted measurement `h(x)` and its Jacobian `H` with
respect to `δx` (`m × 15`, zero where not listed), evaluated at the current
fused state. The noise covariance `R_m` is diagonal.

### 5.1 GNSS position

The fix is the antenna position. With `r_a = sensors.gnss.antenna_body_m`:

* `z = gnss_position_m`
* `h = p + R r_a`
* `H[δp] = I₃`, `H[δθ] = −R [r_a]×`
* `R_m = diag(σ_x², σ_y², σ_z²)`, `σ = sensors.gnss.position_sigma_m`
* gate: `gating.gnss_position_chi2`

### 5.2 GNSS velocity

The fix is the antenna velocity. With `ω = ω̄_e − b_g`, where `ω̄_e` is the IMU
angular rate of the fused epoch (after the hold rule) and `b_g` the current
estimate:

* `z = gnss_velocity_mps`
* `h = v + R (ω × r_a)`
* `H[δv] = I₃`, `H[δθ] = −R [ω × r_a]×`, `H[δb_g] = R [r_a]×`
* `R_m = σ_v² I₃`, `σ_v = sensors.gnss.velocity_sigma_mps`
* gate: `gating.gnss_velocity_chi2`

### 5.3 Laser altimeter

The altimeter measures the slant range along body −z from its mount
`r_m = sensors.altimeter.mount_body_m` to the ground plane z = 0 (icd.md
section 1). With `c = R₃₃` (the world-z component of body z, the cosine of
the tilt) and `ρ = Rᵀ e_z` (the third row of `R` as a vector):

* `z = altimeter_range_m`
* `h = (p_z + (R r_m)_z) / c`
* `H[δp] = (0, 0, 1/c)`, `H[δθ] = (1/c) (ρ × (h e_z − r_m))ᵀ`
* `R_m = σ_alt²`, `σ_alt = sensors.altimeter.sigma_m`
* gate: `gating.altimeter_chi2`

**Validity at fusion time.** The update is **skipped** (not counted) if
`c < cos(altimeter.max_tilt_rad)` (nav.toml) or `h ≤ 0`, both evaluated at the
state the update would linearize at. The ground is the plane z = 0 everywhere;
pads are on it (icd.md section 11).

Derivation of `H[δθ]`: with `R_true = R (I + [δθ]×)`, the numerator gains
`−(ρ × r_m)·δθ` and `c` gains `−(ρ × e_z)·δθ`; to first order
`δh = (1/c)(−ρ × r_m + h ρ × e_z)·δθ`. `tools/nav/test_nav_ref.py` checks every
`H` of this section, and `F`, against finite differences.

## 6. Measurement update

### 6.1 Innovation and gating

For a measurement with `z`, `h`, `H`, `R_m` and gate `γ`:

1. `y = z − h`
2. `S = H P Hᵀ + R_m`, computed as `H (P Hᵀ)` with `R_m` added to the diagonal
3. Cholesky factorization `S = L Lᵀ` (section 8.2). If a pivot is not
   positive (or not finite), the measurement is **rejected**.
4. `w = L⁻¹ y` by forward substitution; `d² = Σ w_i²`, summed in index order.
5. If not `d² ≤ γ` (this includes `d²` = NaN), the measurement is **rejected**.

The gates in nav.toml are the 99.9 % chi-square quantiles for 3 and 1 degrees of
freedom.

### 6.2 Gain and Joseph form

1. `K = P Hᵀ S⁻¹`: row `r` of `K` is the solution of `S k = (P Hᵀ)_r` by
   forward then backward substitution with `L`.
2. `δx = K y`
3. `A = I₁₅ − K H`
4. `P ← A P Aᵀ + K R_m Kᵀ`, computed as `(A P) Aᵀ` plus `K R_m Kᵀ`, then
   symmetrized as in section 3.5.

### 6.3 Injection and reset

1. `p ← p + δp`, `v ← v + δv`, `b_a ← b_a + δb_a`, `b_g ← b_g + δb_g`
2. `q ← normalize(q ⊗ Exp(δθ))`
3. Reset: `P ← G P Gᵀ` with `G = blockdiag(I₆, I₃ − [½ δθ]×, I₆)`, computed as
   `(G P) Gᵀ`, then symmetrized.
4. The measurement counts as **accepted**.

Updates are applied one at a time (sequential): each linearizes at the state
left by the previous one.

### 6.4 Counts

Six counters, reported in `TelemetryState` and `NavRecord.counts`, start at 0
at boot and never reset:

| Index | Counter | Incremented when |
|---|---|---|
| 0 | `gnss_pos_accepted` | a GNSS position update is applied |
| 1 | `gnss_pos_rejected` | a GNSS position is late, replaced, fails its gate or its Cholesky factorization |
| 2 | `gnss_vel_accepted` | a GNSS velocity update is applied |
| 3 | `gnss_vel_rejected` | as for position, for the velocity |
| 4 | `altimeter_accepted` | an altimeter update is applied |
| 5 | `altimeter_rejected` | an altimeter sample is late, replaced, fails its gate or its factorization |

**Skipped** measurements (section 4.3: invalid, not new, before
initialization, non-finite, out of range; section 5.3: too tilted, predicted
range not positive) are not counted. A rejection means "the filter had the
measurement and did not believe it"; a skip means "there was nothing to use".

## 7. Initialization and status

### 7.1 Alignment

The filter starts aligning at the first frame with a usable IMU sample
(section 3.1). It sums the specific force `f̄` of consecutive frames with a
usable sample, component by component in frame order. A frame without a usable
sample discards the sum and restarts the count. When `N = alignment.frames`
samples have been summed, at frame `a`, with `m = sum / N`,
`u = m / |m|`:

* roll `φ = atan2(u_y, u_z)`
* pitch `θ = atan2(−u_x, √(u_y² + u_z²))`
* yaw `ψ = alignment.initial_yaw_rad`
* `q₀ = normalize(q_z(ψ) ⊗ q_y(θ) ⊗ q_x(φ))` with
  `q_x(φ) = (cos(φ/2), sin(φ/2), 0, 0)`, `q_y(θ) = (cos(θ/2), 0, sin(θ/2), 0)`,
  `q_z(ψ) = (cos(ψ/2), 0, 0, sin(ψ/2))`.

The gyro is not averaged: its bias is far below what one second on the pad
could resolve. The vehicle MUST be at rest on the launch pad during alignment;
the hover sequence arms at 1 s and launches at 2 s, after the default 100
frames.

### 7.2 Initial state and covariance

At frame `a`, `t_init = t_f = met_us` of frame `a`, the buffer is empty, and:

| Quantity | Value |
|---|---|
| `p` | `pad + R(q₀) (0, 0, com_height_above_base_m)`, with `pad` the launch pad's `position_m` (site.toml) |
| `v`, `b_a`, `b_g` | 0 |
| `q` | `q₀` |
| `P` | diagonal: `alignment.position_sigma_m²` (E, N, U), `alignment.velocity_sigma_mps²` ×3, `alignment.tilt_sigma_rad²` ×2 (body x, y), `alignment.yaw_sigma_rad²` (body z), `sensors.imu.accel_bias_instability_mps2²` ×3, `sensors.imu.gyro_bias_instability_radps²` ×3 |

Frame `a` itself is not propagated: its IMU sample is the last usable sample
for the hold rule. Processing per section 4.2 starts with frame `a + 1`.

### 7.3 NavStatus

| Status | When |
|---|---|
| `UNINITIALIZED` | no usable IMU sample yet |
| `ALIGNING` | after the first usable IMU sample, until alignment completes (also after a restart) |
| `NOMINAL` | initialized, and `(met_us − t_pos) × 1e−6 ≤ fusion.gnss_outage_degraded_s` |
| `DEGRADED` | initialized, and that interval is longer |

`t_pos` is the measurement time `τ` of the last accepted GNSS position, or
`t_init` before the first. The status is evaluated after the fusion step of
section 4.2 and goes back to `NOMINAL` with the next accepted position. fsw
MAY also report `DEGRADED` while its IMU-loss mode is active (icd.md
section 7); that is outside the filter.

## 8. Numerics and agreement

### 8.1 Arithmetic

* IEEE-754 binary64 for every quantity, including the IMU samples (the wire
  carries f64).
* No fused multiply-add contraction: C++ is built with `-ffp-contract=off`
  (fsw/CMakeLists.txt); Rust does not contract by default; neither may call
  `mul_add`/`std::fma` in the filter.
* Every sum over an index (matrix products, dot products, norms, the
  alignment sum, `d²`) is accumulated in ascending index order starting from
  the first term, without compensation or reordering, and no `-ffast-math`
  or equivalent.
* `sqrt`, `sin`, `cos` and `atan2` come from the platform's math library.
  They may differ in the last bit between platforms, which is why agreement is
  defined by tolerance, not bit equality.

### 8.2 Cholesky

For `j = 0 … m−1`: `d = S_jj − Σ_{k<j} L_jk²`; if not `d > 0`, fail;
`L_jj = √d`; for `i > j`: `L_ij = (S_ij − Σ_{k<j} L_ik L_jk) / L_jj`. Sums in
ascending `k`, each subtraction applied in turn.

### 8.3 Agreement

Two implementations agree on a sensor log if, for every frame, the records
(section 10.2) have the same `tick`, `met_us`, `nav_status`, `fused_met_us`
and `counts`, and, with `a` the implementation under test, `b` the reference
and `σ_i = √P_ii` of `b` (mapped from the error state: `p` and `v` use 0–5,
`b_a` and `b_g` use 9–14):

| Quantity | Condition |
|---|---|
| state except `q` | `|a_i − b_i| ≤ 1e−9 · (|b_i| + σ_i)` |
| `q` | `|a_i − b_i| ≤ 1e−9` per component |
| covariance | `|a_ij − b_ij| ≤ 1e−9 · √(b_ii b_jj)` |

Before initialization the state and covariance are all zero (section 10.2) and
compare exactly. A different `nav_status`, `fused_met_us` or count is a
failure regardless of the numbers: it means a gating or validity decision
differed. Test data MUST NOT sit on a decision boundary (a `d²` within 1e−6
relative of its gate, a range within 1e−9 of a limit); the reference vector
does not.

## 9. Configuration

Every value comes from a configuration file. Implementations MUST read the
files strictly (unknown, missing or mistyped keys are errors) and MUST NOT
hard-code any value below.

**config/nav.toml** (schema 1): the filter tuning.

| Key | Used in | Default |
|---|---|---|
| `nav.schema_version` | | 1 |
| `alignment.frames` | 7.1 | 100 |
| `alignment.initial_yaw_rad` | 7.1 | 0.0 |
| `alignment.position_sigma_m` | 7.2 | [0.1, 0.1, 0.05] |
| `alignment.velocity_sigma_mps` | 7.2 | 0.02 |
| `alignment.tilt_sigma_rad` | 7.2 | 0.002 |
| `alignment.yaw_sigma_rad` | 7.2 | 0.05 |
| `process.accel_bias_random_walk_mps2_rts` | 3.4 | 1e−5 |
| `process.gyro_bias_random_walk_radps_rts` | 3.4 | 1e−6 |
| `fusion.lag_frames` | 4.1 | 5 |
| `fusion.gnss_outage_degraded_s` | 7.3 | 1.0 |
| `gating.gnss_position_chi2` | 5.1 | 16.266236196238129 |
| `gating.gnss_velocity_chi2` | 5.2 | 16.266236196238129 |
| `gating.altimeter_chi2` | 5.3 | 10.827566170662733 |
| `altimeter.min_range_m` | 4.3 | 0.2 |
| `altimeter.max_tilt_rad` | 5.3 | 0.5235987755982988 |

**config/vehicle.toml**: `environment.g0_mps2`,
`geometry.com_height_above_base_m`, `sensors.imu.*` (noise densities and bias
instabilities), `sensors.gnss.position_sigma_m`, `velocity_sigma_mps`,
`antenna_body_m`, `sensors.altimeter.max_range_m`, `sigma_m`, `mount_body_m`.

**config/site.toml**: the launch pad's `position_m`.

Nothing else: the filter does not use the sensor rates, the GNSS latency
(measurement times come from the frame, icd.md section 6.2) or any fsw tuning.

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
| 8 | 2 | format version, 1 |
| 10 | 2 | `protocol_version` of the packets |
| 12 | 4 | reserved, 0 |
| 16 | 8 | `SCHEMA_HASH` of the packets |
| 24 | 8 | config hash of `vehicle.toml` (icd.md section 11.3) |
| 32 | 8 | config hash of `site.toml` |
| 40 | 8 | sim seed |
| 48 | 4 | `physics_rate_hz` |
| 52 | 4 | `fsw_rate_divider` |
| 56 | 8 | reserved, 0 |

Each record is a `u16` length followed by that many bytes: one complete
`SensorFrame` packet (header, payload, CRC). A reader MUST decode each packet
with the generated codec, reject a record of length 0 or above 1024, and treat
a truncated last record as the end of the file (the recorder was stopped). A
reader SHOULD warn if the hashes in the header differ from the configuration
it was given.

### 10.2 Nav output (`.hsnav`)

Written by each navigation replay tool: one record per `SensorFrame` of the
input log, in order. A 64-byte header, then fixed-size records.

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | magic `HSNAV\0\r\n` |
| 8 | 2 | format version, 1 |
| 10 | 2 | implementation: 1 = fsw C++, 2 = Rust, 3 = Python reference, 0 = unspecified |
| 12 | 4 | reserved, 0 |
| 16 | 8 | FNV-1a 64 of the whole input sensor-log file (raw bytes) |
| 24 | 8 | config hash of `vehicle.toml` |
| 32 | 8 | config hash of `site.toml` |
| 40 | 8 | config hash of `nav.toml` |
| 48 | 8 | `SCHEMA_HASH` of the writer |
| 56 | 8 | reserved, 0 |

Record, 1137 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | `tick` (u64) of the frame |
| 8 | 8 | `met_us` (u64) of the frame |
| 16 | 1 | `nav_status` (u8, `NavStatus`) |
| 17 | 8 | `fused_met_us` (u64): `t_f` after this frame; 0 before initialization |
| 25 | 128 | output state, 16 × f64, section 2 order |
| 153 | 960 | output covariance, 120 × f64: the upper triangle with the diagonal, by rows (`P_00 … P_0,14, P_11 … P_14,14`) |
| 1113 | 24 | counts, 6 × u32, section 6.4 order |

Before initialization the state and covariance are all zero. A partial record
is an error (the tool failed).

### 10.3 Replay tools

Both replay tools take a sensor log and the three configuration files and
write a nav output file; the comparison tool applies section 8.3 to two nav
output files and reports the first frame and quantity that differ. They are
stage-2 deliverables of the navigation work, not part of this baseline.

## 11. Reference test vector

[`interface/nav/reference_vector.json`](../interface/nav/reference_vector.json)
is the conformance test for any implementation. It is generated by
[`tools/nav/make_reference_vector.py`](../tools/nav/make_reference_vector.py)
from a synthetic 3 s scenario and the Python reference filter, and checked by
`python3 -m unittest discover -s tools/nav` in CI.

The scenario: the vehicle sits on the launch pad with a small tilt and a yaw
the filter does not know (0.01 rad); the IMU is invalid at frame 20, which
restarts alignment (initialization at frame 120); it lifts off at 1.5 s with
constant acceleration and body rate; the IMU is invalid again at frame 200
(hold rule); the GNSS fix measured at 2.5 s is 15 m off (rejected by the gate);
the altimeter reads about 0 on the pad (skipped by `min_range_m`) and drops out
at frames 250–252. IMU biases and noise are applied; noise comes from a fixed
xorshift generator, so the inputs regenerate within 1e−12 on any platform.

```json
{
  "format": "hoverslam-nav-reference", "version": 1,
  "config_hashes": { "vehicle": "0x…", "site": "0x…", "nav": "0x…" },
  "tolerance": { "state_relative": 1e-9, "quaternion_absolute": 1e-9, "covariance_relative": 1e-9 },
  "params": { "g0_mps2": 9.80665, "lag_frames": 5, … },
  "frames": [ { "tick": 0, "met_us": 0, "imu_valid": true,
                "imu_specific_force_mps2": [x, y, z], "imu_angular_rate_radps": [x, y, z],
                "gnss_position_m": [...], "gnss_velocity_mps": [...], "gnss_valid": false,
                "gnss_fix_count": 0, "gnss_time_met_us": 0,
                "altimeter_range_m": r, "altimeter_valid": true,
                "altimeter_count": 1, "altimeter_time_met_us": 0 }, … ],
  "expected": [ { "tick": 0, "met_us": 0, "nav_status": 1, "fused_met_us": 0,
                  "state": [16 numbers], "counts": [6 numbers],
                  "covariance": [120 numbers, on every 25th frame and the last] }, … ]
}
```

* `params` holds every value of section 9 under the names of
  `hs_nav_ref.Params`; an implementation's test MUST run with these values,
  not with the repository's configuration files (which may change later).
  `config_hashes` records the files they were taken from.
* `frames` hold the `SensorFrame` fields the filter reads, under their wire
  names. Floats are written with Python's shortest round-trip repr, so they
  parse to the exact doubles the reference used.
* An implementation passes if its output for every frame agrees with
  `expected` per section 8.3, using `tolerance`.

When the specification changes, regenerate the vector with the script and
commit it with the change; the unit tests fail if the committed vector no
longer matches the reference filter or the repository configuration.

## 12. Out of scope

* fsw's stage-1 IMU-loss degraded mode (centred gimbal, actuator-model descent,
  `IMU_DEGRADED`) is a guidance and control behaviour, not part of the filter.
* The stage-1 cascaded estimator stays in fsw until the stage-2 filter replaces
  it; until then the navigation fields of `TelemetryState` carry their "not
  provided" values (icd.md section 7).
* No magnetometer, no terrain model (the ground is the plane z = 0), no Earth
  rotation or curvature.
