"""One simulator flight as the 3D render needs it: read, checked and resampled to video frames.

Pure Python (standard library only): it runs in CI without Blender, and Blender's own Python
imports it to key the scene. Nothing here simulates or smooths anything; every value on screen
is a value of the simulator's logs, resampled to the frame's time.

Frames and conventions (docs/icd.md section 1; tested in test_flight.py)
-------------------------------------------------------------------------
* Simulator world: ENU, x east, y north, z up, origin at the LP-1 pad center on the ground
  plane z = 0. Blender world: right-handed, Z up. The mapping is the identity:
  Blender X = east, Y = north, Z = up, 1 Blender unit = 1 m. ``to_blender_vec`` is that map.
* Simulator body frame: origin at the center of mass (CoM), +z toward the nose. The vehicle's
  root object ``HS_vehicle`` is the body frame: its location is the CoM and its local +Z the
  vehicle axis. The model is built along local +Z.
* Attitude: Hamilton quaternion, scalar first, (w, x, y, z), body to world:
  v_world = q v_body q*. Blender's ``Object.rotation_quaternion`` uses the same convention
  (w first, Hamilton, local to parent), so the quaternion is copied component for component;
  ``to_blender_quat`` is that map.
* Gimbal: (dx, dy), the thrust line rotated about body +x, then about body +y:
  d = Ry(dy) Rx(dx) e_z = (sin dy cos dx, -sin dx, cos dy cos dx). Blender's Euler mode 'XYZ'
  applies X, then Y, then Z (R = Rz Ry Rx), so the gimbal node's rotation_euler is
  (dx + mx, dy + my, 0), with (mx, my) the run's fixed thrust misalignment, which makes the
  rendered nozzle axis the simulator's thrust line.
* Time: truth.csv rows are 10 ms apart (truth_log_hz = 100). Video frame k of a 30 fps clip
  shows mission elapsed time t = t0 + k / 30: position is linear between the two rows around t,
  attitude is slerp between them with the quaternion sign made continuous first.
"""

from __future__ import annotations

import bisect
import csv
import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FPS = 30

MODES = ["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DESCENT", "LANDED", "ABORT", "DIVERT",
         "TERMINAL_DESCENT"]

Vec = tuple[float, float, float]
Quat = tuple[float, float, float, float]


# ---------------------------------------------------------------- frames and quaternions

def to_blender_vec(v) -> Vec:
    """Simulator world (ENU) or body vector to Blender coordinates: the identity map."""
    return (float(v[0]), float(v[1]), float(v[2]))


def to_blender_quat(q) -> Quat:
    """Simulator (w, x, y, z) body-to-world quaternion to Blender's rotation_quaternion."""
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def q_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_conj(q: Quat) -> Quat:
    return (q[0], -q[1], -q[2], -q[3])


def q_norm(q: Quat) -> Quat:
    n = math.sqrt(sum(c * c for c in q))
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def q_rotate(q: Quat, v) -> Vec:
    """v_world = q v q* (body to world for an attitude quaternion)."""
    w, x, y, z = q
    r = q_mul(q_mul(q, (0.0, v[0], v[1], v[2])), (w, -x, -y, -z))
    return (r[1], r[2], r[3])


def q_from_axis_angle(axis, angle: float) -> Quat:
    n = math.sqrt(sum(c * c for c in axis))
    s = math.sin(angle / 2) / n
    return (math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s)


def q_angle(a: Quat, b: Quat) -> float:
    """Rotation angle between two attitudes [rad], sign-independent."""
    d = abs(sum(x * y for x, y in zip(a, b)))
    return 2.0 * math.acos(min(1.0, d))


def continuous(qs: list[Quat]) -> list[Quat]:
    """Flips signs so that consecutive quaternions have a non-negative dot product."""
    out: list[Quat] = []
    for q in qs:
        if out and sum(x * y for x, y in zip(out[-1], q)) < 0.0:
            q = (-q[0], -q[1], -q[2], -q[3])
        out.append(q)
    return out


def slerp(a: Quat, b: Quat, u: float) -> Quat:
    """Spherical linear interpolation from a (u = 0) to b (u = 1), shortest arc."""
    d = sum(x * y for x, y in zip(a, b))
    if d < 0.0:
        b, d = (-b[0], -b[1], -b[2], -b[3]), -d
    if d > 0.9999995:  # nearly equal: normalized lerp is exact to double precision here
        return q_norm(tuple(x + (y - x) * u for x, y in zip(a, b)))
    th = math.acos(d)
    s = math.sin(th)
    wa, wb = math.sin((1 - u) * th) / s, math.sin(u * th) / s
    return tuple(wa * x + wb * y for x, y in zip(a, b))


def thrust_direction(gimbal) -> Vec:
    """docs/icd.md section 1: d = (sin dy cos dx, -sin dx, cos dy cos dx)."""
    sx, cx = math.sin(gimbal[0]), math.cos(gimbal[0])
    sy, cy = math.sin(gimbal[1]), math.cos(gimbal[1])
    return (sy * cx, -sx, cy * cx)


def euler_xyz_matrix(ex: float, ey: float, ez: float) -> list[list[float]]:
    """Blender's Euler 'XYZ' rotation matrix: R = Rz(ez) Ry(ey) Rx(ex)."""
    cx, sx = math.cos(ex), math.sin(ex)
    cy, sy = math.cos(ey), math.sin(ey)
    cz, sz = math.cos(ez), math.sin(ez)
    rx = [[1, 0, 0], [0, cx, -sx], [0, sx, cx]]
    ry = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]
    rz = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
    return mat_mul(rz, mat_mul(ry, rx))


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(m, v) -> Vec:
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


# ---------------------------------------------------------------- configuration

def load_toml(path: Path) -> dict:
    with open(path, "rb") as f:
        return tomllib.load(f)


@dataclass
class Vehicle:
    """The nominal vehicle of config/vehicle.toml, as the model uses it."""
    diameter_m: float
    length_m: float
    com_height_m: float
    leg_radius_m: float
    leg_count: int
    first_leg_azimuth_rad: float
    gimbal_point_m: Vec
    gimbal_limit_rad: float
    max_thrust_n: float
    dry_kg: float
    propellant_kg: float
    gnss_antennas_m: list[Vec]
    altimeters_m: list[Vec]

    def legs_body(self) -> list[Vec]:
        """Nominal leg contact points relative to the nominal CoM, body frame
        (sim/src/dynamics.rs Plant::new)."""
        out = []
        for i in range(self.leg_count):
            az = self.first_leg_azimuth_rad + i * 2 * math.pi / self.leg_count
            out.append((self.leg_radius_m * math.cos(az), self.leg_radius_m * math.sin(az),
                        -self.com_height_m))
        return out


def load_vehicle(path: Path = ROOT / "config" / "vehicle.toml") -> Vehicle:
    v = load_toml(path)
    g = v["geometry"]
    return Vehicle(
        diameter_m=g["diameter_m"], length_m=g["length_m"], com_height_m=g["com_height_above_base_m"],
        leg_radius_m=g["leg_footprint_radius_m"], leg_count=g["leg_count"],
        first_leg_azimuth_rad=g["first_leg_azimuth_rad"],
        gimbal_point_m=tuple(v["engine"]["gimbal_point_body_m"]),
        gimbal_limit_rad=v["engine"]["gimbal_limit_rad"], max_thrust_n=v["engine"]["max_thrust_n"],
        dry_kg=v["mass"]["dry_kg"], propellant_kg=v["mass"]["propellant_kg"],
        gnss_antennas_m=[tuple(a) for a in v["sensors"]["gnss"]["antenna_body_m"]],
        altimeters_m=[tuple(a) for a in v["sensors"]["altimeter"]["mount_body_m"]],
    )


@dataclass
class Pad:
    id: int
    name: str
    position_m: Vec
    zone_radius_m: float


def load_pads(path: Path = ROOT / "config" / "site.toml") -> list[Pad]:
    s = load_toml(path)
    return [Pad(p["id"], p["name"], tuple(p["position_m"]), p["landing_zone_radius_m"]) for p in s["pad"]]


def check_geometry(geom: dict, veh: Vehicle, tol: float = 1e-9) -> list[str]:
    """The run's exported geometry against config/vehicle.toml, given the run's own CoM offset:
    the model is built from the vehicle file and moved by -offset, so the two must agree."""
    c = geom["com_offset_m"]
    bad = []
    legs = geom["leg_contact_body_m"]
    if len(legs) != veh.leg_count:
        bad.append(f"leg count {len(legs)} != {veh.leg_count}")
    # Plant::new and apply_dispersion: nominal (r cos, r sin, -(h + cz)) minus the lateral offset.
    for i, (got, nom) in enumerate(zip(legs, veh.legs_body())):
        want = (nom[0] - c[0], nom[1] - c[1], nom[2] - c[2])
        if max(abs(a - b) for a, b in zip(got, want)) > tol:
            bad.append(f"leg {i}: export {got} != vehicle.toml {want}")
    want_g = tuple(gp - ci for gp, ci in zip(veh.gimbal_point_m, c))
    if max(abs(a - b) for a, b in zip(geom["gimbal_point_body_m"], want_g)) > tol:
        bad.append(f"gimbal point {geom['gimbal_point_body_m']} != {want_g}")
    want_b = (-c[0], -c[1], -veh.com_height_m - c[2])
    if max(abs(a - b) for a, b in zip(geom["base_body_m"], want_b)) > tol:
        bad.append(f"base {geom['base_body_m']} != {want_b}")
    want_n = (-c[0], -c[1], veh.length_m - veh.com_height_m - c[2])
    if max(abs(a - b) for a, b in zip(geom["nose_body_m"], want_n)) > tol:
        bad.append(f"nose {geom['nose_body_m']} != {want_n}")
    return bad


# ---------------------------------------------------------------- logs

def read_columns(path: Path) -> dict[str, list[float]]:
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        cols: list[list[float]] = [[] for _ in head]
        for row in r:
            for i, v in enumerate(row):
                cols[i].append(float(v))
    return dict(zip(head, cols))


@dataclass
class Flight:
    """truth.csv, render.csv and render_geometry.json of one run, row-aligned."""
    t: list[float]
    truth: dict[str, list[float]]
    render: dict[str, list[float]]
    geometry: dict
    quats: list[Quat]
    summary: dict = field(default_factory=dict)
    events: list[dict] = field(default_factory=list)

    @property
    def t_end(self) -> float:
        return self.t[-1]

    @property
    def legs(self) -> int:
        return len(self.geometry["leg_contact_body_m"])


def load_flight(run_dir: Path) -> Flight:
    """A run directory of tools/sil/hs_sil.py (seed-0001/) flown with --render-export sim/render."""
    sim = run_dir / "sim"
    truth = read_columns(sim / "truth.csv")
    render = read_columns(sim / "render" / "render.csv")
    geometry = json.loads((sim / "render" / "render_geometry.json").read_text())
    if truth["tick"] != render["tick"]:
        raise ValueError("render.csv rows are not truth.csv's ticks")
    t = truth["met_s"]
    dts = {round(b - a, 9) for a, b in zip(t, t[1:])}
    if dts != {round(1.0 / geometry["log_hz"], 9)}:
        raise ValueError(f"truth rows are not uniformly {1.0 / geometry['log_hz']} s apart: {sorted(dts)[:5]}")
    quats = continuous([(w, x, y, z) for w, x, y, z in
                        zip(truth["q_w"], truth["q_x"], truth["q_y"], truth["q_z"])])
    summary = json.loads((sim / "summary.json").read_text()) if (sim / "summary.json").exists() else {}
    events = []
    if (run_dir / "events.csv").exists():
        with open(run_dir / "events.csv", newline="") as f:
            events = list(csv.DictReader(f))
    return Flight(t, truth, render, geometry, quats, summary, events)


# ---------------------------------------------------------------- resampling

def bracket(t_rows: list[float], t: float) -> tuple[int, float]:
    """Index i and fraction u with t = t_rows[i] + u (t_rows[i+1] - t_rows[i]), clamped to the log."""
    if t <= t_rows[0]:
        return 0, 0.0
    if t >= t_rows[-1]:
        return len(t_rows) - 2, 1.0
    i = bisect.bisect_right(t_rows, t) - 1
    return i, (t - t_rows[i]) / (t_rows[i + 1] - t_rows[i])


def lerp_col(col: list[float], i: int, u: float) -> float:
    return col[i] + (col[i + 1] - col[i]) * u


@dataclass
class Sample:
    """The flight at one instant, every field resampled from the logs."""
    t: float
    pos: Vec               # CoM, world [m]
    quat: Quat             # body to world
    vel: Vec               # CoM velocity, world [m/s]
    gimbal: tuple[float, float]  # actual gimbal angles [rad]
    thrust_n: float
    throttle: float
    mass_kg: float
    wind: Vec              # wind at the vehicle, world [m/s]
    altitude_m: float      # base-center height above the pad
    legs_in_contact: float
    mode: str              # of the row at or before t (a mode is not interpolated)
    engine_on: bool        # engine_on_cmd of the same row (the flight software's command)
    compressions: list[float]
    aero_n: Vec
    contact_n: Vec

    def nozzle_euler(self, misalignment) -> tuple[float, float, float]:
        """The gimbal node's Euler XYZ rotation: actual gimbal + the run's thrust misalignment."""
        return (self.gimbal[0] + misalignment[0], self.gimbal[1] + misalignment[1], 0.0)


def sample(f: Flight, t: float) -> Sample:
    i, u = bracket(f.t, t)
    tr, rd = f.truth, f.render
    L = lambda c: lerp_col(tr[c], i, u)  # noqa: E731
    R = lambda c: lerp_col(rd[c], i, u)  # noqa: E731
    mode_row = i + 1 if u >= 1.0 else i
    return Sample(
        t=t,
        pos=(L("pos_x_m"), L("pos_y_m"), L("pos_z_m")),
        quat=slerp(f.quats[i], f.quats[i + 1], u),
        vel=(L("vel_x_mps"), L("vel_y_mps"), L("vel_z_mps")),
        gimbal=(L("gimbal_x_rad"), L("gimbal_y_rad")),
        thrust_n=L("thrust_n"), throttle=L("throttle"), mass_kg=L("mass_kg"),
        wind=(L("wind_x_mps"), L("wind_y_mps"), L("wind_z_mps")),
        altitude_m=L("altitude_m"), legs_in_contact=tr["legs_in_contact"][mode_row],
        mode=MODES[int(tr["mode"][mode_row])],
        engine_on=tr["engine_on_cmd"][mode_row] > 0.5,
        compressions=[R(f"leg_compression_{k}_m") for k in range(f.legs)],
        aero_n=(R("aero_x_n"), R("aero_y_n"), R("aero_z_n")),
        contact_n=(R("contact_x_n"), R("contact_y_n"), R("contact_z_n")),
    )


def frame_times(t0: float, t1: float, fps: int = FPS) -> list[float]:
    """Video frame times from t0 up to and including t1 (at most), real time."""
    n = int(math.floor((t1 - t0) * fps + 1e-9)) + 1
    return [t0 + k / fps for k in range(n)]


# ---------------------------------------------------------------- derived, for the HUD and effects

def base_world(s: Sample, geom: dict) -> Vec:
    b = q_rotate(s.quat, geom["base_body_m"])
    return (s.pos[0] + b[0], s.pos[1] + b[1], s.pos[2] + b[2])


def gear_height(s: Sample, geom: dict) -> float:
    """Height of the lowest footpad above the pad surface [m]: each leg's contact point
    (render_geometry.json, body axes) in the world, raised by that leg's logged compression,
    as the footpads are drawn. On the ground the compression equals the contact point's depth,
    so this reads 0 where truth.csv's altitude_m (the base centre) reads about -0.01 m."""
    lows = []
    for p, c in zip(geom["leg_contact_body_m"], s.compressions):
        w = q_rotate(s.quat, p)
        lows.append(s.pos[2] + w[2] + c)
    return min(lows)


def distance_to_pad(s: Sample, geom: dict, pad: Pad) -> float:
    """Horizontal distance from the base center to the pad center [m] (what LAND_AT scores)."""
    b = base_world(s, geom)
    return math.hypot(b[0] - pad.position_m[0], b[1] - pad.position_m[1])


def first_contact_time(f: Flight, after: float = 3.0) -> float | None:
    """MET of the first truth row after `after` s with a leg on the ground (the touchdown)."""
    for t, n in zip(f.t, f.truth["legs_in_contact"]):
        if t > after and n > 0:
            return t
    return None


def liftoff_time(f: Flight) -> float | None:
    for t, n in zip(f.t, f.truth["legs_in_contact"]):
        if n == 0:
            return t
    return None


def wind_heading_deg(w) -> float:
    """Direction the wind blows toward, degrees clockwise from north (a windsock's heading)."""
    return math.degrees(math.atan2(w[0], w[1])) % 360.0


def wind_from_deg(w) -> float:
    """Meteorological direction the wind comes from, degrees clockwise from north."""
    return (wind_heading_deg(w) + 180.0) % 360.0
