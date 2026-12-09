"""The replay files of docs/nav.md section 10 in Python, as crates/hs-sensorlog reads and writes them.

* Sensor replay logs (`.hssens`, section 10.1). Every packet is decoded as
  strictly as the generated codecs decode it (crates/hs-msgs/src/wire.rs:
  size, primary header, APID, data length, CRC-16/CCITT-FALSE; a bool byte
  other than 0 or 1 is an error), so a log that hs-nav-replay refuses is
  refused here too. Logs can also be written, for tests and for the reference
  vector's sensor stream (vector_log.py).
* Nav output files (`.hsnav`, section 10.2), written by replay_ref.py.

Packet layouts are read from interface/messages.toml, the file the codecs are
generated from; the writer's SCHEMA_HASH is the one msggen records in
interface/golden/vectors.toml.
"""

from __future__ import annotations

import binascii
import struct
import tomllib
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
MESSAGES = ROOT / "interface" / "messages.toml"
GOLDEN = ROOT / "interface" / "golden" / "vectors.toml"

FILE_HEADER_SIZE = 64
SENSOR_LOG_MAGIC = b"HSSNS\0\r\n"
SENSOR_LOG_VERSION = 2  # 2: three units of each sensor kind per SensorFrame (protocol 4)
NAV_OUTPUT_MAGIC = b"HSNAV\0\r\n"
NAV_OUTPUT_VERSION = 2  # 2: 19 error states (GNSS and altimeter biases)
MAX_DATAGRAM_SIZE = 1024  # largest record a sensor log may hold (section 10.1)

# Nav output implementation codes (section 10.2).
UNSPECIFIED = 0
FSW_CPP = 1
RUST = 2
PYTHON_REFERENCE = 3
IMPLEMENTATION_NAMES = {UNSPECIFIED: "unspecified", FSW_CPP: "fsw C++", RUST: "Rust",
                        PYTHON_REFERENCE: "Python reference"}

# CCSDS space packet framing (docs/icd.md).
PRIMARY_HEADER = 6
SECONDARY_HEADER = 16
CRC_SIZE = 2
APID_MASK = 0x07FF
SEQ_COUNT_MASK = 0x3FFF

ERROR_STATES = 19
STATE_NUMBERS = 20  # the nominal state: q has 4 numbers, its error 3
COVARIANCE_ENTRIES = ERROR_STATES * (ERROR_STATES + 1) // 2
NAV_COUNTS = 11
# tick, met_us, nav_status, fused_met_us, state, covariance, counts.
NAV_RECORD = struct.Struct(f">QQBQ{STATE_NUMBERS}d{COVARIANCE_ENTRIES}d{NAV_COUNTS}I")
NAV_RECORD_SIZE = NAV_RECORD.size  # 1749

_SENSOR_HEADER = struct.Struct(">8sHH4sQQQQIIQ")
_NAV_HEADER = struct.Struct(">8sHH4sQQQQQ8s")
_SCALARS = {"f64": "d", "f32": "f", "u64": "Q", "u32": "I", "u16": "H", "u8": "B",
            "i64": "q", "i32": "i", "i16": "h", "i8": "b", "bool": "B"}


class FormatError(ValueError):
    """A replay file is malformed."""


class DecodeError(ValueError):
    """A packet is not a valid instance of its message (the codec's DecodeError)."""


def fnv1a64(data: bytes) -> int:
    """FNV-1a 64 over `data` (the sensor_log_hash of a nav output header)."""
    h = 0xCBF29CE484222325
    for b in data:
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def config_hash(data: bytes) -> int:
    """Hash of a configuration file (docs/icd.md section 11.3): FNV-1a 64 with CR LF read as LF."""
    return fnv1a64(data.replace(b"\r\n", b"\n"))


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF), the packet trailer."""
    return binascii.crc_hqx(data, 0xFFFF)


def schema_hash() -> int:
    """SCHEMA_HASH of the packet codecs generated from interface/messages.toml."""
    with open(GOLDEN, "rb") as f:
        return int(tomllib.load(f)["schema_hash"], 16)


def protocol_version() -> int:
    """meta.protocol_version of interface/messages.toml."""
    with open(MESSAGES, "rb") as f:
        return int(tomllib.load(f)["meta"]["protocol_version"])


# --------------------------------------------------------------------------
# Packets
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class MessageLayout:
    """Wire layout of one fixed-size message of interface/messages.toml."""

    name: str
    apid: int
    type_bit: int  # 0 telemetry, 1 telecommand
    fields: tuple  # (name, type, count)
    payload: struct.Struct

    @property
    def packet_size(self) -> int:
        return PRIMARY_HEADER + SECONDARY_HEADER + self.payload.size + CRC_SIZE


def message_layout(name: str = "SensorFrame") -> MessageLayout:
    """The layout of message `name` from interface/messages.toml (scalar, bool and array fields)."""
    with open(MESSAGES, "rb") as f:
        doc = tomllib.load(f)
    msg = next(m for m in doc["message"] if m["name"] == name)
    fields = []
    fmt = ">"
    for fd in msg["fields"]:
        t, n = fd["type"], 1
        if "[" in t:
            t, rest = t.split("[")
            n = int(rest.rstrip("]"))
        if t not in _SCALARS:
            raise ValueError(f"{name}.{fd['name']}: type {t} is not supported here")
        fields.append((fd["name"], t, n))
        fmt += f"{n}{_SCALARS[t]}" if n > 1 else _SCALARS[t]
    type_bit = {"tm": 0, "tc": 1}[msg["packet_type"]]
    return MessageLayout(name, int(msg["apid"]), type_bit, tuple(fields), struct.Struct(fmt))


def decode_packet(layout: MessageLayout, pkt: bytes) -> dict:
    """{"tick", "met_us", every field} of one packet, checked like check_packet and the generated decoder."""
    if len(pkt) != layout.packet_size:
        raise DecodeError("wrong packet size")
    word0, word1, data_len = struct.unpack_from(">HHH", pkt, 0)
    if word0 >> 13 != 0:
        raise DecodeError("bad CCSDS version")
    if (word0 >> 12) & 1 != layout.type_bit:
        raise DecodeError("wrong packet type")
    if word0 & 0x0800 == 0:
        raise DecodeError("no secondary header")
    if word0 & APID_MASK != layout.apid:
        raise DecodeError("wrong APID")
    if word1 >> 14 != 0b11:
        raise DecodeError("bad sequence flags")
    if data_len != len(pkt) - PRIMARY_HEADER - 1:
        raise DecodeError("bad data length")
    body = len(pkt) - CRC_SIZE
    if crc16_ccitt_false(pkt[:body]) != struct.unpack_from(">H", pkt, body)[0]:
        raise DecodeError("bad CRC")
    tick, met_us = struct.unpack_from(">QQ", pkt, PRIMARY_HEADER)
    values = layout.payload.unpack_from(pkt, PRIMARY_HEADER + SECONDARY_HEADER)
    frame = {"tick": tick, "met_us": met_us}
    i = 0
    for name, t, n in layout.fields:
        v = values[i : i + n]
        i += n
        if t == "bool":
            if any(b > 1 for b in v):
                raise DecodeError("bad bool value")
            v = tuple(b == 1 for b in v)
        frame[name] = list(v) if n > 1 else v[0]
    return frame


# The single-unit SensorFrame fields of the stage-2 filter (docs/nav.md section 11.1) and how
# each is stored per unit on the wire since protocol 4: 3 = a vector of 3 components per unit
# (unit-major: unit u, axis i at index 3u + i), 1 = one value per unit.
UNITS = 3
UNIT_FIELDS = {
    "imu_specific_force_mps2": 3, "imu_angular_rate_radps": 3, "imu_valid": 1,
    "gnss_position_m": 3, "gnss_velocity_mps": 3, "gnss_valid": 1, "gnss_fix_count": 1,
    "gnss_time_met_us": 1, "altimeter_range_m": 1, "altimeter_valid": 1, "altimeter_count": 1,
    "altimeter_time_met_us": 1,
}


def unit_view(wire: dict, unit: int = 0) -> dict:
    """The single-unit frame of the stage-2 filter (section 11.1) for unit `unit` (0 = A) of
    each kind of a decoded SensorFrame: what fsw and hs-nav read with management off."""
    out = {"tick": wire["tick"], "met_us": wire["met_us"]}
    for name, n in UNIT_FIELDS.items():
        v = wire[name]
        out[name] = list(v[n * unit : n * unit + 3]) if n == 3 else v[unit]
    return out


def to_wire(frame: dict) -> dict:
    """The SensorFrame fields whose units A, B and C all carry the single-unit `frame` (the
    stage-3 sim stub's layout); fields `frame` lacks, such as the leg switches, stay absent
    and encode as zero."""
    out = {k: v for k, v in frame.items() if k not in UNIT_FIELDS}
    for name, n in UNIT_FIELDS.items():
        if name not in frame:
            continue
        v = frame[name]
        out[name] = list(v) * UNITS if n == 3 else [v] * UNITS
    return out


def encode_packet(layout: MessageLayout, frame: dict, seq_count: int = 0) -> bytes:
    """One packet of `frame` ({"tick", "met_us", fields}); fields it lacks are zero."""
    values = []
    for name, t, n in layout.fields:
        v = frame.get(name, [0] * n if n > 1 else 0)
        v = list(v) if n > 1 else [v]
        if len(v) != n:
            raise ValueError(f"{layout.name}.{name}: {len(v)} values, expected {n}")
        values += [int(bool(e)) for e in v] if t == "bool" else v
    size = layout.packet_size
    word0 = (layout.type_bit << 12) | 0x0800 | layout.apid
    word1 = 0xC000 | (seq_count & SEQ_COUNT_MASK)
    body = struct.pack(">HHHQQ", word0, word1, size - PRIMARY_HEADER - 1, frame["tick"], frame["met_us"])
    body += layout.payload.pack(*values)
    return body + struct.pack(">H", crc16_ccitt_false(body))


# --------------------------------------------------------------------------
# Sensor replay log (section 10.1)
# --------------------------------------------------------------------------


@dataclass
class SensorLogHeader:
    protocol_version: int
    schema_hash: int
    vehicle_hash: int
    site_hash: int
    seed: int = 0
    physics_rate_hz: int = 0
    fsw_rate_divider: int = 0
    scenario_hash: int = 0

    def encode(self) -> bytes:
        return _SENSOR_HEADER.pack(
            SENSOR_LOG_MAGIC, SENSOR_LOG_VERSION, self.protocol_version, bytes(4), self.schema_hash,
            self.vehicle_hash, self.site_hash, self.seed, self.physics_rate_hz, self.fsw_rate_divider,
            self.scenario_hash,
        )

    @staticmethod
    def decode(data: bytes) -> "SensorLogHeader":
        if len(data) < FILE_HEADER_SIZE:
            raise FormatError("bad file header: file shorter than its header")
        (magic, version, protocol, reserved, schema, vehicle, site, seed, rate, divider,
         scenario) = _SENSOR_HEADER.unpack_from(data, 0)
        if magic != SENSOR_LOG_MAGIC:
            raise FormatError("bad file header: not a sensor log (magic)")
        if version != SENSOR_LOG_VERSION:
            raise FormatError(f"bad file header: sensor log version {version}, this tool reads "
                              f"{SENSOR_LOG_VERSION}")
        if reserved != bytes(4):
            raise FormatError("bad file header: reserved bytes 12..16 are not zero")
        return SensorLogHeader(protocol, schema, vehicle, site, seed, rate, divider, scenario)


def read_sensor_log(data: bytes, layout: MessageLayout | None = None,
                    per_unit: bool = False) -> tuple[SensorLogHeader, list[dict]]:
    """The header and the decoded SensorFrames of a whole sensor log: the single-unit view of
    unit A (unit_view) unless `per_unit`, which returns every wire field."""
    layout = layout or message_layout("SensorFrame")
    header = SensorLogHeader.decode(data)
    frames = []
    at = FILE_HEADER_SIZE
    while at + 2 <= len(data):
        (n,) = struct.unpack_from(">H", data, at)
        if n == 0 or n > MAX_DATAGRAM_SIZE:
            raise FormatError(f"bad record at byte {at}: length {n}")
        if at + 2 + n > len(data):
            break  # a truncated last record ends the file: the recorder was stopped
        try:
            frame = decode_packet(layout, data[at + 2 : at + 2 + n])
            frames.append(frame if per_unit or layout.name != "SensorFrame" else unit_view(frame))
        except DecodeError as e:
            raise FormatError(f"record {len(frames)} at byte {at}: not a valid {layout.name} ({e})") from None
        at += 2 + n
    return header, frames


def encode_sensor_log(header: SensorLogHeader, packets) -> bytes:
    """A sensor log of `header` and the given packets."""
    out = [header.encode()]
    for p in packets:
        if not 0 < len(p) <= MAX_DATAGRAM_SIZE:
            raise ValueError("bad packet length")
        out.append(struct.pack(">H", len(p)) + p)
    return b"".join(out)


# --------------------------------------------------------------------------
# Nav output (section 10.2)
# --------------------------------------------------------------------------


@dataclass
class NavOutputHeader:
    implementation: int
    sensor_log_hash: int
    vehicle_hash: int
    site_hash: int
    nav_hash: int
    schema_hash: int

    def encode(self) -> bytes:
        return _NAV_HEADER.pack(
            NAV_OUTPUT_MAGIC, NAV_OUTPUT_VERSION, self.implementation, bytes(4), self.sensor_log_hash,
            self.vehicle_hash, self.site_hash, self.nav_hash, self.schema_hash, bytes(8),
        )

    @staticmethod
    def decode(data: bytes) -> "NavOutputHeader":
        if len(data) < FILE_HEADER_SIZE:
            raise FormatError("bad file header: file shorter than its header")
        (magic, version, implementation, r1, log, vehicle, site, nav, schema,
         r2) = _NAV_HEADER.unpack_from(data, 0)
        if magic != NAV_OUTPUT_MAGIC:
            raise FormatError("bad file header: not a nav output file (magic)")
        if version != NAV_OUTPUT_VERSION:
            raise FormatError(f"bad file header: nav output version {version}, this tool reads "
                              f"{NAV_OUTPUT_VERSION}")
        if r1 != bytes(4) or r2 != bytes(8):
            raise FormatError("bad file header: reserved bytes are not zero")
        return NavOutputHeader(implementation, log, vehicle, site, nav, schema)


def encode_nav_record(r) -> bytes:
    """The 1749 bytes of a record with the fields of hs_nav_ref.NavRecord (counters are u32)."""
    return NAV_RECORD.pack(
        r.tick, r.met_us, r.nav_status, r.fused_met_us, *r.state, *r.covariance,
        *(c & 0xFFFFFFFF for c in r.counts),
    )


def read_nav_output(data: bytes) -> tuple[NavOutputHeader, list[dict]]:
    """The header and the records of a whole nav output file; a partial record is an error."""
    header = NavOutputHeader.decode(data)
    body = len(data) - FILE_HEADER_SIZE
    if body % NAV_RECORD_SIZE:
        raise FormatError(f"partial record at byte {FILE_HEADER_SIZE + body - body % NAV_RECORD_SIZE}")
    records = []
    for at in range(FILE_HEADER_SIZE, len(data), NAV_RECORD_SIZE):
        v = NAV_RECORD.unpack_from(data, at)
        c = 4 + STATE_NUMBERS  # the first covariance entry
        records.append({
            "tick": v[0], "met_us": v[1], "nav_status": v[2], "fused_met_us": v[3],
            "state": list(v[4:c]), "covariance": list(v[c : c + COVARIANCE_ENTRIES]),
            "counts": list(v[c + COVARIANCE_ENTRIES :]),
        })
    return header, records
