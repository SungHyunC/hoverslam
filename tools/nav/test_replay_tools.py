"""Tests of the Python side of the navigation cross-check (docs/nav.md section 10.3):
navfiles.py, replay_ref.py, vector_log.py, conformance_logs.py, synthetic_logs.py,
crosscheck.py and the variant configuration.

    python3 -m unittest discover -s tools/nav -v

CrosscheckEndToEndTest runs crosscheck.py on the release builds of
hs-nav-replay and hs-nav-compare, and is skipped where they are not built:
it looks in $HS_NAV_BIN, then $CARGO_TARGET_DIR/release, then
$HS_BUILD_ROOT/target/release (scripts/env.sh), then target/release. One of
its tests adds fsw's hs-fsw-nav-replay: $HS_FSW_NAV_REPLAY, else
$HS_BUILD_ROOT/fsw-release/hs-fsw-nav-replay, and is skipped without it.
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import math
import os
import shlex
import struct
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import conformance_logs  # noqa: E402
import crosscheck  # noqa: E402
import hs_nav_ref as ref  # noqa: E402
import make_reference_vector_mm as mm_vector  # noqa: E402
import navfiles  # noqa: E402
import replay_ref  # noqa: E402
import synthetic_logs  # noqa: E402
import vector_log  # noqa: E402

ROOT = HERE.parent.parent
VARIANT = HERE / "testdata" / "variant"
# Bytes of one sensor-log record: the length prefix and a SensorFrame packet.
RECORD = 2 + navfiles.message_layout("SensorFrame").packet_size
FAKE_IMPL = HERE / "testdata" / "fake_impl.py"


def load_vector() -> dict:
    return json.loads(vector_log.VECTOR.read_text(encoding="utf-8"))


def rust_tools() -> tuple[Path, Path] | None:
    """The release hs-nav-replay and hs-nav-compare: in $HS_NAV_BIN if set (then the tests run, and fail
    if they are not there), else in the first build directory that has both, else None."""
    exe = ".exe" if os.name == "nt" else ""
    if os.environ.get("HS_NAV_BIN"):
        d = Path(os.environ["HS_NAV_BIN"])
        return d / f"hs-nav-replay{exe}", d / f"hs-nav-compare{exe}"
    dirs = [Path(os.environ[v]) / sub for v, sub in (("CARGO_TARGET_DIR", "release"),
                                                     ("HS_BUILD_ROOT", "target/release")) if os.environ.get(v)]
    dirs.append(ROOT / "target" / "release")
    for d in dirs:
        tools = (d / f"hs-nav-replay{exe}", d / f"hs-nav-compare{exe}")
        if all(t.is_file() for t in tools):
            return tools
    return None


RUST_TOOLS = rust_tools()


def cpp_tool() -> Path | None:
    """fsw's hs-fsw-nav-replay: $HS_FSW_NAV_REPLAY if set (then the test runs, and fails if it is not
    there), else $HS_BUILD_ROOT/fsw-release/hs-fsw-nav-replay if it is built, else None."""
    if os.environ.get("HS_FSW_NAV_REPLAY"):
        return Path(os.environ["HS_FSW_NAV_REPLAY"])
    if os.environ.get("HS_BUILD_ROOT"):
        tool = Path(os.environ["HS_BUILD_ROOT"]) / "fsw-release" / "hs-fsw-nav-replay"
        if tool.is_file():
            return tool
    return None


CPP_TOOL = cpp_tool()


def with_crc(pkt: bytearray) -> bytearray:
    pkt[-2:] = struct.pack(">H", navfiles.crc16_ccitt_false(bytes(pkt[:-2])))
    return pkt


class FormatTest(unittest.TestCase):
    def test_hashes(self):
        self.assertEqual(navfiles.fnv1a64(b""), 0xCBF29CE484222325)
        self.assertEqual(navfiles.fnv1a64(b"a"), 0xAF63DC4C8601EC8C)
        self.assertEqual(navfiles.config_hash(b"a = 1\r\nb = 2\r\n"), navfiles.config_hash(b"a = 1\nb = 2\n"))
        self.assertNotEqual(navfiles.config_hash(b"a\r"), navfiles.config_hash(b"a"))
        self.assertEqual(navfiles.config_hash(b"\r\r\n"), navfiles.fnv1a64(b"\r\n"))
        self.assertEqual(navfiles.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_layout_and_hashes_match_the_generated_codecs(self):
        text = (ROOT / "crates" / "hs-msgs" / "src" / "generated.rs").read_text(encoding="utf-8")
        self.assertIn(f"pub const SCHEMA_HASH: u64 = 0x{navfiles.schema_hash():016X};", text)
        self.assertIn(f"pub const PROTOCOL_VERSION: u16 = {navfiles.protocol_version()};", text)
        layout = navfiles.message_layout("SensorFrame")
        self.assertIn(f"APID 0x{layout.apid:03X}, {layout.packet_size} bytes.", text)
        self.assertEqual(navfiles.NAV_RECORD_SIZE, 1749)
        self.assertEqual((navfiles.ERROR_STATES, navfiles.STATE_NUMBERS), (ref.N, ref.STATE_NUMBERS))

    def test_packets_round_trip(self):
        layout = navfiles.message_layout("SensorFrame")
        frame = load_vector()["frames"][300]
        wire = navfiles.decode_packet(layout, navfiles.encode_packet(layout, navfiles.to_wire(frame),
                                                                     seq_count=0x4005))
        self.assertEqual(wire["engine_chamber_pressure_pa"], 0.0)
        self.assertEqual(wire["gimbal_angle_meas_rad"], [0.0, 0.0])
        self.assertEqual(wire["leg_contact"], [False] * 8)
        self.assertEqual(wire["imu_count"], [0] * 3)
        for unit in range(navfiles.UNITS):
            self.assertEqual(navfiles.unit_view(wire, unit), frame, unit)

    def test_decoding_is_as_strict_as_the_generated_codec(self):
        layout = navfiles.message_layout("SensorFrame")
        good = bytearray(navfiles.encode_packet(layout, navfiles.to_wire(load_vector()["frames"][10]),
                                                seq_count=7))
        navfiles.decode_packet(layout, bytes(good))

        def bad(edit, recompute_crc=True):
            pkt = bytearray(good)
            edit(pkt)
            if recompute_crc:
                with_crc(pkt)
            with self.assertRaises(navfiles.DecodeError):
                navfiles.decode_packet(layout, bytes(pkt))

        def set_u16(at, value):
            return lambda p: p.__setitem__(slice(at, at + 2), struct.pack(">H", value))

        word0, word1, data_len = struct.unpack_from(">HHH", good, 0)
        bad(lambda p: p.__setitem__(30, p[30] ^ 1), recompute_crc=False)  # CRC
        bad(set_u16(0, word0 | 0x2000))  # CCSDS version
        bad(set_u16(0, word0 | 0x1000))  # telecommand
        bad(set_u16(0, word0 & ~0x0800))  # no secondary header
        bad(set_u16(0, word0 ^ 0x0001))  # another APID
        bad(set_u16(2, word1 & 0x7FFF))  # sequence flags
        bad(set_u16(4, data_len + 1))  # data length
        for name in ("imu_valid", "gnss_valid", "altimeter_valid", "leg_contact"):  # the bools
            for unit in (0, 2):
                at = conformance_logs._bool_offset(layout, name) + unit
                bad(lambda p, o=at: p.__setitem__(o, 2))
        with self.assertRaises(navfiles.DecodeError):
            navfiles.decode_packet(layout, bytes(good) + b"\0")

    def test_sensor_log_records(self):
        vector = load_vector()
        log = vector_log.vector_sensor_log(vector)
        n = len(vector["frames"])
        record = 2 + navfiles.message_layout("SensorFrame").packet_size
        self.assertEqual(len(log), navfiles.FILE_HEADER_SIZE + n * record)
        # A truncated last record (or length prefix) ends the log.
        self.assertEqual(len(navfiles.read_sensor_log(log[:-3])[1]), n - 1)
        self.assertEqual(len(navfiles.read_sensor_log(log[: len(log) - record + 1])[1]), n - 1)
        # A record of length 0 or above 1024, or an invalid packet, is an error.
        for length in (0, 1025):
            data = log[: navfiles.FILE_HEADER_SIZE + record] + struct.pack(">H", length) + bytes(2000)
            with self.assertRaisesRegex(navfiles.FormatError, f"length {length}"):
                navfiles.read_sensor_log(data)
        data = bytearray(log)
        data[navfiles.FILE_HEADER_SIZE + 5 * record + 40] ^= 1
        with self.assertRaisesRegex(navfiles.FormatError, "record 5 at byte"):
            navfiles.read_sensor_log(bytes(data))
        # The header: magic, version, reserved bytes.
        for at in (0, 9, 13):
            data = bytearray(log)
            data[at] ^= 1
            with self.assertRaises(navfiles.FormatError):
                navfiles.read_sensor_log(bytes(data))

    def test_nav_output(self):
        h = navfiles.NavOutputHeader(navfiles.PYTHON_REFERENCE, 1, 2, 3, 4, 5)
        data = h.encode()
        self.assertEqual(len(data), navfiles.FILE_HEADER_SIZE)
        self.assertEqual(navfiles.NavOutputHeader.decode(data), h)
        self.assertEqual(navfiles.read_nav_output(data), (h, []))
        with self.assertRaisesRegex(navfiles.FormatError, "partial record"):
            navfiles.read_nav_output(data + bytes(navfiles.NAV_RECORD_SIZE - 1))
        bad = bytearray(data)
        bad[60] = 1
        with self.assertRaisesRegex(navfiles.FormatError, "reserved"):
            navfiles.NavOutputHeader.decode(bytes(bad))
        # Version 1 (15 error states, 1157-byte records) and any other version are refused.
        self.assertEqual(navfiles.NAV_OUTPUT_VERSION, 2)
        for version in (1, 3):
            old = bytearray(data)
            old[8:10] = struct.pack(">H", version)
            with self.assertRaisesRegex(navfiles.FormatError, f"nav output version {version}, this tool reads 2"):
                navfiles.read_nav_output(bytes(old) + bytes(navfiles.NAV_RECORD_SIZE))


class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vector = load_vector()
        cls.log = vector_log.vector_sensor_log(cls.vector)
        # The vector's params, not the repository's files (docs/nav.md section 11.1).
        hashes = cls.vector["config_hashes"]
        cls.config = replay_ref.Config(
            ref.Params.from_dict(cls.vector["params"]),
            *(int(hashes[k], 16) for k in ("vehicle", "site", "nav")),
        )

    def test_the_vector_log_holds_the_vector_frames(self):
        header, frames = navfiles.read_sensor_log(self.log)
        hashes = self.vector["config_hashes"]
        self.assertEqual(header.vehicle_hash, int(hashes["vehicle"], 16))
        self.assertEqual(header.site_hash, int(hashes["site"], 16))
        self.assertEqual(header.schema_hash, navfiles.schema_hash())
        self.assertEqual(len(frames), len(self.vector["frames"]))
        for got, want in zip(frames, self.vector["frames"]):
            self.assertEqual({k: got[k] for k in want}, want)

    def test_replay_reproduces_the_vector_bit_for_bit(self):
        out = io.BytesIO()
        stats = replay_ref.replay(self.log, self.config, out)
        self.assertEqual(stats.warnings, [])
        self.assertEqual((stats.frames, stats.ignored), (len(self.vector["frames"]), 1))
        header, records = navfiles.read_nav_output(out.getvalue())
        hashes = self.vector["config_hashes"]
        self.assertEqual(header, navfiles.NavOutputHeader(
            navfiles.PYTHON_REFERENCE, navfiles.fnv1a64(self.log), int(hashes["vehicle"], 16),
            int(hashes["site"], 16), int(hashes["nav"], 16), navfiles.schema_hash(),
        ))
        expected = self.vector["expected"]
        self.assertEqual(len(records), len(expected))
        for n, (got, want) in enumerate(zip(records, expected)):
            for k in ("tick", "met_us", "nav_status", "fused_met_us", "counts"):
                self.assertEqual(got[k], want[k], f"frame {n}: {k}")
            state = f">{navfiles.STATE_NUMBERS}d"
            cov = f">{navfiles.COVARIANCE_ENTRIES}d"
            self.assertEqual(struct.pack(state, *got["state"]), struct.pack(state, *want["state"]), f"frame {n}")
            self.assertEqual(struct.pack(cov, *got["covariance"]), struct.pack(cov, *want["covariance"]),
                             f"frame {n}")

    def test_replay_warns_about_a_log_of_another_configuration(self):
        data = bytearray(self.log[: navfiles.FILE_HEADER_SIZE + 20 * RECORD])
        data[31] ^= 1  # vehicle.toml hash
        stats = replay_ref.replay(bytes(data), self.config, io.BytesIO())
        self.assertEqual(len(stats.warnings), 1)
        self.assertIn("vehicle.toml", stats.warnings[0])

    def test_command_line(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stderr(io.StringIO()):
            d = Path(tmp)
            log = d / "sensors.hssens"
            log.write_bytes(self.log[: navfiles.FILE_HEADER_SIZE + 50 * RECORD])
            out = d / "python.hsnav"
            self.assertEqual(replay_ref.main([str(log), str(out), "-q", "--stats", str(d / "s.json")]), 0)
            header, records = navfiles.read_nav_output(out.read_bytes())
            self.assertEqual(len(records), 50)
            self.assertEqual(json.loads((d / "s.json").read_text(encoding="utf-8"))["frames"], 50)
            # An invalid packet: exit 1 and no output.
            bad = bytearray(log.read_bytes())
            bad[navfiles.FILE_HEADER_SIZE + 3 * RECORD + 50] ^= 1
            log.write_bytes(bytes(bad))
            out.unlink()
            self.assertEqual(replay_ref.main([str(log), str(out), "-q"]), 1)
            self.assertFalse(out.exists())
            self.assertFalse((d / "python.hsnav.partial").exists())
            # A missing log or an invalid configuration: exit 2.
            self.assertEqual(replay_ref.main([str(d / "none.hssens"), str(out)]), 2)
            nav = d / "nav.toml"
            nav.write_text("", encoding="utf-8")
            self.assertEqual(replay_ref.main([str(log), str(out), "--nav", str(nav)]), 2)
            # Stats that cannot be written fail the replay before the output appears.
            good = d / "good.hssens"
            good.write_bytes(self.log[: navfiles.FILE_HEADER_SIZE + 50 * RECORD])
            self.assertEqual(replay_ref.main([str(good), str(out), "-q", "--stats", str(d / "no" / "s.json")]), 1)
            self.assertFalse(out.exists())
            self.assertFalse((d / "python.hsnav.partial").exists())
            # An unexpected exception is exit 3, never 1 (a refusal), and leaves nothing behind.
            stats = d / "s3.json"
            with mock.patch.object(replay_ref, "replay", side_effect=ZeroDivisionError("a bug")):
                self.assertEqual(replay_ref.main([str(good), str(out), "-q", "--stats", str(stats)]), 3)
            self.assertFalse(out.exists())
            self.assertFalse(stats.exists())
            self.assertFalse((d / "python.hsnav.partial").exists())


class ManagedReplayTest(unittest.TestCase):
    """replay_ref.py with management on (docs/nav.md section 12): the vector's tilt case."""

    def test_the_management_records_are_the_vectors(self):
        raw = json.loads(mm_vector.OUT.read_text(encoding="utf-8"))
        (case_raw,) = [c for c in raw["cases"] if c["name"] == "tilt"]
        repository = {k: ROOT / "config" / f"{k}.toml" for k in ("vehicle", "site", "nav")}
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stderr(io.StringIO()) as err:
            d = Path(tmp)
            (case,) = [c for c in crosscheck.mm_vector_cases(d, repository) if c.name.endswith("/tilt")]
            out, stats, management = d / "python.hsnav", d / "s.json", d / "m.jsonl"
            argv = ["--nav", str(case.config["nav"]), "--stats", str(stats), "--management", str(management),
                    str(case.log), str(out)]
            self.assertEqual(replay_ref.main(argv), 0)
            got, _ = crosscheck.read_management(management)
            self.assertEqual(crosscheck.compare_management(case_raw["expected"]["management"], got),
                             {"identical": True, "records": len(case_raw["frames"])})
            events = json.loads(stats.read_text(encoding="utf-8"))["management"]["events"]
            self.assertEqual([(e["frame"], e["event"], e["value"]) for e in events],
                             [(e["frame"], e["event"], e["value"]) for e in case_raw["expected"]["events"]])
            self.assertIn("management event at met 2020000 us: SENSOR_ISOLATED 212", err.getvalue())
            # Management off: an empty --management file and no management in the stats.
            self.assertEqual(replay_ref.main(["-q", "--stats", str(stats), "--management", str(management),
                                              str(case.log), str(out)]), 0)
            self.assertEqual(management.read_text(encoding="utf-8"), "")
            self.assertIsNone(json.loads(stats.read_text(encoding="utf-8"))["management"])
            # A failed replay leaves no management file.
            self.assertEqual(replay_ref.main(["-q", "--management", str(management), str(d / "none.hssens"),
                                              str(out)]), 2)
            bad = bytearray(case.log.read_bytes())
            bad[navfiles.FILE_HEADER_SIZE + 3 * RECORD + 50] ^= 1
            (d / "bad.hssens").write_bytes(bytes(bad))
            management.unlink()
            self.assertEqual(replay_ref.main(["-q", "--nav", str(case.config["nav"]), "--management",
                                              str(management), str(d / "bad.hssens"), str(out)]), 1)
            self.assertFalse(management.exists())
            self.assertFalse((d / "m.jsonl.partial").exists())


class CrosscheckTest(unittest.TestCase):
    def test_case_names(self):
        self.assertEqual(crosscheck.case_name(Path("seed-0001/sim/sensors.hssens")), "seed-0001")
        self.assertEqual(crosscheck.case_name(Path("landing/seed-0002/sim/sensors.hssens")), "landing/seed-0002")
        self.assertEqual(crosscheck.case_name(Path("flights/a.hssens")), "flights/a")

    def test_find_logs(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            for rel in ("sil/seed-0001/sim/sensors.hssens", "sil/seed-0002/sim/sensors.hssens", "x/a.hssens"):
                (d / rel).parent.mkdir(parents=True, exist_ok=True)
                (d / rel).write_bytes(b"")
            cases = crosscheck.find_logs([d / "sil", d / "sil" / "seed-0001", d / "x" / "a.hssens"])
            self.assertEqual([c.name for c in cases], ["seed-0001", "seed-0002", "seed-0001-2", "a"])
            with self.assertRaises(FileNotFoundError):
                crosscheck.find_logs([d / "x" / "none"])
            with self.assertRaises(FileNotFoundError):
                crosscheck.find_logs([d / "sil" / "seed-0001" / "sim" / "nothing-here"])

    def test_the_management_cases_set_their_nav_toml_keys(self):
        text = crosscheck.managed_nav(ROOT / "config" / "nav.toml",
                                      {"gnss_management": {"position_threshold_m": [0.3, 0.3, 1.0]}})
        nav = tomllib.loads(text)
        self.assertIs(nav["management"]["enabled"], True)
        self.assertEqual(nav["gnss_management"]["position_threshold_m"], [0.3, 0.3, 1.0])
        # Only that section's key: the altimeter's threshold_m and the rest are unchanged.
        base = tomllib.loads((ROOT / "config" / "nav.toml").read_text(encoding="utf-8"))
        base["management"]["enabled"] = True
        base["gnss_management"]["position_threshold_m"] = [0.3, 0.3, 1.0]
        self.assertEqual(nav, base)
        with self.assertRaises(KeyError):
            crosscheck.set_toml_key(text, "gnss_management", "no_such_key", 1)

    def test_management_events_are_read_from_either_tools_warnings(self):
        stderr = ("replay_ref: warning: the log was recorded with another vehicle.toml\n"
                  "replay_ref: warning: management at met 2950000 us: GNSS_CALIBRATED 0.708748\n"
                  "hs-fsw-nav-replay: warning: management at met 5120000 us: SENSOR_ISOLATED 111\n")
        self.assertEqual(crosscheck.management_events(stderr),
                         ["management at met 2950000 us: GNSS_CALIBRATED 0.708748",
                          "management at met 5120000 us: SENSOR_ISOLATED 111"])

    def test_impl_command_lines(self):
        config = {"vehicle": Path("v.toml"), "site": Path("s.toml"), "nav": Path("n.toml")}
        impl = crosscheck.parse_impl("cpp=build/fsw nav-replay")
        self.assertEqual(
            impl.argv(Path("l.hssens"), Path("o.hsnav"), Path("s.json"), config),
            ["build/fsw", "nav-replay", "--vehicle", "v.toml", "--site", "s.toml", "--nav", "n.toml",
             "l.hssens", "o.hsnav"],
        )
        impl = crosscheck.parse_impl("cpp=tool --in {log} --out {output} --nav-config {nav}")
        self.assertEqual(
            impl.argv(Path("l.hssens"), Path("o.hsnav"), Path("s.json"), config),
            ["tool", "--in", "l.hssens", "--out", "o.hsnav", "--nav-config", "n.toml"],
        )
        # Braces in the paths, and placeholders inside them, stay as they are.
        impl = crosscheck.parse_impl("cpp=tool {log} {output} --x={other} {nav}")
        self.assertEqual(
            impl.argv(Path("a{nav}.hssens"), Path("o{}.hsnav"), Path("s.json"), {**config, "nav": Path("{n}.toml")}),
            ["tool", "a{nav}.hssens", "o{}.hsnav", "--x={other}", "{n}.toml"],
        )
        self.assertFalse(impl.management)
        # Management records: declared with +management (then --management PATH before the log on
        # the management vector's logs), or by a {management} placeholder.
        impl = crosscheck.parse_impl("cpp+management=build/fsw")
        self.assertTrue(impl.management)
        self.assertEqual(
            impl.argv(Path("l.hssens"), Path("o.hsnav"), Path("s.json"), config, Path("m.jsonl")),
            ["build/fsw", "--vehicle", "v.toml", "--site", "s.toml", "--nav", "n.toml", "--management", "m.jsonl",
             "l.hssens", "o.hsnav"],
        )
        self.assertNotIn("--management", impl.argv(Path("l.hssens"), Path("o.hsnav"), Path("s.json"), config))
        impl = crosscheck.parse_impl("cpp=tool {log} {output} --records {management}")
        self.assertTrue(impl.management)
        self.assertEqual(
            impl.argv(Path("l.hssens"), Path("o.hsnav"), Path("s.json"), config, Path("m.jsonl")),
            ["tool", "l.hssens", "o.hsnav", "--records", "m.jsonl"],
        )
        for spec in ("cpp", "=tool", "rust=tool", "c-pp=tool", "cpp+stats=tool", "rust+management=tool"):
            with self.assertRaises(Exception):
                crosscheck.parse_impl(spec)

    def test_a_managed_nav_toml_changes_only_its_keys(self):
        text = (ROOT / "config" / "nav.toml").read_text(encoding="utf-8")
        overrides = {"gnss_management": {"position_threshold_m": [0.3, 0.3, 1.0]}, "monitor": {}}
        managed = crosscheck.managed_nav_toml(text, overrides)
        want = tomllib.loads(text)
        want["management"]["enabled"] = True
        want["gnss_management"]["position_threshold_m"] = [0.3, 0.3, 1.0]
        self.assertEqual(tomllib.loads(managed), want)
        self.assertEqual(len(managed.splitlines()), len(text.splitlines()))
        with self.assertRaisesRegex(ValueError, "gnss_management.no_such_key"):
            crosscheck.managed_nav_toml(text, {"gnss_management": {"no_such_key": 1.0}})

    def test_management_records_compare_exactly(self):
        same = crosscheck.same_json
        self.assertTrue(same({"a": [1, 0.5, "nan", True]}, {"a": [1, 0.5, "nan", True]}))
        self.assertTrue(same({"a": 1, "b": 2}, {"b": 2, "a": 1}))  # key order is not significant
        self.assertFalse(same(1, 1.0))  # a counter written as a float differs
        self.assertFalse(same(0.0, 0))
        self.assertFalse(same(0.0, -0.0))
        self.assertFalse(same(True, 1))
        self.assertFalse(same(0.1, 0.1 + 2**-56))
        self.assertFalse(same({"a": 1}, {"a": 1, "b": 2}))
        a = [{"health": [[1, 1, 1]], "x": 0.0}, {"health": [[1, 2, 1]], "x": 0.0}]
        b = [{"health": [[1, 1, 1]], "x": 0.0}, {"health": [[1, 1, 1]], "x": 0.0}]
        self.assertEqual(crosscheck.compare_management(a, a), {"identical": True, "records": 2})
        m = crosscheck.compare_management(a, b)
        self.assertFalse(m["identical"])
        self.assertEqual(m["first_difference"], "record 1: health[0][1]: 2 against 1")
        self.assertFalse(crosscheck.compare_management(a, a[:1])["identical"])

    def test_the_management_vector_cases(self):
        vector = mm_vector.load()
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            repository = {k: ROOT / "config" / f"{k}.toml" for k in ("vehicle", "site", "nav")}
            cases = crosscheck.mm_vector_cases(d / "a", repository)
            self.assertEqual([c.name for c in cases], [f"reference-vector-mm/{c['name']}" for c in vector["cases"]])
            for case, want in zip(cases, vector["cases"]):
                self.assertTrue(case.managed)
                self.assertEqual(len(case.expected), len(want["frames"]))  # the vector's configuration
                nav = tomllib.loads(case.config["nav"].read_text(encoding="utf-8"))
                self.assertTrue(nav["management"]["enabled"])
                for section, keys in want["nav_overrides"].items():
                    for k, v in keys.items():
                        self.assertEqual(nav[section][k], v)
                header, frames = navfiles.read_sensor_log(case.log.read_bytes(), per_unit=True)
                self.assertEqual(header.vehicle_hash, navfiles.config_hash(repository["vehicle"].read_bytes()))
                self.assertEqual(len(frames), len(want["frames"]))
                for got, f in zip(frames, want["frames"]):
                    self.assertTrue(crosscheck.same_json(mm_vector.json_safe({k: got[k] for k in f}),
                                                         mm_vector.json_safe(f)))
            # Another configuration: the replays are compared with each other only.
            variant = {**repository, "vehicle": VARIANT / "vehicle.toml", "nav": VARIANT / "nav.toml"}
            self.assertTrue(all(c.expected is None for c in crosscheck.mm_vector_cases(d / "b", variant)))

    def test_conformance_cases(self):
        cases = {c.name: c.must_refuse for c in crosscheck.conformance_cases()}
        self.assertEqual(cases, {
            "conformance/read/truncated-tail": False,
            **{f"conformance/refuse/{n}": True
               for n in ("bad-crc", "bool-byte-2", "length-0", "length-1025", "wrong-apid")},
        })


class ConformanceLogTest(unittest.TestCase):
    """The committed logs of the section 10.1 reading rules."""

    def test_the_committed_logs_are_the_generated_ones(self):
        generated = conformance_logs.conformance_logs()
        committed = conformance_logs.committed()
        self.assertEqual(sorted(committed), sorted(generated))
        for name, (expect, data) in generated.items():
            self.assertEqual(committed[name][0], expect, name)
            self.assertEqual(committed[name][1].read_bytes(), data,
                             f"{name}: regenerate with python3 tools/nav/conformance_logs.py --write")

    def test_the_python_reader_refuses_or_reads_them(self):
        broken_at = navfiles.FILE_HEADER_SIZE + conformance_logs.BROKEN * RECORD
        for name, (expect, path) in conformance_logs.committed().items():
            data = path.read_bytes()
            if expect == "refuse":
                with self.assertRaisesRegex(navfiles.FormatError, f"at byte {broken_at}", msg=name):
                    navfiles.read_sensor_log(data)
            else:
                _, frames = navfiles.read_sensor_log(data)
                self.assertEqual(len(frames), conformance_logs.FRAMES - 1, name)


class SyntheticLogTest(unittest.TestCase):
    """The committed logs of testdata/synthetic, and the paths they take under both cross-check
    configurations."""

    def test_the_committed_logs_are_the_generated_ones(self):
        generated = synthetic_logs.synthetic_logs()
        committed = synthetic_logs.committed()
        self.assertEqual(sorted(committed), sorted(generated))
        for name, data in generated.items():
            self.assertEqual(committed[name].read_bytes(), data,
                             f"{name}: regenerate with python3 tools/nav/synthetic_logs.py --write")

    def test_a_fix_on_a_held_epoch_never_resets(self):
        """held-epoch-reset: section 7.4's reset precondition with the fused epoch the last held
        one of an IMU dropout and every newer epoch usable."""
        _, frames = navfiles.read_sensor_log(synthetic_logs.committed()["held-epoch-reset"].read_bytes())
        site = ROOT / "config" / "site.toml"
        last_held = synthetic_logs.HELD_DROPOUT[-1]
        for vehicle, nav in ((ROOT / "config" / "vehicle.toml", ROOT / "config" / "nav.toml"),
                             (VARIANT / "vehicle.toml", VARIANT / "nav.toml")):
            p = replay_ref.load_config(vehicle, site, nav).params
            with self.subTest(nav=str(nav.relative_to(ROOT))):
                lag = p.lag_frames
                # The dropout makes the filter INVALID; the jumped fix that reaches the reject
                # limit has a held epoch.
                self.assertGreaterEqual(len(synthetic_logs.HELD_DROPOUT), p.max_imu_hold_frames)
                limit_fix = synthetic_logs.HELD_JUMPED_FIXES[p.gnss_reject_limit - 1]
                self.assertIn(limit_fix, synthetic_logs.HELD_SINGLE_DROPOUTS)
                records = ref.run(p, frames)
                resets = [k for k in range(1, len(records))
                          if records[k].counts[ref.NAV_RESETS] != records[k - 1].counts[ref.NAV_RESETS]]
                # Epoch k is fused in frame k + lag. No fix on a held epoch resets: the filter is
                # INVALID once such a fix is fused, and the next fix with a usable epoch resets
                # (after the jump: the fix 10 frames after the last jumped one).
                after_jump = synthetic_logs.HELD_JUMPED_FIXES[-1] + 10
                self.assertEqual(resets, [last_held + 10 + lag, after_jump + lag])
                for held in (last_held, limit_fix):
                    self.assertEqual(records[held + lag].nav_status, ref.INVALID, held)
                self.assertEqual(records[-1].nav_status, ref.NOMINAL)


class VariantConfigTest(unittest.TestCase):
    """tools/nav/testdata/variant: what lets the second cross-check pass see what the first cannot."""

    @classmethod
    def setUpClass(cls):
        site = ROOT / "config" / "site.toml"
        cls.variant = replay_ref.load_config(VARIANT / "vehicle.toml", site, VARIANT / "nav.toml").params
        cls.repository = replay_ref.load_config(ROOT / "config" / "vehicle.toml", site,
                                                ROOT / "config" / "nav.toml").params

    @staticmethod
    def values(params) -> dict:
        """Every value the filter reads but the launch pad, which site.toml puts at the origin."""
        out = {}
        for f in dataclasses.fields(params):
            v = getattr(params, f.name)
            if f.name == "launch_pad_position_m":
                continue
            if isinstance(v, (list, tuple)):
                out.update({f"{f.name}[{i}]": e for i, e in enumerate(v)})
            else:
                out[f.name] = v
        return out

    def test_the_lever_arms_are_off_the_body_z_axis(self):
        for arm in (self.variant.gnss_antenna_body_m, self.variant.altimeter_mount_body_m):
            self.assertTrue(arm[0] != 0.0 and arm[1] != 0.0 and abs(arm[0]) != abs(arm[1]), arm)

    def test_every_value_differs_from_the_repository_and_from_every_other(self):
        variant, repository = self.values(self.variant), self.values(self.repository)
        self.assertEqual(variant.keys(), repository.keys())
        seen: dict = {}
        for k, v in variant.items():
            self.assertNotEqual(v, repository[k], f"{k} is the repository's value")
            self.assertNotIn(abs(v), seen, f"{k} and {seen.get(abs(v))} are both {v}")
            seen[abs(v)] = k

    def test_the_gates_are_tighter(self):
        for gate in ("gnss_position_chi2", "gnss_velocity_chi2", "altimeter_chi2", "zupt_chi2"):
            self.assertLess(getattr(self.variant, gate), getattr(self.repository, gate), gate)


@unittest.skipUnless(RUST_TOOLS, "hs-nav-replay and hs-nav-compare are not built "
                                 "(cargo build --release -p hs-nav-replay; HS_NAV_BIN=DIR names their directory)")
class CrosscheckEndToEndTest(unittest.TestCase):
    """crosscheck.main() with real tools and a stand-in third implementation (testdata/fake_impl.py):
    the exit codes the CI job's verdict rests on."""

    FRAMES = 150  # of the vector: alignment, then the first fixes; the reference needs about a second
    FLIP = 120

    @classmethod
    def setUpClass(cls):
        for tool in RUST_TOOLS:
            if not tool.is_file():
                raise FileNotFoundError(f"{tool} does not exist")
        cls.tmp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls.tmp.name)
        cls.log = cls.dir / "vector-head.hssens"
        cls.log.write_bytes(vector_log.vector_sensor_log(load_vector())[: navfiles.FILE_HEADER_SIZE
                                                                           + cls.FRAMES * RECORD])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def crosscheck(self, mode: str | None, *args: str, management: bool = False) -> tuple[int, dict]:
        """management: the fake declares management records (fake+management=...)."""
        replay, compare = RUST_TOOLS
        out = self.dir / self.id().rsplit(".", 1)[-1]
        argv = ["--rust", str(replay), "--compare", str(compare), "--out", str(out), *args]
        if mode is not None:
            command = " ".join(shlex.quote(str(a)) for a in (sys.executable, FAKE_IMPL, mode, replay))
            argv += ["--impl", f"fake{'+management' if management else ''}={command}"]
        with contextlib.redirect_stdout(io.StringIO()):
            code = crosscheck.main(argv)
        return code, json.loads((out / "summary.json").read_text(encoding="utf-8"))

    def pairs(self, summary: dict, case: str) -> dict:
        (c,) = [c for c in summary["cases"] if c["name"] == case]
        return {(p["candidate"], p["reference"]): p for p in c["pairs"]}

    def test_agreeing_implementations_exit_0(self):
        code, summary = self.crosscheck("faithful", "--conformance", str(self.log))
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        self.assertTrue(summary["agree"])
        pairs = self.pairs(summary, "vector-head")
        self.assertEqual(set(pairs), {("rust", "python"), ("fake", "python"), ("fake", "rust")})
        self.assertTrue(all(p["verdict"] == "AGREE" and p["bit_identical"] for p in pairs.values()))
        refused = [c for c in summary["cases"] if c["expect"] == "refuse"]
        self.assertEqual(len(refused), 5)
        for c in refused:
            self.assertEqual({r["outcome"] for r in c["replays"].values()}, {"refused"}, c["name"])
        (tail,) = [c for c in summary["cases"] if c["name"] == "conformance/read/truncated-tail"]
        self.assertEqual(tail["replays"]["rust"]["stats"]["frames"], conformance_logs.FRAMES - 1)

    def test_a_flipped_byte_exits_1_and_names_the_frame(self):
        code, summary = self.crosscheck(f"flip:{self.FLIP}", str(self.log))
        self.assertEqual(code, 1)
        pairs = self.pairs(summary, "vector-head")
        self.assertEqual(pairs[("rust", "python")]["verdict"], "AGREE")
        for key in (("fake", "python"), ("fake", "rust")):
            first = pairs[key]["report"]["first_difference"]
            self.assertEqual((pairs[key]["verdict"], first["frame"], first["quantity"]), ("DIFFER", self.FLIP, "tick"))

    def test_a_failing_tool_exits_2(self):
        code, summary = self.crosscheck("crash", str(self.log))
        self.assertEqual(code, 2)
        (case,) = summary["cases"]
        self.assertIn("fake replay failed (exit 3)", " ".join(case["errors"]))

    def test_a_refusal_the_others_do_not_share_exits_1_with_every_exit_code(self):
        code, summary = self.crosscheck("refuse", str(self.log))
        self.assertEqual(code, 1)
        (case,) = summary["cases"]
        self.assertEqual(case["errors"], [])
        (text,) = case["differences"]
        self.assertIn("refused by fake but read by Python reference, Rust", text)
        self.assertIn("fake exit 1", text)
        self.assertIn("Rust exit 0", text)

    def test_an_output_with_another_implementations_code_exits_2(self):
        code, summary = self.crosscheck("same-code", str(self.log))
        self.assertEqual(code, 2)
        (case,) = summary["cases"]
        self.assertIn("fake wrote implementation code 2, the code of Rust", " ".join(case["errors"]))
        self.assertEqual(set(self.pairs(summary, "vector-head")), {("rust", "python")})

    def test_a_value_read_from_another_key_differs_only_in_the_variant_pass(self):
        # The altimeter bias sigma read from the altimeter noise sigma: both are 0.02 m in
        # config/, so the repository pass agrees; the variant gives each key its own value.
        mode = "mutant:altimeter_bias_sigma_m=altimeter_sigma_m"
        code, summary = self.crosscheck(mode, str(self.log))
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        self.assertTrue(all(p["verdict"] == "AGREE" for p in self.pairs(summary, "vector-head").values()))
        code, summary = self.crosscheck(mode, "--vehicle", str(VARIANT / "vehicle.toml"),
                                        "--nav", str(VARIANT / "nav.toml"), str(self.log))
        self.assertEqual(code, 1)
        pairs = self.pairs(summary, "vector-head")
        self.assertEqual(pairs[("rust", "python")]["verdict"], "AGREE")
        for key in (("fake", "python"), ("fake", "rust")):
            first = pairs[key]["report"]["first_difference"]
            # The prior of b_h is the first number that differs, at initialization (frame 110:
            # the alignment restarts at frame 20 and the variant aligns on 90 frames).
            self.assertEqual((pairs[key]["verdict"], first["frame"], first["quantity"]),
                             ("DIFFER", 110, "P[18][18]"))

    def test_reading_a_log_that_must_be_refused_exits_1(self):
        code, summary = self.crosscheck("read-all", "--conformance")
        self.assertEqual(code, 1)
        for c in summary["cases"]:
            if c["expect"] == "refuse":
                (text,) = c["differences"]
                self.assertTrue(text.startswith("fake read a log that section 10.1 requires to be refused"), text)
            else:
                self.assertEqual(c["differences"], [])

    def managed_crosscheck(self, mode: str, edit=None, *args: str, management: bool = False) -> tuple[int, dict]:
        """--vector with the management vector's tilt case only (the Python reference is slow);
        edit(case) may change the case first."""
        real = crosscheck.mm_vector_cases

        def tilt_only(out, config):
            (case,) = [c for c in real(out, config) if c.name.endswith("/tilt")]
            return [edit(case) if edit else case]

        with mock.patch.object(crosscheck, "mm_vector_cases", tilt_only):
            return self.crosscheck(mode, "--vector", *args, management=management)

    def test_management_records_identical_and_a_tool_without_management_not_ported(self):
        code, summary = self.managed_crosscheck("stage-2")
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        self.assertEqual(tilt["not_ported"], ["fake"])
        self.assertEqual(tilt["replays"]["fake"]["outcome"], "not ported")
        self.assertEqual({m["label"]: m["identical"] for m in tilt["management"]}, {
            "Rust vs Python reference": True, "Python reference vs the vector": True, "Rust vs the vector": True})
        # The two tools write the same bytes (section 12.9: MgmtRecord.to_json's layout).
        (pair,) = [m for m in tilt["management"] if m["label"] == "Rust vs Python reference"]
        self.assertTrue(pair["bytes_identical"])
        self.assertTrue(self.pairs(summary, "reference-vector-mm/tilt")[("rust", "python")]["bit_identical"])
        self.assertIn(("fake", "python"), self.pairs(summary, "reference-vector"))
        # A tool that reads the managed log is compared on its filter records like the others.
        code, summary = self.managed_crosscheck("faithful")
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        self.assertIn(("fake", "rust"), self.pairs(summary, "reference-vector-mm/tilt"))

    def test_a_tool_declaring_management_records_is_compared_on_them(self):
        code, summary = self.managed_crosscheck("faithful", management=True)
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        labels = {m["label"]: m["identical"] for m in tilt["management"]}
        for label in ("fake vs Python reference", "fake vs Rust", "fake vs the vector"):
            self.assertTrue(labels[label], label)
        # One flag off in one record: exit 1, and the comparison names the record.
        code, summary = self.managed_crosscheck("mgmt-flip:120", management=True)
        self.assertEqual(code, 1)
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        verdicts = {m["label"]: m for m in tilt["management"]}
        self.assertTrue(verdicts["Rust vs Python reference"]["identical"])
        self.assertEqual(verdicts["fake vs Rust"]["first_difference"], "record 120: monitor_flags: 0 against 1")

    def test_require_management_fails_a_tool_that_writes_none(self):
        # Not ported is a skip, unless --require-management names the tool.
        code, summary = self.managed_crosscheck("stage-2", None, "--require-management", "fake", management=True)
        self.assertEqual(code, 2)
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        self.assertEqual(tilt["not_ported"], [])
        self.assertIn("fake refused management on as not implemented, but --require-management names it",
                      " ".join(tilt["errors"]))
        # Faithful: it writes them, so the requirement holds.
        code, summary = self.managed_crosscheck("faithful", None, "--require-management", "fake",
                                                "--require-management", "rust", management=True)
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        # A tool that does not declare management records cannot be required to write them.
        with contextlib.redirect_stderr(io.StringIO()) as err:
            code = crosscheck.main(["--rust", str(RUST_TOOLS[0]), "--compare", str(RUST_TOOLS[1]),
                                    "--out", str(self.dir / "undeclared"), "--impl", "fake=tool",
                                    "--require-management", "fake", str(self.log)])
        self.assertEqual(code, 2)
        self.assertIn("does not declare management records", err.getvalue())

    def test_a_management_record_off_the_vector_exits_1(self):
        def edit(case):
            records = [dict(r) for r in case.expected]
            records[100] = {**records[100], "monitor_flags": records[100]["monitor_flags"] + 1}
            return dataclasses.replace(case, expected=tuple(records))

        code, summary = self.managed_crosscheck("stage-2", edit)
        self.assertEqual(code, 1)
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        verdicts = {m["label"]: m for m in tilt["management"]}
        self.assertTrue(verdicts["Rust vs Python reference"]["identical"])
        for label in ("Python reference vs the vector", "Rust vs the vector"):
            self.assertFalse(verdicts[label]["identical"])
            self.assertTrue(verdicts[label]["first_difference"].startswith("record 100: monitor_flags: "),
                            verdicts[label]["first_difference"])

    @unittest.skipUnless(CPP_TOOL, "hs-fsw-nav-replay is not built (HS_FSW_NAV_REPLAY=PATH names it)")
    def test_the_cpp_tool_on_the_management_vector_is_not_ported(self):
        if not CPP_TOOL.is_file():
            raise FileNotFoundError(f"{CPP_TOOL} does not exist")
        code, summary = self.managed_crosscheck(None, None, "--impl", f"cpp={shlex.quote(str(CPP_TOOL))}")
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        (tilt,) = [c for c in summary["cases"] if c["name"] == "reference-vector-mm/tilt"]
        self.assertEqual(tilt["not_ported"], ["cpp"])

    @unittest.skipUnless(CPP_TOOL, "hs-fsw-nav-replay is not built (HS_FSW_NAV_REPLAY=PATH names it)")
    def test_the_cpp_tool_replays_the_management_vector_as_the_reference(self):
        # FDIR-2 (docs/fdir.md): the management vector's cases with management on, fsw's C++
        # against the Python reference: records bit-identical, the same management events. Rust
        # refuses management.enabled = true until its port: pending, not a failure, when named.
        if not CPP_TOOL.is_file():
            raise FileNotFoundError(f"{CPP_TOOL} does not exist")
        cpp = f"cpp={shlex.quote(str(CPP_TOOL))}"
        code, summary = self.crosscheck(None, "--impl", cpp, "--vector-mm", "--management-pending", "rust")
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        cases = [c for c in summary["cases"] if c["managed"]]
        self.assertEqual(len(cases), 5)
        vector = crosscheck.gen_mm.load()
        for c, want in zip(cases, vector["cases"]):
            self.assertEqual(c["replays"]["rust"]["outcome"], "pending", c["name"])
            (pair,) = c["pairs"]
            self.assertEqual((pair["candidate"], pair["reference"]), ("cpp", "python"))
            self.assertTrue(pair["verdict"] == "AGREE" and pair["bit_identical"], c["name"])
            self.assertEqual(c["replays"]["cpp"]["management_events"], len(want["expected"]["events"]), c["name"])
            self.assertEqual(c["replays"]["python"]["management_events"], len(want["expected"]["events"]))
        # Without --management-pending, Rust's refusal is a tool failure.
        code, summary = self.crosscheck(None, "--impl", cpp, "--vector-mm")
        self.assertEqual(code, 2)

    @unittest.skipUnless(CPP_TOOL, "hs-fsw-nav-replay is not built (HS_FSW_NAV_REPLAY=PATH names it)")
    def test_the_cpp_tool_agrees_refuses_and_writes_its_own_code(self):
        # The C++ tool as the CI job runs it: its output, its exit codes on the section 10.1
        # logs and its implementation code (1) pass the same checks as the fake's above.
        if not CPP_TOOL.is_file():
            raise FileNotFoundError(f"{CPP_TOOL} does not exist")
        code, summary = self.crosscheck(None, "--impl", f"cpp={shlex.quote(str(CPP_TOOL))}", "--conformance",
                                        str(self.log))
        self.assertEqual(code, 0, json.dumps(summary["cases"], indent=1)[:3000])
        pairs = self.pairs(summary, "vector-head")
        self.assertEqual(set(pairs), {("rust", "python"), ("cpp", "python"), ("cpp", "rust")})
        self.assertTrue(all(p["verdict"] == "AGREE" and p["bit_identical"] for p in pairs.values()))
        (head,) = [c for c in summary["cases"] if c["name"] == "vector-head"]
        self.assertEqual(head["replays"]["cpp"]["implementation"], navfiles.FSW_CPP)
        refused = [c for c in summary["cases"] if c["expect"] == "refuse"]
        self.assertEqual(len(refused), 5)
        for c in refused:
            self.assertEqual(c["replays"]["cpp"]["outcome"], "refused", c["name"])
        # The cross-check runs an --impl tool without --stats, so the C++ tool's frame count shows
        # in its records: the same bytes as Rust's and Python's, which read FRAMES - 1 frames.
        (tail,) = [c for c in summary["cases"] if c["name"] == "conformance/read/truncated-tail"]
        self.assertEqual(tail["replays"]["cpp"]["outcome"], "read")
        self.assertEqual(tail["replays"]["rust"]["stats"]["frames"], conformance_logs.FRAMES - 1)
        tail_pairs = {(p["candidate"], p["reference"]): p for p in tail["pairs"]}
        for ref in ("python", "rust"):
            self.assertTrue(tail_pairs[("cpp", ref)]["bit_identical"], ref)


if __name__ == "__main__":
    unittest.main()
