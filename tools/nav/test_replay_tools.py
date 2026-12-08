"""Tests of the Python side of the navigation cross-check (docs/nav.md section 10.3):
navfiles.py, replay_ref.py, vector_log.py and crosscheck.py.

    python3 -m unittest discover -s tools/nav -v
"""

from __future__ import annotations

import contextlib
import io
import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import crosscheck  # noqa: E402
import hs_nav_ref as ref  # noqa: E402
import navfiles  # noqa: E402
import replay_ref  # noqa: E402
import vector_log  # noqa: E402

ROOT = HERE.parent.parent


def load_vector() -> dict:
    return json.loads(vector_log.VECTOR.read_text(encoding="utf-8"))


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
        self.assertEqual(navfiles.NAV_RECORD_SIZE, 1157)

    def test_packets_round_trip(self):
        layout = navfiles.message_layout("SensorFrame")
        frame = load_vector()["frames"][300]
        got = navfiles.decode_packet(layout, navfiles.encode_packet(layout, frame, seq_count=0x4005))
        self.assertEqual(got.pop("engine_chamber_pressure_pa"), 0.0)
        self.assertEqual(got.pop("gimbal_angle_meas_rad"), [0.0, 0.0])
        self.assertEqual(got, frame)

    def test_decoding_is_as_strict_as_the_generated_codec(self):
        layout = navfiles.message_layout("SensorFrame")
        good = bytearray(navfiles.encode_packet(layout, load_vector()["frames"][10], seq_count=7))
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
        for offset in (48, 97, 118):  # the three bools
            bad(lambda p, o=offset: p.__setitem__(navfiles.PRIMARY_HEADER + navfiles.SECONDARY_HEADER + o, 2))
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
            self.assertEqual(struct.pack(">16d", *got["state"]), struct.pack(">16d", *want["state"]), f"frame {n}")
            self.assertEqual(struct.pack(">120d", *got["covariance"]), struct.pack(">120d", *want["covariance"]),
                             f"frame {n}")

    def test_replay_warns_about_a_log_of_another_configuration(self):
        data = bytearray(self.log[: navfiles.FILE_HEADER_SIZE + 20 * 181])
        data[31] ^= 1  # vehicle.toml hash
        stats = replay_ref.replay(bytes(data), self.config, io.BytesIO())
        self.assertEqual(len(stats.warnings), 1)
        self.assertIn("vehicle.toml", stats.warnings[0])

    def test_command_line(self):
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stderr(io.StringIO()):
            d = Path(tmp)
            log = d / "sensors.hssens"
            log.write_bytes(self.log[: navfiles.FILE_HEADER_SIZE + 50 * 181])
            out = d / "python.hsnav"
            self.assertEqual(replay_ref.main([str(log), str(out), "-q", "--stats", str(d / "s.json")]), 0)
            header, records = navfiles.read_nav_output(out.read_bytes())
            self.assertEqual(len(records), 50)
            self.assertEqual(json.loads((d / "s.json").read_text(encoding="utf-8"))["frames"], 50)
            # An invalid packet: exit 1 and no output.
            bad = bytearray(log.read_bytes())
            bad[navfiles.FILE_HEADER_SIZE + 3 * 181 + 50] ^= 1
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
        for spec in ("cpp", "=tool", "rust=tool", "c-pp=tool"):
            with self.assertRaises(Exception):
                crosscheck.parse_impl(spec)


if __name__ == "__main__":
    unittest.main()
