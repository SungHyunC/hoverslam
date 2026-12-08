"""Unit tests for the stage-2 campaign tools: python3 -m unittest discover -s tools/sil -v

stage2_table.py, wind_sweep.py, plot_tracks.py and svgplot.py, on synthetic
campaign data (no binaries). The real campaigns run in the sil-precision CI job.
"""

from __future__ import annotations

import json
import sys
import tempfile
import tomllib
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_tracks  # noqa: E402
import stage2_table  # noqa: E402
import svgplot  # noqa: E402
import wind_sweep  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


def run(seed: int, passed: bool = True, **metrics: object) -> dict:
    m = {
        "scenario": "precision_landing", "landed_on_target": passed, "precision_ok": passed,
        "target_pad_name": "TP-1", "landing_miss_m": 0.1 * seed, "guidance_miss_m": 0.02 * seed,
        "touchdown_vertical_mps": 0.5 + 0.01 * seed, "touchdown_lateral_mps": 0.05 * seed,
        "propellant_land_at_to_touchdown_kg": 90.0 + seed, "overruns": seed - 1, "exec_max_us": 100 * seed,
        "gnss_bias_horizontal_m": 0.3,
    }
    m.update(metrics)
    return {"seed": seed, "name": f"seed-{seed:04d}", "pass": passed,
            "failures": [] if passed else ["sim verdict: precision_landing_ok false"], "metrics": m}


def report(runs: list[dict], command: str = "scripts/sil.sh --seeds 1-3") -> dict:
    return {"schema": "hoverslam.sil-report/1", "runs": runs,
            "config": {"seeds": [r["seed"] for r in runs], "scenario": "sim/scenarios/precision_landing.toml",
                       "command": command}}


class Stage2Table(unittest.TestCase):
    def test_seed_ranges(self) -> None:
        self.assertEqual(stage2_table.seed_ranges([7, 1, 2, 3, 9, 10]), "1-3, 7, 9-10")
        self.assertEqual(stage2_table.seed_ranges([4]), "4")

    def test_row_failures_and_reproduce_block(self) -> None:
        rep = report([run(1), run(2), run(3, passed=False)])
        md = stage2_table.render([("Calm", rep)], "tools/sil/stage2_table.py out/a")
        self.assertIn(
            "| Calm | 1-3 | 2/3 on TP-1 | 2/3 | 2/3 | 0.10 / 0.20 / 0.30 m | 0.02 / 0.04 / 0.06 m | 0.52 / 0.53 m/s | "
            "0.10 / 0.15 m/s | 91.0 / 92.0 / 93.0 kg | 3 (2), 0.3 ms |", md)
        self.assertIn("* Calm, seed 3: sim verdict: precision_landing_ok false", md)
        self.assertIn("# Calm\nscripts/sil.sh --seeds 1-3\n# this table\ntools/sil/stage2_table.py out/a\n", md)

    def test_main_reads_report_json_and_labels(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp) / "camp"
            d.mkdir()
            (d / "report.json").write_text(json.dumps(report([run(1)])))
            out = Path(tmp) / "t.md"
            self.assertEqual(stage2_table.main([str(d), "--out", str(out), "--per-seed"]), 0)
            md = out.read_text()
            self.assertIn("| precision_landing | 1 |", md)
            self.assertIn("### precision_landing", md)
            (d / "report.json").write_text(json.dumps({"schema": "other"}))
            self.assertEqual(stage2_table.main([str(d)]), 2)


class WindSweep(unittest.TestCase):
    base = (REPO / wind_sweep.BASE_SCENARIO).read_text(encoding="utf-8")

    def test_generated_scenario_changes_only_name_and_wind(self) -> None:
        text = wind_sweep.make_scenario(self.base, "wind_sweep_head_9", -7.2, -5.4, 9.0)
        new, old = tomllib.loads(text), tomllib.loads(self.base)
        self.assertEqual(new["scenario"]["name"], "wind_sweep_head_9")
        self.assertEqual(new["wind"]["steady_mps"], [-7.2, -5.4, 0.0])
        self.assertEqual(new["wind"]["gust_sigma_mps"], [0.0, 0.0, 0.0])
        self.assertEqual(new["wind"]["turbulence"], {"model": "dryden", "w20_mps": 9.0, "min_airspeed_mps": 1.0})
        for key in old:
            if key not in ("scenario", "wind"):
                self.assertEqual(new[key], old[key], key)

    def test_committed_wind_variants_differ_from_the_base_only_in_name_and_wind(self) -> None:
        old = tomllib.loads(self.base)
        for name, direction in (("precision_headwind", "head"), ("precision_crosswind", "cross")):
            with self.subTest(name=name):
                new = tomllib.loads((REPO / f"sim/scenarios/{name}.toml").read_text(encoding="utf-8"))
                self.assertEqual(new["scenario"]["name"], name)
                for key in old:
                    if key not in ("scenario", "wind"):
                        self.assertEqual(new[key], old[key], key)
                (ue, un), _ = wind_sweep.DIRECTIONS[direction]
                self.assertEqual(new["wind"]["steady_mps"], [round(6 * ue, 6), round(6 * un, 6), 0.0])
                self.assertEqual(new["wind"]["gust_sigma_mps"], [0.0, 0.0, 0.0])
                self.assertEqual(new["wind"]["turbulence"]["model"], "dryden")
                self.assertEqual(new["wind"]["turbulence"]["w20_mps"], 6.0, "W20 = the mean wind")

    def test_directions_are_unit_vectors_along_and_across_the_divert(self) -> None:
        (he, hn), _ = wind_sweep.DIRECTIONS["head"]
        (ce, cn), _ = wind_sweep.DIRECTIONS["cross"]
        self.assertAlmostEqual(he * 40 + hn * 30, -50.0)  # against LP-1 -> TP-1
        self.assertAlmostEqual(ce * 40 + cn * 30, 0.0)
        self.assertAlmostEqual(ce * ce + cn * cn, 1.0)

    def test_classify_a_refused_land_at(self) -> None:
        r = run(2, passed=False, land_at_met_s=None, final_mode="DESCENT")
        summary = {
            "end": {"kind": "vehicle_lost", "loss": "hard_touchdown", "detail": "touchdown outside limits"},
            "touchdown": {"vertical_ok": True, "lateral_ok": False, "tilt_ok": True, "lateral_speed_mps": 0.59},
            "landing": {"target_pad_position_m": [40.0, 30.0, 0.0], "scored": True, "miss_ok": False,
                        "miss_distance_m": 54.65, "propellant_ok": True, "limits": {"max_miss_distance_m": 1.0}},
            "pass": {"hover_ok": True},
        }
        with tempfile.TemporaryDirectory() as tmp:
            truth = Path(tmp) / "truth.csv"
            truth.write_text("met_s,pos_x_m,pos_y_m,altitude_m,mode\n13.99,-14,-13,20,4\n14.0,-13.7,-13.1,20,4\n")
            why = wind_sweep.classify(r, summary, truth, 14.0)
        causes = [c for c, _ in why]
        self.assertEqual(causes, ["LAND_AT refused, no divert", "touchdown too fast (lateral)",
                                  "missed the pad centre by more than 1 m", "fsw final mode DESCENT"])
        self.assertIn("68.9 m from the pad and 19.0 m off LP-1", why[0][1])
        self.assertEqual(wind_sweep.classify(run(1), summary, truth, 14.0), [])

    def test_svg_and_markdown_render(self) -> None:
        pt = {"runs": 2, "landed": 1, "causes": {"missed the pad centre by more than 1 m": [2]},
              "details": ["seed 2: missed (1.7 m)"], "max_tilt_deg": {"median": 15.0, "max": 17.4}}
        for k in ("landing_miss_m", "guidance_miss_m", "touchdown_vertical_mps", "touchdown_lateral_mps",
                  "propellant_land_at_to_touchdown_kg"):
            pt[k] = {"min": 0.1, "median": 0.5, "max": 60.0}
        points = {"head": {0.0: pt, 35.0: pt}, "cross": {0.0: pt}}
        ET.fromstring(wind_sweep.render_svg(points, "t"))
        md = wind_sweep.render_md(points, "1-2", "tools/sil/wind_sweep.py --seeds 1-2")
        self.assertIn("| 35 m/s | 1/2 |", md)
        self.assertIn("* 35 m/s, seed 2: missed (1.7 m)", md)


class Plots(unittest.TestCase):
    def test_nice_ticks(self) -> None:
        self.assertEqual(svgplot.nice_ticks(0, 1.05), [0, 0.25, 0.5, 0.75, 1.0])
        self.assertEqual(svgplot.nice_ticks(-3, 47), [0, 10, 20, 30, 40])

    def test_track_plot_from_run_directories(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            for seed, (tx, ty) in ((1, (39.8, 30.3)), (2, (40.4, 29.9))):
                sim = Path(tmp) / f"seed-{seed:04d}" / "sim"
                sim.mkdir(parents=True)
                rows = ["met_s,pos_x_m,pos_y_m"] + [f"{t / 10},{tx * t / 300},{ty * t / 300}" for t in range(301)]
                (sim / "truth.csv").write_text("\n".join(rows) + "\n")
                (sim / "summary.json").write_text(json.dumps({
                    "scenario": "precision_landing", "seed": seed,
                    "landing": {"target_pad_id": 2, "target_pad_position_m": [40, 30, 0],
                                "touchdown_position_m": [tx, ty], "miss_distance_m": ((tx - 40) ** 2 + (ty - 30) ** 2) ** 0.5,
                                "limits": {"max_miss_distance_m": 1.0}},
                    "dispersions": {"gnss_position_bias_m": [0.1, -0.2, 0.0]},
                }))
            out = Path(tmp) / "tracks.svg"
            rc = plot_tracks.main([tmp, "--site", str(REPO / "config/site.toml"), "--out", str(out)])
            self.assertEqual(rc, 0)
            svg = out.read_text()
            ET.fromstring(svg)
            self.assertIn("TP-1 close up", svg)
            self.assertIn("LP-1 (3 m zone)", svg)
            self.assertIn("(seeds 1-2)", svg)

    def test_track_plot_gnss_bias_null_is_zero_and_missing_is_an_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            sim = Path(tmp) / "seed-0003" / "sim"
            sim.mkdir(parents=True)
            rows = ["met_s,pos_x_m,pos_y_m"] + [f"{t / 10},{40 * t / 300},{30 * t / 300}" for t in range(301)]
            (sim / "truth.csv").write_text("\n".join(rows) + "\n")
            summary = {
                "scenario": "precision_landing", "seed": 3,
                "landing": {"target_pad_id": 2, "target_pad_position_m": [40, 30, 0],
                            "touchdown_position_m": [40.3, 30.4], "miss_distance_m": 0.5,
                            "limits": {"max_miss_distance_m": 1.0}},
                "dispersions": None,
            }
            (sim / "summary.json").write_text(json.dumps(summary))
            out = Path(tmp) / "tracks.svg"
            args = [tmp, "--site", str(REPO / "config/site.toml"), "--out", str(out)]
            self.assertEqual(plot_tracks.main(args), 0)
            self.assertIn("guidance-relative median 0.50 m", out.read_text())
            del summary["dispersions"]
            (sim / "summary.json").write_text(json.dumps(summary))
            self.assertEqual(plot_tracks.main(args), 2)


if __name__ == "__main__":
    unittest.main()
