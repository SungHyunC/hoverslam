"""Unit tests for the stage-2 campaign tools: python3 -m unittest discover -s tools/sil -v

stage2_table.py, wind_sweep.py, plot_tracks.py, plot_flight.py, derive_bounds.py,
stage2_results.py and svgplot.py, on synthetic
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
import derive_bounds  # noqa: E402
import hs_sil  # noqa: E402
import plot_flight  # noqa: E402
import plot_tracks  # noqa: E402
import stage2_results  # noqa: E402
import stage2_table  # noqa: E402
import svgplot  # noqa: E402
import wind_sweep  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


def run(seed: int, passed: bool = True, **metrics: object) -> dict:
    m = {
        "scenario": "precision_landing", "landed_on_target": passed, "precision_ok": passed,
        "target_pad_name": "TP-1", "landing_miss_m": 0.1 * seed, "fsw_miss_m": 0.02 * seed,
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
            # A hop: the first contact was too fast sideways, the latest (where it rests) was not.
            "touchdown": {"vertical_ok": True, "lateral_ok": True, "tilt_ok": True, "lateral_speed_mps": 0.1},
            "touchdowns": [
                {"vertical_ok": True, "lateral_ok": False, "tilt_ok": True, "lateral_speed_mps": 0.59},
                {"vertical_ok": True, "lateral_ok": True, "tilt_ok": True, "lateral_speed_mps": 0.1},
            ],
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
        self.assertEqual(why[1][1], "0.59 m/s")  # the first contact's, not the latest's
        self.assertEqual(wind_sweep.classify(run(1), summary, truth, 14.0), [])

    def test_failure_categories(self) -> None:
        self.assertEqual(wind_sweep.category([]), "")
        self.assertEqual(wind_sweep.category([("missed the pad centre by more than 1 m", "1.2 m")]),
                         "missed TP-1 by more than 1 m")
        # A fast touchdown counts as such even when the miss comes first.
        self.assertEqual(wind_sweep.category([("missed the pad centre by more than 1 m", ""),
                                              ("touchdown too fast (lateral)", "")]),
                         "touchdown over the lateral limit")
        self.assertEqual(wind_sweep.category([("LAND_AT refused, no divert", "")]), "LAND_AT refused")
        self.assertEqual(wind_sweep.category([("fsw ABORT", "x")]), "fsw ABORT, fault or mode")
        self.assertEqual(wind_sweep.category([("no touchdown", "x")]), wind_sweep.OTHER)

    def test_svg_and_markdown_render(self) -> None:
        pt = {"runs": 2, "landed": 1, "causes": {"missed the pad centre by more than 1 m": [2]},
              "categories": {"missed TP-1 by more than 1 m": 1},
              "details": ["seed 2: missed (1.7 m)"], "max_tilt_deg": {"median": 15.0, "max": 17.4}}
        for k in ("landing_miss_m", "fsw_miss_m", "touchdown_vertical_mps", "touchdown_lateral_mps",
                  "propellant_land_at_to_touchdown_kg", "landed_truth_miss_m"):
            pt[k] = {"min": 0.1, "median": 0.5, "max": 0.9}
        points = {"head": {0.0: pt, 35.0: pt}, "cross": {0.0: pt}}
        landed = wind_sweep.render_landed_svg(points, "t")
        ET.fromstring(landed)
        self.assertIn("missed TP-1 by more than 1 m", landed)
        ET.fromstring(wind_sweep.render_miss_svg(points, "t"))
        md = wind_sweep.render_md(points, "1-2", "tools/sil/wind_sweep.py --seeds 1-2")
        self.assertIn("| 35 m/s | 1/2 | 0.10 / 0.50 / 0.90 m |", md)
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
                (sim.parent / "fsw_landed.json").write_text(json.dumps({"base_m": [tx + 0.1, ty, 0.0]}))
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
            # Review #23 item 6: the footer quotes the command without local paths.
            self.assertNotIn(tmp, svg)
            self.assertIn(".../tracks.svg", svg)
            self.assertIn("--site config/site.toml", svg)

    def test_public_arg(self) -> None:
        self.assertEqual(plot_tracks.public_arg("out/x"), "out/x")
        self.assertEqual(plot_tracks.public_arg(str(REPO / "out" / "a b")), "out/a b")
        self.assertEqual(plot_tracks.public_arg("/elsewhere/tracks.svg"), ".../tracks.svg")
        self.assertEqual(plot_tracks.public_arg(f"--out={REPO / 'x.svg'}"), "--out=x.svg")

    def test_track_plot_needs_fsws_landed_estimate(self) -> None:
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
            self.assertEqual(plot_tracks.main(args), 2)
            (sim.parent / "fsw_landed.json").write_text(json.dumps({"base_m": [40.3, 29.6, 0.0]}))
            self.assertEqual(plot_tracks.main(args), 0)
            self.assertIn("fsw-estimated miss median 0.50 m", out.read_text())


class DeriveBoundsTest(unittest.TestCase):
    def test_margin_rule(self) -> None:
        self.assertEqual(derive_bounds.round_up(0.30), 0.30)
        self.assertEqual(derive_bounds.round_up(0.1 + 0.2), 0.30)  # 0.30000000000000004
        self.assertEqual(derive_bounds.round_up(0.301), 0.35)
        self.assertEqual(derive_bounds.bound_for("times", 0.71, None)[0], 0.9)  # 0.852 -> 0.90
        self.assertEqual(derive_bounds.bound_for("plus", 0.17, 1.0)[0], 0.3)  # 0.27 -> 0.30
        b, note = derive_bounds.bound_for("plus", 0.97, 1.0)
        self.assertEqual(b, 1.0)
        self.assertIn("capped at the 1 m limit", note)

    def _campaign(self, tmp: str, ok: bool = True) -> Path:
        camp = Path(tmp) / "precision_landing"
        camp.mkdir()
        runs = [run(s) for s in (1, 2, 3)]
        if not ok:
            runs[1]["metrics"]["precision_ok"] = False
        (camp / "report.json").write_text(json.dumps(report(runs)))
        sim = camp / "seed-0001" / "sim"
        sim.mkdir(parents=True)
        (sim / "summary.json").write_text(json.dumps({"landing": {"limits": {"max_miss_distance_m": 1.0}}}))
        return camp

    def test_derive_and_write(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            d = derive_bounds.derive(self._campaign(tmp))
            q = {x["key"]: x for x in d["quantities"]}
            self.assertEqual(d["seeds"], "1-3")
            self.assertEqual((q["max_truth_miss_m"]["worst"], q["max_truth_miss_m"]["seed"]), (0.1 * 3, 3))
            self.assertEqual(q["max_truth_miss_m"]["bound"], 0.4)  # 0.30 + 0.10
            self.assertEqual(q["max_fsw_miss_m"]["bound"], 0.1)  # 0.06 x 1.2 = 0.072
            self.assertEqual(q["max_touchdown_vertical_mps"]["bound"], 0.65)  # 0.53 x 1.2 = 0.636
            toml = Path(tmp) / "bounds.toml"
            toml.write_text('[precision_landing]\nderivation = "old"\nmax_truth_miss_m = 0.95\n'
                            "max_fsw_miss_m = 0.0\nmax_touchdown_vertical_mps = 2.0\n"
                            "max_touchdown_lateral_mps = 1.0\nfsw_faults_allowed = [\"LOOP_OVERRUN\"]\n"
                            '\n[precision_headwind]\nderivation = "untouched"\nmax_truth_miss_m = 0.95\n')
            derive_bounds.write_bounds(toml, [d], "abc123")
            data = tomllib.loads(toml.read_text())
            self.assertEqual(data["precision_landing"]["max_truth_miss_m"], 0.4)
            self.assertEqual(data["precision_landing"]["max_fsw_miss_m"], 0.1)
            self.assertEqual(data["precision_landing"]["fsw_faults_allowed"], ["LOOP_OVERRUN"])
            self.assertTrue(data["precision_landing"]["derivation"].startswith(
                "commit abc123, seeds 1-3, worst truth miss 0.300 m (seed 3)"))
            self.assertEqual(data["precision_headwind"], {"derivation": "untouched", "max_truth_miss_m": 0.95})
            md = derive_bounds.render([d], {"precision_landing": {"max_truth_miss_m": 0.95}})
            self.assertIn("| truth miss | 0.300 m (seed 3) | 0.4 m | 0.95 m |", md)
            self.assertIn("| fsw-estimated miss | 0.060 m (seed 3) | 0.1 m | ungated |", md)

    def _salt_campaign(self, root: Path, salt: int, scale: float, seeds: tuple[int, ...] = (1, 2, 3, 4)) -> Path:
        camp = root / f"salt-{salt}" / "precision_landing"
        camp.mkdir(parents=True)
        runs = [run(s, landing_miss_m=scale * 0.1 * s, fsw_miss_m=scale * 0.02 * s) for s in seeds]
        (camp / "report.json").write_text(json.dumps(report(runs)))
        for r in runs:
            sim = camp / r["name"] / "sim"
            sim.mkdir(parents=True)
            (sim / "summary.json").write_text(json.dumps({"sensor_noise_salt": salt} if salt else {}))
        return camp

    def test_median_bounds_from_salted_campaigns(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            camps = [self._salt_campaign(root, 0, 1.0), self._salt_campaign(root, 1, 1.5)]
            (d,) = derive_bounds.derive_medians(camps)
            q = {x["key"]: x for x in d["quantities"]}
            self.assertEqual((d["seeds"], d["salts"]), ("1-4", [0, 1]))
            # Salt 1's medians: truth 1.5 x 0.25 = 0.375, fsw 1.5 x 0.05 = 0.075.
            self.assertAlmostEqual(q["max_median_truth_miss_m"]["worst"], 0.375)
            self.assertEqual(q["max_median_truth_miss_m"]["salt"], 1)
            self.assertEqual(q["max_median_truth_miss_m"]["bound"], 0.45)  # 0.375 x 1.2 = 0.450
            self.assertEqual(q["max_median_fsw_miss_m"]["bound"], 0.09)  # 0.075 x 1.2 = 0.090
            self.assertAlmostEqual(q["max_median_fsw_miss_m"]["low"], 0.05)
            toml = root / "bounds.toml"
            toml.write_text('[precision_landing]\nderivation = "kept"\nmedian_derivation = "old"\n'
                            "max_median_truth_miss_m = 1.0\nmax_median_fsw_miss_m = 1.0\n")
            derive_bounds.write_bounds(toml, [], "abc123", [d])
            data = tomllib.loads(toml.read_text())["precision_landing"]
            self.assertEqual((data["max_median_truth_miss_m"], data["max_median_fsw_miss_m"]), (0.45, 0.09))
            self.assertEqual(data["derivation"], "kept")
            self.assertEqual(data["median_derivation"], "commit abc123, seeds 1-4 under sensor-noise salts 0-1, "
                             "largest campaign median truth miss 0.375 m (salt 1), fsw-estimated miss 0.075 m (salt 1)")
            md = derive_bounds.render([], None, [d])
            self.assertIn("| fsw-estimated miss | 0.050-0.075 m (largest: salt 1) | 0.09 m |", md)
            self.assertIn("(0-1; salt 0 is the unchanged noise)", md)

    def test_median_campaigns_must_match(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            a = self._salt_campaign(root, 0, 1.0)
            with self.assertRaisesRegex(ValueError, "salt flown twice"):
                derive_bounds.derive_medians([a, a])
            b = self._salt_campaign(root, 2, 1.0, seeds=(1, 2, 3))
            with self.assertRaisesRegex(ValueError, "different seeds"):
                derive_bounds.derive_medians([a, b])

    def test_refuses_a_campaign_that_did_not_land(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, "seed 2 did not land on target"):
                derive_bounds.derive(self._campaign(tmp, ok=False))


class Stage2ResultsTest(unittest.TestCase):
    def test_lists_every_invocation(self) -> None:
        self.assertEqual(stage2_results._commands(["a --jobs 4"]), "Command: `a --jobs 4`.")
        self.assertEqual(stage2_results._commands(["a", "a --only timing"]),
                         "Commands, in order: `a`; then `a --only timing`.")
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "commands.txt").write_text("s --jobs 4 --write-bounds\ns --only timing,summary\n")
            self.assertEqual(stage2_results.main([tmp]), 0)
            md = (Path(tmp) / "results.md").read_text()
            self.assertIn("Commands, in order: `s --jobs 4 --write-bounds`; then `s --only timing,summary`.", md)

    def test_collects_what_exists_and_reports_what_is_missing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            camp = out / "precision-gated" / "precision_landing"
            camp.mkdir(parents=True)
            (camp / "report.json").write_text(json.dumps(report([run(1), run(2), run(3)])))
            faults = out / "ci" / "sil-faults"
            faults.mkdir(parents=True)
            (faults / "results.json").write_text(json.dumps([
                {"case": "gnss_dropout", "seed": s, "touchdown_ok": True, "hard_impact": 0, "impact_events": [],
                 "final_mode": "LANDED", "faults_raised": ["GNSS_STALE"], "touchdown_vertical_mps": 0.4 + s / 10,
                 "touchdown_lateral_mps": 0.1, "abort_to_touchdown_m": None, "start_to_touchdown_m": 2.0}
                for s in (1, 2, 3)]))
            timing = out / "timing"
            (timing / "precision_landing").mkdir(parents=True)
            (timing / "precision_landing" / "report.json").write_text(json.dumps(report([
                run(s, exec_p99_us=200 + s, exec_mean_us=50.0, exec_max_us=3000 * s, overruns=0) for s in (1, 2)])))
            (timing / "alloc_test.txt").write_text(
                "[no-alloc] 6000 cycles, 0 allocations, 4000 engine-on cycles, landed=1\n"
                "[no-alloc guidance] 500 cycles, 0 allocations, re-plans 3 (0 rejected)\n"
                "[stack] LAND_AT flight, 6000 cycles: 9120 bytes; the fault flight (ABORT, NAV_INVALID, the "
                "backup, 2 resets): 9400 bytes; nav filter steps alone (300 frames, 20 GNSS positions accepted): "
                "7000 bytes; a 19 x 19 covariance is 1520 bytes\n[  PASSED  ] 5 tests.\n")
            self.assertEqual(stage2_results.main([tmp]), 0)
            r = json.loads((out / "results.json").read_text())
            p = r["precision"]["precision_landing"]
            self.assertEqual((p["runs"], p["passed"], p["seeds"]), (3, 3, "1-3"))
            self.assertAlmostEqual(p["truth_miss_m"]["max"], 0.3)
            self.assertIsNone(r["precision"]["precision_headwind"])
            self.assertEqual(r["faults"]["gnss_dropout"]["landed"], 3)
            self.assertAlmostEqual(r["faults"]["gnss_dropout"]["vertical"]["max"], 0.7)
            self.assertEqual(r["timing"]["exec_max_us"]["max"], 6000)
            self.assertEqual(r["timing"]["worst"]["seed"], 2)
            self.assertEqual(r["timing"]["stack_bytes"], {"land_at_flight": 9120, "fault_flight": 9400,
                                                          "filter_steps": 7000, "budget": 65536})
            self.assertEqual([a["allocations"] for a in r["timing"]["allocations"]], [0, 0])
            self.assertTrue(r["timing"]["alloc_test_passed"])
            md = (out / "results.md").read_text()
            self.assertIn("| Nominal (2.2 m/s) | 1-3 | 3/3 | 0.20 / 0.30 m |", md)
            self.assertIn("| precision_headwind | missing |", md)
            self.assertIn("missing (nav_check.json)", md)
            self.assertIn("| gnss_dropout | 3/3 | LANDED | GNSS_STALE |", md)
            self.assertIn("worst cycle (the first divert plan) 6.00 ms (precision_landing seed 2)", md)


class SvgplotClipTest(unittest.TestCase):
    def test_every_panel_has_its_own_clip_path(self) -> None:
        # Panels made in a loop are collected and their id() reused; the ids must not be.
        c = svgplot.Canvas(100, 300)
        for i in range(3):
            svgplot.Axes(c, 0, 100 * i, 100, 90, (0, 1), (0, 1)).line([0, 1], [0, 1])
        ids = [e.get("id") for e in ET.fromstring(c.svg()).iter("{http://www.w3.org/2000/svg}clipPath")]
        self.assertEqual(len(set(ids)), 3)


class PlotFlightTest(unittest.TestCase):
    def test_packed_covariance_diagonal(self) -> None:
        n, k, idx = plot_flight.N_ERR, 0, {}
        for i in range(n):
            for j in range(i, n):
                idx[(i, j)] = k
                k += 1
        self.assertEqual([plot_flight.diag_index(i) for i in range(n)], [idx[(i, i)] for i in range(n)])
        self.assertEqual(k, n * (n + 1) // 2)

    def test_mode_spans(self) -> None:
        rows = [{"met_s": t / 10, "mode": m} for t, m in enumerate([1, 1, 2, 2, 2, 1])]
        names = hs_sil.FLIGHT_MODES
        self.assertEqual(plot_flight.mode_spans(rows),
                         [(names[1], 0.0, 0.1), (names[2], 0.2, 0.4), (names[1], 0.5, 0.5)])


if __name__ == "__main__":
    unittest.main()
