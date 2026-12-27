"""Run from the repository root with python3 -m unittest discover -s scripts -p test_calibrate_rs_gripper.py."""
import csv
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import calibrate_rs_gripper as cal


class TestGripperCalibration(unittest.TestCase):
    def test_fit_offset_and_direction_on_shared_range(self):
        rows = [dict(direction=d, motor_rad=q, width_mm=q * 16 + offset)
                for d, offset in (("opening", .1), ("closing", .3)) for q in (0, 1, 3, 5)]
        result = cal.report(rows)
        self.assertAlmostEqual(result["all"]["slope_mm_per_rad"], 16)
        self.assertAlmostEqual(result["all"]["intercept_mm"], .2)
        self.assertAlmostEqual(result["all"]["width_at_5_rad_mm"], 80.2)
        self.assertAlmostEqual(result["all"]["rmse_mm"], .1)
        self.assertAlmostEqual(result["direction_comparison"]["max_fit_difference_mm"], .2)

    def test_repeated_and_partial_positions(self):
        row = dict(motor_rad=.02, width_mm=0, direction="opening")
        self.assertIsNone(cal.fit([row, row]))
        partial = cal.fit([row, dict(motor_rad=2.02, width_mm=34)])
        self.assertNotIn("width_at_5_rad_mm", partial)
        self.assertAlmostEqual(partial["slope_mm_per_rad"], 17)
        for value in ["nan", "-1", "inf"]:
            with self.assertRaises(ValueError):
                cal.width(value)

    def test_fresh_raw_feedback_is_not_clamped_to_five(self):
        reader = cal.RosReader.__new__(cal.RosReader)
        reader.samples = [(0, 0, 0)]
        clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))
        reader.node = SimpleNamespace(get_clock=lambda: clock)
        # Stale, wrong joint, invalid, duplicate and out-of-order frames are ignored.
        events = iter([(0, .1, "gripper"), (1000, .1, "joint1"), (1010, float("nan"), "gripper"),
                       (1020, 5.61, "gripper"), (1020, 1., "gripper"), (1015, 0., "gripper"),
                       (1310, 5.612, "gripper"), (1630, 5.611, "gripper")])

        def spin(node, timeout_sec):
            ms, pos, name = next(events)
            stamp = SimpleNamespace(sec=ms // 1000, nanosec=(ms % 1000) * 1_000_000)
            reader.receive(SimpleNamespace(header=SimpleNamespace(stamp=stamp), joint_name=name,
                                           position=pos, status_code=1))

        reader.ros = SimpleNamespace(ok=lambda: True, spin_once=spin)
        sample = reader.capture()
        self.assertEqual(sample["messages"], 3)
        self.assertAlmostEqual(sample["motor_rad"], 5.611)
        self.assertAlmostEqual(sample["span_rad"], .002)
        with self.assertRaises(ValueError):
            cal.summarize([])
        with self.assertRaises(ValueError):
            cal.summarize([(0, 1, 0), (10, 1, 0), (100, 1, 0)])

    def test_capture_skip_undo_and_reload(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            samples = iter([0, .5, 1, 2, 1])
            reader = SimpleNamespace(capture=lambda: dict(motor_rad=next(samples), span_rad=.001,
                                                          status_code=1, messages=61))
            inputs = ["", "0", "", "", "", "16", "", "39", "u", "c", "", "16", "q"]
            with patch("builtins.input", side_effect=inputs), redirect_stdout(io.StringIO()):
                cal.collect(directory, reader, cal.TOPIC)
            rows = cal.load_rows(directory / "points.csv")
            self.assertEqual([r["width_mm"] for r in rows], [0, 16, 16])
            self.assertEqual(rows[-1]["direction"], "closing")
            saved = json.loads((directory / "fit.json").read_text(encoding="utf8"))
            self.assertEqual(saved, cal.report(rows))
            with (directory / "points.csv").open(encoding="utf8") as stream:
                self.assertEqual(next(csv.DictReader(stream))["source"], cal.TOPIC)


if __name__ == "__main__":
    unittest.main()
