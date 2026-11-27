#!/usr/bin/env python3
"""tools/mini_sim/fork_yaw_trace.py on a synthetic mission (tests/fixtures/fork_yaw): events, yaw budget, laterals.

Fixture truth: pallet line 180 deg at (5.4, 0) (Unity yaw 0 -> dock convention 180); detected line +0.10 deg;
odom yaw error e = -0.50 (T0), -0.95 (T1), -0.70 (T2/T3), -1.05 (T5); logged correction -0.25 (halves -0.45 / +0.20);
the controller ends +0.02 deg off the locked line. A station docking after it must be ignored.
"""
import io
import os
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent / "tools" / "mini_sim"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import fork_yaw_trace as fyt  # noqa: E402

FIX = HERE / "fixtures" / "fork_yaw"


class ForkYawTraceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(FIX / "mission.log") as f:
            cls.msgs = fyt.parse_log(f)
        cls.ins = fyt.find_insertions(cls.msgs)
        cls.rows = fyt.load_pose_csv(str(FIX / "pose.csv"))
        cls.res = fyt.analyse(cls.ins[0], cls.rows, (5.4, 0.0, 0.0))

    def test_parse_keeps_only_mission_node(self):
        self.assertTrue(all(m != "" for _, m in self.msgs))
        self.assertFalse(any("other node" in m for _, m in self.msgs))
        self.assertEqual(self.msgs[0][0], 35.0)

    def test_one_rack_insertion_with_events(self):
        self.assertEqual(len(self.ins), 1)
        one = self.ins[0]
        self.assertAlmostEqual(one["det"]["yaw"], 179.60)
        self.assertEqual(sorted(one["halves"]), [1, 2])
        self.assertAlmostEqual(one["halves"][1]["corr"], -0.45)
        self.assertAlmostEqual(one["total"]["corr"], -0.25)
        self.assertAlmostEqual(one["locked"]["yaw"], 179.3)
        self.assertEqual([e["ok"] for e in one["entries"]], [False, True])
        self.assertEqual(one["dock"]["status"], "COMPLETE")
        self.assertEqual(one["dock"]["t"], 75.0)

    def test_budget_terms(self):
        b = self.res["budget"]
        self.assertAlmostEqual(abs(b["gline"]), 180.0, places=6)
        self.assertAlmostEqual(b["det_err"], 0.10, places=2)
        self.assertAlmostEqual(b["real_turn"], -0.20, places=3)
        self.assertAlmostEqual(b["match_err"], -0.05, places=3)
        self.assertAlmostEqual(b["reverse_drift"], -0.35, places=3)
        self.assertAlmostEqual(b["ctrl_resid"], 0.02, places=3)
        self.assertAlmostEqual(b["final"], 0.42, places=2)
        self.assertAlmostEqual(b["closure"], 0.0, places=6)
        self.assertAlmostEqual(b["halves"][1]["real"], -0.45, places=3)
        self.assertAlmostEqual(b["halves"][2]["real"], 0.25, places=3)
        self.assertEqual(b["retries"], 1)
        self.assertEqual(fyt.verdict(b), "b")

    def test_laterals_at_dock_stop(self):
        t5 = [p for p in self.res["points"] if p["name"].startswith("T5")][0]
        self.assertAlmostEqual(t5["dc_lat_mm"], -2.0, places=1)
        # tip 0.268 m behind drive_center, heading 0.42 deg off the line: -2.0 - 268 * sin(0.42 deg)
        self.assertAlmostEqual(t5["tip_lat_mm"], -2.0 - 268.0 * 0.00733, places=1)

    def test_helpers(self):
        self.assertAlmostEqual(abs(fyt.dock_yaw(0.0, 179.6)), 180.0)
        self.assertAlmostEqual(fyt.dock_yaw(90.3, 90.0), 90.3)
        self.assertAlmostEqual(fyt.dock_yaw(-0.4, 89.0), 89.6)
        self.assertIsNone(fyt.pose_at(self.rows, 10.0))
        self.assertAlmostEqual(fyt.pose_at(self.rows, 45.01)[0], 45.0)

    def test_main_prints_result(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = fyt.main(["--log", str(FIX / "mission.log"), "--pose", str(FIX / "pose.csv"),
                           "--pallets", str(FIX / "pallets.json"), "--key", "Mini_Pallet_A2_T1", "--tag", "fx"])
        self.assertEqual(rc, 0)
        self.assertIn("RESULT test=fork_yaw_trace tag=fx n=1", buf.getvalue())
        self.assertIn("verdict=b", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
