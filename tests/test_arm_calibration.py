"""The evaluation of tools/ball_calibration.py and floor_test.py, with what was measured on the robot on 2026-12-29."""
import contextlib
import io
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))
import ball_calibration      # noqa: E402
import floor_test            # noqa: E402

DATA = ROOT / 'data/arm_calibration_2026_12_29'


def quiet(function, name, keep=lambda e: True):
    with contextlib.redirect_stdout(io.StringIO()):
        return function([e for e in json.loads((DATA / name).read_text()) if keep(e)])


class Evaluation(unittest.TestCase):
    def test_correction_from_the_edges(self):
        self.assertEqual(quiet(ball_calibration.evaluate, 'ball_edges.json'), ([14.6, 8.4, 6.0], -1.1))

    def test_no_correction_if_an_edge_or_an_angle_is_missing(self):
        self.assertIsNone(quiet(ball_calibration.evaluate, 'ball_edges.json', lambda e: e['shift'] >= 0))
        self.assertIsNone(quiet(ball_calibration.evaluate, 'ball_edges.json', lambda e: e['wrist'] != 870))
        self.assertIsNone(quiet(ball_calibration.evaluate, 'ball_check.json'))

    def test_floor_is_felt_at_every_touch(self):
        felt = quiet(floor_test.evaluate, 'floor.json')
        self.assertEqual(len(felt), 15)
        self.assertAlmostEqual(sum(felt) / 15, 4.8, delta=0.05)


if __name__ == '__main__':
    unittest.main()
