import io
import math
import unittest
from contextlib import redirect_stdout
import numpy as np

from scara_pick_place import (
    L1,
    L2,
    R_max,
    R_min,
    home_angles,
    transform_2d,
    forward_kinematics,
    check_workspace,
    solve_fk_sweep,
)


class TestScaraKinematics(unittest.TestCase):
    def test_transform_2d_is_se2(self):
        T = transform_2d(37.5, 120.0, -45.0)
        self.assertEqual(T.shape, (3, 3))
        R = T[:2, :2]
        np.testing.assert_allclose(R.T @ R, np.eye(2), atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=12)
        self.assertAlmostEqual(float(T[0, 2]), 120.0, places=12)
        self.assertAlmostEqual(float(T[1, 2]), -45.0, places=12)
        np.testing.assert_allclose(T[2, :], [0.0, 0.0, 1.0], atol=1e-12)

    def test_forward_kinematics_home_pose(self):
        elbow, wrist = forward_kinematics(0.0, 0.0)
        self.assertAlmostEqual(elbow[0], L1, places=6)
        self.assertAlmostEqual(elbow[1], 0.0, places=6)
        self.assertAlmostEqual(wrist[0], L1 + L2, places=6)
        self.assertAlmostEqual(wrist[1], 0.0, places=6)

    def test_case1_nominal_accuracy(self):
        pick_xy = (350, -150)
        place_xy = (-200, 300)
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertTrue(check_workspace(*pick_xy, "Pick"))
            self.assertTrue(check_workspace(*place_xy, "Place"))
            t1_p, t2_p, posture_p = solve_fk_sweep(*pick_xy, *home_angles)
            t1_pl, t2_pl, posture_pl = solve_fk_sweep(*place_xy, t1_p, t2_p)

        _, (wx1, wy1) = forward_kinematics(t1_p, t2_p)
        _, (wx2, wy2) = forward_kinematics(t1_pl, t2_pl)
        err_pick = math.hypot(wx1 - pick_xy[0], wy1 - pick_xy[1])
        err_place = math.hypot(wx2 - place_xy[0], wy2 - place_xy[1])

        self.assertEqual(posture_p, "Elbow-Left")
        self.assertEqual(posture_pl, "Elbow-Left")
        self.assertLess(err_pick, 1.0)
        self.assertLess(err_place, 1.0)

    def test_case2_target_too_far_rejected(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            ok = check_workspace(450, 400, "Pick")
        self.assertFalse(ok)
        self.assertIn("Error: Target Too Far (Out of Reach)", buf.getvalue())

    def test_case3_inner_dead_zone_rejected(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            ok = check_workspace(30, 40, "Pick")
        self.assertFalse(ok)
        self.assertIn("Error: Target Too Close (Inner Dead-Zone)", buf.getvalue())

    def test_case4_elbow_continuity(self):
        pick_xy = (250, 100)
        place_xy = (220, 140)
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertTrue(check_workspace(*pick_xy, "Pick"))
            self.assertTrue(check_workspace(*place_xy, "Place"))
            t1_p, t2_p, posture_p = solve_fk_sweep(*pick_xy, *home_angles)
            t1_pl, t2_pl, posture_pl = solve_fk_sweep(*place_xy, t1_p, t2_p)

        travel = abs(t1_pl - t1_p) + abs(t2_pl - t2_p)
        _, (wx2, wy2) = forward_kinematics(t1_pl, t2_pl)
        err_place = math.hypot(wx2 - place_xy[0], wy2 - place_xy[1])

        self.assertEqual(posture_p, "Elbow-Right")
        self.assertEqual(posture_pl, "Elbow-Right")
        self.assertLess(travel, 20.0)
        self.assertLess(err_place, 1.0)


if __name__ == "__main__":
    unittest.main()
