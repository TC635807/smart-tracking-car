"""Desktop-only regression checks. Run from sim_lab with python -m unittest test_pitch45."""
import math
from pathlib import Path
import unittest

from run_benchmark import load_module

car = load_module("final_task", Path(__file__).resolve().parents[1] / "src" / "final_task.py")


class TestTurnDirection(unittest.TestCase):
    def setUp(self):
        self.g = car.CameraGeometry()
        self.ctrl = car.ApexRaceController(dry_run=True)
        self.now = 0

    def step(self, *points):
        self.now += 83
        f = car.VisionFrame(self.now // 83)
        f.valid = bool(points)
        for u, v in points:
            f.obs_px.append((u, v, False))
            f.obs_pts.append((*self.g.pixel_to_ground(u, v), 1.0))
        return self.ctrl.update(f, 83, self.now)

    def test_geometry(self):
        self.assertEqual(car.CAM_PITCH_DEG, 45)
        self.assertAlmostEqual(self.g.pixel_to_ground(160, 120)[0], car.CAM_X_M + car.CAM_H_M)
        for u, v in [(10, 12), (310, 228), (160, 120)]:
            x, y = self.g.pixel_to_ground(u, v)
            for got, expected in zip(self.g.ground_to_pixel(x, y), (u, v)):
                self.assertAlmostEqual(got, expected)

    def test_opposite_corner_and_mirror(self):
        # Endpoints only, run_005 frames 40..49. No inference about unlogged pixels.
        frames = [
            [(168, 196), (25, 75)], [(147, 196), (28, 106)], [(123, 227), (12, 140)],
            [(98, 227), (21, 167)], [(40, 228), (15, 199)], [(28, 228)],
            [(302, 6)], [(297, 9)], [(310, 36), (289, 11)], [(305, 37), (294, 10)],
        ]
        for sign in (1, -1):
            self.ctrl = car.ApexRaceController(dry_run=True)
            for i, points in enumerate(frames):
                cmd = self.step(*[(160 + sign * (u - 160), v) for u, v in points])
                if i >= 5:
                    self.assertEqual(self.ctrl.vision_exit_dir, sign)
                    self.assertEqual(self.ctrl.recover_dir, sign)
                    self.assertEqual(cmd.mode, car.MODE_NORMAL)
                    if self.ctrl.status.startswith("KT_FWD_"):
                        self.assertGreater(sign * cmd.steer, 0)
                        self.assertGreater(cmd.speed, 0)
                    else:
                        self.assertLess(sign * cmd.steer, 0)
                        self.assertLessEqual(cmd.speed, 0)
                    self.assertFalse(self.ctrl.slam.map_pts)
            self.assertEqual(self.ctrl.guard, "CORNER")

    def test_reversed_map_and_edge(self):
        # Inject the erroneous map heading logged in run_004, frame 21.
        self.step((127, 196), (90, 11))
        self.step((114, 196), (54, 11))
        query = self.ctrl.slam.query

        def reversed_once(speed):
            q = query(speed)
            q.e_psi = math.radians(-123)
            self.ctrl.slam.query = query
            return q

        self.ctrl.slam.query = reversed_once
        cmd = self.step((91, 227), (6, 14))
        self.assertEqual(self.ctrl.guard, "RESEED")
        self.assertGreater(self.ctrl.last_query.e_psi, 0)
        self.assertGreater(cmd.steer, 0)
        jump_cmd = self.step((305, 180), (298, 70))
        self.assertEqual(jump_cmd.mode, car.MODE_NORMAL)
        self.assertEqual(self.ctrl.status, "KT_FWD_L")
        self.assertGreater(jump_cmd.steer, 0)
        self.assertEqual(self.ctrl.guard, "JUMP")

    def test_relock_requires_two_consecutive_frames(self):
        line = [(160, 228), (160, 105)]
        self.step(*line)
        self.step(*line)
        for _ in range(4):
            self.step()
        self.assertEqual(self.step(*line).speed, 0)
        self.assertEqual(self.ctrl.status, "RELOCK")
        self.step((304, 9))
        self.assertEqual(self.step(*line).speed, 0)
        self.assertGreater(self.step(*line).speed, 0)
        self.assertEqual(self.ctrl.status, "RACE")
        self.assertIsNone(self.ctrl.lost_start_ms)

    def test_edge_assist_and_exit(self):
        edge = [(55, 228), (13, 157)]
        for _ in range(3):
            cmd = self.step(*edge)
        # 禁用差速搓地后，出边保持正常阿克曼模式减速大舵拉回
        self.assertEqual(cmd.mode, car.MODE_NORMAL)
        self.assertGreater(cmd.steer, 0.40)
        self.assertLessEqual(cmd.speed, car.EDGE_SPEED)
        self.assertEqual(self.step((145, 228), (168, 130), (190, 46)).mode, car.MODE_NORMAL)
        self.assertEqual(self.ctrl.edge_dir, 0)

    def test_noise_cannot_reset_timeout(self):
        line = [(90, 227), (20, 107)]
        self.step(*line)
        self.step(*line)
        self.step()
        start = self.ctrl.lost_start_ms
        for i in range(75):
            cmd = self.step(*line) if i % 2 == 0 else self.step((304, 10))
            if self.ctrl.status == "LOST_STOP":
                break
            self.assertEqual(start, self.ctrl.lost_start_ms)
        self.assertEqual(self.ctrl.status, "LOST_STOP")
        self.assertEqual(cmd.speed, 0)

    def test_log_keeps_raw_outlier_and_reason(self):
        logger = car.SDCardFlightLogger.__new__(car.SDCardFlightLogger)
        logger.active, logger.buf, logger.t0_ms, logger.csv_max_bytes = True, [], None, 0
        f = car.VisionFrame(1)
        f.valid = True
        f.obs_px.append((302, 6, False))
        f.obs_pts.append((*self.g.pixel_to_ground(302, 6), 1.0))
        cmd = self.ctrl.update(f, 83, 83)
        logger.log_frame(83, 83, None, self.g, f, self.ctrl, cmd)
        header = logger.CSV_HDR.strip().split(",")
        row = logger.buf[0].strip().split(",")
        self.assertEqual(len(row), len(header))
        self.assertEqual(row[header.index("guard")], "SINGLE")
        self.assertEqual(row[header.index("near_u")], "302")

    def test_reverse_stop_restart(self):
        line = [(90, 227), (20, 107)]
        self.step(*line)
        self.step(*line)
        states = []
        cmds = []
        for _ in range(85):
            cmd = self.step((304, 10))
            states.append(self.ctrl.status)
            cmds.append((cmd.speed, cmd.steer, cmd.mode))
            if self.ctrl.status == "LOST_STOP":
                break
        self.assertIn("KT_FWD_L", states)
        self.assertIn("KT_SW_L", states)
        self.assertIn("KT_REV_L", states)
        # 验证揉库全程为 MODE_NORMAL，且倒车段为负速度+右满舵（继续向左转车头）
        self.assertTrue(all(m == car.MODE_NORMAL for _, _, m in cmds))
        rev_cmds = [c for s, c in zip(states, cmds) if s == "KT_REV_L"]
        self.assertTrue(all(v < 0 and st < -0.5 for v, st, _ in rev_cmds))
        self.assertEqual(states[-1], "LOST_STOP")
        self.assertEqual(cmd.speed, 0)
        self.assertEqual(self.step(*line).speed, 0)
        self.assertEqual(self.ctrl.status, "LOCKING")
        self.assertGreater(self.step(*line).speed, 0)


if __name__ == "__main__":
    unittest.main()
