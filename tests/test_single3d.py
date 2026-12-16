"""기울인 한 번의 측정만으로 경로를 찾는지 알려진 방에서 확인한다."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from laptop import live2d, map_compare, single3d, slam2d, tilt3d


def state(t):
    u = np.maximum(0, t - 3)
    return 0.25 * u, 0.35 * (1 - np.cos(u)), 0.42 + 0.13 * np.sin(2 * u)


def simulate(folder):
    phone = folder / "phone_room.csv"
    lidar = folder / "room.csv"
    with phone.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["phone_s", "sensor", "x", "y", "z", "unit"])
        for t in np.arange(0, 11, 0.02):
            _, _, pitch = state(t)
            u = max(0, t - 3)
            head = 0.35 * np.sin(u)
            slope = 0.26 * np.cos(2 * u) if u else 0
            w.writerow([t, "gyro", -slope, -head * np.sin(pitch), head * np.cos(pitch), "rad/s"])
            w.writerow([t, "accel", 0, -9.81 * np.sin(pitch), 9.81 * np.cos(pitch), "m/s²"])
    with lidar.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["scan", "t_s", "theta_deg", "dist_mm", "quality"])
        th = np.arange(360)
        radians = -np.radians(th)
        for i, t in enumerate(np.arange(1, 10, 0.15)):
            x, yaw, pitch = state(t - 0.15 * (1 - th / 360))
            # 각 빔과 방의 여섯 면이 만나는 거리 중 가장 가까운 값을 사용한다.
            front = np.cos(radians) * np.cos(pitch)
            left = np.sin(radians)
            dx = front * np.cos(yaw) - left * np.sin(yaw)
            dy = front * np.sin(yaw) + left * np.cos(yaw)
            dz = -np.cos(radians) * np.sin(pitch)
            dist = np.minimum.reduce(
                [
                    (np.where(dx > 0, 3, -2) - x) / (dx + 1e-12),
                    2 / (np.abs(dy) + 1e-12),
                    1.5 / (np.abs(dz) + 1e-12),
                ]
            )
            w.writerows((i, t, ang, d * 1000, 10) for ang, d in zip(th, dist))
    return lidar, phone


class SingleTest(unittest.TestCase):
    def test_walk(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, phone = simulate(root)
            args = [str(walk), "--imu", str(phone), "--imu-start", "0", "--height", "1.5", "--compare"]
            tilt3d.main(args)
            rows = np.loadtxt(root / "room_single_traj.csv", delimiter=",", skiprows=1)
            x, yaw, _ = state(rows[:, 1])
            err = np.hypot(rows[:, 2] - x, rows[:, 3])
            print("단일 녹화 평균 위치 차이", err.mean(), "m")
            self.assertLess(err.mean(), 0.10)
            self.assertLess(np.abs(rows[:, 4] - np.degrees(yaw)).mean(), 2)
            self.assertTrue((root / "room_single_3d.ply").exists())
            data = (root / "room_single_3d_compare.html").read_text(encoding="utf-8")
            (_, left, right, _), _ = json.JSONDecoder().raw_decode(data.split("dim,left,right,note]=", 1)[1])
            self.assertNotEqual(left["points"], right["points"])
            self.assertIn("평균 위치 차이", right["delta"])

    def test_matching_scans_only(self):
        a = np.array([[2, 1, 2, 3, 0, 1], [3, 2, 50, 50, 0, 0], [4, 3, 1, 2, 0, 1]])
        b = np.array([[3, 2, 0, 0, 0, 1], [2, 1, 2.03, 3.04, 0, 1]])
        self.assertIn("5.0 cm", map_compare.difference(a, b))
        self.assertIn("없어요", map_compare.difference(a, b[:1]))

    def test_down_180(self):
        scan = (1, np.array([0, 180]), np.array([2000, 2000]))
        _, x, y, z = single3d.project(scan, 0.15, np.pi, None, np.pi / 6)
        np.testing.assert_allclose(x, [np.sqrt(3), -np.sqrt(3)])
        np.testing.assert_allclose(y, 0, atol=1e-10)
        np.testing.assert_allclose(z, [1, -1])

    def test_no_wall(self):
        args = tilt3d.build_parser().parse_args(["test", "--height", "1.5"])
        scans = [(i * 0.15, np.zeros(100), np.full(100, 3000)) for i in range(8)]
        with self.assertRaisesRegex(ValueError, "벽 점"):
            single3d.track(scans, args, None, np.pi / 6)

    def test_no_phones(self):
        with self.assertRaisesRegex(SystemExit, "LiDAR IMU"):
            with tempfile.TemporaryDirectory() as d:
                walk, _ = simulate(Path(d))
                tilt3d.main([str(walk)])


class LiveTest(unittest.TestCase):
    def test_live3d_replay(self):
        """실시간 3D: 처음 바퀴들로 기울기를 정하고, 바퀴마다 위치와 3D 점이 쌓이는지"""
        import types
        with tempfile.TemporaryDirectory() as d:
            walk, _ = simulate(Path(d))
            scans = slam2d.load_walk(str(walk))
        a = types.SimpleNamespace(down=0.0, ceiling=None, height=1.5, tilt="auto", voxel=0.05,
                                  min_range=0.3, blind=None)
        live = live2d.Live3D(a)
        outs = [live.step(t, th, dist) for t, th, dist in scans]
        self.assertTrue(all(o is None for o in outs[:live.WARMUP - 1]))
        self.assertIsNotNone(live.tilt)
        self.assertTrue(10 < live.tilt < 40, live.tilt)
        self.assertEqual(len(live.poses), len(scans))
        self.assertGreater(len(live.map_pts), 1000)
        z = live.map_pts[:, 2]
        # 시험 방은 바닥 0 m, 천장 3 m
        self.assertTrue(-0.3 < np.percentile(z, 5) and np.percentile(z, 95) < 3.4)

    def test_track_uses_same_steps(self):
        """track()은 Track3D를 바퀴마다 부른 것과 같아야 함 (실시간과 저장 결과가 같은 계산)"""
        import types
        with tempfile.TemporaryDirectory() as d:
            walk, _ = simulate(Path(d))
            scans = slam2d.load_walk(str(walk))
        a = types.SimpleNamespace(down=0.0, height=1.5, voxel=0.04, min_range=0.3, max_range=8.0, ceiling=None)
        _, poses = single3d.track(scans, a, None, np.radians(24))
        tr = single3d.Track3D(a, None, np.radians(24))
        rows = np.array([tr.step(s)[0] for s in scans])
        np.testing.assert_allclose(rows, poses)
