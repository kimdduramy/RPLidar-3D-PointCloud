"""기울인 한 번의 측정만으로 경로를 찾는지 알려진 방에서 확인한다."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from laptop import floor3d, live2d, map_compare, single3d, slam2d, tilt3d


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

    def test_recover_and_split(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, phone = simulate(root)
            args = [str(walk), "--imu", str(phone), "--imu-start", "0", "--height", "1.5"]
            a = tilt3d.build_parser().parse_args(args)
            scans = tilt3d.load_walk(walk)
            motion = tilt3d.imu.load(a, 10, tilted=True)
            # 16바퀴를 비워도 모서리를 다시 찾는다. 빠진 점과 경로는 억지로 채우지 않는다.
            missing = [(t, th, np.zeros_like(r) if 21 <= i < 37 else r)
                       for i, (t, th, r) in enumerate(scans)]
            cloud, rows = single3d.track(missing, a, motion, None)
            np.testing.assert_equal(np.flatnonzero(rows[:, 5] == 0), np.arange(21, 37))
            self.assertLess(abs(rows[-1, 2] - state(rows[-1, 1])[0]), 0.10)
            self.assertTrue(np.isnan(tilt3d.visible_path(rows)[21:37]).all())
            self.assertEqual(map_compare.panel(cloud, rows)["breaks"], [21])
            # 더 길게 끊기면 독립된 두 파일로 보관하고 원래의 바퀴 번호를 유지한다.
            with walk.open(encoding="utf-8") as f:
                raw = list(csv.reader(f))
            for line in raw[1:]:
                if 21 <= int(line[0]) < 43:
                    line[3] = "0"
            with walk.open("w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerows(raw)
            tilt3d.main(args + ["--compare"])
            for name, begin, end, other in (("single", 0, 20, "part02"), ("part02", 43, 59, "single")):
                page = (root / f"room_{name}_3d.html").read_text(encoding="utf-8")
                self.assertIn(f"room_{other}_3d.html", page)
                self.assertTrue((root / f"room_{name}_3d.ply").is_file())
                path = np.loadtxt(root / f"room_{name}_traj.csv", delimiter=",", skiprows=1)
                np.testing.assert_equal(path[:, 0], np.arange(begin, end + 1))
                np.testing.assert_equal(path[0, 2:4], 0)
            self.assertIn("부분 결과", (root / "room_single_3d_compare.html").read_text(encoding="utf-8"))

    def test_ceiling_needs_repeated_views(self):
        class Motion:
            def attitude(self, t):
                return np.radians(27 + np.sin(t) * 5), 0

            def heading(self, t):
                return 0

        args = tilt3d.build_parser().parse_args(["test", "--height", "0.9", "--down", "180"])
        motion = Motion()
        th = np.arange(360)
        scans = []
        for t in np.arange(0, 6, 0.15):
            bt = t - (0.15 if t else 0) * (1 - th / 360)
            dz = np.cos(np.radians(th)) * np.sin(motion.attitude(bt)[0])
            scans.append((t, th, 1700 / np.maximum(dz, 0.01)))
        self.assertEqual(floor3d.estimate_ceiling(scans, args, motion), (2.6, len(scans)))
        self.assertIsNone(floor3d.estimate_ceiling(scans[:5], args, motion))
        # 1.5초 부근만 보면 기울기가 거의 같아서 천장인지 확신할 수 없다.
        self.assertIsNone(floor3d.estimate_ceiling(scans[6:16], args, motion))
        mixed = [(t, a, d * (1.3 if i % 2 else 1)) for i, (t, a, d) in enumerate(scans)]
        self.assertIsNone(floor3d.estimate_ceiling(mixed, args, motion))

    def test_retry_checks_old_boundary(self):
        from unittest.mock import patch

        args = tilt3d.build_parser().parse_args(["test", "--height", "0.9"])
        args.motion = object()
        rows = np.zeros((40, 7))
        rows[:, 0], rows[:, 5] = np.arange(40), 0.9
        parts = [(None, rows[:20].copy()), (None, rows[20:].copy())]
        parts[0][1][4, 5] = 0
        new = [(None, rows)]
        with (
            patch.object(tilt3d.floor3d, "estimate_ceiling", return_value=(2.6, 30)),
            patch.object(tilt3d.single3d, "track_sections", return_value=new),
        ):
            out, used, note = tilt3d.retry_upper_walls(range(40), args, parts)
            self.assertIs(out, new)
            self.assertEqual(used.ceiling, 2.6)
            self.assertIsNone(args.ceiling)
            self.assertIn("높은 벽", note)
            rows[20, 5] = 0
            self.assertIs(tilt3d.retry_upper_walls(range(40), args, parts)[0], parts)
            rows[20, 5] = 0.9
            args.ceiling = 2.4
            self.assertIs(tilt3d.retry_upper_walls(range(40), args, parts)[0], parts)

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

    def test_tilt_log_only(self):
        """자이로 없이 기울기 기록(시각, 각도)만으로도 한 번 걷기가 되고, 고정 각도보다 낫다."""
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, _ = simulate(root)
            log = root / "tilt.csv"
            with log.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time_s", "tilt_deg"])
                for t in np.arange(0, 11, 0.02):
                    w.writerow([t, np.degrees(state(t)[2])])
            tilt3d.main([str(walk), "--phone", str(log), "--phone-col", "tilt", "--height", "1.5"])
            rows = np.loadtxt(root / "room_single_traj.csv", delimiter=",", skiprows=1)
            err = np.hypot(rows[:, 2] - state(rows[:, 1])[0], rows[:, 3]).mean()
            print("기울기 기록만 쓴 평균 위치 차이", err, "m")
            self.assertLess(err, 0.10)
            self.assertTrue((root / "room_single_3d.ply").exists())
            # 같은 녹화를 평균 각도 하나로만 계산하면 벽이 번져 위치가 더 틀어진다.
            a = tilt3d.build_parser().parse_args([str(walk), "--height", "1.5"])
            _, flat = single3d.track_sections(tilt3d.load_walk(walk), a, None, np.radians(24))[0]
            flat_err = np.hypot(flat[:, 2] - state(flat[:, 1])[0], flat[:, 3]).mean()
            print("고정 24° 평균 위치 차이", flat_err, "m")
            self.assertLess(err, flat_err)

    def test_no_phones(self):
        with self.assertRaisesRegex(SystemExit, "LiDAR IMU"):
            with tempfile.TemporaryDirectory() as d:
                walk, _ = simulate(Path(d))
                tilt3d.main([str(walk)])

    def test_floor_and_auto_height(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, phone = simulate(root)
            args = [str(walk), "--imu", str(phone), "--imu-start", "0", "--auto-height"]
            tilt3d.main(args)
            traj = root / "room_single_traj.csv"
            ply = root / "room_single_3d.ply"
            data = np.loadtxt(traj, delimiter=",", skiprows=1)
            np.testing.assert_allclose(data[:, 6], 1.5, atol=0.02)
            original = traj.read_bytes(), ply.read_bytes()
            floor = root / "같은 방_map.csv"
            x, y = np.linspace(-2, 3, 120), np.linspace(-2, 2, 120)
            walls = np.vstack(
                [np.c_[x, x * 0 + 2], np.c_[x, x * 0 - 2], np.c_[y * 0 - 2, y], np.c_[y * 0 + 3, y]]
            )
            np.savetxt(
                floor, floor3d.rotate(walls, -20) + [2, -1], header="x_m,y_m", comments="", delimiter=","
            )
            tilt3d.main(args + ["--map", str(floor)])
            self.assertEqual(original, (traj.read_bytes(), ply.read_bytes()))
            page = (root / "room_single_3d.html").read_text(encoding="utf-8")
            self.assertIn("같은 방_map.csv", page)
            pose = json.JSONDecoder().raw_decode(page.split("const floorPose=")[1])[0]
            self.assertLess(abs(pose[2] - 20), 2)
            fitted = floor3d.rotate(floor3d.load_map(floor), pose[2]) + pose[:2]
            self.assertLess(np.mean(np.linalg.norm(fitted - walls, axis=1)), 0.10)

    def test_fixed_wall_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            walk, phone = simulate(Path(d))
            a = tilt3d.build_parser().parse_args([str(walk), "--imu", str(phone), "--imu-start", "0"])
            motion = tilt3d.imu.load(a, 10, tilted=True)
            # 시작할 때 숙인 쪽 빔은 바닥에 닿기 전에 정면 벽에 닿는다.
            with self.assertRaisesRegex(ValueError, "직접 입력"):
                floor3d.estimate_height(tilt3d.load_walk(walk)[:12], a, motion)

    def test_floor_input(self):
        with tempfile.TemporaryDirectory() as d:
            walk, _ = simulate(Path(d))
            with self.assertRaisesRegex(ValueError, "map.csv"):
                floor3d.load_map(walk)
            walk.write_text("x_m,y_m\n1,0\n1,2\n1,nan\n")
            with self.assertRaisesRegex(ValueError, "map.csv"):
                floor3d.load_map(walk)
        pose, hint = floor3d.align_map(np.ones((10, 2)), np.zeros((3, 3)))
        np.testing.assert_equal(pose, [0, 0, 0])
        self.assertIn("원래 위치", hint)

    def test_tablet_edges(self):
        # 태블릿의 오른쪽이 센서 +X인 경우와 충전 단자가 -Y인 경우 등을 같은 움직임으로 비교한다.
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, phone = simulate(root)
            with phone.open(encoding="utf-8") as f:
                rows = list(csv.reader(f))
            args = [str(walk), "--imu", str(phone), "--imu-start", "90.258", "--auto-height"]
            reference = None
            for edge in ("+Y", "+X", "-X", "-Y"):
                with self.subTest(edge=edge):
                    with phone.open("w", newline="", encoding="utf-8") as f:
                        writer = csv.writer(f)
                        writer.writerow(rows[0])
                        for t, sensor, x, y, z, unit in rows[1:]:
                            x, y = float(x), float(y)
                            raw = {"+Y": (x, y), "+X": (y, -x), "-X": (-y, x), "-Y": (-x, -y)}
                            writer.writerow([float(t) + 90.258, sensor, *raw[edge], z, unit])
                    raw_file = phone.read_bytes()
                    tilt3d.main(args)
                    self.assertEqual(phone.read_bytes(), raw_file)
                    result = (root / "room_single_traj.csv").read_bytes(), (root / "room_single_3d.ply").read_bytes()
                    if reference is None:
                        reference = result
                    self.assertEqual(reference, result)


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
