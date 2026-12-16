"""정답을 아는 모의 측정으로 2D 회전과 3D 기울기, 시간 맞추기를 확인한다."""

import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from laptop import imu, phyphox, slam2d, tilt3d


def yaw(t):
    return 0.6 * (1 - np.cos(np.maximum(t - 3, 0) * 2))


def pitch(t):
    return 0.55 + 0.13 * np.sin(np.maximum(t - 3, 0) * 2)


def phone(path, tilted=False, gyro_only=False, gap=False):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["phone_s", "sensor", "x", "y", "z", "unit", "pc_request_unix_s", "pc_response_unix_s"])
        for i in range(701):
            t = i / 50 - 3
            if gap and 4 < t < 5:
                continue
            pc = 1000 + (i + 9) // 10 * 0.2
            p = pitch(t) if tilted else 0
            gx = -0.26 * np.cos(2 * (t - 3)) if tilted and t > 3 else 0
            gz = 1.2 * np.sin(2 * max(t - 3, 0)) if not tilted else 0
            w.writerow([t + 3, "gyro", gx, 0, gz + 0.005, "rad/s", pc - 0.01, pc + 0.01])
            if not gyro_only:
                w.writerow(
                    [t + 3, "accel", 0, -9.81 * np.sin(p), 9.81 * np.cos(p), "m/s²", pc - 0.01, pc + 0.01]
                )


def position(t):
    return 0.3 * np.maximum(0, t - 3)


def room():
    # 3초 뒤부터 직사각형 방 안에서 직진하며 좌우로 방향을 바꾼다.
    th = np.arange(360)
    for t in np.arange(1, 10, 0.15):
        beam_t = t - 0.15 * (1 - th / 360)
        angle = yaw(beam_t) - np.radians(th)
        x, y = np.cos(angle), np.sin(angle)
        d = np.minimum((np.where(x > 0, 4, -3) - position(beam_t)) / (x + 1e-12), np.where(y > 0, 2, -3) / (y + 1e-12))
        yield t, th, d * 1000


class FusionTest(unittest.TestCase):
    def test_still_bias(self):
        # 시작 시각부터 천천히 돌면 그 이전의 안정된 자이로 표본만 기준으로 삼는다.
        t = np.arange(0, 10, 0.02)
        zero = np.zeros(len(t))
        gyro = np.c_[t, zero, zero, np.where(t < 4, 0.002, 0.060)]
        accel = np.c_[t, zero, zero, zero + 9.81]
        rows = {"gyro": gyro, "accel": accel}
        np.testing.assert_allclose(imu.still_bias(rows, 5, 4), [0, 0, 0.002])
        accel[:, 1] = np.sin(t * 10)
        self.assertIsNone(imu.still_bias(rows, 5, 4))
        self.assertIsNone(imu.still_bias({"gyro": gyro, "accel": []}, 5, 4))

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "phone_test.csv"
        self.walk = Path(folder.name) / "walk01.csv"
        self.args = SimpleNamespace(imu=self.path, imu_start=3, file=self.walk)

    def test_pair(self):
        phone(self.path)
        self.walk.write_text("scan,t_s\n0,1.0\n1,1.2\n2,1.4\n", encoding="utf-8")
        phyphox.pair(self.walk, self.path, {0: (1, 1004.01), 1: (1.2, 1004.2), 2: (1.4, 1004.43)})
        self.args.imu_start = None
        m = imu.Motion(self.args, 10)
        self.assertAlmostEqual(m.turn(1, 4), yaw(4), places=3)
        with self.assertRaises(ValueError):
            imu.auto_start(self.walk, "other.csv", {})

    def test_gyro_only_and_gap(self):
        phone(self.path, gyro_only=True)
        m = imu.Motion(self.args, 10)
        self.assertAlmostEqual(m.turn(1, 4), yaw(4), places=3)
        with self.assertRaisesRegex(ValueError, "가속도"):
            imu.Motion(self.args, 10, True)
        phone(self.path, gap=True)
        with self.assertRaisesRegex(ValueError, "끊겼"):
            imu.Motion(self.args, 10)
        phone(self.path)
        self.args.imu_start = 30
        with self.assertRaisesRegex(ValueError, "덮지"):
            imu.Motion(self.args, 10)

    def test_late_still(self):
        # 시작 때 0.6초 동안 회전한 후 멈춰도 첫 회전량을 잃지 않는다.
        phone(self.path, gyro_only=True)
        with self.path.open(encoding="utf-8") as f:
            rows = list(csv.reader(f))
        for r in rows[1:]:
            if 3 <= float(r[0]) < 3.6:
                r[4] = "0.505"
        with self.path.open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows(rows)
        m = imu.Motion(self.args, 10)
        self.assertAlmostEqual(m.turn(0, 2), 0.295, places=3)
        self.assertAlmostEqual(m.turn(3, 4), yaw(4), places=3)

    def test_reconstruct_before_anchor(self):
        t = np.arange(301) / 50
        rate = np.zeros((len(t), 3))
        rate[:, 0] = -0.4 * np.clip(1 - t, 0, 1)
        p = 0.3 + 0.2 * (1 - np.maximum(1 - t, 0) ** 2)
        acc = 9.81 * np.column_stack([np.zeros_like(t), -np.sin(p), np.cos(p)])
        bias, v, begin = imu.calibration(t, rate, t, acc)
        self.assertGreaterEqual(begin, 1)
        up = imu.gravity(t, rate - bias, t, acc, v, begin)
        np.testing.assert_allclose(up, acc / 9.81, atol=1e-5)

    def test_face_down(self):
        """흔들림이 아니라 화면이 아래를 향한 경우는 장착 방향을 알려 준다."""
        t = np.arange(301) / 50
        rate = np.zeros((len(t), 3))
        acc = np.tile([0.0, -3.2, -9.25], (len(t), 1))
        with self.assertRaisesRegex(ValueError, "화면이 아래를 향하거나"):
            imu.calibration(t, rate, t, acc)
        acc[:, 2] = 9.25
        self.assertEqual(imu.calibration(t, rate, t, acc, quiet=True)[2], 0)

    def test_no_still(self):
        t = np.arange(901) / 50
        rate = np.zeros((len(t), 3))
        rate[t < 15, 2] = 0.4
        with self.assertRaisesRegex(ValueError, "안정된 자이로"):
            imu.calibration(t, rate)

    def test_2d(self):
        phone(self.path)
        scans = list(room())
        a = slam2d.build_parser().parse_args(["walk01.csv"])

        def error():
            poses, _, times, _, _ = slam2d.run_slam(scans, a)
            ref = np.array([yaw(t) for _, t in times])
            dx = poses[:, 0] - position(np.array([t for _, t in times]))
            return np.degrees(np.mean(np.abs(poses[:, 2] - ref))), np.hypot(dx, poses[:, 1]).mean()

        before, dist0 = error()
        a.motion = imu.Motion(self.args, 10)
        after, dist1 = error()
        print(f"모의 2D 위치 평균 오차 {dist0:.4f} m → {dist1:.4f} m")
        self.assertLess(dist1, dist0)
        print(f"모의 2D 방향 평균 절대 오차 {before:.3f}° → {after:.3f}°")
        self.assertLess(after, before)
        self.assertLess(after, 0.5)

    def test_3d(self):
        phone(self.path, tilted=True)
        a = tilt3d.build_parser().parse_args(["test", "--poses", "test", "--height", "1.7"])
        poses = np.array([[0, 0, 0, 0, 0], [1, 10, 0, 0, 0]])
        scans = []
        for t in np.arange(1, 10, 0.15):
            th = np.arange(6.0)
            p = pitch(t - 0.15 * (1 - th / len(th)))
            d = 1700 / (np.sin(p) * np.cos(np.radians(th)))
            scans.append((t, th, d))
        before = tilt3d.build_cloud(scans, poses, a, lambda t: np.degrees(0.55))
        a.motion = imu.Motion(self.args, 10, True)
        after = tilt3d.build_cloud(scans, poses, a, None)
        e0, e1 = [np.mean(np.abs(points[:, 2])) for points in (before, after)]
        print(f"모의 3D 바닥 높이 평균 절대 오차 {e0:.4f} m → {e1:.4f} m")
        self.assertLess(e1, e0)
        self.assertLess(e1, 0.01)

    def test_roll(self):
        a = tilt3d.build_parser().parse_args(["test", "--poses", "test", "--height", "1.7", "--down", "180"])
        a.motion = SimpleNamespace(attitude=lambda t: (0, np.pi / 6))
        poses = np.array([[0, 0, 0, 0, 0], [1, 1, 0, 0, 0]])
        p = tilt3d.build_cloud([(1, np.array([90]), np.array([1000]))], poses, a, None)
        np.testing.assert_allclose(p[0], [0, -np.cos(np.pi / 6), 2.2], atol=1e-8)

    def test_unclear_mount(self):
        # 수평, 대각선, 중간에 고정 방향이 바뀐 기기를 임의로 회전하지 않는다.
        up = np.tile([0.0, 0.0, 1.0], (40, 1))
        rate = np.zeros_like(up)
        with self.assertRaisesRegex(ValueError, "수평"):
            imu.align_device(up, rate, up * 9.81)
        up[:] = [-0.4, -0.4, np.sqrt(0.68)]
        with self.assertRaisesRegex(ValueError, "불분명"):
            imu.align_device(up, rate, up * 9.81)
        up[:20] = [0.5, 0, np.sqrt(0.75)]
        up[20:] = [-0.5, 0, np.sqrt(0.75)]
        with self.assertRaisesRegex(ValueError, "불분명"):
            imu.align_device(up, rate, up * 9.81)
