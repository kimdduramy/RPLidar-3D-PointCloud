"""센서 묶음이 라이다보다 늦게 도착해도 해당 시각의 자세를 쓰는지 확인한다."""

import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np

from laptop import live2d, single3d, tilt3d
from test_single3d import simulate, state


class LiveImuTest(unittest.TestCase):
    def test_stream(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            walk, phone = simulate(root)
            dest = root / "live.csv"
            a = live2d.build_parser().parse_args(["--3d", "--live-imu", str(dest)])
            live = live2d.Live3D(a)
            scans = tilt3d.load_walk(walk)
            with phone.open(encoding="utf-8") as src, dest.open("w", newline="", encoding="utf-8") as f:
                data = csv.reader(src)
                w = csv.writer(f)
                w.writerow(next(data) + ["pc_request_unix_s", "pc_response_unix_s"])
                rows = list(data)
                tilts = []
                for t, theta, dist in scans:
                    # 매번 한 바퀴보다 조금 덜 받은 상태에서 계산한다.
                    limit = int((t - 0.04) * 5) / 5
                    while rows and float(rows[0][0]) <= limit:
                        r = rows.pop(0)
                        end = 1000 + np.ceil(float(r[0]) * 5 - 1e-8) / 5
                        w.writerow(r + [end - 0.01, end + 0.01])
                    f.flush()
                    live.step(t, theta, dist, received=1000+t)
                    self.assertFalse(live.failed, live.error)
                    if live.poses:
                        last = scans[len(live.poses)-1][0]
                        self.assertLess(last, t)
                        self.assertAlmostEqual(live.tilt, np.degrees(state(last)[2]), delta=0.4)
                        tilts.append(live.tilt)
                self.assertGreater(np.ptp(tilts), 13)
                self.assertGreater(len(live.poses), len(scans)-4)
                self.assertIs(live.tracker.motion, live.motion)
                # 같은 방향, 같은 거리여도 한 바퀴 안에서 기울기가 바뀌면 높이가 달라진다.
                bt, _, _, z = single3d.project((6.2, np.zeros(5), np.full(5, 2000)), 0.15, 0, live.motion, None)
                np.testing.assert_allclose(z, -2*np.sin(state(bt)[2]), atol=0.012)
                self.assertGreater(np.ptp(z), 0.04)
                n = len(live.poses)
                f.write("12,gyro,0")
                f.flush()
                for t in np.arange(10.1, 13, 0.15):
                    live.step(t, theta, dist, received=1000+t)
                self.assertTrue(live.failed)
                self.assertIn("지연", live.error)
                self.assertEqual(n, len(live.poses))
                self.assertIsNone(live.tracker.fixed)

    def test_sensor_missing(self):
        a = live2d.build_parser().parse_args(["--3d", "--live-imu", "missing.csv"])
        live = live2d.Live3D(a)
        live.step(1, [0], [1000], received=1001)
        self.assertTrue(live.failed)
        self.assertIsNone(live.tracker)
        self.assertFalse(live.poses)
