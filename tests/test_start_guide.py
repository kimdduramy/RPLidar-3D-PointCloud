"""녹화마다 실제로 받은 센서 값이 안정된 뒤 출발을 한 번만 안내하는지 확인한다."""

import unittest
from unittest.mock import patch

from laptop import live2d, slam2d

from laptop.start_guide import StartGuide


class GuideTest(unittest.TestCase):
    def setUp(self):
        self.guide = StartGuide("3d", ("gyro", "accel"))
        self.st = dict(source="live", session=42, mode="3d", rx_age=0, tilt=21, imu3d=True)
        self.anchors = {i: (i+1, 101+i) for i in range(5)}
        self.last = -1

    def feed(self, end, spin=0, gravity=9.25, paused=False, gap=False):
        for k in range(self.last+1, end+1):
            if gap and 12 <= k < 17:
                continue
            batch = {"gyro": [], "accel": []}
            for i in range(k*10-9, k*10+1):
                t = 90+i/50
                batch["gyro"].append((t, 0, 0, spin))
                if gravity is not None:
                    batch["accel"].append((t, 0, -3.2, gravity))
            now = 100+k/5
            self.guide.add(now-0.01, now+0.01, not paused, batch)
        self.last = end
        self.st["t"] = end/5
        return self.check()

    def check(self, delay=0):
        return self.guide.check(self.st, self.anchors, "42", 100.01+self.last/5+delay)[0]

    def test_six_seconds_once(self):
        self.assertEqual(self.feed(29), "wait")
        self.assertEqual(self.feed(30), "signal")
        self.assertEqual(self.feed(35, spin=1), "go")
        self.assertEqual(self.check(delay=2), "error")

    def test_recent_motion(self):
        self.feed(24)
        self.assertEqual(self.feed(30, spin=0.8), "wait")
        self.assertEqual(self.feed(39), "signal")

    def test_no_calibration(self):
        self.assertEqual(self.feed(31, spin=0.3), "wait")
        self.assertEqual(self.feed(76, spin=0.3), "error")

    def test_late_still(self):
        self.assertEqual(self.feed(32, spin=0.3), "wait")
        self.assertEqual(self.feed(44), "signal")

    def test_accel(self):
        self.assertEqual(self.feed(76, gravity=0), "error")

    def test_face_down(self):
        # 6초 전에도 바로 알리고, 화면을 위로 돌리면 다시 영점을 찾는다.
        self.assertEqual(self.feed(10, gravity=-9.25), "error")
        self.assertIn("화면이 아래", self.guide.check(self.st, self.anchors, "42", 100.01 + 2)[1])
        self.assertEqual(self.feed(31, gravity=-9.25), "error")
        self.assertFalse(self.guide.failed)
        self.assertEqual(self.feed(40), "signal")

    def test_data_gap(self):
        self.assertEqual(self.feed(31, gap=True), "error")

    def test_missing_sensor(self):
        self.assertEqual(self.feed(31, gravity=None), "error")

    def test_stale_or_wrong_recording(self):
        self.assertEqual(self.feed(31, paused=True), "error")
        self.st["session"] = 41
        self.assertEqual(self.feed(32), "wait")
        self.st["session"] = 42
        self.assertEqual(self.check(delay=3), "error")
        self.st["rx_age"] = 2
        self.assertEqual(self.check(), "error")
        self.st.update(rx_age=0, error3d="3D 중지")
        self.assertEqual(self.check(), "error")
        self.st.update(error3d=None, source="replay")
        self.assertEqual(self.check(), "wait")
        self.st.update(source="live", imu3d=False)
        self.assertEqual(self.check(), "error")
        self.st.update(imu3d=True, tilt=None)
        self.assertEqual(self.check(), "wait")
        self.st.update(tilt=22)
        self.anchors.clear()
        self.assertEqual(self.check(), "error")

    def test_phone_signal(self):
        args = live2d.build_parser().parse_args(["--no-save"])
        live = live2d.Live(args, slam2d.build_parser().parse_args(["live"]))
        live._new_session(42)
        with patch("time.monotonic", return_value=30):
            live.last_rx = 30
            live.set_cue("41", "signal", "이전 녹화")
            self.assertNotIn("cue", live.state(0, 0, 0))
            live.set_cue("42", "signal", StartGuide.SIGNAL)
            self.assertEqual(live.state(0, 0, 0)["cue"]["text"], StartGuide.SIGNAL)
        with patch("time.monotonic", return_value=33):
            live.last_rx = 33
            self.assertNotIn("cue", live.state(0, 0, 0))
            live.set_cue("42", "signal", StartGuide.SIGNAL)
            live.set_cue("42", None, "")
            self.assertNotIn("cue", live.state(0, 0, 0))

    def test_handheld(self):
        for k in range(31):
            batch = {"gyro": [], "accel": []}
            for i in range(k*10-9, k*10+1):
                t = 90+i/50
                batch["gyro"].append((t, 0.085 if i % 2 else -0.085, 0, 0))
                batch["accel"].append((t, 0, -3.2, 9.25))
            now = 100+k/5
            self.guide.add(now-0.01, now+0.01, True, batch)
        self.last = 30
        self.st["t"] = 6
        self.assertEqual(self.check(), "signal")

    def test_2d_gyro(self):
        self.st.update(mode="2d")
        self.guide = StartGuide("2d", ("gyro",))
        self.assertEqual(self.feed(31, gravity=None), "signal")
