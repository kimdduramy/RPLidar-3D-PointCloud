"""실제 장비나 네트워크 없이 실시간 2D 기능 확인."""
import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from chungmi import load_config
from chungmi.demo2d import demo_scan
from chungmi.motion import Motion
from laptop.slam2d import build_parser, iter_slam, load_walk
from rpi import record_live as live


class MappingTests(unittest.TestCase):
    def test_moving_sensor(self):
        for moving in (True, False):
            scans = (demo_scan(i/6, moving) for i in range(91))
            motion = Motion()
            detections = []
            sizes = []
            args = build_parser().parse_args(["test"])
            for i, frame in enumerate(iter_slam(scans, args, motion.observe)):
                sizes.append(len(frame.walls))
                if motion.dots:
                    detections.append(i)
                    t = i/6
                    actual = [1.55 + 0.35*np.sin(t), 2.55*np.sin((t-3)*0.51)]
                    self.assertLess(np.linalg.norm(np.array(motion.dots[0])-actual), 0.5)
            self.assertGreater(sizes[-1], 2*sizes[0])
            self.assertLess(np.linalg.norm(frame.pose[:2]), 0.2)
            if moving:
                self.assertGreater(len(detections), 25)
            else:
                self.assertEqual(detections, [])

    def test_blank_scan(self):
        session = live.Session(load_config(), "demo")
        session._map(iter([demo_scan(0), (0.2, np.array([]), np.array([]))]))
        state = session.snapshot()
        self.assertTrue(state["walls"])
        self.assertEqual(state["dots"], [])
        self.assertEqual(state["scan"], [])
        self.assertIsNone(state["score"])

    def test_classroom(self):
        session = live.Session(load_config(), "walk17")
        scans = load_walk(live.ROOT / "recordings/walk17.csv")
        session._map(iter(scans))
        state = session.snapshot()
        self.assertEqual(state["count"], len(scans))
        self.assertGreater(len(state["walls"]), 1000)
        self.assertLess(np.linalg.norm(state["pose"][:2]), 0.5)
        json.dumps(state, allow_nan=False)


class CaptureTests(unittest.TestCase):
    def test_record_then_disconnect(self):
        lidar = Mock()

        def scans():
            yield [(2, 3, 500)]  # 첫 바퀴는 버린다
            yield [(15, 90, 3000), (0, 123, 0)]
            raise OSError("USB")

        lidar.iter_scans.return_value = scans()
        stop = Mock()
        stop.is_set.return_value = stop.wait.return_value = False
        cfg = load_config()
        with tempfile.TemporaryDirectory() as tmp:
            cfg["output"]["dir"] = tmp
            publish = Mock()
            with self.assertRaisesRegex(OSError, "USB"):
                live.record(cfg, stop, publish, Mock(), device=lambda *_: lidar)
            path, = Path(tmp).glob("walk_live_*.csv")
            self.assertEqual(len(load_walk(path)), 1)
            self.assertIn("90.00,3000.0,15", path.read_text())
            publish.assert_called_once()
        lidar.start_motor.assert_called_once()
        lidar.stop.assert_called_once()
        lidar.stop_motor.assert_called_once()
        lidar.disconnect.assert_called_once()

    def test_stop_during_startup(self):
        cfg = load_config()
        lidar = Mock()
        stop = threading.Event()
        stop.set()
        lidar.stop.side_effect = OSError("통신 실패")
        with tempfile.TemporaryDirectory() as tmp:
            cfg["output"]["dir"] = tmp
            with self.assertRaisesRegex(RuntimeError, "모터 정지"):
                live.record(cfg, stop, Mock(), Mock(), device=lambda *_: lidar)
        lidar.stop_motor.assert_called_once()
        lidar.disconnect.assert_called_once()

    def test_single_session(self):
        session = live.Session(load_config(), "demo")
        self.assertFalse(session.start("../config.yaml"))
        self.assertTrue(session.start("demo"))
        self.assertFalse(session.start("lidar"))
        session.end()
        session.thread.join(3)
        self.assertEqual(session.snapshot()["status"], "done")

    def test_map_failure_does_not_block_capture(self):
        session = live.Session(load_config(), "lidar")
        captured = []

        def record(cfg, stop, publish, report):
            for i in range(20):
                publish(demo_scan(i/6))
                captured.append(i)
        with patch.object(live, "record", record), patch.object(session, "_map", side_effect=ValueError("test")):
            session.start("lidar")
            session.thread.join(3)
        state = session.snapshot()
        self.assertEqual(len(captured), 20)
        self.assertIn("test", state["map_error"])
        self.assertEqual(state["status"], "done")


if __name__ == "__main__":
    unittest.main()
