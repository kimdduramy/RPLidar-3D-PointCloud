"""실제 핸드폰 없이 수신과 저장을 확인한다."""

import csv
import tempfile
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch
from urllib.parse import parse_qs, urlsplit

from laptop import phyphox


class PhoneTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.stop = threading.Event()
        self.events = []
        xml = ET.parse(Path(__file__).resolve().parents[1] / "docs" / "LiDAR.phyphox")
        self.config = {"inputs": [
            {"source": sensor.get("type"),
             "outputs": [{o.get("component"): o.text} for o in sensor]}
            for sensor in xml.findall("input/sensor")
        ]}

    def packet(self, times):
        buffers = {key: {"buffer": times} for keys in phyphox.channels(self.config).values() for key in keys}
        return {"buffer": buffers, "status": {"session": "1", "measuring": True}}

    def receive(self):
        def send(key, value):
            self.events.append((key, value))
            if len([k for k, _ in self.events if k == "values"]) == 2:
                self.stop.set()
        return phyphox.record("http://192.168.137.2:8080/", self.stop, send, self.folder)

    def rows(self):
        with next(self.folder.glob("*.csv")).open(encoding="utf-8") as f:
            return list(csv.DictReader(f))

    @patch("laptop.phyphox.get")
    def test_distinct_samples(self, get):
        get.side_effect = [self.config, self.packet([0, 0.02]), self.packet([0.02, None, 0.04])]
        self.assertEqual(self.receive(), 6)
        query = parse_qs(urlsplit(get.call_args.args[1]).query)
        self.assertEqual(query["accX"], ["0.02|accT"])
        self.assertEqual(query["gyrY"], ["0.02|gyrT"])
        rows = self.rows()
        self.assertEqual(len(rows), 6)
        self.assertEqual({r["sensor"] for r in rows}, {"gyro", "accel"})

    @patch("laptop.phyphox.get")
    def test_disconnect(self, get):
        get.side_effect = [self.config, self.packet([0]), TimeoutError()]
        with self.assertRaises(TimeoutError):
            self.receive()
        self.assertEqual(len(self.rows()), 2)

    def test_gyro_only(self):
        names = ["gyr_time", "gyrX", "gyrY", "gyrZ"]
        config = {"buffers": [{"name": n} for n in names]}
        self.assertEqual(phyphox.channels(config), {"gyro": names})
        with self.assertRaises(ValueError):
            phyphox.channels({})

    def test_address(self):
        self.assertEqual(phyphox.address("192.168.137.2:8080"), ("192.168.137.2", 8080))
        for raw in ["", "https://example.org", "http://8.8.8.8"]:
            with self.assertRaises(ValueError):
                phyphox.address(raw)
