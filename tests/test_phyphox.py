"""실제 핸드폰 없이 수신과 저장을 확인한다."""

import csv
import io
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

    @patch("laptop.phyphox.http.client.HTTPConnection")
    def test_large_response(self, connect):
        response = connect.return_value.getresponse.return_value
        response.status = 200
        response.length = None
        # 마지막 측정값이 예전 8,000,000 바이트 경계 너머에 있다.
        data = b'{"buffer":' + b' ' * 8_000_000 + b'[1,2,3]}'
        response.read.side_effect = io.BytesIO(data).read
        self.assertEqual(phyphox.get(("127.0.0.1", 8080), "/get?gyrT=full"), {"buffer": [1, 2, 3]})
        connect.return_value.close.assert_called_once()

    @patch("laptop.phyphox.http.client.HTTPConnection")
    def test_incomplete_and_oversized(self, connect):
        response = connect.return_value.getresponse.return_value
        response.status = 200
        response.length = None
        response.read.return_value = b'{"buffer":[1,'
        with self.assertRaisesRegex(phyphox.ResponseError, "다시 연결"):
            phyphox.get(("127.0.0.1", 8080), "/get")
        response.length = phyphox.MAX_RESPONSE + 1
        with self.assertRaisesRegex(phyphox.ResponseError, "내보내고"):
            phyphox.get(("127.0.0.1", 8080), "/get")
        with patch.object(phyphox, "MAX_RESPONSE", 4):
            response.length = None
            response.read.return_value = b"12345"
            with self.assertRaisesRegex(phyphox.ResponseError, "내보내고"):
                phyphox.get(("127.0.0.1", 8080), "/get")

    @patch("laptop.phyphox.get")
    def test_distinct_samples(self, get):
        get.side_effect = [self.config, self.packet([0, 0.02]), self.packet([0.02, None, 0.04])]
        self.assertEqual(self.receive(), 6)
        batches = [event for key, event in self.events if key == "samples"]
        self.assertEqual(len(batches), 2)
        self.assertTrue(batches[-1][2])
        for key in ("gyro", "accel"):
            self.assertEqual(list(batches[-1][3][key]), [(0.04,) * 4])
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
