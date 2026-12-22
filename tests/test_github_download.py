"""깃허브에서 가져오기: 종류 나누기, 검색, 덮어쓰지 않기 (인터넷 없이)"""
import io
import os
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "laptop"))
import github_download as g  # noqa: E402

FILES = {p: 1 for p in [
    "2026-12-16/ptest10.csv", "2026-12-16/ptest9.csv", "2026-12-16/ptest9.imu.json",
    "2026-12-16/phone_20261216_1.csv", "2026-12-16/import/live/live_014111.csv",
    "2026-12-16/import/walk/walk18_3d.ply", "2026-12-16/import/walk/walk18_traj.csv",
    "2026-12-22/결과/2D/x/ptest1_map.csv", "2026-12-22/결과/2D/x/ptest1_map.png",
    "2026-12-22/교실1_폰IMU_수평_20261222_143022_01.csv", "2026-12-22/big.csv.part0001",
    "2026-12-22/walk30.phone.csv"]}


class Search(unittest.TestCase):
    def test_kinds(self):
        self.assertEqual(g.search(FILES, ("녹화 원본",)), [
            "2026-12-22/교실1_폰IMU_수평_20261222_143022_01.csv", "2026-12-16/ptest9.csv", "2026-12-16/ptest10.csv"])
        self.assertEqual(g.search(FILES, ("폰 기록",)), ["2026-12-22/walk30.phone.csv", "2026-12-16/phone_20261216_1.csv"])
        self.assertEqual(g.search(FILES, ("2D 지도",), ext=".csv"), ["2026-12-22/결과/2D/x/ptest1_map.csv"])
        self.assertEqual(len(g.search(FILES)), len(FILES) - 2)  # .imu.json과 조각은 숨김

    def test_words(self):
        self.assertEqual(g.search(FILES, text="12-16 PTEST9"), ["2026-12-16/ptest9.csv"])
        self.assertEqual(g.search(FILES, text="없는이름"), [])


class Download(unittest.TestCase):
    def test_keep_existing(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(g, "ROOT", d):
            def get(body, path):
                with mock.patch.object(g, "_open", lambda *a, **k: io.BytesIO(body)):
                    return g.download(path, FILES, emit=lambda m: None)
            path = "2026-12-22/결과/2D/x/ptest1_map.csv"
            a, same, b = get(b"1", path), get(b"1", path), get(b"2", path)
            self.assertEqual(a, same)
            self.assertNotEqual(a, b)
            self.assertTrue(b.endswith("_map.csv"))
            with open(a, "rb") as f:
                self.assertEqual(f.read(), b"1")
            phone = get(b"3", "2026-12-22/walk30.phone.csv")
            self.assertEqual(os.path.dirname(phone), os.path.join(d, "data", "phone"))


if __name__ == "__main__":
    unittest.main()
