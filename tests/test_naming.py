"""파일 이름 규칙(장소_추가센서_기울기조건_날짜시간_회차) 확인."""

import os
import tempfile
import time
import unittest

from chungmi import naming


class NamingTest(unittest.TestCase):
    def test_make_and_parse(self):
        when = time.strptime("20261217_143022", "%Y%m%d_%H%M%S")
        name = naming.make_name("교실1", "폰IMU", "수평", when, 1)
        self.assertEqual(name, "교실1_폰IMU_수평_20261217_143022_01")
        info = naming.parse_name(name + ".csv")
        self.assertEqual(info["place"], "교실1")
        self.assertEqual(info["sensor"], "폰IMU")
        self.assertEqual(info["tilt"], "수평")
        self.assertEqual(info["date"], "20261217")
        self.assertEqual(info["time"], "143022")
        self.assertEqual(info["round"], 1)

    def test_sanitize(self):
        # _와 공백·슬래시는 구분자를 깨지 않게 -로 바꾼다
        self.assertEqual(naming.sanitize_part("교실 1/2", "장소없음", 20), "교실-1-2")
        self.assertEqual(naming.sanitize_part("", "장소없음", 20), "장소없음")
        self.assertEqual(naming.sanitize_part("  ", "없음", 12), "없음")

    def test_old_and_new_recording(self):
        self.assertTrue(naming.is_walk_recording("walk10.csv"))
        self.assertFalse(naming.is_walk_recording("walk10_map.csv"))
        self.assertTrue(naming.is_walk_recording("교실1_폰IMU_수평_20261217_143022_01.csv"))
        self.assertFalse(naming.is_walk_recording("교실1_폰IMU_수평_20261217_143022_01_map.csv"))
        # 멈춰서 스캔(스윕)은 걸은 녹화가 아니다
        self.assertFalse(naming.is_walk_recording("교실1위치1_없음_스윕0-90_20261217_143022_01.csv"))
        self.assertTrue(naming.is_any_recording("교실1위치1_없음_스윕0-90_20261217_143022_01.csv"))
        self.assertTrue(naming.is_any_recording("pos01.csv"))
        self.assertFalse(naming.is_any_recording("walk10_traj.csv"))

    def test_next_round_and_unique(self):
        when = time.strptime("20261217_143022", "%Y%m%d_%H%M%S")
        with tempfile.TemporaryDirectory() as d:
            n1 = naming.unique_name(d, "교실1", "없음", "수평", when)
            self.assertTrue(n1.endswith("_01"))
            open(os.path.join(d, n1 + ".csv"), "w").close()
            # 같은 날 같은 조건이면 다음은 02
            n2 = naming.unique_name(d, "교실1", "없음", "수평", when)
            self.assertTrue(n2.endswith("_02"))
            # 기울기가 다르면 01부터
            n3 = naming.unique_name(d, "교실1", "없음", "기울기30도", when)
            self.assertTrue(n3.endswith("_01"))

    def test_valid_name_korean(self):
        self.assertTrue(naming.is_valid_name("교실1_폰IMU_수평_20261217_143022_01"))
        self.assertTrue(naming.is_valid_name("walk20"))
        self.assertFalse(naming.is_valid_name("walk 20"))
        self.assertFalse(naming.is_valid_name("../walk20"))

    def test_tilt_sweep_label(self):
        self.assertEqual(naming.tilt_label_sweep(0, 90), "스윕0-90")
        self.assertEqual(naming.tilt_label_sweep(0, 0), "기울기0도")


if __name__ == "__main__":
    unittest.main()
