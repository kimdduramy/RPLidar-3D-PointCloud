"""녹화가 끝난 뒤 깃허브에 같이 올릴 미리보기를 자동으로 만드는지 확인한다."""

import json
import shutil
import tempfile
import unittest
from pathlib import Path

from laptop import auto_view

ROOT = Path(__file__).resolve().parent.parent


class AutoViewTest(unittest.TestCase):
    def test_2d_preview(self):
        with tempfile.TemporaryDirectory() as d:
            walk = Path(d) / "walk10.csv"
            shutil.copyfile(ROOT / "recordings" / "walk10.csv", walk)
            ok, msg = auto_view.make(walk, "2d")
            self.assertTrue(ok, msg)
            self.assertIn("walk10_view.png", msg)
            self.assertTrue((Path(d) / "walk10_view.png").stat().st_size > 1000)
            self.assertTrue((Path(d) / "walk10_map.png").exists())  # 원래 결과도 그대로

    def test_3d_needs_phone(self):
        with tempfile.TemporaryDirectory() as d:
            walk = Path(d) / "walk30.csv"
            walk.write_text("scan,t_s,theta_deg,dist_mm,quality\n", encoding="utf-8")
            old = Path(d) / "walk30_view.png"
            old.write_text("old")
            ok, msg = auto_view.make(walk, "3d", 180)
            self.assertFalse(ok)
            self.assertIn("폰 기록", msg)
            # 폰 파일 이름이 경로를 가리키면 따라가지 않는다.
            Path(d, "walk30.imu.json").write_text(json.dumps({"phone": "../secret.csv"}), encoding="utf-8")
            with self.assertRaises(ValueError):
                auto_view.command(walk, "3d")
            Path(d, "phone").mkdir()
            Path(d, "phone", "phone_1.csv").write_text("x")
            Path(d, "walk30.imu.json").write_text(json.dumps({"phone": "phone_1.csv"}), encoding="utf-8")
            cmd, copies = auto_view.command(walk, "3d", 180)
            self.assertIn("--auto-height", cmd)
            self.assertIn("--down", cmd)
            self.assertEqual(cmd[cmd.index("--down") + 1], "180")
            self.assertEqual([dst.name for _, dst in copies], ["walk30_view.png", "walk30_view.html"])


if __name__ == "__main__":
    unittest.main()
