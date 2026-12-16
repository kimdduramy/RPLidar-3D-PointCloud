"""QR 코드: 참고 라이브러리(qrcode)와 칸 하나까지 같고 OpenCV로 읽힌 결과를 지문으로 고정해 둔다.
(확인할 때만 qrcode·opencv를 따로 설치해서 비교했고, 프로그램은 추가 설치 없이 동작)"""

import hashlib
import unittest

from laptop import qr


def fingerprint(m):
    return hashlib.sha1("".join("1" if v else "0" for row in m for v in row).encode()).hexdigest()


class QRTest(unittest.TestCase):
    def test_known_codes(self):
        cases = [
            ("http://192.168.137.1:8000", 25, "bfdf1307c0755bf722928854a4a7df31e5aafe02"),
            (qr.wifi_text("청미프 핫스팟", "pass;word:12"), 33, "7aee0bb9eeaa141958c5999baf5cc46cbe4271bc"),
            ("http://192.168.137.1:8000/" + "y" * 120, 49, "242aa8e2f268b26238fa8e86e9865eff73f59f6c"),
        ]
        for text, size, fp in cases:
            m = qr.make(text)
            self.assertEqual(len(m), size)
            self.assertEqual(fingerprint(m), fp, text)

    def test_finder_and_limits(self):
        m = qr.make("A")
        self.assertEqual(len(m), 21)
        for x0, y0 in ((0, 0), (14, 0), (0, 14)):  # 세 모서리 무늬: 바깥 검은 테두리 + 가운데 3×3
            self.assertTrue(all(m[y0][x0 + i] and m[y0 + 6][x0 + i] for i in range(7)))
            self.assertTrue(all(m[y0 + 2 + j][x0 + 2 + i] for i in range(3) for j in range(3)))
        self.assertEqual(qr.wifi_text("a;b", ""), "WIFI:T:nopass;S:a\;b;;")
        with self.assertRaises(ValueError):
            qr.make("x" * 200)


if __name__ == "__main__":
    unittest.main()
