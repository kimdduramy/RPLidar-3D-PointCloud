"""이번 녹화의 시작 시각과 실제 센서 표본으로 노트북의 출발 안내를 결정한다."""

from collections import deque

import numpy as np

if __package__:
    from . import imu
else:
    import imu


class StartGuide:
    WAIT = 6.0
    SIGNAL = "✓  안정 확인 · 출발하세요!"

    def __init__(self, mode, sensors):
        self.mode = mode
        self.required = ("gyro", "accel") if mode == "3d" or "accel" in sensors else ("gyro",)
        self.samples = {k: deque(maxlen=16000) for k in self.required}
        self.clocks = {}
        self.started = False
        self.failed = ""
        self.measuring = False
        self.last = {}

    def add(self, begin, end, measuring, batch):
        self.measuring = measuring
        for k in self.required:
            if batch.get(k):
                self.last[k] = end
                if not self.started and not self.failed:
                    self.samples[k].extend(batch[k])
        if not self.started and not self.failed and 0 <= end - begin < 0.25:
            latest = [rows[-1][0] for rows in batch.values() if rows]
            if latest:
                self.clocks[begin, end] = max(latest)
                if len(self.clocks) > 60:
                    del self.clocks[next(iter(self.clocks))]

    def check(self, st, anchors, session, now):
        """초록 신호는 한 번만 낸다. 출발 후 걷는 동작을 정지 검사에 넣지 않는다."""
        if self.failed:
            return "error", self.failed
        if (st.get("source") != "live" or not session or str(st.get("session")) != session
                or st.get("mode") != self.mode):
            return "wait", "이번 녹화의 라이다 신호 대기 중"
        elapsed = st["t"]
        if st.get("rx_age") is None or st["rx_age"] > 1:
            return "error", "라이다 수신을 확인하세요"
        if not self.measuring:
            return "error", "폰에서 측정 ▶ 확인"
        for k in self.required:
            if k not in self.last or not 0 <= now - self.last[k] < 1:
                return "error", ("자이로" if k == "gyro" else "가속도") + " 수신을 확인하세요"
        if self.mode == "3d":
            if not st.get("imu3d"):
                return "error", "폰 보정이 꺼져 있어요"
            if (st.get("error3d") or "").startswith("영점 찾는 중"):
                return "wait", st["error3d"]
            if st.get("error3d"):
                return "error", st["error3d"].split(". ")[0]
        if self.started:
            return "go", "출발 신호 완료 · 측정 중"
        accel = self.samples.get("accel")
        if accel and len(accel) >= 10:
            # 6초를 다 기다리기 전에 장착 방향부터 알려 준다. 바로잡으면 계속 진행한다.
            recent = np.asarray(list(accel)[-25:])[:, 1:]
            if imu.face_down(np.median(recent, axis=0)):
                return "error", imu.FACE_DOWN
        if elapsed < self.WAIT:
            return "wait", f"가만히 계세요  ·  {int(elapsed * 10) / 10:.1f} / 6초"
        if len(anchors) < 3:
            return "error", "라이다 시각 부족 · 다시 녹화하세요"
        if self.mode == "3d" and st.get("tilt") is None:
            return "wait", "3D 기울기 확인 중 · 가만히 계세요"
        try:
            epoch = imu.phone_epoch(self.clocks)
        except ValueError:
            return "error", "폰 시각 불안정 · 연결 확인"
        start = min(received - t for t, received in anchors.values()) - epoch
        ends = [rows[-1][0] for rows in self.samples.values()]
        if max(ends) - min(ends) > imu.GAP:
            return "wait", "자이로와 가속도 수신 대기 중"
        stop = min(ends) - start
        if stop < elapsed - 0.75 or stop > elapsed + 1:
            return "error", "폰과 라이다 시간 차이 확인"
        if stop < self.WAIT:
            return "wait", "6초 구간의 센서 값 대기 중"
        try:
            # 저장 후 보정과 같은 영점 탐색 범위를 적용한다.
            data = []
            for k in self.required:
                label = "자이로" if k == "gyro" else "가속도"
                data.extend(imu.series(self.samples[k], start, stop, label))
            try:
                imu.calibration(*data, quiet=True)
            except ValueError as exc:
                if imu.FACE_DOWN in str(exc) and data[0][-1] < imu.CALIBRATION_LIMIT:
                    return "error", imu.FACE_DOWN
                if data[0][-1] < imu.CALIBRATION_LIMIT:
                    return "wait", f"영점 찾는 중 · 가만히 계세요 ({stop:.1f}/{imu.CALIBRATION_LIMIT:.0f}초)"
                raise
        except ValueError as exc:
            self.failed = str(exc).split(". ")[0].rstrip(".") + ". 다시 녹화하세요"
            return "error", self.failed
        # 초반에만 잠깐 멈췄다가 신호 직전에 움직였을 수도 있다.
        recent = []
        for t, values in zip(data[::2], data[1::2]):
            recent.extend((t - (stop - 1.5), values))
        try:
            imu.calibration(*recent, quiet=True)
        except ValueError as exc:
            what = "가속도" if "가속도" in str(exc) else "자이로"
            return "wait", f"{what} 불안정 · 조금 더 가만히 계세요"
        if self.mode == "2d" and len(data) == 4:
            up = np.median(data[3][data[2] >= stop - 1.5], axis=0)
            if imu.unit(up)[2] < np.cos(np.deg2rad(15)):
                return "wait", "2D는 기기를 수평으로 들어 주세요"
        self.started = True
        self.samples.clear()
        return "signal", self.SIGNAL
