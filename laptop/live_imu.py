"""저장 중인 phyphox 기록에서 라이다와 시간이 겹치는 부분만 실시간 3D에 전달한다."""

import csv
from pathlib import Path

import numpy as np

if __package__:
    from . import imu
else:
    import imu


class LiveMotion(imu.Motion):
    timeout = imu.CALIBRATION_LIMIT

    def __init__(self, path):
        self.path = Path(path)
        self.offset = 0
        self.fields = None
        self.samples = {"gyro": [], "accel": []}
        self.batches = {}
        self.epoch = np.inf
        self.start = None
        self.t = np.empty(0)
        self.waiting = "자이로·가속도 시간 맞추는 중"

    def _read(self):
        # 저장 도중 잘린 마지막 줄은 다음 번에 다시 읽는다.
        with self.path.open("rb") as f:
            if not self.offset:
                # 앱을 오래 켜 둔 경우 녹화 전의 모든 실험을 다시 읽지 않는다.
                f.seek(0, 2)
                if f.tell() > 8_000_000:
                    f.seek(0)
                    self.fields = next(csv.reader([f.readline().decode("utf-8-sig")]))
                    f.seek(-8_000_000, 2)
                    f.readline()
                    self.offset = f.tell()
            f.seek(self.offset)
            data = f.read()
        data = data[:data.rfind(b"\n") + 1]
        if not data:
            return
        rows = csv.DictReader(data.decode("utf-8-sig").splitlines(), fieldnames=self.fields)
        self.fields = rows.fieldnames
        imu.collect(rows, self.samples, self.batches)
        self.offset += len(data)
        self.batches = dict(list(self.batches.items())[-40:])

    def update(self, t, received):
        if received is not None and self.start is None:
            self.epoch = min(self.epoch, received - t)
        self._read()
        if not all(self.samples.values()):
            self.waiting = "LiDAR IMU에서 gyro와 accel을 모두 켜 주세요"
            return
        first = not len(self.t)
        if first:
            if len(self.batches) < 4 or not np.isfinite(self.epoch) or t < 2:
                return
            try:
                self.start = self.epoch - imu.phone_epoch(self.batches)
            except ValueError:
                self.waiting = "폰 시간 차이가 불안정해요"
                return
        # 두 센서가 모두 도착한 시각까지만 계산한다.
        end = min(v[-1][0] for v in self.samples.values()) - self.start
        if (first and end < 1.6) or (not first and end <= self.t[-1]):
            return
        gyro, accel = (np.asarray(v) for v in self.samples.values())
        gt, at = gyro[:, 0] - self.start, accel[:, 0] - self.start
        lo = max(0, np.searchsorted(gt, 0, side="right") - 1) if first else 0
        hi = np.searchsorted(gt, end, side="right")
        if hi - lo < 2:
            return
        times, rate = gt[lo:hi], gyro[lo:hi, 1:]
        j = max(0, np.searchsorted(at, times[0], side="right") - 1)
        at, acc = at[j:], accel[j:, 1:]
        if first and max(times[0], at[0]) > 0.06:
            raise ValueError("폰 기록이 늦게 시작됐어요. 센서 수신 후 녹화하세요")
        for axis in (times, at):
            if np.any(np.diff(axis) <= 0) or np.any(np.diff(axis) > imu.GAP):
                raise ValueError("폰 센서 기록이 끊겼어요. 수신을 확인하고 새 녹화를 시작하세요")
        if first:
            try:
                self.bias, initial, begin = imu.calibration(times, rate, at, acc)
            except ValueError as exc:
                if times[-1] >= self.timeout:
                    raise
                self.waiting = (imu.FACE_DOWN if imu.FACE_DOWN in str(exc)
                                else f"영점 찾는 중 · 가만히 계세요 ({end:.1f}/{self.timeout:.0f}초)")
                return
            if np.linalg.norm(self.bias) > 0.015:
                stable = imu.still_bias(self.samples, self.start, end)
                if stable is not None:
                    self.bias = stable
        else:
            initial, begin = self.up, times[0]
        rate = rate - self.bias
        up = imu.gravity(times, rate, at, acc, initial, begin)
        self.up = up[-1].copy()
        if first:
            self.axes = imu.device_axes(up)
        up = up @ self.axes.T
        keep = np.searchsorted(self.t, t - 8)
        keys = ("pitch", "roll", "heading_rad", "speed_change", "t")
        previous = {} if first else {k: getattr(self, k)[keep:-1] for k in keys}
        self.t = times
        self.pitch = np.arcsin(np.clip(-up[:, 1], -1, 1))
        self.roll = np.arctan2(-up[:, 0], up[:, 2])
        self._prepare_tracking(rate @ self.axes.T, at, acc @ self.axes.T,
                               0 if first else self.heading_rad[-1],
                               0 if first else self.speed_change[-1])
        # 시작할 때는 멈춰 있으므로 걷기용 바닥 여유를 미리 확보한다.
        self.shaking = True
        # 마지막 표본을 다음 묶음 첫 표본으로 겹쳐서 회전량 적분을 잇는다.
        for key, old in previous.items():
            setattr(self, key, np.concatenate((old, getattr(self, key))))
        self.samples["gyro"] = self.samples["gyro"][hi-1:]
        k = max(0, np.searchsorted(at, times[-1], side="right") - 1)
        self.samples["accel"] = self.samples["accel"][j+k:]
