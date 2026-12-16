"""청미프 센서 CSV를 라이다 시각에 맞춰 회전량과 기울기를 구한다."""

import csv
import json
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_trapezoid

CALIBRATION_LIMIT = 15.0  # 출발 대기는 최소 6초, 영점 탐색은 최대 15초
GYRO_NOISE = 0.10  # 손에 든 기기의 축별 각속도 표준편차 허용값(rad/s)
GAP = 0.25  # 이보다 오래 센서 값이 비면 사이를 추측하지 않는다.
FACE_DOWN = "폰 화면이 아래를 향하거나 거의 세워져 있어요. 화면이 위를 보게 장착하세요"


def options(parser):
    parser.add_argument("--imu", help="스마트폰 센서 탭에서 저장한 phone_*.csv")
    parser.add_argument("--imu-start", type=float, help="라이다 0초에 해당하는 폰 실험 경과 시간(초)")


def read(path):
    samples = {"gyro": [], "accel": []}
    batches = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f)
        collect(rows, samples, batches)
    return samples, batches


def collect(rows, samples, batches):
    if not {"phone_s", "sensor", "x", "y", "z", "unit"} <= set(rows.fieldnames or []):
        raise ValueError("스마트폰 센서 탭에서 저장한 CSV를 골라 주세요.")
    for r in rows:
        kind = r["sensor"]
        if kind not in samples:
            continue
        if r["unit"] != ("rad/s" if kind == "gyro" else "m/s²"):
            raise ValueError("각속도(rad/s)와 가속도(m/s²) 단위를 확인해 주세요.")
        row = [float(r[k]) for k in ("phone_s", "x", "y", "z")]
        if not np.isfinite(row).all():
            raise ValueError("센서 값에 빈 값이나 잘못된 숫자가 있어요.")
        samples[kind].append(row)
        if r.get("pc_request_unix_s") and r.get("pc_response_unix_s"):
            a, b = float(r["pc_request_unix_s"]), float(r["pc_response_unix_s"])
            if 0 <= b - a < 0.25:
                batches[a, b] = max(row[0], batches.get((a, b), -np.inf))



def link_path(walk):
    return Path(walk).with_suffix(".imu.json")


def auto_start(walk, phone, batches):
    path = link_path(walk)
    if not path.is_file():
        raise ValueError("자동 연결 정보가 없어요. 라이다 0초일 때의 폰 시간을 직접 넣어 주세요.")
    meta = json.loads(path.read_text(encoding="utf-8"))
    if meta["phone"] != Path(phone).name:
        raise ValueError("이 녹화와 연결한 폰 파일이 달라요. 파일을 다시 선택해 주세요.")
    return float(meta["lidar_unix_s"]) - phone_epoch(batches)


def phone_epoch(batches):
    # 폰의 시계는 요청과 응답 중간 시각에서 해당 묶음의 마지막 표본 시각을 빼서 맞춘다.
    clocks = [(a + b) / 2 - t for (a, b), t in batches.items()]
    if len(clocks) < 4 or np.ptp(np.percentile(clocks, [10, 90])) > 0.15:
        raise ValueError("폰 시간 차이가 불안정해요. 실험을 중간에 멈추지 말고 다시 측정해 주세요.")
    return float(np.median(clocks))


def series(rows, start, end, label):
    if len(rows) < 10:
        raise ValueError(f"{label} 값이 부족해요. LiDAR IMU 실험으로 다시 측정해 주세요.")
    data = np.asarray(rows)
    t = data[:, 0] - start
    if np.any(np.diff(t) <= 0):
        raise ValueError(f"{label} 시간 순서가 잘못됐어요.")
    if t[0] > 0.06 or t[-1] < end - 0.06:
        raise ValueError(f"{label} 기록이 녹화를 덮지 못해요 ({t[0]:.2f}~{t[-1]:.2f}초, 필요 0~{end:.2f}초).")
    lo = max(0, np.searchsorted(t, 0, side="right") - 1)
    hi = min(len(t), np.searchsorted(t, end) + 1)
    t = t[lo:hi]
    if len(t) < 10 or np.max(np.diff(t)) > GAP:
        raise ValueError(f"{label} 기록이 끊겼어요. 폰 화면을 켜고 다시 측정해 주세요.")
    return t, data[lo:hi, 1:]


def unit(v):
    return v / np.linalg.norm(v)


def face_down(gravity):
    """중력 크기는 정상인데 화면 쪽(z)이 위를 향하지 않으면 참."""
    return 8.5 < np.linalg.norm(gravity) < 11.1 and gravity[2] < 1


def calibration(t, rate, at=None, acc=None, *, quiet=False):
    """첫 1.5초가 흔들렸으면 초반에 실제로 멈춘 구간을 찾는다. 시간축은 바꾸지 않는다."""
    best = None
    limit = min(CALIBRATION_LIMIT, t[-1])
    enough = gyro_ok = flipped = False
    for begin in np.arange(0, limit - 1.5 + 1e-6, 0.1):
        # 첫 6초에 찾았으면 이후 걷다가 잠시 멈춘 구간으로 바꾸지 않는다.
        if begin > 4.5 and best is not None:
            break
        sl = slice(np.searchsorted(t, begin), np.searchsorted(t, begin + 1.5, side="right"))
        block = rate[sl]
        if len(block) < 8 or np.ptp(t[sl]) < 1.25:
            continue
        enough = True
        bias = np.median(block, axis=0)
        speed = np.linalg.norm(bias)
        noise = np.std(block, axis=0).max()
        if speed > 0.08 or noise > GYRO_NOISE:
            continue
        gyro_ok = True
        v = None
        score = speed / 0.08 + noise / 0.06
        if acc is not None:
            a = acc[(at >= begin) & (at <= begin + 1.5)]
            if len(a) < 8:
                continue
            v = np.median(a, axis=0)
            shake = np.std(a, axis=0).max()
            if face_down(v) and shake <= 0.7:
                flipped = True  # 흔들림이 아니라 장착 방향 문제라서 따로 알린다.
            if not 8.5 < np.linalg.norm(v) < 11.1 or v[2] < 1 or shake > 0.7:
                continue
            score += shake / 0.7
        # 기존 기준을 통과하던 구간을 우선한다.
        if noise > 0.06:
            score += 4
        if best is None or score < best[0]:
            best = (score, begin, bias, v)
        if begin == 0 and noise <= 0.06:
            break  # 처음부터 안정적이면 기존 구간을 사용한다.
    if best is None:
        if not enough:
            raise ValueError("초반 자이로 표본이 부족해요. 폰에서 측정 개수가 늘어나는지 확인하세요.")
        if gyro_ok and flipped:
            raise ValueError(FACE_DOWN + ".")
        if gyro_ok:
            raise ValueError("중력 포함 가속도가 불안정해요. LiDAR IMU 실험과 폰 화면이 위를 향하는지 확인하세요.")
        raise ValueError(f"처음 {limit:.1f}초에 안정된 자이로 구간이 없어요. 같은 녹화의 폰 파일과 시차를 확인하세요. "
                         "2D는 스마트폰 보정을 끄고도 만들 수 있어요.")
    _, begin, bias, v = best
    if not quiet:
        print(f"스마트폰 영점 구간 · 라이다 {begin:.1f}~{begin + 1.5:.1f}초")
    return bias, v, begin


def still_bias(rows, start, end):
    """3D용 자이로 기준값만 찾는다. 태블릿을 내려놓은 자세는 스캔 각도에 사용하지 않는다."""
    gyro, accel = (np.asarray(rows[k]) for k in ("gyro", "accel"))
    if len(gyro) < 50 or len(accel) < 50:
        return None
    # 같은 파일 안에서 녹화에 가까운 정지 구간을 우선한다.
    low = max(start - 60, gyro[0, 0], accel[0, 0])
    high = min(start + end + 60, gyro[-1, 0], accel[-1, 0])
    times = np.arange(low, high - 3, 1)
    for t in sorted(times, key=lambda t: abs(t + 1.5 - start)):
        blocks = []
        for data in (gyro, accel):
            i, j = np.searchsorted(data[:, 0], [t, t + 3])
            block = data[i:j]
            if len(block) < 50 or np.ptp(block[:, 0]) < 2.8 or np.max(np.diff(block[:, 0])) > GAP:
                break
            blocks.append(block[:, 1:])
        if len(blocks) < 2:
            continue
        g, a = blocks
        drift = g.mean(axis=0)
        if (np.linalg.norm(drift) < 0.01 and g.std(axis=0).max() < 0.007
                and a.std(axis=0).max() < 0.10 and 9.3 < np.linalg.norm(a.mean(axis=0)) < 10.3):
            print(f"3D 자이로 기준 보정 · 기기가 멈춰 있던 폰 시각 {t:.1f}~{t+3:.1f}초 사용")
            return drift
    return None


def gravity(t, rate, at, acc, initial, begin):
    """선택한 구간에서 위쪽을 정하고 이전과 이후의 자세를 각각 복원한다."""
    up = np.empty_like(rate)
    anchor = int(np.searchsorted(t, begin))
    up[anchor] = unit(initial)
    obs = np.column_stack([np.interp(t, at, col) for col in acc.T])

    def advance(previous, i):
        dt = t[i] - t[previous]
        step = -0.5 * (rate[previous] + rate[i]) * dt
        angle = np.linalg.norm(step)
        v = up[previous].copy()
        if angle > 1e-10:
            axis = step / angle
            v = (
                v * np.cos(angle)
                + np.cross(axis, v) * np.sin(angle)
                + axis * (axis @ v) * (1 - np.cos(angle))
            )
        if abs(np.linalg.norm(obs[i]) - 9.81) < 1.2:
            v += (1 - np.exp(-abs(dt) / 0.8)) * (unit(obs[i]) - v)
        up[i] = unit(v)

    for i in range(anchor - 1, -1, -1):
        advance(i + 1, i)
    for i in range(anchor + 1, len(t)):
        advance(i - 1, i)
    return up


def device_axes(up):
    """3D에서 낮아진 변을 찾고 녹화 전체를 같은 축으로 돌린다. 화면 회전 설정은 쓰지 않는다."""
    # 위쪽 벡터를 화면에 투영한 뒤 부호를 뒤집으면 낮아진 쪽을 가리킨다.
    down = -up[:, :2]
    lengths = np.linalg.norm(down, axis=1)
    tilt = np.degrees(np.arctan2(lengths, up[:, 2]))
    angle = float(np.median(tilt))
    print(f"폰·태블릿 기울기 · 수평 기준 중앙값 {angle:.1f}°")
    if angle <= 1:
        raise ValueError("기기가 거의 수평이에요. 3D는 기울여서 찍은 녹화와 그때의 센서 파일을 골라 주세요.")
    if angle >= 85:
        raise ValueError("기기가 너무 가파르거나 뒤집혔어요. 화면을 위로 두고 수평에서 20~30° 숙여 주세요.")
    # 거의 수평인 구간에서는 아래쪽 방향이 흔들리므로 방향 판별에서만 제외한다.
    use = (tilt > 1) & (tilt < 85)
    if use.sum() < len(tilt) / 2:
        raise ValueError("기울어진 구간이 부족해요. 라이다와 동시에 기록한 센서 파일인지 확인해 주세요.")
    directions = down[use] / lengths[use, None]
    # 기기마다 충전 단자의 방향과 센서 축이 다르므로 네 변을 모두 시험한다.
    edges = np.array([[0, 1], [1, 0], [0, -1], [-1, 0]])
    cosines = directions @ edges.T
    support = np.mean(cosines >= np.cos(np.radians(35)), axis=0)
    best = int(np.argmax(support))
    if support[best] < 0.65:
        raise ValueError("어느 변이 낮았는지 불분명해요. 같은 측정의 센서 파일인지 확인하세요. "
                         "대각선이 아닌 한 변을 아래로 두고 기기를 라이다와 평행하게 고정해 주세요.")
    x, y = edges[best]
    name = ("+Y", "+X", "-Y", "-X")[best]
    print(f"폰·태블릿 방향 자동 감지 · 낮은 쪽은 센서 {name} · 기울인 구간 중 {support[best]:.0%}")
    # 낮은 쪽을 +Y로 통일한다. 중력, 각속도, 가속도에 같은 회전을 적용해야 회전 방향도 유지된다.
    return np.array([[y, -x, 0], [x, y, 0], [0, 0, 1]])


def align_device(up, rate, acc):
    axes = device_axes(up)
    return up @ axes.T, rate @ axes.T, acc @ axes.T


class Motion:
    def __init__(self, args, end, tilted=False):
        rows, batches = read(args.imu)
        start = args.imu_start
        if start is None:
            start = auto_start(args.file, args.imu, batches)
        if not np.isfinite(start) or end < 2:
            raise ValueError("시작 시차를 확인하고 처음 3초간 정지한 녹화를 사용하세요.")
        t, rate = series(rows["gyro"], start, end, "자이로")
        print(f"스마트폰 시간 맞춤 · 라이다 0초 = 폰 {start:.3f}초 · 자이로 {len(t)}개")
        at = acc = None
        if tilted or rows["accel"]:
            at, acc = series(rows["accel"], start, end, "가속도")
        bias, initial, begin = calibration(t, rate, at, acc)
        if tilted and np.linalg.norm(bias) > 0.015:
            stable = still_bias(rows, start, end)
            if stable is not None:
                bias = stable
        rate -= bias
        self.t = t
        if acc is not None:
            up = gravity(t, rate, at, acc, initial, begin)
            if not tilted and np.median(up[:, 2]) < np.cos(np.deg2rad(15)):
                raise ValueError("2D에는 화면이 위를 향하도록 수평으로 걸은 파일을 골라 주세요.")
            if tilted:
                up, rate, acc = align_device(up, rate, acc)
            # 축을 맞춘 뒤 라이다 좌표의 앞, 왼쪽, 위 = 기기 y, -x, z.
            self.pitch = np.arcsin(np.clip(-up[:, 1], -1, 1))
            self.roll = np.arctan2(-up[:, 0], up[:, 2])
            omega = np.sum(rate * up, axis=1)
            if tilted:
                self._prepare_tracking(rate, at, acc)
        else:
            omega = rate[:, 2]
        self.yaw = cumulative_trapezoid(omega, t, initial=0)

    def _prepare_tracking(self, rate, at, acc, heading0=0, speed0=0):
        # 걷는 동안 중력 외의 가속도가 잦으면 바닥점의 높이도 흔들릴 수 있다.
        self.shaking = np.std(np.linalg.norm(acc, axis=1)) > 0.15
        # 폰 앞·왼쪽·위 축에서의 각속도와 가속도를 수평면 기준으로 변환한다.
        sr, cr = np.sin(self.roll), np.cos(self.roll)
        sp, cp = np.sin(self.pitch), np.cos(self.pitch)
        yaw_rate = (-rate[:, 0] * sr + rate[:, 2] * cr) / np.maximum(cp, 0.15)
        self.heading_rad = heading0 + cumulative_trapezoid(yaw_rate, self.t, initial=0)
        x, y, z = [np.interp(self.t, at, col) for col in acc.T]
        front = cp * y + sp * (-sr * x + cr * z)
        left = -cr * x - sr * z
        c, s = np.cos(self.heading_rad), np.sin(self.heading_rad)
        self.speed_change = speed0 + cumulative_trapezoid(
            np.column_stack([c * front - s * left, s * front + c * left]), self.t, axis=0, initial=0)

    def heading(self, t):
        return np.interp(t, self.t, self.heading_rad)

    def delta_velocity(self, t0, t1, yaw):
        # 걷다가 흔들린 값이 다음 위치를 크게 밀어내지 않도록 한 바퀴의 영향만 제한한다.
        dv = np.array([np.interp(t1, self.t, col) - np.interp(t0, self.t, col)
                       for col in self.speed_change.T])
        angle = yaw - self.heading(t0)
        c, s = np.cos(angle), np.sin(angle)
        return np.array([[c, -s], [s, c]]) @ dv / max(1.0, np.linalg.norm(dv) / 0.35)

    def turn(self, start, end):
        return np.interp(end, self.t, self.yaw) - np.interp(start, self.t, self.yaw)

    def attitude(self, times):
        return np.interp(times, self.t, self.pitch), np.interp(times, self.t, self.roll)


def load(args, end, tilted=False):
    try:
        return Motion(args, end, tilted)
    except (OSError, ValueError, TypeError, KeyError, csv.Error) as exc:
        raise SystemExit(f"스마트폰 보정 중단 · {exc}") from None
