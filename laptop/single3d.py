"""기울여 한 번 걸은 녹화에서 자세와 위치를 구하고 같은 시각의 점을 쌓는다."""

from collections import deque

import numpy as np
from scipy.spatial import cKDTree

if __package__:
    from . import slam2d
else:
    import slam2d


def rotate(x, y, angle):
    c, s = np.cos(angle), np.sin(angle)
    return x * c - y * s, x * s + y * c


def level(x, y, z, pitch, roll):
    y, z = rotate(y, z, roll)
    x, z = rotate(x, z, -pitch)
    return x, y, z


def project(scan, period, down, motion, fixed):
    """기기 축을 맞춘 뒤 +Y가 숙인 방향. 평면 회전 전의 라이다 0도 축을 기준으로 돌려놓는다."""
    t, th, d = scan
    bt = t - period * (1 - np.arange(len(d)) / max(1, len(d)))
    a = -np.radians(th) + down
    r = d / 1000.0
    if motion is not None:
        pitch, roll = motion.attitude(bt)
    else:
        # fixed: 숫자(라디안, 계속 같은 기울기) 또는 시각(초) → 라디안 함수(기울기 기록). 빔마다 그 순간의 값을 쓴다.
        pitch, roll = (fixed(bt) if callable(fixed) else fixed), 0.0
    x, y, z = level(r * np.cos(a), r * np.sin(a), 0.0, pitch, roll)
    x, y = rotate(x, y, -down)
    return bt, x, y, z


def relocate(points, model, origin, yaw, elapsed):
    """마지막으로 확인한 위치 주변을 탐색하고 서로 다른 방향의 벽이 함께 맞을 때만 복귀한다."""
    tree, _, normals = model
    radius = min(3.0, 1.8 * elapsed + 0.04)
    # 자이로로 방향을 고정한 채 16 cm 격자를 훑고 겹침이 큰 몇 곳만 정밀하게 맞춘다.
    steps = np.arange(-int(radius / 0.16), int(radius / 0.16) + 1) * 0.16
    shifts = np.stack(np.meshgrid(steps, steps), axis=-1).reshape(-1, 2)
    shifts = shifts[np.linalg.norm(shifts, axis=1) <= radius]
    sample = slam2d.transform(points[::max(1, len(points) // 90)], [*origin, yaw])
    distances = tree.query(sample + shifts[:, None, :], distance_upper_bound=0.22)[0]
    votes = np.maximum(0, 1 - distances / 0.22).mean(axis=1)
    seeds, matches = [], []
    for j in np.argsort(-votes):
        if votes[j] < 0.14 or len(seeds) >= 6:
            break
        if any(np.linalg.norm(shifts[j] - prev) < 0.30 for prev in seeds):
            continue
        seeds.append(shifts[j])
        p, score = slam2d.icp(points, model, np.r_[origin + shifts[j], yaw], thr0=0.32, yaw_prior=yaw)
        if (score < 0.55 or np.linalg.norm(p[:2] - origin) > radius
                or abs(slam2d.wrap(p[2] - yaw)) > np.radians(6)):
            continue
        dist, idx = tree.query(slam2d.transform(points, p))
        n = normals[idx[dist < 0.10]]
        if len(n) < 24 or np.linalg.eigvalsh(n.T @ n / len(n))[0] < 0.07:
            continue
        matches.append((p, score))
    if not matches:
        return None
    best, score = max(matches, key=lambda pair: pair[1])
    # 반복되는 벽에서 두 곳이 비슷하게 맞으면 어느 쪽인지 확신할 수 없다.
    if any(s >= score - 0.05 and np.linalg.norm(q[:2] - best[:2]) > 0.30 for q, s in matches):
        return None
    return best, score


class Track3D:
    """한 바퀴씩 넣으면 위치를 찾고 그 바퀴의 3D 점을 돌려준다 (실시간 3D와 _section()이 같이 씀).

    live=True면 기록이 끊기거나 벽을 오래 놓쳐도 멈추지 않고 계속 시도한다 (실시간 화면용).
    """

    def __init__(self, args, motion, fixed, live=False):
        self.args, self.motion, self.fixed, self.live = args, motion, fixed, live
        self.down = np.radians(args.down)
        # 기울기가 변하면 벽에 닿는 높이도 바뀐다. 같은 높이로 본 오래된 단면에 매달리지 않는다.
        self.shaking = getattr(motion, "shaking", False)
        self.keys = deque(maxlen=7 if self.shaking else 12)
        # 보정 전후에 같은 바닥 제외 범위를 적용한다. 고정 각도 쪽에는 폰의 경로 정보를 주지 않는다.
        vibrating = self.shaking or getattr(getattr(args, "motion", None), "shaking", False)
        self.floor_margin = 0.20 if vibrating else 0.11
        self.model = None
        self.last_key = None
        self.pose = np.zeros(3)
        self.velocity = np.zeros(3)
        self.previous = None
        self.weak = 0
        self.height = args.height
        self.last_match = None
        self.anchor = None
        self.last_good = -1
        self.i = 0
        if (not np.isfinite(self.height) or self.height <= 0 or not 0 < args.voxel
                or args.min_range >= args.max_range):
            raise ValueError("라이다 높이, 거리 범위와 점 간격을 확인하세요.")
        # 실시간은 오래 놓쳐도 끊지 않고 계속 맞춰 본다.
        self.max_gap = np.inf if live else (3.0 if motion is not None else 1.5)

    def step(self, scan):
        """반환: (기록 한 줄 [i, t, x, y, yaw°, 일치율, 높이], 3D 점 N×3 또는 None).
        벽을 너무 오래 놓쳐 이 구간을 끝내야 하면 None (live=False일 때만)."""
        args, motion, down = self.args, self.motion, self.down
        pose, velocity, model, anchor = self.pose, self.velocity, self.model, self.anchor
        height, i = self.height, self.i
        t, th, d = scan
        previous = t if self.previous is None else self.previous
        dt = t - previous
        if i and not 0 < dt <= 0.8:
            if not self.live:
                raise ValueError(f"{t:.1f}초 근처 라이다 기록이 끊겨 위치를 연결할 수 없어요.")
            # 실시간: 끊긴 동안 움직임을 모르니 속도를 버리고 한 바퀴 간격으로 본다.
            velocity[:] = 0
            previous, dt = t - 0.15, 0.15
        period = min(dt, 0.25)
        bt, x, y, z = project(scan, period, down, motion, self.fixed)
        valid = (d >= 1000 * args.min_range) & (d <= 1000 * args.max_range) & np.isfinite(x + y + z)
        # 바닥과 천장은 수평 이동량을 알려주지 않는다. 위치 추정에서만 빼고 3D에는 남긴다.
        ceiling = args.ceiling if args.ceiling else height + 1.0
        # 걸을 때 높이 오차 때문에 바닥선이 벽으로 들어오는 것을 줄인다.
        keep = valid & (z + height > self.floor_margin) & (z + height < ceiling - 0.14)
        turn = velocity[2] * dt
        dv = np.zeros(2)
        if motion is not None and dt > 0:
            turn = motion.heading(t) - motion.heading(previous)
            if abs(turn) > np.radians(220) * dt:
                raise ValueError(f"{t:.1f}초에서 회전이 너무 빨라요. 천천히 돌아 주세요.")
            # 가속도는 한 바퀴 동안만 적분한다. 위치를 계속 이중 적분하면 오차가 누적된다.
            dv = motion.delta_velocity(previous, t, pose[2] - down)
        v = velocity[:2] + 0.5 * dv
        local = np.array(rotate(*v, -pose[2] - turn))
        if motion is None:
            angles = (bt - t) * velocity[2]
        else:
            angles = motion.heading(bt) - motion.heading(t)
        x, y = rotate(x, y, angles)
        xy = np.column_stack([x, y]) + (bt - t)[:, None] * local
        points = slam2d.voxel(xy[keep], 0.045)
        guess = pose + np.r_[v * dt, turn]
        guess[2] = slam2d.wrap(guess[2])
        score = 0.0
        estimated = guess
        last_match = self.last_match
        gap = t - last_match if last_match is not None else 0
        if len(points) >= 24 and gap <= self.max_gap:
            if model is None:
                estimated = np.zeros(3)
                score = 1.0
            elif motion is not None and gap > 0.55:
                found = relocate(points, model, anchor[:2], guess[2], gap)
                if found is not None:
                    estimated, score = found
            else:
                # 갑작스러운 방향 전환에서 첫 정합이 실패하면 인접한 방향으로 재시도한다.
                seeds = (0, -4, 4) if motion is not None else (0, -10, 10, -20, 20)
                for offset in seeds:
                    p, quality = slam2d.icp(
                        points, model, guess + [0, 0, np.radians(offset)], thr0=0.42,
                        yaw_prior=guess[2] if motion is not None else None
                    )
                    error = abs(slam2d.wrap(p[2] - guess[2]))
                    if (quality >= 0.35 and quality > score
                            and np.linalg.norm(p[:2] - pose[:2]) <= 1.8 * dt + 0.04
                            and error <= np.radians(6 if motion is not None else 22)):
                        estimated, score = p, quality
                    if score >= 0.60:
                        break
        cloud = None
        if score:
            if motion is not None and gap > 0.55:
                # 놓친 동안의 이동을 한 바퀴 동안의 속도로 계산하지 않는다.
                velocity = (estimated - anchor) / gap
                velocity[2] = slam2d.wrap(estimated[2] - anchor[2]) / gap
                print(f"  위치 다시 찾음 · {last_match:.1f}~{t:.1f}초 사이 점 제외 · 일치율 {score:.0%}")
            elif dt and anchor is not None:
                step = estimated - pose
                step[2] = slam2d.wrap(step[2])
                velocity = 0.45 * velocity + 0.55 * step / dt
                velocity[:2] += 0.25 * dv
            self.last_match, self.anchor, self.last_good = t, estimated, i
            last_key = self.last_key
            if last_key is None or (
                score >= (0.50 if self.shaking else 0.55)
                and (
                    np.linalg.norm(estimated[:2] - last_key[:2]) > 0.10
                    or abs(slam2d.wrap(estimated[2] - last_key[2])) > 0.12
                )
            ):
                self.keys.append(slam2d.transform(points, estimated))
                m = slam2d.voxel(np.vstack(self.keys), 0.045)
                tree = cKDTree(m)
                self.model = (tree, m, slam2d.map_normals(m, tree))
                self.last_key = estimated.copy()
            normals = self.model[2]
            if np.linalg.eigvalsh(normals.T @ normals / len(normals))[0] < 0.05:
                self.weak += 1
            cloud = np.column_stack([slam2d.transform(xy[valid], estimated), height + z[valid]])
        else:
            velocity *= 0.5
            if gap > self.max_gap:
                self.velocity = velocity
                return None
        self.pose, self.velocity, self.previous = estimated, velocity, t
        self.i += 1
        return [i, t, estimated[0], estimated[1], np.degrees(estimated[2]), score, height], cloud


def _section(scans, args, motion, fixed):
    """경로 파일 없이 라이다의 수직면과 폰의 짧은 구간 운동을 함께 사용한다."""
    tracker = Track3D(args, motion, fixed)
    rows = []
    clouds = []
    stamps = []
    for scan in scans:
        out = tracker.step(scan)
        if out is None:
            # 실패가 시작된 지점부터 새 좌표계로 다시 계산할 수 있도록 뒤쪽은 돌려준다.
            rows = rows[:tracker.last_good + 1]
            break
        row, cloud = out
        rows.append(row)
        if cloud is not None:
            clouds.append(cloud)
            stamps.append(np.full(len(cloud), row[1]))  # 3D 뷰어 시간 막대용: 이 점을 잰 바퀴의 시각
    poses = np.array(rows)
    if not clouds:
        return None, poses, None
    if tracker.weak > len(rows) * 0.2:
        print("  ⚠ 평행한 벽이 많아 벽을 따라 이동한 거리는 부정확할 수 있어요.")
    points = np.vstack(clouds)
    _, idx = np.unique(np.floor(points / args.voxel).astype(np.int64), axis=0, return_index=True)
    idx = np.sort(idx)
    return points[idx], poses, np.concatenate(stamps)[idx]


def track_sections(scans, args, motion, fixed, times=False):
    """연결 근거가 없는 구간은 원래 시각과 바퀴 번호를 유지하되 서로 다른 지도로 만든다.
    times=True면 (점, 경로, 점마다 측정 시각)을, 아니면 (점, 경로)를 구간마다 돌려준다."""
    parts = []
    start = 0
    while start < len(scans):
        cloud, rows, stamps = _section(scans[start:], args, motion, fixed)
        if cloud is None:
            break
        restarted = start > 0
        rows[:, 0] += start
        start += len(rows)
        valid = np.flatnonzero(rows[:, 5] > 0)
        if len(valid) < max(4, 0.5 * (valid[-1] - valid[0] + 1)):
            continue
        first = valid[0] if restarted or rows[valid[0], 1] - rows[0, 1] > 1.5 else 0
        end = valid[-1] + 1 if rows[-1, 1] - rows[valid[-1], 1] > 1.5 else len(rows)
        parts.append((cloud, rows[first:end], stamps) if times else (cloud, rows[first:end]))
    if not parts:
        raise ValueError("벽 점이 부족해요. 바닥만 보이지 않도록 기울기를 줄이고 벽 모서리 가까이에서 측정하세요.")
    return parts


def track(scans, args, motion, fixed):
    """한 경로로 비교할 때는 시간 범위가 다른 부분 결과를 쓰지 않는다."""
    parts = track_sections(scans, args, motion, fixed)
    if len(parts) != 1 or len(parts[0][1]) != len(scans):
        raise ValueError("이 구간을 한 경로로 추적하지 못했어요.")
    return parts[0]
