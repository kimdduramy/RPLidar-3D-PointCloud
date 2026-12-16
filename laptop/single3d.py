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
    """폰 위쪽이 숙인 방향. 평면 회전 전의 라이다 0도 축을 기준으로 돌려놓는다."""
    t, th, d = scan
    bt = t - period * (1 - np.arange(len(d)) / max(1, len(d)))
    a = -np.radians(th) + down
    r = d / 1000.0
    pitch, roll = motion.attitude(bt) if motion is not None else (fixed, 0.0)
    x, y, z = level(r * np.cos(a), r * np.sin(a), 0.0, pitch, roll)
    x, y = rotate(x, y, -down)
    return bt, x, y, z


class Track3D:
    """한 바퀴씩 넣으면 위치를 찾고 그 바퀴의 3D 점을 돌려준다 (실시간 3D와 track()이 같이 씀).

    live=True면 기록이 끊기거나 벽을 오래 놓쳐도 멈추지 않고 계속 시도한다 (실시간 화면용).
    """

    def __init__(self, args, motion, fixed, live=False):
        self.args, self.motion, self.fixed, self.live = args, motion, fixed, live
        self.down = np.radians(args.down)
        self.keys = deque(maxlen=12)
        self.model = None
        self.last_key = None
        self.pose = np.zeros(3)
        self.velocity = np.zeros(3)
        self.previous = None
        self.weak = 0
        self.height = args.height
        self.last_match = None
        self.i = 0
        if (not np.isfinite(self.height) or self.height <= 0 or not 0 < args.voxel
                or args.min_range >= args.max_range):
            raise ValueError("라이다 높이, 거리 범위와 점 간격을 확인하세요.")

    def step(self, scan):
        """반환: (기록 한 줄 [i, t, x, y, yaw°, 일치율, 높이], 3D 점 N×3 또는 None)"""
        a, motion, down = self.args, self.motion, self.down
        pose, velocity = self.pose, self.velocity
        t, th, d = scan
        previous = t if self.previous is None else self.previous
        dt = t - previous
        if self.i and not 0 < dt <= 0.8:
            if not self.live:
                raise ValueError(f"{t:.1f}초 근처 라이다 기록이 끊겨 위치를 연결할 수 없어요.")
            # 실시간: 끊긴 동안 움직임을 모르니 속도를 버리고 한 바퀴 간격으로 본다.
            velocity[:] = 0
            previous = t - 0.15
            dt = 0.15
        period = min(dt, 0.25)
        bt, x, y, z = project(scan, period, down, motion, self.fixed)
        valid = (d >= 1000 * a.min_range) & (d <= 1000 * a.max_range) & np.isfinite(x + y + z)
        height = self.height
        # 바닥과 천장은 수평 이동량을 알려주지 않는다. 위치 추정에서만 빼고 3D에는 남긴다.
        ceiling = a.ceiling if a.ceiling else height + 1.0
        keep = valid & (z + height > 0.11) & (z + height < ceiling - 0.14)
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
        model = self.model
        if len(points) >= 24:
            if model is None:
                score = 1.0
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
            self.last_match = t
            if dt:
                step = estimated - pose
                step[2] = slam2d.wrap(step[2])
                velocity = 0.45 * velocity + 0.55 * step / dt
                velocity[:2] += 0.25 * dv
            last_key = self.last_key
            if last_key is None or (
                score >= 0.55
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
            if not self.live and self.last_match is not None and t - self.last_match > 1.5:
                raise ValueError(
                    f"{t:.1f}초 부근에서 벽을 놓쳤어요. 모서리가 보이도록 덜 숙이고 천천히 이동하세요."
                )
        row = [self.i, t, estimated[0], estimated[1], np.degrees(estimated[2]), score, height]
        self.pose, self.velocity, self.previous = estimated, velocity, t
        self.i += 1
        return row, cloud


def track(scans, args, motion, fixed):
    """경로 파일 없이 라이다의 수직면과 폰의 짧은 구간 운동을 함께 사용한다."""
    tracker = Track3D(args, motion, fixed)
    rows = []
    clouds = []
    for scan in scans:
        row, cloud = tracker.step(scan)
        rows.append(row)
        if cloud is not None:
            clouds.append(cloud)
    poses = np.array(rows)
    if len(clouds) < max(4, 0.5 * len(scans)):
        raise ValueError(
            "벽 점이 부족해요. 바닥만 보이지 않도록 기울기를 줄이고 벽 모서리 가까이에서 측정하세요."
        )
    if tracker.weak > len(scans) * 0.2:
        print("  ⚠ 평행한 벽이 많아 벽을 따라 이동한 거리는 부정확할 수 있어요.")
    points = np.vstack(clouds)
    _, idx = np.unique(np.floor(points / args.voxel).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(idx)], poses
