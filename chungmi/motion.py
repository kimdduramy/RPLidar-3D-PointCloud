"""지도 좌표에서 빈 공간의 변화를 찾는다. 사람 여부를 판별하지 않는다."""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree


def clusters(points):
    """가까이 붙은 반사점들을 하나로 묶는다."""
    if len(points) < 3:
        return
    tree = cKDTree(points)
    neighbors = tree.query_ball_tree(tree, 0.26)
    unseen = set(range(len(points)))
    while unseen:
        group = [unseen.pop()]
        for idx in group:
            more = unseen.intersection(neighbors[idx])
            unseen.difference_update(more)
            group.extend(more)
        if len(group) >= 3:
            pts = points[group]
            if 0.06 < np.linalg.norm(np.ptp(pts, axis=0)) < 0.95:
                yield pts.mean(0)


def polar(xy):
    return np.arctan2(xy[:, 1], xy[:, 0]), np.linalg.norm(xy, axis=1)


class Motion:
    def __init__(self):
        self.history = deque(maxlen=16)
        self.tracks = []
        self.dots = []

    def clear(self):
        self.history.clear()
        self.tracks.clear()
        self.dots.clear()

    def observe(self, t, pose, score, points, model):
        self.dots = []
        mask = np.ones(len(points), dtype=bool)
        if score < 0.65:
            self.clear()
            return mask
        # 라이다가 이동하므로 현재 점을 과거 각 바퀴의 원점에서 다시 바라본다.
        # 양쪽 광선이 모두 더 멀리 갔다면 그때는 이 지점이 비어 있었다.
        if model is not None and self.history:
            dist, _ = model[0].query(points, distance_upper_bound=0.16)
            idx = np.flatnonzero(~np.isfinite(dist))
            votes = np.zeros(len(idx), dtype=int)
            for stamp, origin, angles, ranges in self.history:
                if not 0.35 <= t - stamp <= 2.6:
                    continue
                a, r = polar(points[idx] - origin)
                j = np.searchsorted(angles, a)
                votes += ((angles[j] - angles[j-1] < np.deg2rad(4.5))
                          & (np.minimum(ranges[j], ranges[j-1]) > r + 0.32))
            mask[idx[votes >= 2]] = False

        a, r = polar(points - pose[:2])
        order = np.argsort(a)
        a, r = a[order], r[order]
        self.history.append((t, pose[:2], np.r_[a[-1]-2*np.pi, a, a[0]+2*np.pi],
                             np.r_[r[-1], r, r[0]]))
        # 한 번 반짝인 점이나 새로 보인 벽은 제외한다. 오래된 표시는 지운다.
        active = [track for track in self.tracks if 0 < t - track[0] <= 0.55]
        updated = []
        for center in clusters(points[~mask]):
            choices = [(np.linalg.norm(center - prev), i)
                       for i, (last, prev, _) in enumerate(active)
                       if np.linalg.norm(center - prev) <= 0.12 + 1.8*(t-last)]
            trail = []
            if choices:
                _, i = min(choices)
                _, _, trail = active.pop(i)
                trail = [(ts, p) for ts, p in trail if t-ts < 0.85]
            trail.append((t, center))
            if len(trail) >= 3 and np.linalg.norm(center-trail[0][1]) >= 0.12:
                self.dots.append(center.round(3).tolist())
            updated.append((t, center, trail))
        self.tracks = updated + active
        return mask
