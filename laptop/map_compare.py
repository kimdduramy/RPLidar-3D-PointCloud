"""같은 녹화를 두 번 계산하고 공통 좌표계로 독립 실행 HTML에 담는다."""
import base64
import json
from pathlib import Path

import numpy as np


def encode(points):
    return base64.b64encode(np.asarray(points, dtype="<f4").tobytes()).decode("ascii")


def panel(points, poses, tracking=True, threshold=0.35):
    if not len(points) or not len(poses):
        return {"error": "표시할 점이나 경로가 없어요."}
    if len(points) > 75000:
        points = points[np.random.default_rng(0).choice(len(points), 75000, replace=False)]
    path = poses[:, 2:4]
    breaks = []
    if tracking and points.shape[1] == 3:
        valid = np.flatnonzero(poses[:, 5] >= threshold)
        if not len(valid):
            return {"error": "위치를 추적한 바퀴가 없어요."}
        path = path[valid]
        breaks = (np.flatnonzero(np.diff(valid) > 1) + 1).tolist()
    gap = np.linalg.norm(path[-1] - path[0])
    stats = [f"시작·끝 거리 {gap:.2f} m"]
    if tracking and points.shape[1] == 3:
        reach = np.linalg.norm(path - path[0], axis=1).max()
        stats.append(f"출발점에서 최대 {reach:.2f} m")
    if tracking:
        scores = poses[:, 5]
        stats += [f"평균 일치율 {scores.mean():.1%}", f"추적 실패 {np.sum(scores < threshold)}/{len(scores)}"]
    return {"points": encode(points), "path": encode(path), "breaks": breaks, "stats": stats}


def difference(before, after, threshold=0.35):
    """두 계산 모두 위치를 찾은 같은 바퀴만 비교한다."""
    _, a, b = np.intersect1d(before[:, 0], after[:, 0], return_indices=True)
    ok = (before[a, 5] >= threshold) & (after[b, 5] >= threshold)
    if not ok.any():
        return "함께 추적한 바퀴가 없어 위치 차이를 계산할 수 없어요."
    delta = before[a[ok], 2:4] - after[b[ok], 2:4]
    cm = np.linalg.norm(delta, axis=1).mean() * 100
    return f"평균 위치 차이 {cm:.1f} cm · 양쪽 모두 추적한 {len(delta)}바퀴 기준"


def write(path, dimension, before, after, note, delta=""):
    if delta:
        after["delta"] = delta
    template = Path(__file__).with_name("compare.html").read_text(encoding="utf-8")
    payload = json.dumps([dimension, before, after, note], ensure_ascii=False, allow_nan=False)
    Path(path).write_text(template.replace("__DATA__", payload.replace("<", "\\u003c")), encoding="utf-8")
    print(f"보정 비교 저장: {path}")
