"""한 번 걷기에서 선택하는 바닥 높이 추정과 2D 지도 표시."""

import numpy as np
from scipy.spatial import cKDTree

if __package__:
    from . import single3d
else:
    import single3d


def estimate_height(scans, args, motion):
    """아래쪽의 넓은 단면이 자세가 달라져도 같은 높이에서 반복되는지 확인한다."""
    down = np.radians(args.down)
    previous = scans[0][0]
    candidates = []
    for scan in scans:
        t, th, d = scan
        period = np.clip(t - previous, 0, 0.25)
        previous = t
        _, _, _, z = single3d.project(scan, period, down, motion, None)
        angle = (th - args.down + 180) % 360 - 180
        valid = (np.abs(angle) < 65) & (d >= args.min_range * 1000) & (d <= args.max_range * 1000)
        if valid.sum() < 18:
            continue
        # 가장 낮은 쪽 점들이 가로로 퍼져야 한다. 한두 개의 먼 반사점은 무시한다.
        depth = -z[valid]
        low = np.percentile(depth, 95)
        near = np.abs(depth - low) < 0.055
        if near.sum() < 12 or len(np.unique(np.floor(angle[valid][near] / 4))) < 6:
            continue
        pitch, roll = motion.attitude(t)
        candidates.append((np.median(depth[near]), pitch, roll, motion.heading(t)))
    fail = (
        "바닥 높이를 구분하기 어려워요. ‘높이·기울기 직접 입력’으로 라이다 높이를 넣거나 "
        "처음 3초 정지 후 트인 바닥을 향해 기울기를 조금씩 바꿔 보세요."
    )
    if len(candidates) < 6:
        raise ValueError(fail)
    values = np.asarray(candidates)
    # 벽·책상은 바닥보다 가까울 수 있다. 여러 바퀴에서 반복되는 가장 아래쪽 묶음을 찾는다.
    h = values[:, 0]
    support = max(5, int(np.ceil(len(values) * 0.05)))
    for level in np.unique(np.round(h, 2))[::-1]:
        hits = values[np.abs(h - level) <= 0.065]
        if len(hits) < support:
            continue
        height = float(np.median(hits[:, 0]))
        hits = values[np.abs(h - height) <= 0.065]
        # 고정된 자세로 정면 벽을 찍어도 한 줄이 생긴다. 기울기 또는 방향 변화가 있어야 한다.
        if (
            len(hits) < support
            or not 0.3 < height < 3.0
            or not np.any(np.ptp(hits[:, 1:], axis=0) > np.radians([3, 4, 12]))
        ):
            raise ValueError(fail)
        return round(height, 2), len(hits)
    raise ValueError(fail)


def estimate_ceiling(scans, args, motion):
    """위쪽에서 넓게 반복되는 수평면이 뚜렷할 때만 벽 탐색 상한을 높인다."""
    candidates = []
    previous = scans[0][0]
    for scan in scans:
        t, th, d = scan
        period = np.clip(t - previous, 0, 0.25)
        previous = t
        angle = (th - args.down) % 360 - 180
        valid = (np.abs(angle) < 65) & (d >= args.min_range * 1000) & (d <= args.max_range * 1000)
        if valid.sum() < 18:
            continue
        _, _, _, z = single3d.project(scan, period, np.radians(args.down), motion, None)
        high = z[valid] + args.height
        near = np.abs(high - np.percentile(high, 95)) < 0.055
        if near.sum() >= 12 and len(np.unique(np.floor(angle[valid][near] / 4))) >= 6:
            candidates.append((np.median(high[near]), *motion.attitude(t), motion.heading(t)))
    if len(candidates) < 8:
        return None
    values = np.asarray(candidates)
    heights = values[:, 0]
    hits = values[np.abs(heights - np.median(heights)) <= 0.08]
    # 같은 자세에서만 보인 면이나 서로 다른 높이의 면이 섞이면 원래 범위를 유지한다.
    if (len(hits) < max(8, len(scans) * 0.25, len(values) * 0.65)
            or not np.any(np.ptp(hits[:, 1:], axis=0) > np.radians([3, 4, 12]))):
        return None
    ceiling = round(float(np.median(hits[:, 0])), 2)
    if ceiling > args.height + 1.20:
        return ceiling, len(hits)
    return None


def load_map(path):
    try:
        with open(path, encoding="utf-8-sig") as f:
            if [c.strip() for c in f.readline().strip().split(",")] != ["x_m", "y_m"]:
                raise ValueError
            xy = np.loadtxt(f, delimiter=",", ndmin=2)
        if xy.shape[1] != 2 or len(xy) < 3 or not np.isfinite(xy).all():
            raise ValueError
    except (ValueError, OSError) as exc:
        raise ValueError("2D 지도 만들기로 저장한 *_map.csv를 골라 주세요. 첫 줄은 x_m,y_m이에요.") from exc
    return xy


def rotate(xy, degrees):
    a = np.radians(degrees)
    c, s = np.cos(a), np.sin(a)
    return xy @ np.array([[c, s], [-s, c]])


def align_map(xy, cloud):
    """벽 점의 겹침으로 2D 표시 위치만 추정한다. 3D나 경로를 수정하지 않는다."""
    from scipy.signal import fftconvolve

    wall = cloud[(cloud[:, 2] > 0.30) & (cloud[:, 2] < 1.90), :2]
    fallback = (np.zeros(3), "벽이 충분히 겹치지 않아 원래 위치에 놓았어요. 위에서 보고 조절하세요.")
    if min(len(wall), len(xy)) < 30:
        return fallback
    step = max(0.10, np.linalg.norm(np.ptp(wall, axis=0)) / 240, np.linalg.norm(np.ptp(xy, axis=0)) / 240)

    def grid(points):
        ij = np.rint(points / step).astype(int)
        origin = ij.min(axis=0)
        ij -= origin
        image = np.zeros(ij.max(axis=0) + 1, dtype=np.float32)
        image[tuple(ij.T)] = 1
        return image, origin

    target, origin = grid(wall)
    # 각 방향에서 벽이 겹치는 칸이 가장 많은 평행 이동을 찾는다.
    candidates = []
    for angle in range(-180, 180, 4):
        image, start = grid(rotate(xy, angle))
        corr = fftconvolve(target, image[::-1, ::-1])
        peak = np.unravel_index(np.argmax(corr), corr.shape)
        shift = (np.array(peak) - image.shape + 1 + origin - start) * step
        candidates.append((float(corr[peak]), angle, shift))
    reference = wall[:: max(1, len(wall) // 10000)]
    tree = cKDTree(reference)
    samples = xy[:: max(1, len(xy) // 3500)]
    choices = []
    # 0도·같은 출발점도 후보로 둔다. 가까운 벽끼리 맞추며 각도와 위치를 조금씩 고친다.
    for _, angle, shift in sorted(candidates, reverse=True)[:10] + [(0, 0, np.zeros(2))]:
        for _ in range(16):
            points = rotate(samples, angle) + shift
            distances, indices = tree.query(points)
            ok = distances < 3 * step
            if ok.sum() < 20:
                break
            a, b = samples[ok], reference[indices[ok]]
            ac, bc = a.mean(axis=0), b.mean(axis=0)
            cross = (a - ac).T @ (b - bc)
            angle = np.degrees(np.arctan2(cross[0, 1] - cross[1, 0], np.trace(cross)))
            shift = bc - rotate(ac, angle)
        points = rotate(samples, angle) + shift
        forward = np.maximum(0, 1 - tree.query(points)[0] / (2.5 * step)).mean()
        backward = np.maximum(0, 1 - cKDTree(points).query(reference)[0] / (2.5 * step)).mean()
        score = 2 * forward * backward / max(forward + backward, 1e-6)
        choices.append((score, np.r_[shift, angle]))
    best = max(s for s, _ in choices)
    if best < 0.35:
        return fallback
    close = [p for s, p in choices if s >= best - 0.025]
    pose = max(choices, key=lambda row: row[0])[1]
    ambiguous = any(np.linalg.norm(p[:2] - pose[:2]) > 0.5 or abs(p[2] - pose[2]) > 10 for p in close)
    if ambiguous:
        pose = min(close, key=lambda p: np.linalg.norm(p[:2]) + abs(p[2]) / 30)
    hint = "비슷한 배치가 여러 개예요." if ambiguous else "벽에 맞춰 2D 지도를 배치했어요."
    return pose, hint + " 위에서 보고 모서리를 확인하세요."
