"""가상 교실에서 직접 광선을 쏜다. 실제와 같은 각도와 거리만 계산기에 넘긴다."""
import numpy as np


def demo_scan(t, moving=True):
    # 3초 정지 후 두 방 사이를 왕복한다.
    phase = min(max((t-3)/12, 0), 1)
    x = 3.2*(1-np.cos(phase*2*np.pi))
    y = 0.55*np.sin(phase*2*np.pi)
    heading = 0.22*np.sin(phase*2*np.pi)
    theta = np.arange(0, 360, 1.0)
    a = heading - np.radians(theta)
    dx, dy = np.cos(a), np.sin(a)
    d = np.full(len(a), 15.0)
    # 직선 벽과 책상
    def segment(p, v, q, w, plane, lo, hi):
        hit = np.divide(plane-p, v, out=np.full_like(v, -1), where=np.abs(v)>1e-8)
        z = q + hit*w
        ok = (hit > 0) & (z >= lo) & (z <= hi)
        d[ok] = np.minimum(d[ok], hit[ok])

    def box(left, bottom, right, top):
        for side in (left, right):
            segment(x, dx, y, dy, side, bottom, top)
        for side in (bottom, top):
            segment(y, dy, x, dx, side, left, right)

    box(-3.5, -4, 10, 4)
    box(3, -4, 3.2, -1.5)
    box(3, 1.5, 3.2, 4)
    for left, bottom in [(-2.5, -3), (-2.5, 2), (4.1, 2), (7.5, -3), (7.5, 2)]:
        box(left, bottom, left+1.55, bottom+0.85)
    if moving and t > 2.5:
        # 원통이 시야를 지나가는 상황. 정답 좌표는 화면에 직접 보내지 않는다.
        cx, cy = 1.55 + 0.35*np.sin(t), 2.55*np.sin((t-3)*0.51)
        u, v = cx-x, cy-y
        along = dx*u + dy*v
        disc = 0.19**2 - (u*dy-v*dx)**2
        ok = (disc >= 0) & (along > 0)
        d[ok] = np.minimum(d[ok], along[ok]-np.sqrt(disc[ok]))
    d += np.random.default_rng(round(t*1000)).normal(0, 0.006, len(d))
    return t, theta, d*1000
