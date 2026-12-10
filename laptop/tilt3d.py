"""
기울인 라이다 녹화 → 3D 포인트클라우드 (노트북)

  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv
  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --tilt 50 --height 1.3 --show

원리
  기울인 라이다 한 바퀴 = 공간을 비스듬히 자른 단면 한 장.
  "그 순간 내가 어디 있었는지(위치)"를 알면 단면을 그 자리에 세워서 쌓을 수 있고, 쌓으면 3D가 됨.
  기울인 데이터만으로는 위치를 못 구하니까(시행착오 기록 walk11 참고), 위치는 다른 곳에서 받아옴:
    - 지금: 같은 코스를 수평으로 걸은 녹화(walk10)의 경로를 시간 비율로 맞춰서 빌려 씀 (같은 속도로 걸었다고 가정)
    - 나중: 수평 라이다를 하나 더 달아서 같은 순간의 위치를 바로 받기

가정 (틀리면 3D가 비뚤어짐)
  - 기울기는 녹화 내내 같음 (--tilt, 'auto'면 바닥까지 거리로 추정)
  - 바닥에서 라이다까지 높이가 일정함 (--height)
  - 두 녹화 모두 몸(라이다) 방향을 돌리지 않고, 같은 코스를 같은 속도로 걸음

결과: walk11_3d.ply (3D 점), walk11_3d.png (위·옆에서 본 그림)
"""
import argparse
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slam2d import load_walk  # noqa: E402


def find_down_direction(scans, min_r):
    """기울여서 아래(바닥)를 향한 라이다 각도 = 거리가 가장 짧게 나오는 방향 (10° 구간 중앙값 기준)"""
    th = np.concatenate([s[1] for s in scans]) % 360
    d = np.concatenate([s[2] for s in scans]) / 1000.0
    ok = d >= min_r
    bins = (th[ok] // 10).astype(int)
    med = np.full(36, np.inf)
    for b in range(36):
        if (bins == b).sum() > 50:
            med[b] = np.median(d[ok][bins == b])
    b = int(np.argmin(med))
    return b * 10 + 5.0, float(med[b])


def main():
    ap = argparse.ArgumentParser(description="기울인 라이다 녹화를 3D로 쌓기")
    ap.add_argument("file", help="기울여서 녹화한 walk CSV")
    ap.add_argument("--poses", required=True, help="위치를 빌려올 경로 파일 (slam2d.py가 만든 *_traj.csv)")
    ap.add_argument("--tilt", default="auto", help="기울기(°). auto = 아래 방향 바닥까지 거리와 --height로 계산")
    ap.add_argument("--height", default="2.0",
                    help="바닥에서 라이다까지 높이(m). auto = 바닥이 높이 0에 오도록 기울기로 계산")
    ap.add_argument("--down", default="0",
                    help="아래로 숙인 쪽의 라이다 각도(°). 0 = 라이다 0° 방향(삼각형 표시)을 숙임. auto = 가장 가까운 방향")
    ap.add_argument("--min-range", type=float, default=0.3)
    ap.add_argument("--max-range", type=float, default=8.0)
    ap.add_argument("--voxel", type=float, default=0.04, help="3D 점 간격(m)")
    ap.add_argument("--show", action="store_true", help="Open3D 3D 창 띄우기")
    a = ap.parse_args()

    scans = load_walk(a.file)
    traj = np.loadtxt(a.poses, delimiter=",", skiprows=1, ndmin=2)
    tp, px, py, pyaw = traj[:, 1], traj[:, 2], traj[:, 3], np.radians(traj[:, 4])

    # 아래 방향, 기울기
    if a.down == "auto":
        down, r_down = find_down_direction(scans, a.min_range)
    else:
        down = float(a.down)
        r_down = None
    def median_range(center):
        th = np.concatenate([s[1] for s in scans]) % 360
        d = np.concatenate([s[2] for s in scans]) / 1000.0
        m = (np.abs(((th - center + 180) % 360) - 180) < 5) & (d >= a.min_range)
        return float(np.median(d[m])) if m.any() else np.nan

    if r_down is None:
        r_down = median_range(down)
    # 바닥까지 비스듬한 거리 r_down = 높이 / sin(기울기)  → 둘 중 하나를 알면 나머지가 정해짐
    if a.tilt == "auto":
        height = float(a.height)
        tilt = float(np.degrees(np.arcsin(np.clip(height / r_down, 0.05, 1.0))))
    else:
        tilt = float(a.tilt)
        height = r_down * np.sin(np.radians(tilt)) if a.height == "auto" else float(a.height)
    a.height = round(float(height), 2)
    print(f"아래를 향한 라이다 각도 {down:.0f}°, 바닥까지 비스듬한 거리 {r_down:.2f}m"
          f" → 기울기 {tilt:.0f}°, 높이 {a.height}m")
    r_up = median_range(down + 180)  # 반대쪽(위로 들린 쪽) 빔 → 천장 높이로 확인
    print(f"확인용: 반대쪽 빔 거리 {r_up:.2f}m → 천장 높이 약 {a.height + r_up * np.sin(np.radians(tilt)):.2f}m"
          " (실제 천장 높이와 비슷하면 가정이 맞는 것)")

    # 시간 맞추기: 기울인 녹화 전체 시간을 수평 녹화 전체 시간에 비율로 대응
    t0, t1 = scans[0][0], scans[-1][0]
    phi = np.radians(tilt)
    pts = []
    for t, th, d in scans:
        tq = tp[0] + (t - t0) / max(t1 - t0, 1e-6) * (tp[-1] - tp[0])
        x0, y0 = np.interp(tq, tp, px), np.interp(tq, tp, py)
        yaw = np.interp(tq, tp, np.unwrap(pyaw))

        r = d / 1000.0
        k = (r >= a.min_range) & (r <= a.max_range)
        # 라이다 평면 좌표: 아래 방향 = xl, 그에 수직(반시계) = yl  (A1은 시계방향 각도)
        ang = -np.radians(th[k] - down)
        xl, yl = r[k] * np.cos(ang), r[k] * np.sin(ang)
        # 기울이기: xl 방향이 아래로 tilt만큼 숙여짐
        X, Y, Z = xl * np.cos(phi), yl, -xl * np.sin(phi)
        # 아래 방향이 지도에서 향하는 쪽 (지도 +x = 시작 때 라이다 0°, 시계방향 각도라 부호 반대)
        h = yaw - np.radians(down)
        c, s = np.cos(h), np.sin(h)
        pts.append(np.column_stack([x0 + c * X - s * Y, y0 + s * X + c * Y, a.height + Z]))
    P = np.vstack(pts)

    # 점 간격 줄이기
    _, idx = np.unique(np.floor(P / a.voxel).astype(np.int64), axis=0, return_index=True)
    P = P[np.sort(idx)]
    print(f"3D 점 {len(P)}개 | 높이 범위 {np.percentile(P[:, 2], 2):.2f} ~ {np.percentile(P[:, 2], 98):.2f} m")

    base = os.path.splitext(a.file)[0] + "_3d"
    with open(base + ".ply", "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n")
        np.savetxt(f, P, fmt="%.3f")

    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    sc = ax[0].scatter(P[:, 0], P[:, 1], s=0.5, c=P[:, 2], cmap="turbo", vmin=0, vmax=2.8)
    ax[0].plot(px, py, "k-", lw=1, label="borrowed path")
    ax[0].set_aspect("equal")
    ax[0].set_title("top view (color = height)")
    ax[0].legend(loc="upper right")
    ax[1].scatter(P[:, 0], P[:, 2], s=0.5, c=P[:, 2], cmap="turbo", vmin=0, vmax=2.8)
    ax[1].set_aspect("equal")
    ax[1].set_title("side view (x vs height)")
    ax[1].set_ylim(-0.5, 3.5)
    for x in ax:
        x.grid(alpha=0.3)
    fig.colorbar(sc, ax=ax, label="height (m)", shrink=0.7)
    fig.suptitle(f"{os.path.basename(a.file)} | tilt {tilt:.0f}°, height {a.height} m | poses from {os.path.basename(a.poses)}")
    fig.savefig(base + ".png", dpi=130, bbox_inches="tight")
    print(f"저장: {base}.ply, {base}.png")

    if a.show:
        import open3d as o3d
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(P)
        z = P[:, 2]
        t = np.clip(z / 2.8, 0, 1)
        pcd.colors = o3d.utility.Vector3dVector(plt.get_cmap("turbo")(t)[:, :3])
        o3d.visualization.draw_geometries([pcd, o3d.geometry.TriangleMesh.create_coordinate_frame(0.5)])


if __name__ == "__main__":
    main()
