"""
기울인 녹화 + 스마트폰 센서 또는 기존 2D 경로 → 3D 포인트클라우드와 돌려 보는 3D 뷰어 (노트북)

  # 한 번 걸어서 3D 만들고 보정 전후 함께 보기
  python laptop/tilt3d.py data/walk01.csv --imu data/phone/phone_test.csv --height 1.7 --compare

  # 기존 방식: 기울인 녹화 + 같은 코스를 수평으로 걸은 녹화의 경로
  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --height 2.0 --tilt 34

  # 기울기를 모르면: 높이만 주면 "앞쪽 빔이 닿은 곳 = 바닥"으로 기울기를 계산
  python laptop/tilt3d.py data/walk11.csv --poses data/walk10_traj.csv --height 2.0

  # 나중에 핸드폰을 같이 붙여서 찍었다면: 바퀴마다 기울기를 핸드폰 값으로 (실험용)
  python laptop/tilt3d.py data/walk12.csv --poses data/walk12h_traj.csv --height 2.0 --phone data/phone12.csv

결과 (기울인 녹화 이름 기준)
  walk11_3d.html  브라우저에서 손가락/마우스로 돌려 보는 3D (파일 하나, 그대로 보내거나 저장소 docs/3d/에 올리면 됨)
  walk11_3d.ply   3D 점 파일 (Open3D, MeshLab, CloudCompare 등에서 열림)
  walk11_3d.png   위·옆에서 본 그림

원리
  기울인 라이다 한 바퀴 = 공간을 비스듬히 자른 단면 한 장.
  그 순간의 위치(2D 지도의 경로)와 높이·기울기를 알면 단면을 제자리에 세울 수 있고, 쌓으면 3D가 됨.

위치 맞추기 (--align)
  stretch : 위치를 "다른" 녹화에서 빌려올 때. 두 녹화가 같은 코스를 같은 속도로 걸었다고 보고 전체 시간을 비율로 맞춤
  time    : 위치가 "같은 순간" 기록일 때 (나중에 수평 라이다를 하나 더 달았을 때). 녹화 시각 그대로 맞춤

좌표 약속
  --down : 아래로 숙인 쪽의 라이다 각도. 0 = 라이다 0° 방향(본체 삼각형 표시)을 숙임
  지도 +x = 수평 녹화를 시작할 때 라이다 0° 방향
"""
import argparse
from html import escape
from urllib.parse import quote
import json
import copy
import base64
import os
import sys

import matplotlib
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imu
import floor3d
import map_compare
import single3d
from slam2d import load_walk  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- 기울기 정하기
def median_range(scans, center, min_r):
    th = np.concatenate([s[1] for s in scans]) % 360
    d = np.concatenate([s[2] for s in scans]) / 1000.0
    m = (np.abs(((th - center + 180) % 360) - 180) < 5) & (d >= min_r)
    return float(np.median(d[m])) if m.any() else np.nan


def load_phone_tilt(path, col, offset, zero):
    """phyphox 등에서 내보낸 CSV → (시간, 기울기°). 첫 열 = 시간(초), col = 기울기 열 이름 일부"""
    import csv
    with open(path, encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    head = [h.strip() for h in rows[0]]
    if col:
        j = next((i for i, h in enumerate(head) if col.lower() in h.lower()), None)
    else:
        j = next((i for i, h in enumerate(head) if any(k in h.lower() for k in ("tilt", "incl", "pitch", "기울"))), None)
    if j is None:
        sys.exit(f"핸드폰 파일에서 기울기 열을 못 찾음. 열 목록: {head} → --phone-col 로 지정하세요")
    data = np.array([[float(r[0]), float(r[j])] for r in rows[1:] if len(r) > j and r[0] and r[j]])
    print(f"핸드폰 기울기: '{head[j]}' 열, {len(data)}개 값, {data[:, 1].min():.0f}~{data[:, 1].max():.0f}°")
    return data[:, 0] + offset, np.abs(data[:, 1] - zero)


def floor_distance(scans, down, min_r, half=40):
    """숙인 쪽 빔이 닿은 평면(바닥)까지의 수직 거리 (스캔 평면 안에서).
    바닥은 스캔 평면에서 직선으로 보이니까, ±half° 안의 점들로 r·cos(각도)의 중앙값을 씀 (정면 한 방향만 보는 것보다 안정적)"""
    vals = []
    for _, th, d in scans:
        a = ((th - down + 180) % 360) - 180
        m = (np.abs(a) < half) & (d / 1000.0 >= min_r)
        if m.sum() >= 10:
            vals.append(np.median(d[m] / 1000.0 * np.cos(np.radians(a[m]))))
    return float(np.median(vals)) if vals else np.nan


# ---------------------------------------------------------------- 3D 만들기
def build_cloud(scans, poses, a, tilt_of):
    tp, px, py = poses[:, 1], poses[:, 2], poses[:, 3]
    pyaw = np.unwrap(np.radians(poses[:, 4]))
    t0, t1 = scans[0][0], scans[-1][0]
    out = []
    motion = getattr(a, "motion", None)
    previous = t0
    for t, th, d in scans:
        period = min(t - previous, 0.25)
        previous = t
        if a.align == "stretch":
            tq = tp[0] + (t - t0) / max(t1 - t0, 1e-6) * (tp[-1] - tp[0])
        else:
            tq = t
            if tq < tp[0] or tq > tp[-1]:
                continue
        x0, y0, yaw = np.interp(tq, tp, px), np.interp(tq, tp, py), np.interp(tq, tp, pyaw)


        r = d / 1000.0
        k = (r >= a.min_range) & (r <= a.max_range)
        ang = -np.radians(th[k] - a.down)          # 숙인 방향 기준, 반시계 (A1은 시계방향 각도)
        xl, yl = r[k] * np.cos(ang), r[k] * np.sin(ang)
        if motion is None:
            phi = np.radians(tilt_of(t))
            X, Y, Z = xl * np.cos(phi), yl, -xl * np.sin(phi)
        else:
            # 측정 순서로 빔 시각을 근사하고 좌우 기울기와 앞뒤 기울기를 차례로 적용한다.
            beam_t = t - period * (1 - np.flatnonzero(k) / max(len(d), 1))
            phi, roll = motion.attitude(beam_t)
            z = yl * np.sin(roll)
            X = xl * np.cos(phi) + z * np.sin(phi)
            Y = yl * np.cos(roll)
            Z = -xl * np.sin(phi) + z * np.cos(phi)
        h = yaw - np.radians(a.down)
        c, s = np.cos(h), np.sin(h)
        out.append(np.column_stack([x0 + c * X - s * Y, y0 + s * X + c * Y, a.height + Z]))
    P = np.vstack(out)
    _, idx = np.unique(np.floor(P / a.voxel).astype(np.int64), axis=0, return_index=True)
    return P[np.sort(idx)]


# ---------------------------------------------------------------- 결과물
def b64_int16(arr_m):
    return base64.b64encode(np.round(arr_m * 100).astype(np.int16).tobytes()).decode()


def visible_path(poses):
    xy = poses[:, 2:4].copy()
    if poses.shape[1] == 7:
        xy[poses[:, 5] == 0] = np.nan
    return xy


def angle_samples(motion, times):
    """각 바퀴 끝의 자세를 표시용으로 남긴다. 실제 점은 한 바퀴 안에서도 따로 보정한다."""
    if motion is None:
        return []
    pitch, roll = np.degrees(motion.attitude(times))
    return np.round(np.column_stack([times, pitch, roll]), 3).tolist()


def write_viewer(path, P, path_xy, map_xy, title, desc, note, max_points=40000, floor_pose=None, nav="", angles=None):
    rng = np.random.default_rng(0)
    if len(P) > max_points:
        P = P[rng.choice(len(P), max_points, replace=False)]
        note += f" 화면에는 점 {max_points:,}개만 골라서 보여줘요."
    top = max(1.0, round(float(np.percentile(P[:, 2], 99)), 1))
    with open(os.path.join(HERE, "viewer_template.html"), encoding="utf-8") as f:
        html = f.read()
    # 경로를 놓친 구간을 가로지르는 선을 그리지 않는다.
    valid = np.isfinite(path_xy).all(axis=1)
    runs = np.split(path_xy, np.flatnonzero(valid[1:] != valid[:-1]) + 1)
    paths = [b64_int16(run) for run in runs if len(run) and np.isfinite(run[0]).all()]
    rep = {"{{ANGLES}}": json.dumps(angles or [], allow_nan=False), "{{PTS}}": b64_int16(P), "{{PATHS}}": json.dumps(paths), "{{SECTIONS}}": nav,
           "{{MAP}}": b64_int16(map_xy) if map_xy is not None else "",
           "{{TOPZ}}": str(top), "{{CUTMAX}}": f"{top + 0.7:.2f}",
           "{{FLOOR_POSE}}": json.dumps(floor_pose.tolist() if floor_pose is not None else None),
           "{{TITLE}}": escape(title), "{{DESC}}": escape(desc), "{{NOTE}}": escape(note)}
    for k, v in rep.items():
        html = html.replace(k, v)
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)


def write_ply(path, P):
    with open(path, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n")
        np.savetxt(f, P, fmt="%.3f")


def write_png(path, P, poses, title, floor=None):
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    top = float(np.percentile(P[:, 2], 99))
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    m = (P[:, 2] > 0.3) & (P[:, 2] < min(1.8, top - 0.3))
    if floor is not None:
        ax[0].scatter(*floor.T, s=3, color="#b43ebe", alpha=0.65)
    ax[0].scatter(P[m, 0], P[m, 1], s=0.5, c=P[m, 2], cmap="turbo", vmin=0, vmax=top)
    ax[0].plot(*visible_path(poses).T, "k-", lw=1)
    ax[0].set_aspect("equal")
    ax[0].set_title("top view, height 0.3-1.8 m (walls, desks)")
    ax[1].scatter(P[:, 0], P[:, 2], s=0.3, c=P[:, 2], cmap="turbo", vmin=0, vmax=top)
    ax[1].set_aspect("equal")
    ax[1].set_title("side view (x vs height)")
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(title)
    fig.savefig(path, dpi=120, bbox_inches="tight")


def build_parser():
    """명령어 옵션 목록. GUI(laptop/gui.py)도 이 함수로 입력칸을 만든다."""
    ap = argparse.ArgumentParser(description="기울인 녹화 + 스마트폰 센서 또는 기존 2D 경로 → 3D")
    ap.add_argument("file", help="기울여서 녹화한 walk CSV")
    imu.options(ap)
    ap.add_argument("--poses", help="기존 경로를 빌릴 때만 사용. 생략하면 --imu와 기울인 녹화에서 경로 추정")
    ap.add_argument("--compare", action="store_true", help="보정 전후를 한 화면에 표시")
    ap.add_argument("--auto-height", action="store_true",
                    help="한 번 걷기에서 폰 기울기와 바닥까지의 거리로 라이다 높이 추정")
    ap.add_argument("--map", help="바닥에 깔 2D 지도 (기본: --poses 옆의 *_map.csv)")
    ap.add_argument("--height", type=float, default=2.0, help="바닥에서 라이다까지 높이(m)")
    ap.add_argument("--tilt", default="auto", help="숙인 각도(°). auto = 앞쪽 빔이 바닥에 닿았다고 보고 계산")
    ap.add_argument("--ceiling", type=float,
                    help="천장 높이(m)를 알면: 바닥·천장 거리로 높이와 기울기를 둘 다 계산 (--height, --tilt 무시)")
    ap.add_argument("--down", type=float, default=0.0, help="아래로 숙인 쪽의 라이다 각도(°), 기본 0")
    ap.add_argument("--align", choices=["stretch", "time"], default="stretch",
                    help="stretch = 다른 녹화의 경로를 시간 비율로 빌려옴, time = 같은 순간 기록")
    ap.add_argument("--phone", help="(선택) 핸드폰 센서 CSV — 바퀴마다 기울기를 이 값으로 (첫 열 = 시간)")
    ap.add_argument("--phone-col", help="핸드폰 CSV에서 기울기 열 이름 (일부만 써도 됨)")
    ap.add_argument("--phone-offset", type=float, default=0.0, help="핸드폰 시간 + 이 값(초) = 녹화 시간")
    ap.add_argument("--phone-zero", type=float, default=0.0, help="라이다가 수평일 때 핸드폰 기울기 값(°)")
    ap.add_argument("--min-range", type=float, default=0.3)
    ap.add_argument("--max-range", type=float, default=8.0)
    ap.add_argument("--voxel", type=float, default=0.04, help="3D 점 간격(m)")
    ap.add_argument("--show", action="store_true", help="Open3D 창으로도 띄우기")
    return ap


def save_trajectory(path, poses):
    np.savetxt(path, poses, delimiter=",", header="scan,t_s,x_m,y_m,yaw_deg,score,height_m",
               comments="", fmt=["%d", "%.3f", "%.4f", "%.4f", "%.2f", "%.3f", "%.3f"])


def segment_nav(names, parts, index):
    links = []
    for i, (_, rows) in enumerate(parts):
        label = f"{i+1}구간 {rows[0, 1]:.1f}~{rows[-1, 1]:.1f}초"
        url = quote(os.path.basename(names[i]) + "_3d.html")
        links.append(f"<strong>{label}</strong>" if i == index else f'<a href="{url}">{label}</a>')
    return "<nav>부분 결과 · 구간마다 출발점이 달라요. " + " · ".join(links) + "</nav>"


def retry_upper_walls(scans, args, parts):
    """나뉜 지도를 이어 붙이지 않고, 높은 벽을 포함해 원본부터 다시 추적한다."""
    if len(parts) < 2 or args.motion is None or args.ceiling is not None:
        return parts, args, ""
    result = floor3d.estimate_ceiling(scans, args, args.motion)
    if result is None:
        return parts, args, ""
    retry = copy.copy(args)
    retry.ceiling, hits = result
    retry.wall_history = 5
    print(f"  천장 추정 {retry.ceiling:.2f} m · {hits}바퀴에서 확인 · 높은 벽까지 포함해 경로를 다시 찾아요.")
    try:
        new = single3d.track_sections(scans, retry, args.motion, None)
    except ValueError:
        return parts, args, ""
    if len(new) != 1 or len(new[0][1]) != len(scans):
        return parts, args, ""
    scores = new[0][1][:, 5]
    old = np.concatenate([rows[:, 5] for _, rows in parts])
    if np.count_nonzero(scores) < np.count_nonzero(old) or scores.mean() < max(0.55, old.mean() - 0.05):
        return parts, args, ""
    # 원래 끊겼던 경계의 앞뒤에서도 실제로 벽이 이어져야 한다.
    for (_, before), (_, after) in zip(parts, parts[1:]):
        start, end = int(before[-1, 0]), int(after[0, 0])
        window = scores[max(0, start - 2):end + 3]
        if window.min() < 0.35 or window.mean() < 0.55:
            return parts, args, ""
    note = (f"천장 추정 {retry.ceiling:.2f} m를 기준으로 높은 벽까지 써서 한 경로를 찾았어요. "
            "벽이 겹쳐 보이는 곳은 위치 오차가 남아 있을 수 있어요. ")
    print("  " + note)
    return new, retry, note


def main(argv=None):
    a = build_parser().parse_args(argv)

    scans = load_walk(a.file)
    height_note = ""
    single = not a.poses
    # 기울기 기록(--phone)만 있어도 한 번 걷기를 할 수 있다: 바퀴·빔마다 그 시각의 기울기를 쓴다.
    tilt_log = single and bool(a.phone) and not a.imu
    if (single or a.compare) and not a.imu and not tilt_log:
        sys.exit("동시에 기록한 LiDAR IMU 센서 파일이나 기울기 기록(--phone)이 필요해요. 기존 방법은 --poses로 경로를 지정하세요.")
    if tilt_log and (a.compare or a.auto_height or a.ceiling is not None):
        sys.exit("기울기 기록만으로는 보정 전후 비교, 높이 자동 추정, 천장 기준 계산을 할 수 없어요. --height를 직접 넣으세요.")
    a.motion = None
    if a.auto_height and (not single or a.ceiling is not None):
        sys.exit("바닥 높이 자동 추정은 한 번 걷기에서 천장 높이를 비우고 사용하세요.")
    map_xy = None
    if single:
        a.align = "time"
        if a.map:
            try:
                map_xy = floor3d.load_map(a.map)
            except ValueError as exc:
                sys.exit(str(exc))
    else:
        poses = np.loadtxt(a.poses, delimiter=",", skiprows=1, ndmin=2)
        map_path = a.map or a.poses.replace("_traj.csv", "_map.csv")
        map_xy = np.loadtxt(map_path, delimiter=",", skiprows=1, ndmin=2) if os.path.exists(map_path) else None

    # 기울기
    r_down = floor_distance(scans, a.down, a.min_range)
    r_up = median_range(scans, a.down + 180, a.min_range)
    if a.ceiling and not a.phone:
        # 숙인 쪽 빔은 바닥, 반대쪽 빔은 천장에 닿음: (바닥 거리 + 천장 거리) × sin(기울기) = 천장 높이
        r_up_line = floor_distance(scans, a.down + 180, a.min_range)
        sphi = np.clip(a.ceiling / (r_down + r_up_line), 0.05, 1.0)
        a.tilt = str(float(np.degrees(np.arcsin(sphi))))
        a.height = round(float(r_down * sphi), 2)
        print(f"천장 {a.ceiling}m 기준: 바닥 {r_down:.2f}m + 천장 {r_up_line:.2f}m → 기울기 {float(a.tilt):.0f}°, 높이 {a.height}m")
    if a.imu:
        if a.phone:
            sys.exit("기존 각도 CSV와 스마트폰 센서 보정 중 하나만 선택하세요.")
        a.motion = imu.load(a, scans[-1][0], tilted=True)
        angles, rolls = a.motion.attitude([s[0] for s in scans])
        tilt_mid = float(np.degrees(np.median(angles)))
        roll_mid = float(np.degrees(np.median(np.abs(rolls))))
        print(f"방향 맞춘 뒤 · 앞뒤 {tilt_mid:.1f}° · 좌우 기울기 절댓값 중앙값 {roll_mid:.1f}°")
        if not 1 < tilt_mid < 85 or roll_mid > 30:
            sys.exit("자동으로 방향을 맞춘 뒤에도 기울기 범위를 벗어났어요. "
                     "측정 내내 기기와 라이다가 평행했는지, 센서 파일과 시차가 맞는지 확인하세요.")
        if a.auto_height:
            try:
                a.height, hits = floor3d.estimate_height(scans, a, a.motion)
            except ValueError as exc:
                sys.exit(f"높이 자동 추정 중단 · {exc}")
            print(f"높이 자동 추정 · {a.height:.2f} m · {len(scans)}바퀴 중 {hits}바퀴의 바닥을 기준으로 고정")
            if hits < len(scans) * 0.15:
                height_note = (f"바닥으로 판단한 바퀴가 {hits}/{len(scans)}개로 적어요. "
                               "실제 라이다 높이와 다르면 높이를 직접 입력하세요. ")
                print("  ⚠ " + height_note)
        if not np.isfinite(a.height) or a.height <= 0:
            sys.exit("높이를 계산하지 못했어요. 라이다 높이를 직접 입력하세요.")
        tilt_txt = f"스마트폰 기울기 시각별 보정 (앞뒤 중앙값 {tilt_mid:.1f}°)"
        tilt_of = None
    elif a.phone:
        pt, pv = load_phone_tilt(a.phone, a.phone_col, a.phone_offset, a.phone_zero)
        tilt_of = lambda t: float(np.interp(t, pt, pv))  # noqa: E731
        tilt_txt = "핸드폰 기울기"
        tilt_mid = float(np.median(pv))
    else:
        if a.tilt == "auto":
            tilt_mid = float(np.degrees(np.arcsin(np.clip(a.height / r_down, 0.05, 1.0))))
            print(f"기울기 계산: 숙인 쪽 평면(바닥)까지 거리 {r_down:.2f}m, 높이 {a.height}m → {tilt_mid:.0f}°")
        else:
            tilt_mid = float(a.tilt)
        tilt_of = lambda t: tilt_mid  # noqa: E731
        tilt_txt = f"기울기 {tilt_mid:.0f}°"
    print(f"높이 {a.height}m, {tilt_txt}, 숙인 쪽 라이다 각도 {a.down:.0f}°, 위치 맞추기: {a.align}")
    if not a.auto_height and np.isfinite(r_up):
        print(f"확인용: 반대쪽 빔 {r_up:.2f}m → 천장 높이 약 {a.height + r_up * np.sin(np.radians(tilt_mid)):.2f}m"
              " (실제 천장과 비슷하면 높이·기울기가 맞는 것)")
    if not a.auto_height and np.isfinite(r_down) and abs(a.height / np.sin(np.radians(tilt_mid)) - r_down) > 0.5:
        print(f"  ⚠ 이 높이·기울기라면 숙인 쪽 빔이 바닥까지 {a.height / np.sin(np.radians(tilt_mid)):.1f}m여야 하는데"
              f" 실제는 {r_down:.1f}m — 값이나 --down 방향을 확인하세요")

    stem = os.path.splitext(a.file)[0]
    nav = partial = route_summary = ""
    path_offset = 0
    if single:
        try:
            fixed = None
            if tilt_log:
                # 기록한 기울기를 시각마다 보간해 빔마다 적용한다 (자이로·가속도 없이).
                fixed = lambda bt: np.radians(np.interp(bt, pt, pv))  # noqa: E731
            parts = single3d.track_sections(scans, a, a.motion, fixed)
            parts, a, retry_note = retry_upper_walls(scans, a, parts)
            height_note += retry_note
        except ValueError as exc:
            sys.exit(f"한 번 걷기 경로 추정 중단 · {exc}")
        # 안 맞는 두 지도를 한 좌표계에 포개지 않는다. 추적에 성공한 바퀴가 가장 많은 구간을 먼저 연다.
        primary = max(range(len(parts)), key=lambda i: np.count_nonzero(parts[i][1][:, 5]))
        P, poses = parts[primary]
        if len(poses) != len(scans):
            path_offset = int(poses[0, 0])
            names = [stem + ("_single" if i == primary else f"_part{i+1:02d}") for i in range(len(parts))]
            nav = segment_nav(names, parts, primary)
            partial = (f"부분 결과 · {len(parts)}개 구간 중 {poses[0, 1]:.1f}~{poses[-1, 1]:.1f}초만 표시해요. "
                       "연결을 확인할 수 없는 구간은 합치지 않았어요. ")
            print("  ⚠ " + partial + "[3D 뷰어 열기]에서 구간을 확인하세요.")
            for i, (points, rows) in enumerate(parts):
                if i == primary:
                    continue
                save_trajectory(names[i] + "_traj.csv", rows)
                write_ply(names[i] + "_3d.ply", points)
                write_viewer(names[i] + "_3d.html", points, visible_path(rows), None,
                             title=f"부분 결과 · {i+1}구간", desc=height_note + f"이 구간의 첫 위치가 원점이에요. 높이 {a.height} m 고정 · {tilt_txt}",
                             angles=angle_samples(a.motion, rows[:, 1]),
                             note="다른 구간과 위치를 맞추지 않았어요.", nav=segment_nav(names, parts, i))
                print(f"  별도 구간 저장 · {names[i]}_3d.html")
            scans = scans[path_offset:path_offset + len(poses)]
            angles = angles[path_offset:path_offset + len(poses)]
        traj = stem + "_single_traj.csv"
        save_trajectory(traj, poses)
        seen = poses[poses[:, 5] > 0]
        distances = np.linalg.norm(seen[:, 2:4] - seen[0, 2:4], axis=1)
        gap = distances[-1]
        route_summary = (f"추정 경로 · 출발점에서 최대 {distances.max():.2f} m · "
                         f"시작과 끝 사이 {gap:.2f} m")
        print(route_summary)
        print(f"한 번 걷기 · 경로 {traj} · 시작-끝 거리 {gap:.2f} m")
        if len(seen) < len(poses):
            print(f"  ⚠ 추적 실패 {len(poses)-len(seen)}/{len(poses)}바퀴는 점을 쌓지 않았어요.")
    else:
        P = build_cloud(scans, poses, a, tilt_of)
    print(f"3D 점 {len(P):,}개 | 높이 {np.percentile(P[:, 2], 2):.2f} ~ {np.percentile(P[:, 2], 98):.2f} m")

    name = os.path.splitext(os.path.basename(a.file))[0]
    base = stem + ("_single" if single else "_imu" if a.imu else "") + "_3d"
    src = "같은 녹화에서 추정한 경로" if single else os.path.basename(a.poses)
    floor_pose = floor = None
    info = "폰 기울기와 바닥까지의 거리로 높이를 추정했어요. " if a.auto_height else ""
    if single and map_xy is not None:
        floor_pose, hint = floor3d.align_map(map_xy, P)
        floor = floor3d.rotate(map_xy, floor_pose[2]) + floor_pose[:2]
        info += f"바닥 지도 {os.path.basename(a.map)} · {hint} "
        print(f"2D 바닥 지도 · {os.path.basename(a.map)} · {hint}")
    write_ply(base + ".ply", P)
    samples = angle_samples(a.motion, [s[0] for s in scans])
    label = f"tilt {tilt_mid:.0f}°"
    if samples:
        pitch, roll = np.asarray(samples)[:, 1:].T
        label = f"pitch {pitch.min():.1f} to {pitch.max():.1f}°"
        tilt_txt = (f"점마다 측정 시각에 맞춰 폰 기울기를 반영했어요. 이 구간의 바퀴 끝 기준 "
                    f"앞뒤 {pitch.min():.1f}~{pitch.max():.1f}°, 좌우 {roll.min():.1f}~{roll.max():.1f}°")
        print(tilt_txt)
    write_png(base + ".png", P, poses, f"{name} | height {a.height} m, {label} | poses: {'single pass' if single else src}", floor)
    write_viewer(base + ".html", P, visible_path(poses), map_xy,
                 title=f"{name} 3D 스캔", nav=nav, angles=samples,
                 desc=partial + (route_summary + " · " if single else "")
                 + height_note + f"높이 {a.height} m 고정 · {tilt_txt}. {src}에 맞춰 쌓았어요. 색은 높이예요.",
                 floor_pose=floor_pose,
                 note=(info + "\"위에서 자르기\"를 내리면 천장이 사라지고 안쪽이 보여요. "
                       + ("위치를 다른 녹화에서 시간 비율로 빌려 와서 벽이 조금 번져 보일 수 있어요."
                          if a.align == "stretch" else "")))
    print(f"저장: {base}.html (브라우저로 열기), {base}.ply, {base}.png")

    if a.compare:
        # 높이는 양쪽에 같은 값을 쓰고, 왼쪽은 고정 각도로 계산한다.
        if a.tilt != "auto":
            fixed = float(a.tilt)
        else:
            fixed = np.degrees(np.arcsin(np.clip(a.height / r_down, 0.05, 1.0)))
        try:
            if not np.isfinite(fixed) or not 0 < fixed < 90:
                raise ValueError("바닥에서 고정 기울기를 추정하지 못했어요.")
            if single:
                p0, path0 = single3d.track(scans, a, None, np.radians(fixed))
                path0[:, 0] += path_offset
            else:
                raw = copy.copy(a)
                raw.motion = None
                p0, path0 = build_cloud(scans, poses, raw, lambda t: fixed), poses
            left = map_compare.panel(p0, path0, single)
        except ValueError as exc:
            left = {"error": str(exc)}
        spread = np.degrees(np.percentile(angles, [5, 95]))
        delta = map_compare.difference(path0, poses) if single and "error" not in left else ""
        label = f"고정 기울기 {fixed:.1f}°" if np.isfinite(fixed) and 0 < fixed < 90 else "각도 추정 실패"
        note = partial + (f"왼쪽은 {label}, 오른쪽은 폰으로 측정한 기울기 "
                f"{spread[0]:.1f}~{spread[1]:.1f}°(가운데 90%)를 사용했어요. "
                + ("같은 바닥 제외 범위로 각 경로를 추정했어요. 일치율은 벽 점이 겹치는 비율이에요. 이동 거리의 정확도를 뜻하지 않아요." if single else
                   "두 결과에 같은 외부 경로를 사용해 기울기 보정만 비교해요."))
        if a.auto_height:
            note += f" 두 결과 모두 폰과 라이다로 추정한 높이 {a.height} m를 사용해요."
        if floor is not None:
            note += " 바닥 지도는 [3D 뷰어 열기]에서 확인하세요."
        map_compare.write(base + "_compare.html", 3, left, map_compare.panel(P, poses, single), note, delta)

    if a.show:
        import open3d as o3d
        import matplotlib.pyplot as plt
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(P)
        pcd.colors = o3d.utility.Vector3dVector(plt.get_cmap("turbo")(np.clip(P[:, 2] / 2.8, 0, 1))[:, :3])
        o3d.visualization.draw_geometries([pcd, o3d.geometry.TriangleMesh.create_coordinate_frame(0.5)])


if __name__ == "__main__":
    main()
