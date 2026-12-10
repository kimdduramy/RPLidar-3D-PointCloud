"""
걸으면서 2D 측정값 녹화 — 라즈베리파이에서 실행

  python rpi/record_2d.py --name walk01
  (걷기 시작 → 다 걸었으면 Ctrl + C)

파이는 측정값을 시간과 함께 저장만 하고, 지도는 노트북에서 만듦 (laptop/slam2d.py)

들고 다닐 때 요령
  - 라이다를 가슴 높이에서 최대한 수평으로
  - 천천히 걷기 (보통 걸음의 절반 정도), 방향 바꿀 때는 더 천천히
  - 시작할 때 3초 정도 가만히 서 있다가 출발
  - 가능하면 출발한 자리로 돌아와서 끝내기 (지도가 얼마나 틀어졌는지 확인 가능)

저장 형식 (data/walk01.csv): scan, t_s, theta_deg, dist_mm, quality
  scan = 라이다 몇 번째 바퀴인지, t_s = 녹화 시작 후 시간(초)
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="걸으면서 2D 측정값 녹화")
    ap.add_argument("--name", default=None, help="파일 이름 (기본: walk_시분초)")
    ap.add_argument("--config", default=None)
    a = ap.parse_args()

    cfg = load_config(a.config)
    lid = cfg["lidar"]
    out_dir = cfg["output"]["dir"]
    os.makedirs(out_dir, exist_ok=True)
    name = a.name or time.strftime("walk_%H%M%S")
    path = os.path.join(out_dir, name + ".csv")
    if os.path.exists(path):
        path = os.path.join(out_dir, f"{name}_{time.strftime('%H%M%S')}.csv")

    from rplidar import RPLidar  # 라즈베리파이에서만 필요

    lidar = RPLidar(lid["port"], baudrate=lid["baudrate"])
    print("라이다:", lidar.get_info(), "| 상태:", lidar.get_health())
    lidar.start_motor()
    time.sleep(2.0)  # 회전 속도 안정화

    n_scans = n_pts = 0
    t0 = time.monotonic()
    last_report = t0
    print(f"녹화 시작 → {path}\n  3초 가만히 있다가 걷기 시작. 끝내려면 Ctrl + C")
    with open(path, "w", encoding="utf-8", buffering=1 << 20) as f:
        f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        try:
            for i, scan in enumerate(lidar.iter_scans(max_buf_meas=3000)):
                if i == 0:
                    continue  # 첫 바퀴는 중간부터 잘려 있음
                t = time.monotonic() - t0
                lines = [f"{n_scans},{t:.3f},{ang:.2f},{dist:.1f},{q}\n"
                         for q, ang, dist in scan if dist > 0 and q > 0]
                f.writelines(lines)
                n_scans += 1
                n_pts += len(lines)
                now = time.monotonic()
                if now - last_report >= 5:
                    print(f"  {t:5.0f}초 | {n_scans}바퀴 ({n_scans / t:.1f}바퀴/초) | 바퀴당 점 {len(lines)}개")
                    last_report = now
        except KeyboardInterrupt:
            pass
        finally:
            try:
                lidar.stop()
                lidar.stop_motor()
                lidar.disconnect()
            except Exception as e:
                print("라이다 종료 중 오류:", e)

    dur = time.monotonic() - t0
    print(f"\n저장: {path} | {dur:.0f}초, {n_scans}바퀴, 점 {n_pts}개")
    print("노트북에서: python laptop/slam2d.py " + path.replace(os.sep, "/"))


if __name__ == "__main__":
    main()
