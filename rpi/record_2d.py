"""
걸으면서 2D 측정값 녹화 — 라즈베리파이에서 실행

  python rpi/record_2d.py --place 교실1 --sensor 폰IMU --tilt 수평
  (걷기 시작 → 다 걸었으면 Ctrl + C)

파일 이름은 장소_추가센서_기울기조건_날짜시간_회차.csv 로 자동이에요.
  예: 교실1_폰IMU_수평_20261217_143022_01.csv
옛 방식(--name walk01)도 그대로 쓸 수 있어요.

파이는 측정값을 시간과 함께 저장만 하고, 지도는 노트북에서 만듦 (laptop/slam2d.py)

들고 다닐 때 요령
  - 라이다를 가슴 높이에서 최대한 수평으로
  - 천천히 걷기 (보통 걸음의 절반 정도), 방향 바꿀 때는 더 천천히
  - 시작할 때 3초 정도 가만히 서 있다가 출발
  - 가능하면 출발한 자리로 돌아와서 끝내기 (지도가 얼마나 틀어졌는지 확인 가능)

실시간 지도 (노트북 화면·핸드폰으로 보기)
  python rpi/record_2d.py --place 교실1 --sensor 폰IMU --tilt 수평 --live
  → 바퀴마다 측정값을 노트북(핫스팟을 켠 컴퓨터)으로도 보냄. 노트북에서 laptop/live2d.py 실행.
    와이파이가 끊겨도 녹화 파일은 지금처럼 그대로 저장됨.

저장 형식 (data/교실1_폰IMU_수평_20261217_143022_01.csv): scan, t_s, theta_deg, dist_mm, quality
  scan = 라이다 몇 번째 바퀴인지, t_s = 녹화 시작 후 시간(초)
"""
import argparse
import os
import random
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from chungmi import load_config  # noqa: E402
from chungmi import naming  # noqa: E402


LIVE_PORT = 5600


def default_gateway():
    """이 파이가 연결된 와이파이의 공유기 주소 (윈도우 핫스팟이면 노트북 = 192.168.137.1)"""
    try:
        with open("/proc/net/route") as f:
            for line in f.readlines()[1:]:
                p = line.split()
                if p[1] == "00000000" and int(p[3], 16) & 2:
                    return socket.inet_ntoa(struct.pack("<L", int(p[2], 16)))
    except Exception:
        pass
    return "192.168.137.1"


class LiveSender:
    """바퀴마다 측정값을 UDP로 노트북에 보냄. 실패해도 녹화에는 영향 없음 (조용히 건너뜀)

    패킷: 'CMF1', 녹화 번호(uint32), 바퀴(uint32), 시간 s(double), 점 개수(uint16), 점마다 (각도, 거리mm, 품질) float32
    """

    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.session = random.getrandbits(32)
        self.n_fail = 0

    def send(self, n_scan, t, pts):
        pts = pts[:4000]
        body = struct.pack(f"<{3 * len(pts)}f", *[v for p in pts for v in p])
        msg = struct.pack("<4sIIdH", b"CMF1", self.session, n_scan, t, len(pts)) + body
        try:
            self.sock.sendto(msg, self.addr)
        except OSError:
            self.n_fail += 1


def main():
    ap = argparse.ArgumentParser(description="걸으면서 2D 측정값 녹화")
    ap.add_argument("--name", default=None,
                    help="파일 이름 그대로 (예: walk01). 주면 --place/--sensor/--tilt보다 우선해요")
    ap.add_argument("--place", default=None, help="장소 (예: 교실1). 안 쓰면 장소없음")
    ap.add_argument("--sensor", default=None, help="추가센서 (없음, 폰IMU). 안 쓰면 없음")
    ap.add_argument("--tilt", default=None, help="기울기조건 (수평, 기울기30도, 기울임). 안 쓰면 수평")
    ap.add_argument("--round", type=int, default=None, help="회차 (안 쓰면 같은 날 같은 조건 중 다음 번호)")
    ap.add_argument("--config", default=None)
    ap.add_argument("--live", nargs="?", const="auto", metavar="노트북주소",
                    help="실시간 지도용으로 노트북에도 보내기 (주소를 안 쓰면 핫스팟 컴퓨터로 자동)")
    ap.add_argument("--live-port", type=int, default=LIVE_PORT, help="보낼 포트 (노트북 live2d.py와 같아야 함)")
    a = ap.parse_args()

    sender = None
    if a.live:
        host = default_gateway() if a.live == "auto" else a.live
        sender = LiveSender(host, a.live_port)
        print(f"실시간 보내기: {host}:{a.live_port} (노트북에서 python laptop/live2d.py 실행)")

    cfg = load_config(a.config)
    lid = cfg["lidar"]
    out_dir = cfg["output"]["dir"]
    os.makedirs(out_dir, exist_ok=True)
    if a.name:
        name = a.name
        path = os.path.join(out_dir, name + ".csv")
        if os.path.exists(path):
            info = naming.parse_name(name)
            if info is not None:  # 새 형식이면 회차를 올려서 겹치지 않게
                name = naming.unique_name(out_dir, info["place"], info["sensor"], info["tilt"],
                                          round_no=info["round"])
                path = os.path.join(out_dir, name + ".csv")
            else:
                path = os.path.join(out_dir, f"{name}_{time.strftime('%H%M%S')}.csv")
                name = os.path.basename(path)[:-4]
            print(f"⚠ 이미 있어서 이번 녹화는 {os.path.basename(path)} 로 저장해요 (노트북으로 가져올 때 이 이름!)")
    else:
        name = naming.unique_name(out_dir, a.place, a.sensor, a.tilt, round_no=a.round)
        path = os.path.join(out_dir, name + ".csv")
        print(f"파일 이름: {name}.csv (장소_추가센서_기울기조건_날짜시간_회차)")

    from rplidar import RPLidar, RPLidarException  # 라즈베리파이에서만 필요

    class SafeLidar(RPLidar):
        """데이터가 2초 넘게 안 오면 멈춰 있지 말고 오류를 내서 다시 시작하게 함
        (원래 라이브러리는 선이 잠깐 빠지면 영원히 기다림)"""
        def _read_response(self, dsize):
            t_wait = time.monotonic()
            while self._serial.inWaiting() < dsize:
                if time.monotonic() - t_wait > 2.0:
                    raise RPLidarException("2초 동안 데이터 없음")
                time.sleep(0.001)
            return self._serial.read(dsize)

    lidar = SafeLidar(lid["port"], baudrate=lid["baudrate"])
    print("라이다:", lidar.get_info(), "| 상태:", lidar.get_health())
    lidar.start_motor()
    time.sleep(2.0)  # 회전 속도 안정화

    n_scans = n_pts = 0
    t0 = time.monotonic()
    last_report = t0
    print(f"녹화 시작 → {path}\n  3초 가만히 있다가 걷기 시작. 끝내려면 Ctrl + C")
    with open(path, "w", encoding="utf-8", buffering=1 << 20) as f:
        f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        n_recover = 0
        try:
            while True:
                try:
                    for i, scan in enumerate(lidar.iter_scans(max_buf_meas=3000)):
                        if i == 0:
                            continue  # 시작 직후 바퀴는 중간부터 잘려 있음
                        t = time.monotonic() - t0
                        good = [(ang, dist, q) for q, ang, dist in scan if dist > 0 and q > 0]
                        lines = [f"{n_scans},{t:.3f},{ang:.2f},{dist:.1f},{q}\n" for ang, dist, q in good]
                        f.writelines(lines)
                        if sender:
                            sender.send(n_scans, t, good)
                        n_scans += 1
                        n_pts += len(lines)
                        now = time.monotonic()
                        if now - last_report >= 5:
                            print(f"  {t:5.0f}초 | {n_scans}바퀴 ({n_scans / t:.1f}바퀴/초) | 바퀴당 점 {len(lines)}개")
                            last_report = now
                except Exception as e:  # 선이 흔들려 데이터가 깨지거나 끊긴 경우 → 다시 시작
                    n_recover += 1
                    print(f"  ⚠ 라이다 데이터 끊김 ({e}) → 다시 시작 [{n_recover}번째]."
                          " 자주 나오면 라이다 USB 선/커넥터를 고정하세요")
                    if n_recover > 30:
                        print("  너무 자주 끊겨서 녹화를 멈춤")
                        break
                    try:
                        lidar.stop()
                        lidar.clean_input()
                        lidar.start_motor()
                    except Exception:
                        time.sleep(0.5)
                    time.sleep(1.0)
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
