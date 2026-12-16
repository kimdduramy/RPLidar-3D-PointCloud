"""
실시간 2D 지도 — 걸으면서 노트북 화면·핸드폰으로 지도가 그려지는 걸 봄 (노트북)

  [파이]   python rpi/record_2d.py --name walk20 --live
  [노트북] python laptop/live2d.py
  → 노트북 브라우저가 자동으로 열림. 핸드폰은 같은 핫스팟에 연결하고 화면에 나온 주소로 접속
    (예: http://192.168.137.1:8000)

  녹화로 시험·시연 (라이다 없이):
  python laptop/live2d.py --replay recordings/walk17.csv            # 실제 속도로 다시 재생
  python laptop/live2d.py --replay recordings/walk17.csv --loop     # 끝나면 처음부터 계속 (부스용)
  재생 중 일시정지·건너뛰기: POST /pause, /play, /seek?t=초 (GUI 녹화 화면의 시간 막대가 씀)

구조
  파이가 바퀴마다 측정값을 보냄(UDP) → 여기서 위치·지도 계산 (slam2d.py의 LiveSLAM, 같은 계산)
  → 웹페이지(live_view.html)가 0.5초마다 지도를 받아 그림

  - 받은 측정값은 data/live_시분초.csv 로도 저장 (형식은 walk CSV와 같음)
    → 나중에 python laptop/slam2d.py data/live_시분초.csv 로 깨끗한 지도를 다시 만들 수 있음
  - 파이 녹화 파일(walkNN.csv)이 원본. 여기 저장은 예비용
  - 지도 청소(잔상 지우기)는 실시간으로는 안 함 (녹화가 끝나야 계산 가능)

처음 실행할 때 윈도우 방화벽 창이 뜨면 "허용"을 눌러야 파이·핸드폰이 접속할 수 있음
"""
import argparse
import json
import os
import queue
import socket
import struct
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import slam2d  # noqa: E402

HEADER = struct.Struct("<4sIIdH")


# ---------------------------------------------------------------- 측정값 받기
def udp_source(port, q, stop, sync=False):
    """파이가 보낸 바퀴를 받아 큐에 넣음: (녹화 번호, 바퀴, 시간, 각도, 거리, 품질)"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    while not stop.is_set():
        try:
            msg, _ = sock.recvfrom(65535)
            received = time.time()
        except socket.timeout:
            continue
        except OSError:
            continue
        if len(msg) < HEADER.size or msg[:4] != b"CMF1":
            continue
        _, sess, n, t, k = HEADER.unpack_from(msg)
        if len(msg) != HEADER.size + 12 * k:
            continue
        if sync and n < 20 and np.isfinite(t):
            print(f"IMU_SYNC {sess} {n} {t:.8f} {received:.6f}", flush=True)
        v = np.frombuffer(msg, dtype="<f4", offset=HEADER.size).reshape(-1, 3).astype(float)
        q.put((sess, n, t, v[:, 0], v[:, 1], v[:, 2]))


class ReplayControl:
    """녹화 재생 조종: 일시정지와 시간 막대로 건너뛰기 (웹·GUI가 바꾸고 재생 스레드가 읽음)"""

    def __init__(self):
        self.lock = threading.Lock()
        self.paused = False
        self.ended = False
        self.duration = 0.0
        self._seek = None

    def seek(self, t):
        with self.lock:
            self._seek = max(0.0, min(float(t), self.duration))

    def take_seek(self):
        with self.lock:
            t, self._seek = self._seek, None
            return t

    def has_seek(self):
        with self.lock:
            return self._seek is not None


def replay_source(path, speed, loop, q, stop, restart, ctl=None):
    """녹화 파일을 실제 시간 간격대로 한 바퀴씩 큐에 넣음 (라이다 없이 시험·시연).
    ctl로 일시정지하고, 원하는 시각으로 건너뛸 수 있음 (뒤로 가면 처음부터 빠르게 다시 계산)."""
    ctl = ctl or ReplayControl()
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    cut = np.flatnonzero(np.diff(data[:, 0])) + 1
    scans = np.split(data, cut)
    t_first = scans[0][0, 1]
    times = [s[0, 1] - t_first for s in scans]
    ctl.duration = times[-1]
    sess = 0
    while not stop.is_set():
        sess += 1
        restart.clear()
        ctl.ended = False
        i, fast_to, wall0 = 0, None, None
        while i < len(scans) and not stop.is_set() and not restart.is_set():
            target = ctl.take_seek()
            if target is not None:
                if i > 0 and target < times[i - 1]:
                    ctl.seek(target)  # 뒤로 가기: 지도를 처음부터 다시 쌓아야 해서 새로 시작
                    break
                fast_to, wall0 = target, None
            if fast_to is not None and times[i] <= fast_to:
                while q.qsize() > 2 and not stop.is_set():  # 빨리 감기: 계산이 따라올 만큼만 넣음 (건너뛰는 바퀴 없게)
                    time.sleep(0.005)
            else:
                fast_to = None
                if ctl.paused:
                    wall0 = None
                    time.sleep(0.05)
                    continue
                if wall0 is None:
                    wall0 = time.monotonic() - times[i] / speed
                wait = wall0 + times[i] / speed - time.monotonic()
                if wait > 0:
                    time.sleep(min(wait, 0.05))  # 조금씩 기다려서 일시정지·건너뛰기에 바로 반응
                    continue
            s = scans[i]
            q.put((sess, int(s[0, 0]), times[i], s[:, 2], s[:, 3], s[:, 4]))
            i += 1
        else:
            if stop.is_set() or restart.is_set():
                continue
            ctl.ended = True
            if not loop:
                print("재생 끝 (Ctrl + C로 종료, 화면의 '처음부터'로 다시 재생)")
                while not (stop.is_set() or restart.is_set() or ctl.has_seek()):
                    time.sleep(0.05)
                continue
            end = time.monotonic() + 3.0  # 반복 재생: 끝난 지도를 3초 보여주고 다시
            while time.monotonic() < end and not (stop.is_set() or restart.is_set() or ctl.has_seek()):
                time.sleep(0.05)


# ---------------------------------------------------------------- 계산
class Live:
    """SLAM + 화면에 보낼 상태. 웹 서버 스레드와 계산 스레드가 같이 씀 (lock)"""

    def __init__(self, a, slam_args):
        self.a = a
        self.slam_args = slam_args
        self.lock = threading.Lock()
        self.sid = 0
        self.save_f = None
        self.save_path = None
        self.reset_flag = threading.Event()
        self.restart_replay = threading.Event()
        self.ctl = ReplayControl()
        self._new_session(None)

    def _new_session(self, src_sess):
        with self.lock:
            self.sid += 1
            self.slam = slam2d.LiveSLAM(self.slam_args)
            self.src_sess = src_sess
            self.last_t = None
            self.lost_run = 0
            self.n_skip = 0
            self.calc_ms = 0.0
            self.t_now = 0.0
            self.last_rx = None
            self.delay = 0.0
        if self.save_f:
            self.save_f.close()
            print(f"  저장됨: {self.save_path}  → 깨끗한 지도: python laptop/slam2d.py {self.save_path.replace(os.sep, '/')}")
            self.save_f = None

    def _open_save(self):
        if self.a.replay or self.a.no_save:
            return
        os.makedirs(self.a.save_dir, exist_ok=True)
        self.save_path = os.path.join(self.a.save_dir, time.strftime("live_%H%M%S.csv"))
        self.save_f = open(self.save_path, "w", encoding="utf-8", buffering=1 << 16)
        self.save_f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        print(f"  새 녹화 받는 중 → 예비 저장 {self.save_path}")

    def feed(self, item):
        sess, n, t, th, d, qual = item
        # 파이에서 녹화를 새로 시작했거나(번호 바뀜), 시간이 거꾸로 가면 새 지도
        if sess != self.src_sess or (self.last_t is not None and t < self.last_t - 1.0):
            self._new_session(sess)
            self._open_save()
        if self.save_f:
            self.save_f.writelines(f"{n},{t:.3f},{a:.2f},{b:.1f},{int(c)}\n" for a, b, c in zip(th, d, qual))
            if n % 10 == 0:
                self.save_f.flush()  # 갑자기 꺼져도 거의 다 남게
        self.last_t = t
        t0 = time.perf_counter()
        out = self.slam.step(t, th, d)
        ms = (time.perf_counter() - t0) * 1000
        with self.lock:
            self.calc_ms = 0.8 * self.calc_ms + 0.2 * ms if self.calc_ms else ms
            self.t_now = t
            self.last_rx = time.monotonic()
            if out is not None:
                self.lost_run = self.lost_run + 1 if out[1] < self.slam_args.lost_score else 0

    def run(self, q, stop):
        while not stop.is_set():
            if self.reset_flag.is_set():
                self.reset_flag.clear()
                self._new_session(self.src_sess)
                if self.a.replay:
                    self.src_sess = None
                    self.restart_replay.set()
                    while not q.empty():
                        q.get_nowait()
                else:
                    self._open_save()
            try:
                item = q.get(timeout=0.2)
            except queue.Empty:
                continue
            # 계산이 밀리면 오래된 바퀴는 계산만 건너뜀 (저장은 함)
            while q.qsize() > self.a.max_lag:
                old = q.get_nowait()
                if self.save_f and old[0] == self.src_sess:
                    sess, n, t, th, d, qual = old
                    self.save_f.writelines(f"{n},{t:.3f},{a:.2f},{b:.1f},{int(c)}\n" for a, b, c in zip(th, d, qual))
                with self.lock:
                    self.n_skip += 1
            self.delay = q.qsize()
            self.feed(item)
        self._new_session(None)

    def state(self, sid, m0, p0):
        """화면이 이미 가진 지도 점 m0개, 경로 p0개 이후의 새 것만 보냄 (cm 단위 정수로 작게)"""
        with self.lock:
            slam = self.slam
            if sid != self.sid:
                m0 = p0 = 0
            mp = slam.map_pts
            n_map = 0 if mp is None else len(mp)
            m0 = min(m0, n_map)
            poses = slam.poses[p0:]
            scores = slam.scores[p0:]
            n_tr = len(slam.poses)
            pose = slam.poses[-1] if slam.poses else None
            score = slam.scores[-1] if slam.scores else None
            age = None if self.last_rx is None else time.monotonic() - self.last_rx
            out = {
                "sid": self.sid,
                "map0": m0,
                "map": [] if mp is None else np.round(mp[m0:] * 100).astype(int).tolist(),
                "n_map": n_map,
                "traj0": p0,
                "traj": [[int(round(p[0] * 100)), int(round(p[1] * 100)), int(s < self.slam_args.lost_score)]
                         for p, s in zip(poses, scores)],
                "n_traj": n_tr,
                "pose": None if pose is None else [float(pose[0]), float(pose[1]), float(np.degrees(pose[2]))],
                "score": score,
                "t": self.t_now,
                "n_lost": slam.n_lost,
                "lost_run": self.lost_run,
                "calc_ms": round(self.calc_ms, 1),
                "n_skip": self.n_skip,
                "rx_age": age,
                "source": "replay" if self.a.replay else "live",
                "replay_name": os.path.basename(self.a.replay) if self.a.replay else None,
                "duration": self.ctl.duration if self.a.replay else None,
                "paused": self.ctl.paused,
                "ended": self.ctl.ended,
            }
        return out


# ---------------------------------------------------------------- 웹 서버
def make_handler(live):
    page_path = os.path.join(HERE, "live_view.html")

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass  # 0.5초마다 오는 요청을 화면에 찍지 않음

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path in ("/", "/index.html"):
                with open(page_path, "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            elif u.path == "/state.json":
                qs = parse_qs(u.query)

                def num(k):
                    try:
                        return int(qs.get(k, ["0"])[0])
                    except ValueError:
                        return 0
                body = json.dumps(live.state(num("sid"), num("m"), num("p"))).encode()
                self._send(200, body, "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            u = urlparse(self.path)
            if u.path == "/reset":
                live.reset_flag.set()
                self._send(200, b"ok", "text/plain")
            elif u.path in ("/pause", "/play"):  # 녹화 재생 일시정지 · 계속
                live.ctl.paused = u.path == "/pause"
                self._send(200, b"ok", "text/plain")
            elif u.path == "/seek":  # 녹화 재생 시간 막대: /seek?t=초
                try:
                    live.ctl.seek(float(parse_qs(u.query).get("t", ["0"])[0]))
                except ValueError:
                    self._send(400, b"t must be a number", "text/plain")
                    return
                self._send(200, b"ok", "text/plain")  # 멈춘 상태였으면 그 시각에서 멈춘 채로 보여 줌
            else:
                self._send(404, b"not found", "text/plain")

    return H


def my_addresses():
    """핸드폰이 접속할 이 컴퓨터 주소 후보"""
    addrs = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addrs.add(info[4][0])
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        addrs.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    addrs.discard("127.0.0.1")
    # 윈도우 핫스팟 주소(192.168.137.x)를 맨 앞에
    return sorted(addrs, key=lambda x: (not x.startswith("192.168.137."), x))


# ---------------------------------------------------------------- 실행
def build_parser():
    ap = argparse.ArgumentParser(description="실시간 2D 지도 (파이에서 받거나 녹화를 재생)")
    ap.add_argument("--replay", metavar="CSV", help="라이다 대신 녹화 파일을 재생 (시험·시연용)")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 속도 배수 (2 = 두 배 빠르게)")
    ap.add_argument("--loop", action="store_true", help="재생이 끝나면 처음부터 계속 (부스용)")
    ap.add_argument("--udp-port", type=int, default=5600, help="파이가 보내는 포트 (record_2d.py --live-port와 같게)")
    ap.add_argument("--port", type=int, default=8000, help="웹페이지 포트")
    ap.add_argument("--save-dir", default="data", help="받은 측정값 예비 저장 폴더")
    ap.add_argument("--no-save", action="store_true", help="받은 측정값을 저장하지 않음")
    ap.add_argument("--no-browser", action="store_true", help="노트북 브라우저를 자동으로 열지 않음")
    ap.add_argument("--stdin-stop", action="store_true", help="(GUI용) 입력이 닫히면 깔끔하게 종료")
    ap.add_argument("--max-lag", type=int, default=5, help="계산이 이만큼 바퀴 밀리면 오래된 바퀴는 건너뜀")
    ap.add_argument("--min-range", type=float, default=0.30, help="이보다 가까운 점 무시(m) — 들고 있는 사람 몸")
    ap.add_argument("--blind", type=float, nargs=2, metavar=("FROM", "TO"), help="무시할 라이다 각도 범위(°)")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    sargv = ["live", "--min-range", str(a.min_range)]
    if a.blind:
        sargv += ["--blind", str(a.blind[0]), str(a.blind[1])]
    slam_args = slam2d.build_parser().parse_args(sargv)

    live = Live(a, slam_args)
    q, stop = queue.Queue(), threading.Event()
    if a.replay:
        src = threading.Thread(target=replay_source, daemon=True,
                               args=(a.replay, a.speed, a.loop, q, stop, live.restart_replay, live.ctl))
    else:
        src = threading.Thread(target=udp_source, args=(a.udp_port, q, stop, a.stdin_stop), daemon=True)
    worker = threading.Thread(target=live.run, args=(q, stop), daemon=True)

    try:
        server = ThreadingHTTPServer(("0.0.0.0", a.port), make_handler(live))
    except OSError as e:
        sys.exit(f"웹페이지 포트 {a.port}를 열 수 없음 ({e}) — live2d.py가 이미 켜져 있는지 확인하거나 --port 8001")
    server.daemon_threads = True
    src.start()
    worker.start()

    print("실시간 2D 지도 시작" + (f" — 재생: {a.replay}" if a.replay else f" — 파이 측정값 기다리는 중 (포트 {a.udp_port})"))
    print(f"  노트북: http://localhost:{a.port}")
    for ip in my_addresses():
        print(f"  핸드폰: http://{ip}:{a.port}")
    if not a.replay:
        print("  파이에서: python rpi/record_2d.py --name walkNN --live")
    print("  끝내려면 Ctrl + C")
    if a.stdin_stop:  # GUI가 [멈추기]를 누르면 입력을 닫음 → 저장 파일을 닫고 끝냄
        def wait_stdin():
            try:
                while sys.stdin.read(1024):
                    pass
            except Exception:
                pass
            threading.Thread(target=server.shutdown, daemon=True).start()
        threading.Thread(target=wait_stdin, daemon=True).start()
    if not a.no_browser:
        threading.Timer(1.0, webbrowser.open, args=(f"http://localhost:{a.port}",)).start()
    try:
        server.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        worker.join(timeout=2.0)
        print("종료")


if __name__ == "__main__":
    main()
