"""
실시간 2D·3D 지도 — 걸으면서 노트북 화면·핸드폰으로 지도가 그려지는 걸 봄 (노트북)

  [파이]   python rpi/record_2d.py --name walk20 --live
  [노트북] python laptop/live2d.py
  → 노트북 브라우저가 자동으로 열림. 핸드폰은 같은 핫스팟에 연결하고 화면에 나온 주소로 접속
    (예: http://192.168.137.1:8000)

  녹화로 시험·시연 (라이다 없이):
  python laptop/live2d.py --replay recordings/walk17.csv            # 실제 속도로 다시 재생
  python laptop/live2d.py --replay recordings/walk17.csv --loop     # 끝나면 처음부터 계속 (부스용)
  실시간 3D (라이다를 기울여 들기): python laptop/live2d.py --3d --ceiling 3.0   (처음 2초 가만히)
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
import csv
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
        q.put((sess, n, t, v[:, 0], v[:, 1], v[:, 2], received))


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
class Live3D:
    """실시간 3D: 기울여 든 라이다로 한 바퀴씩 위치를 찾고 3D 점을 쌓는다 (single3d.py와 같은 계산).

    LiveSLAM과 같은 모양(map_pts, poses, scores, n_lost, step)이라 Live 클래스가 그대로 쓴다.
    map_pts는 [x, y, z] (m). 폰이 연결되면 각 점의 시각에 맞춰 기울기를 바꾼다.
    """

    WARMUP = 15  # 기울기를 재는 바퀴 수 (약 2초)

    def __init__(self, a):
        self.a = a
        self.poses, self.scores = [], []
        self.n_lost = 0
        self.buf = []
        self.tracker = None
        self.motion = None
        if getattr(a, "live_imu", None):
            from live_imu import LiveMotion
            self.motion = LiveMotion(a.live_imu)
        self.failed = False
        self.tilt = self.roll = None
        self.height = None      # 라이다 높이(m)
        self.error = None       # 기울기를 못 정했을 때 안내
        self._pts = np.zeros((4096, 3))
        self._n = 0
        self._keys = set()

    @property
    def map_pts(self):
        return self._pts[:self._n] if self._n else None

    def _blind(self, th, d):
        if not self.a.blind:
            return th, d
        lo, hi = (v % 360 for v in self.a.blind)
        t = th % 360
        cut = (t >= lo) & (t <= hi) if lo <= hi else (t >= lo) | (t <= hi)
        if self.motion is not None:
            # 가려진 점의 자리를 남겨 다른 빔의 시각이 밀리지 않게 한다.
            return th, np.where(cut, 0.0, d)
        return th[~cut], d[~cut]

    def _setup(self):
        """처음 바퀴들에서 숙인 쪽 바닥까지 거리를 재서 기울기·높이를 정한다 (tilt3d.py와 같은 방법)."""
        import types
        import single3d
        import tilt3d
        a = self.a
        r_down = tilt3d.floor_distance(self.buf, a.down, a.min_range)
        height = a.height
        if not np.isfinite(r_down) or r_down <= 0.2:
            if len(self.buf) < 4 * self.WARMUP:
                return False  # 조금 더 모아 봄
            self.error = "숙인 쪽에서 바닥이 안 보여요 — 더 숙이거나 --down 방향을 확인하세요"
            self.buf = self.buf[-self.WARMUP:]
            return False
        if a.tilt != "auto":
            tilt = float(a.tilt)
            if not height:
                height = r_down * np.sin(np.radians(tilt))
        elif a.ceiling:
            r_up = tilt3d.floor_distance(self.buf, a.down + 180, a.min_range)
            if not np.isfinite(r_up):
                r_up = tilt3d.median_range(self.buf, a.down + 180, a.min_range)
            sphi = np.clip(a.ceiling / (r_down + r_up), 0.05, 1.0) if np.isfinite(r_up) else np.nan
            if not np.isfinite(sphi):
                self.error = "천장이 안 보여요 — 높이(--height)를 넣어 주세요"
                return False
            tilt = float(np.degrees(np.arcsin(sphi)))
            height = r_down * sphi
        else:
            height = height or 1.5
            tilt = float(np.degrees(np.arcsin(np.clip(height / r_down, 0.05, 1.0))))
        if not 5 <= tilt <= 85:
            self.error = f"기울기가 {tilt:.0f}°로 나와 이상해요 — 높이나 --down 방향을 확인하세요"
            self.buf = self.buf[-self.WARMUP:]
            return False
        self.tilt, self.height, self.error = tilt, round(float(height), 2), None
        args = types.SimpleNamespace(down=a.down, height=self.height, voxel=a.voxel, min_range=a.min_range,
                                     max_range=8.0, ceiling=a.ceiling)
        self.tracker = single3d.Track3D(args, None, np.radians(tilt), live=True)
        print(f"  3D: 기울기 {tilt:.0f}°, 라이다 높이 {self.height} m (숙인 쪽 바닥까지 {r_down:.2f} m)")
        return True

    def _add(self, cloud):
        k = np.floor(cloud / self.a.voxel).astype(np.int64)
        code = (k[:, 0] + 50000) * 10**10 + (k[:, 1] + 50000) * 10**5 + (k[:, 2] + 50000)
        new = []
        for j, c in enumerate(code.tolist()):
            if c not in self._keys:
                self._keys.add(c)
                new.append(j)
        if not new:
            return
        p = cloud[new]
        while self._n + len(p) > len(self._pts):
            grown = np.zeros((2 * len(self._pts), 3))
            grown[:self._n] = self._pts[:self._n]
            self._pts = grown
        self._pts[self._n:self._n + len(p)] = p
        self._n += len(p)

    def _one(self, scan):
        row, cloud = self.tracker.step(scan)
        pose = np.array([row[2], row[3], np.radians(row[4])])
        score = float(row[5])
        self.poses.append(pose)
        self.scores.append(score)
        if score <= 0:
            self.n_lost += 1
        if cloud is not None and len(cloud):
            self._add(cloud)
        return pose, score

    def drain(self, received=None):
        """폰보다 먼저 도착한 라이다 바퀴는 센서가 따라올 때까지 잠시 보관한다."""
        if self.motion is None or self.failed or not self.buf:
            return
        latest = self.buf[-1][0]
        lag = latest - self.buf[0][0]
        m = self.motion
        try:
            if lag > (2 if self.tracker else m.timeout + 2) or len(self.buf) > 240:
                raise ValueError("센서 지연 · 센서 수신 후 새 녹화를 시작하세요")
            m.update(latest, received)
            if not len(m.t):
                self.error = m.waiting if lag > 2 else None
                return
            if self.tracker is None:
                import single3d
                import types
                self.height = self.a.height if self.a.height is not None else 1.5
                args = types.SimpleNamespace(down=self.a.down, height=self.height, voxel=self.a.voxel,
                                             min_range=self.a.min_range, max_range=8.0, ceiling=self.a.ceiling)
                self.tracker = single3d.Track3D(args, m, None, live=True)
            out = None
            while self.buf and self.buf[0][0] <= m.t[-1]:
                scan = self.buf.pop(0)
                if scan[0] < m.t[0]:
                    raise ValueError("폰 기록과 라이다 시간이 겹치지 않아요")
                out = self._one(scan)
                self.tilt, self.roll = map(float, np.degrees(m.attitude(scan[0])))
            self.error = "폰 센서 기다리는 중 · 점 추가 보류" if latest - m.t[-1] > 0.6 else None
            return out
        except (OSError, ValueError, TypeError, KeyError, csv.Error) as exc:
            self.failed = True
            self.buf.clear()
            msg = "폰 센서 파일을 읽지 못했어요. 센서 저장을 다시 시작하세요" if isinstance(exc, OSError) else str(exc)
            self.error = f"3D 중지 · {msg}"
            print(self.error)

    def step(self, t, th, d, i=None, received=None):
        th, d = self._blind(np.asarray(th, float), np.asarray(d, float))
        scan = (float(t), th, d)
        if self.motion is not None:
            if not self.failed:
                self.buf.append(scan)
                return self.drain(received)
            return None
        if self.tracker is None:
            self.buf.append(scan)
            if len(self.buf) < self.WARMUP or not self._setup():
                return None
            out = None
            for s in self.buf:
                out = self._one(s)
            self.buf = []
            return out
        return self._one(scan)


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
            self.slam = Live3D(self.a) if self.a.mode3d else slam2d.LiveSLAM(self.slam_args)
            self.src_sess = src_sess
            self.cue = None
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
        stem = time.strftime("live_%H%M%S")
        # 같은 시각의 예비 녹화를 다시 저장해도 이전 파일이 사라지지 않게 한다.
        n = 0
        while True:
            suffix = f"_{n}" if n else ""
            self.save_path = os.path.join(self.a.save_dir, stem + suffix + ".csv")
            try:
                self.save_f = open(self.save_path, "x", encoding="utf-8", buffering=1 << 16)
                break
            except FileExistsError:
                n += 1
        self.save_f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        print(f"  새 녹화 받는 중 → 예비 저장 {self.save_path}")

    def feed(self, item):
        sess, n, t, th, d, qual = item[:6]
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
        if self.a.mode3d and len(item) > 6:
            out = self.slam.step(t, th, d, received=item[6])
        else:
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
                if self.a.mode3d:
                    self.slam.drain()
                continue
            # 계산이 밀리면 오래된 바퀴는 계산만 건너뜀 (저장은 함)
            while q.qsize() > self.a.max_lag:
                old = q.get_nowait()
                if self.save_f and old[0] == self.src_sess:
                    sess, n, t, th, d, qual = old[:6]
                    self.save_f.writelines(f"{n},{t:.3f},{a:.2f},{b:.1f},{int(c)}\n" for a, b, c in zip(th, d, qual))
                with self.lock:
                    self.n_skip += 1
            self.delay = q.qsize()
            self.feed(item)
        self._new_session(None)

    def set_cue(self, session, status, message):
        """GUI에서 이번 녹화에 보낸 신호만 핸드폰에 전달한다."""
        with self.lock:
            if self.a.replay or self.src_sess is None or str(self.src_sess) != session:
                return
            self.cue = (time.monotonic(), status, message) if status else None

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
                "sid": self.sid, "session": self.src_sess,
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
                "mode": "3d" if self.a.mode3d else "2d",
            }
            if self.cue and time.monotonic() - self.cue[0] < 2 and age is not None and age <= 1:
                out["cue"] = {"state": self.cue[1], "text": self.cue[2]}
            if self.a.mode3d:
                out.update(tilt=slam.tilt, roll=slam.roll, imu3d=slam.motion is not None,
                           height=slam.height, ceiling=self.a.ceiling,
                           warmup=len(slam.buf), warmup_need=Live3D.WARMUP, error3d=slam.error)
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
    ap.add_argument("--live-imu", help="실시간 3D에 쓸 저장 중인 LiDAR IMU CSV")
    ap.add_argument("--3d", dest="mode3d", action="store_true",
                    help="실시간 3D: 라이다를 기울여 들고 걸으면 3D 점이 쌓임")
    ap.add_argument("--height", type=float, help="(3D) 바닥에서 라이다까지 높이(m). 없고 --ceiling도 없으면 1.5")
    ap.add_argument("--ceiling", type=float, help="(3D) 천장 높이(m). 폰이 없을 때 기울기·라이다 높이를 같이 계산")
    ap.add_argument("--tilt", default="auto", help="(3D) 숙인 각도(°, 수평 기준). auto = 처음 2초로 계산")
    ap.add_argument("--down", type=float, default=0.0, help="(3D) 아래로 숙인 쪽의 라이다 각도(°). 3D가 거꾸로면 180")
    ap.add_argument("--voxel", type=float, default=0.05, help="(3D) 3D 점 간격(m)")
    ap.add_argument("--blind", type=float, nargs=2, metavar=("FROM", "TO"), help="무시할 라이다 각도 범위(°)")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    if a.live_imu and (not a.mode3d or a.replay or a.tilt != "auto"):
        sys.exit("--live-imu는 실시간 --3d에서만 사용하세요. 재생이나 고정 각도와 함께 쓸 수 없어요.")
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

    if a.mode3d:
        print("실시간 3D 모드 — 라이다를 기울여 들고, 폰 보정 중에는 출발 안내를 기다려 주세요")
    print(f"실시간 {'3D' if a.mode3d else '2D'} 지도 시작" + (f" — 재생: {a.replay}" if a.replay else f" — 파이 측정값 기다리는 중 (포트 {a.udp_port})"))
    print(f"  노트북: http://localhost:{a.port}")
    for ip in my_addresses():
        print(f"  핸드폰: http://{ip}:{a.port}")
    if not a.replay:
        print("  파이에서: python rpi/record_2d.py --name walkNN --live")
    print("  끝내려면 Ctrl + C")
    if a.stdin_stop:  # GUI가 [멈추기]를 누르면 입력을 닫음 → 저장 파일을 닫고 끝냄
        def wait_stdin():
            try:
                for line in sys.stdin:
                    # 같은 창에서 다시 녹화해도 다음 세션부터 새 센서 파일을 쓴다.
                    if line.startswith("CUE "):
                        live.set_cue(*json.loads(line[4:]))
                    elif a.mode3d and not a.replay and line.startswith("IMU "):
                        path = json.loads(line[4:])
                        if isinstance(path, str) or path is None:
                            a.live_imu = path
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
