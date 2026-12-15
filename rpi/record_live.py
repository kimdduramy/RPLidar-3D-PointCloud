"""실시간 2D 지도. 파이에서는 --lan, 노트북에서 연습할 때는 --open."""
import argparse
import hmac
from itertools import tee
import json
import os
from pathlib import Path
import queue
import secrets
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np  # noqa: E402

from chungmi import load_config  # noqa: E402
from chungmi.demo2d import demo_scan  # noqa: E402
from chungmi.motion import Motion  # noqa: E402
from laptop.slam2d import build_parser, iter_slam, load_walk  # noqa: E402

SOURCES = {"lidar", "demo", "walk17", "walk10"}


def connect(lid, stop):
    from rplidar import RPLidar, RPLidarException

    class SafeLidar(RPLidar):
        def _read_response(self, dsize):
            if stop.is_set():
                raise RPLidarException("측정 정지")
            deadline = time.monotonic() + 2
            while self._serial.inWaiting() < dsize:
                if stop.wait(0.002) or time.monotonic() >= deadline:
                    raise RPLidarException("라이다 응답이 없어요. USB 연결을 확인하세요.")
            return self._serial.read(dsize)

    return SafeLidar(lid["port"], baudrate=lid["baudrate"], timeout=2)


def record(cfg, stop, publish, report, device=connect):
    folder = ROOT / cfg["output"]["dir"]
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / (time.strftime("walk_live_%Y%m%d_%H%M%S_") + secrets.token_hex(3) + ".csv")
    try:
        lidar = device(cfg["lidar"], stop)
    except ModuleNotFoundError:
        raise
    except Exception as exc:
        raise RuntimeError(f"라이다 연결 실패 · {cfg['lidar']['port']}와 USB 선을 확인하세요. {exc}") from exc
    try:
        lidar.start_motor()
        if stop.wait(2):
            return
        with path.open("x", encoding="utf-8") as f:
            f.write("scan,t_s,theta_deg,dist_mm,quality\n")
            report(file=path.name)
            start = time.monotonic()
            n = 0
            try:
                for i, scan in enumerate(lidar.iter_scans(max_buf_meas=3000)):
                    if stop.is_set():
                        break
                    if i == 0:
                        continue
                    t = time.monotonic() - start
                    rows = [(q, a, d) for q, a, d in scan if d > 0 and q > 0]
                    if not rows:
                        continue
                    f.writelines(f"{n},{t:.3f},{a:.2f},{d:.1f},{q}\n" for q, a, d in rows)
                    f.flush()
                    _, angles, distances = np.array(rows, dtype=float).T
                    publish((t, angles, distances))
                    n += 1
            except Exception:
                if not stop.is_set():
                    raise
            if not stop.is_set():
                raise RuntimeError("라이다 스트림이 끝났어요. 연결을 확인하세요.")
    finally:
        # 한 단계가 실패해도 나머지 정리 작업은 계속한다.
        errors = []
        for close in (lidar.stop, lidar.stop_motor, lidar.disconnect):
            try:
                close()
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError("모터 정지를 직접 확인하세요. " + " / ".join(errors))


def replay(source, stop, publish):
    if source == "demo":
        scans = (demo_scan(i/6) for i in range(91))
    else:
        scans = load_walk(ROOT / "recordings" / (source + ".csv"))
    start, first = time.monotonic(), None
    for t, a, d in scans:
        if first is None:
            first = t
        elapsed = float(t - first)
        if stop.wait(max(0, start + elapsed - time.monotonic())):
            return
        publish((elapsed, a, d))


def cm(points):
    return np.rint(points*100).astype(int).tolist()


class Session:
    """입력, 지도 계산, 화면 전달이 서로 기다리지 않게 한다."""
    def __init__(self, cfg, default):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = None
        self.state = dict(source=default, status="idle", port=cfg["lidar"]["port"])

    def report(self, **values):
        with self.lock:
            self.state.update(values)

    def snapshot(self):
        with self.lock:
            return dict(self.state)

    def start(self, source):
        with self.lock:
            if source not in SOURCES or (self.thread and self.thread.is_alive()):
                return False
            self.stop.clear()
            self.state = dict(source=source, status="running", port=self.cfg["lidar"]["port"],
                              count=0, dropped=0)
            self.thread = threading.Thread(target=self._run)
            self.thread.start()
            return True

    def end(self):
        with self.lock:
            if self.state["status"] == "running":
                self.state["status"] = "stopping"
            self.stop.set()

    def _run(self):
        frames = queue.Queue(maxsize=3)
        source = self.snapshot()["source"]
        dropped = 0

        def publish(scan):
            nonlocal dropped
            try:
                frames.put_nowait(scan)
            except queue.Full:
                try:
                    frames.get_nowait()
                    dropped += 1
                except queue.Empty:
                    pass
                frames.put_nowait(scan)
            self.report(dropped=dropped)

        def calculate():
            try:
                self._map(iter(frames.get, None))
            except Exception as exc:
                self.report(map_error=f"지도 계산 중단 · {exc}")

        worker = threading.Thread(target=calculate)
        worker.start()
        error = ""
        try:
            if source == "lidar":
                record(self.cfg, self.stop, publish, self.report)
            else:
                replay(source, self.stop, publish)
        except ModuleNotFoundError as exc:
            error = f"{exc.name} 모듈이 없어요. requirements_rpi.txt를 설치하세요."
        except Exception as exc:
            error = str(exc) or type(exc).__name__
        finally:
            while worker.is_alive():
                try:
                    frames.put(None, timeout=0.2)
                    break
                except queue.Full:
                    pass
            worker.join()
            self.report(status="error" if error else "done", error=error, dots=[], scan=[])

    def _map(self, scans):
        motion = Motion()
        path = []
        args = build_parser().parse_args(["live"])
        frames, times = tee(scans)
        results = iter_slam(frames, args, motion.observe)
        for n, (frame, scan) in enumerate(zip(results, times), 1):
            t = float(scan[0])
            info = dict(count=n, t=round(t, 2), dots=[], scan=[], score=None)
            if frame is None:
                motion.clear()
            else:
                score = frame.score
                info["score"] = int(score*100)
                if score >= args.lost_score:
                    x, y, yaw = frame.pose
                    info.update(pose=[round(float(x), 3), round(float(y), 3),
                                      round(float(np.degrees(yaw)), 1)],
                                scan=cm(frame.points), dots=motion.dots)
                    if not path or np.hypot(x-path[-1][0], y-path[-1][1]) > 0.06:
                        path.append([x, y])
                        info["path"] = cm(np.array(path))
                if frame.updated:
                    info["walls"] = cm(frame.walls)
            self.report(**info)


def handler(session, key):
    page = Path(__file__).with_name("live.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def respond(self, data, status=200, mime="application/json"):
            self.send_response(status)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def authorized(self):
            if hmac.compare_digest(self.headers.get("X-Live-Key", "").encode(), key.encode()):
                return True
            self.respond(b'{}', 403)
            return False

        def do_GET(self):
            if self.path == "/":
                self.respond(page, mime="text/html")
            elif self.path != "/state":
                self.respond(b'{}', 404)
            elif self.authorized():
                data = json.dumps(session.snapshot(), separators=(",", ":"), allow_nan=False)
                self.respond(data.encode())

        def do_POST(self):
            if not self.authorized():
                return
            if self.path == "/stop":
                session.end()
            elif self.path.startswith("/start/"):
                if not session.start(self.path[7:]):
                    self.respond(b'{}', 409)
                    return
            else:
                self.respond(b'{}', 404)
                return
            self.respond(b'{}')
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lan", action="store_true", help="같은 핫스팟에서 열기")
    ap.add_argument("--open", action="store_true", help="브라우저 열기")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--config", default=None)
    a = ap.parse_args()
    session = Session(load_config(a.config), "lidar" if a.lan else "demo")
    key = secrets.token_urlsafe(16)
    address = "0.0.0.0" if a.lan else "127.0.0.1"
    with ThreadingHTTPServer((address, a.port), handler(session, key)) as http:
        url = f"http://127.0.0.1:{http.server_port}/#{key}"
        print("이 기기에서 열기", url)
        if a.lan:
            print("신뢰하는 핫스팟에서만 사용하세요. 아래 주소는 제어 권한이 있어요.")
            for ip in subprocess.check_output(["hostname", "-I"], text=True).split():
                if "." in ip:
                    print("폰 · 노트북에서 열기", url.replace("127.0.0.1", ip))
        print("서버 종료는 Ctrl+C", flush=True)
        if a.open:
            webbrowser.open(url)
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            session.end()
            if session.thread:
                session.thread.join()


if __name__ == "__main__":
    main()
