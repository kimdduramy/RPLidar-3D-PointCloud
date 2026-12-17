"""
파이 조종 프로그램 — 노트북 GUI의 버튼으로 녹화 시작·끝, 녹화 파일 가져오기, 코드 업데이트 (라즈베리파이)

처음 한 번 설치하면 파이가 켜질 때마다 저절로 실행됨 (rpi/install_agent.sh)
  bash rpi/install_agent.sh

직접 실행해서 시험할 때:
  python rpi/pi_agent.py

노트북 GUI(실시간 지도 탭)가 http://파이주소:8100 으로 명령을 보냄
  GET  /status              녹화 중인지, 최근 출력, 녹화 파일 목록
  POST /start?name=...      녹화 시작 (record_2d.py --live 보낸컴퓨터주소)
                            이름은 장소_추가센서_기울기조건_날짜시간_회차 (예: 교실1_폰IMU_수평_20261217_143022_01)
  POST /stop                녹화 끝 (Ctrl + C와 같음)
  GET  /file/이름.csv       녹화 파일 내려받기 (data/ 안의 csv만)
  POST /update              git pull (인터넷 필요) → 끝나면 이 프로그램을 다시 시작

녹화는 record_2d.py가 그대로 함 (파일 형식, 저장 위치 같음). 이 프로그램은 켜고 끄기만 함.
"""
import collections
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data")
PORT = 8100
NAME_OK = re.compile(r"^[\w\-]{1,80}$", re.UNICODE)  # 한글·영어·숫자·_·- 만 (새 파일 이름도 받음)


class Recorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.name = None
        self.t0 = None
        self.lines = collections.deque(maxlen=60)
        self.n_line = 0           # 지금까지 나온 줄 수 (GUI가 새 줄만 가져가게)
        self.last_saved = None
        self.updating = False

    def _add(self, line):
        with self.lock:
            self.lines.append(line)
            self.n_line += 1

    def start(self, name, live_host):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return False, "이미 녹화 중이에요"
            if self.updating:
                return False, "코드 업데이트 중이에요"
        cmd = [sys.executable, "-u", os.path.join("rpi", "record_2d.py"), "--name", name, "--live", live_host]
        self._add("> " + " ".join(["python"] + cmd[2:]))
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, text=True, errors="replace",
                                env=dict(os.environ, PYTHONUNBUFFERED="1"))
        with self.lock:
            self.proc, self.name, self.t0 = proc, name, time.time()
        threading.Thread(target=self._read, args=(proc,), daemon=True).start()
        return True, "녹화 시작"

    def _read(self, proc):
        for line in proc.stdout:
            line = line.rstrip("\n")
            self._add(line)
            m = re.search(r"저장: (\S+\.csv)", line)
            if m:
                with self.lock:
                    self.last_saved = os.path.basename(m.group(1))
        code = proc.wait()
        self._add(f"[녹화 프로그램 끝남 (종료 코드 {code})]")

    def stop(self):
        with self.lock:
            proc = self.proc
        if proc is None or proc.poll() is not None:
            return False, "녹화 중이 아니에요"
        proc.send_signal(signal.SIGINT)  # Ctrl + C와 같음 → 파일을 닫고 라이다를 멈춤
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
        time.sleep(0.3)  # 마지막 출력 줄(저장: ...)을 읽을 시간
        return True, "녹화 끝"

    def update(self):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return False, "녹화 중에는 업데이트할 수 없어요"
            self.updating = True
        try:
            out = subprocess.run(["git", "pull"], cwd=ROOT, capture_output=True, text=True, timeout=120)
            for line in (out.stdout + out.stderr).splitlines():
                self._add(line)
            ok = out.returncode == 0
        except Exception as e:
            self._add(f"업데이트 실패: {e}")
            ok = False
        finally:
            with self.lock:
                self.updating = False
        if ok:
            # 새 코드로 다시 시작 (설치한 서비스는 꺼지면 저절로 다시 켜짐)
            threading.Timer(1.0, lambda: os._exit(0)).start()
        return ok, "업데이트 완료 — 조종 프로그램을 다시 시작해요" if ok else "업데이트 실패 — 인터넷 연결 확인"

    def status(self, since):
        with self.lock:
            rec = self.proc is not None and self.proc.poll() is None
            n = self.n_line
            k = max(0, min(len(self.lines), n - since))
            new = list(self.lines)[len(self.lines) - k:] if k else []
            return {
                "recording": rec,
                "name": self.name,
                "elapsed": time.time() - self.t0 if rec and self.t0 else None,
                "n_line": n,
                "lines": new,
                "last_saved": self.last_saved,
                "updating": self.updating,
            }


def list_files():
    out = []
    if os.path.isdir(DATA):
        for f in os.listdir(DATA):
            p = os.path.join(DATA, f)
            if f.lower().endswith(".csv") and os.path.isfile(p):
                st = os.stat(p)
                out.append({"name": f, "size": st.st_size, "mtime": st.st_mtime})
    return sorted(out, key=lambda x: -x["mtime"])


def make_handler(rec):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/status":
                since = int((parse_qs(u.query).get("since") or ["0"])[0] or 0)
                st = rec.status(since)
                st["files"] = list_files()[:30]
                self._json(st)
            elif u.path.startswith("/file/"):
                name = os.path.basename(unquote(u.path[len("/file/"):]))
                p = os.path.join(DATA, name)
                if not name.lower().endswith(".csv") or not os.path.isfile(p):
                    self._json({"ok": False, "msg": "파일이 없어요"}, 404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/csv")
                self.send_header("Content-Length", str(os.path.getsize(p)))
                self.end_headers()
                with open(p, "rb") as f:
                    while True:
                        chunk = f.read(1 << 16)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
            elif u.path == "/":
                self._json({"ok": True, "msg": "청미프 파이 조종 프로그램"})
            else:
                self._json({"ok": False, "msg": "없는 주소"}, 404)

        def do_POST(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path == "/start":
                name = (q.get("name") or [""])[0] or time.strftime("walk_%H%M%S")
                if not NAME_OK.match(name):
                    self._json({"ok": False, "msg": "녹화 이름은 한글·영어·숫자·_·-만 써 주세요 (예: 교실1_폰IMU_수평_20261217_143022_01)"})
                    return
                ok, msg = rec.start(name, self.client_address[0])  # 실시간 지도는 명령을 보낸 노트북으로
                self._json({"ok": ok, "msg": msg})
            elif u.path == "/stop":
                ok, msg = rec.stop()
                self._json({"ok": ok, "msg": msg, "last_saved": rec.last_saved})
            elif u.path == "/update":
                ok, msg = rec.update()
                self._json({"ok": ok, "msg": msg})
            else:
                self._json({"ok": False, "msg": "없는 주소"}, 404)

    return H


def main():
    rec = Recorder()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(rec))
    server.daemon_threads = True
    print(f"파이 조종 프로그램 켜짐 — 포트 {PORT} (노트북 GUI 실시간 지도 탭에서 사용)", flush=True)

    def bye(*_):
        rec.stop()
        os._exit(0)
    signal.signal(signal.SIGTERM, bye)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        bye()


if __name__ == "__main__":
    main()
