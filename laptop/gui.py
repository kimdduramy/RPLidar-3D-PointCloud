"""
청미프 라이다 도구 — 실시간 지도 → 2D 지도 만들기 → 3D 만들기 → 결과 보기 → 코드 업데이트를 한 창에서 (노트북)

  python laptop/gui.py        (또는 저장소 폴더의 run_gui.bat 더블클릭)

하는 일
  - 스마트폰 센서 탭에서 phyphox 측정값을 별도 CSV로 기록한다.
  - 지도 계산은 하지 않는다. laptop/slam2d.py, laptop/tilt3d.py, laptop/live2d.py를 "실행만" 한다.
  - 실행할 때 로그 첫 줄에 실제 명령어를 찍는다 → GUI 없이도 같은 결과를 낼 수 있음 (보고서에 그대로 옮기기)
  - 옵션 칸은 각 스크립트의 build_parser()를 읽어 자동으로 만든다 (laptop/gui_options.py)
  - 녹화 파일(walk*.csv), data/, recordings/, config.yaml은 지우거나 덮어쓰지 않는다

설계서: docs/GUI_DESIGN.md
"""
import io
import json
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import traceback
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
import zipfile
from fnmatch import fnmatch
from pathlib import Path

import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import tkinter.font as tkfont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import phyphox
import gui_options  # noqa: E402

SETTINGS_PATH = os.path.join(ROOT, "gui_settings.json")
ZIP_URL = "https://github.com/kimdduramy/rplidar-3d-pointcloud/archive/refs/heads/main.zip"
SEARCH_DIRS = ["data", "recordings"]  # 녹화·결과 파일을 찾는 폴더

SCRIPTS = {"2d": "laptop/slam2d.py", "3d": "laptop/tilt3d.py"}
LIVE_SCRIPT = "laptop/live2d.py"  # 실시간 지도 (켜 두는 프로그램이라 다른 실행과 따로 관리)
PI_HOST, PI_USER, PI_PORT = "192.168.137.210", "bsraspberryy", 8100  # 파이 조종 프로그램 (rpi/pi_agent.py)
PI_REPO = "rplidar-3d-pointcloud"  # 파이에서 저장소 폴더 이름 (홈 폴더 안)

# 위에 보일 옵션 (나머지는 "고급 옵션" 안). 팀이 써 보며 여기만 고치면 됨
MAIN_OPTIONS = {
    "2d": {"start": "시작 시각 (초)", "end": "끝 시각 (초)", "blind": "몸에 가린 각도 (°)"},
    # 3D 탭은 위쪽 칸을 따로 만든다 (높이 정하는 방법 라디오 때문에)
    "3d": {"poses": "", "height": "", "tilt": "", "ceiling": "", "down": "", "align": ""},
}
MAIN_HINTS = {
    "start": "녹화 초반을 뺄 때. 비워도 돼요",
    "end": "비워도 돼요",
    "blind": "가슴 앞에 들었을 때 예: 150, 210. 비워도 돼요",
}
# 화면에 칸을 만들지 않는 옵션 (GUI가 알아서 정함)
HIDDEN = {"2d": {"file", "no_show", "imu", "imu_start", "compare"}, "3d": {"file", "show", "imu", "imu_start", "compare"}}

SINGLE_OPTIONS = {"min_range", "max_range", "voxel"}
ALIGN_TEXT = {"stretch": "stretch — 다른 녹화에서 경로를 빌려옴", "time": "time — 같은 순간 기록"}

RESULT_KINDS = [("_compare.html", "보정 전후 비교"), ("_map.png", "2D 지도 그림"), ("_3d.html", "3D 뷰어"), ("_3d.png", "3D 그림"), ("_traj.csv", "경로")]

# 업데이트(ZIP)할 때 복사하는 것. config.yaml, data/, recordings/, gui_settings.json은 복사 안 함
UPDATE_DIRS = ("laptop", "rpi", "chungmi", "docs")
UPDATE_FILES = ("README.md", "CLAUDE.md", "AGENTS.md", "run_gui.bat", "run_live.bat")

WARN_BG = "#fff3b0"
ERR_FG = "#c00000"
NO_INTERNET = 99  # 업데이트 작업이 돌려주는 "인터넷 안 됨" 코드


# ---------------------------------------------------------------- 파일·경로 도우미
def rel(path):
    """저장소 안이면 'recordings/walk10.csv'처럼 짧게, 밖이면 전체 경로"""
    if not path:
        return ""
    try:
        r = os.path.relpath(os.path.abspath(path), ROOT)
    except ValueError:  # 윈도우에서 다른 드라이브
        return os.path.abspath(path)
    if r.startswith(".."):
        return os.path.abspath(path)
    return r.replace(os.sep, "/")


def absp(path):
    return path if os.path.isabs(path) else os.path.join(ROOT, path)


def is_recording(name):
    """walk*.csv 녹화 파일인지 (walk03_193012.csv 포함, _map/_traj 결과는 제외)"""
    n = name.lower()
    return n.startswith("walk") and n.endswith(".csv") and not re.search(r"_(map|traj|3d)\.csv$", n)


def find_files(test, extra_dir=None):
    found = set()
    dirs = [os.path.join(ROOT, d) for d in SEARCH_DIRS]
    if extra_dir and os.path.isdir(extra_dir):
        dirs.append(extra_dir)
    for d in dirs:
        for dirpath, _, files in os.walk(d):
            for f in files:
                if test(f):
                    found.add(rel(os.path.join(dirpath, f)))
    return sorted(found)


def quote(arg):
    return f'"{arg}"' if (not arg or any(c in arg for c in ' \t"&')) else arg


def show_cmd(cmd):
    """로그에 찍을 명령어. 파이썬 실행 파일 경로 대신 python이라고 쓴다."""
    parts = ["python" if (i == 0 and c == sys.executable) else c for i, c in enumerate(cmd)]
    return "> " + " ".join(quote(p) for p in parts)


def open_path(path):
    """파일·폴더를 윈도우 탐색기(또는 기본 프로그램)로 열기"""
    if sys.platform == "win32":
        os.startfile(path)
    elif sys.platform == "darwin":
        subprocess.Popen(["open", path])
    else:
        subprocess.Popen(["xdg-open", path])


def reveal_file(path):
    """탐색기에서 파일을 선택한 상태로 열기"""
    if sys.platform == "win32":
        subprocess.Popen(["explorer", "/select,", os.path.normpath(path)])
    elif sys.platform == "darwin":
        subprocess.Popen(["open", "-R", path])
    else:
        open_path(os.path.dirname(path))


def open_in_browser(path):
    webbrowser.open(Path(path).resolve().as_uri())


def load_settings():
    try:
        with open(SETTINGS_PATH, encoding="utf-8") as f:
            s = json.load(f)
        return s if isinstance(s, dict) else {}
    except Exception:  # 없거나 깨졌으면 기본값으로 시작 (오류 안 띄움)
        return {}


# ---------------------------------------------------------------- 업데이트
def update_allowed(relpath):
    parts = relpath.split("/")
    if any(p in ("", ".", "..") for p in parts) or ":" in parts[0]:
        return False
    if fnmatch(parts[-1].lower(), "walk*.csv"):  # 녹화 파일은 어디에 있든 안 건드림
        return False
    if len(parts) > 1:
        return parts[0] in UPDATE_DIRS
    return relpath in UPDATE_FILES or fnmatch(relpath, "requirements_*.txt")


def zip_update(emit, url=ZIP_URL):
    """git이 없을 때: ZIP을 받아 허용된 코드 파일만 덮어쓴다. 아무 파일도 지우지 않는다."""
    emit("깃허브에서 최신 코드(ZIP)를 내려받는 중...")
    try:
        with urllib.request.urlopen(url, timeout=60) as r:
            data = r.read()
        zf = zipfile.ZipFile(io.BytesIO(data))
    except (urllib.error.URLError, OSError, zipfile.BadZipFile) as e:
        emit(f"내려받기 실패: {e}")
        return NO_INTERNET
    plan = []
    for info in zf.infolist():
        if info.is_dir():
            continue
        top_rest = info.filename.split("/", 1)  # 맨 위 폴더(rplidar-3d-pointcloud-main/) 빼기
        if len(top_rest) == 2 and update_allowed(top_rest[1]):
            plan.append((top_rest[1], info))
    if not plan:
        emit("ZIP 안에 코드 파일이 없어요 — 아무것도 바꾸지 않았어요")
        return 1
    # 먼저 모두 읽어 둔다 (도중에 실패하면 아무 파일도 안 바뀌게)
    contents = [(r, zf.read(info)) for r, info in plan]
    n_new = n_changed = 0
    for r, new in contents:
        dst = os.path.join(ROOT, *r.split("/"))
        old = None
        if os.path.exists(dst):
            with open(dst, "rb") as f:
                old = f.read()
        if old == new:
            continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, "wb") as f:
            f.write(new)
        if old is None:
            n_new += 1
            emit(f"  새 파일: {r}")
        else:
            n_changed += 1
            emit(f"  바뀜: {r}")
    emit(f"업데이트 끝: 바뀐 파일 {n_changed}개, 새 파일 {n_new}개 "
         "(data/, recordings/, config.yaml은 건드리지 않았어요)")
    return 0


# ---------------------------------------------------------------- 화면 부품
class ScrollFrame(ttk.Frame):
    """세로 스크롤이 되는 칸. 내용은 self.inner에 넣는다."""

    def __init__(self, master):
        super().__init__(master)
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=8)
        win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(win, width=e.width))
        self.bind_all("<MouseWheel>", self._wheel, add="+")
        self.bind_all("<Button-4>", self._wheel, add="+")
        self.bind_all("<Button-5>", self._wheel, add="+")

    def _wheel(self, e):
        w = self.winfo_containing(e.x_root, e.y_root)
        while w is not None and w is not self:
            if isinstance(w, (tk.Text, ttk.Treeview, ttk.Combobox)):
                return
            w = w.master
        if w is None or not self.winfo_ismapped():
            return
        step = -1 if (getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0) else 1
        self.canvas.yview_scroll(step, "units")


class OptionForm(ttk.Frame):
    """옵션 목록(gui_options.option_list)으로 입력칸을 자동으로 만든다."""

    def __init__(self, master, options, labels=None, hints=None, wrap=360):
        super().__init__(master)
        self.options = options
        self.labels = labels or {}
        self.vars = {}
        self.columnconfigure(2, weight=1)
        for row, o in enumerate(options):
            label = self.labels.get(o["dest"]) or o["flag"]
            hint = (hints or {}).get(o["dest"], o["help"])
            if o["kind"] in ("flag", "flag_off"):
                v = tk.BooleanVar(value=False)
                ttk.Checkbutton(self, text=o["flag"], variable=v).grid(row=row, column=0, columnspan=2,
                                                                       sticky="w", pady=2)
            else:
                ttk.Label(self, text=label).grid(row=row, column=0, sticky="w", padx=(0, 6), pady=2)
                if o["kind"] == "choice":
                    v = tk.StringVar(value=str(o["default"]))
                    ttk.Combobox(self, textvariable=v, values=o["choices"], state="readonly",
                                 width=10).grid(row=row, column=1, sticky="w")
                elif o["kind"] == "pair":
                    v = (tk.StringVar(), tk.StringVar())
                    box = ttk.Frame(self)
                    ttk.Entry(box, textvariable=v[0], width=6).pack(side="left")
                    ttk.Label(box, text=" ~ ").pack(side="left")
                    ttk.Entry(box, textvariable=v[1], width=6).pack(side="left")
                    box.grid(row=row, column=1, sticky="w")
                else:
                    v = tk.StringVar(value="" if o["default"] is None else str(o["default"]))
                    ttk.Entry(self, textvariable=v, width=12).grid(row=row, column=1, sticky="w")
            ttk.Label(self, text=hint, foreground="#555", wraplength=wrap).grid(
                row=row, column=2, sticky="w", padx=(8, 0))
            self.vars[o["dest"]] = v

    def _label(self, o):
        return self.labels.get(o["dest"]) or o["flag"]

    def _num(self, o, text):
        if o["type"] in ("float", "int"):
            try:
                return float(text)
            except ValueError:
                raise ValueError(f"'{self._label(o)}' 칸에는 숫자를 넣어 주세요 (지금: {text})")
        return text

    def args(self, allowed=None):
        """기본값과 다른 칸만 명령어 옵션으로. 잘못 넣은 칸이 있으면 ValueError(안내 글)"""
        out = []
        for o in self.options:
            if allowed is not None and o["dest"] not in allowed:
                continue
            v = self.vars[o["dest"]]
            k = o["kind"]
            if k in ("flag", "flag_off"):
                if v.get():
                    out.append(o["flag"])
            elif k == "pair":
                a, b = v[0].get().strip(), v[1].get().strip()
                if not a and not b:
                    continue
                if not a or not b:
                    raise ValueError(f"'{self._label(o)}' 칸은 숫자 두 개를 모두 넣어 주세요")
                self._num(o, a), self._num(o, b)
                out += [o["flag"], a, b]
            else:
                text = v.get().strip()
                if not text:
                    continue
                val = self._num(o, text)
                default = o["default"]
                if default is not None:
                    try:
                        same = float(val) == float(default) if o["type"] in ("float", "int") else val == str(default)
                    except (TypeError, ValueError):
                        same = False
                    if same:
                        continue
                out += [o["flag"], text]
        return out

    def values(self):
        return {d: ([x.get() for x in v] if isinstance(v, tuple) else v.get()) for d, v in self.vars.items()}

    def set_values(self, vals):
        for d, val in (vals or {}).items():
            v = self.vars.get(d)
            try:
                if isinstance(v, tuple):
                    v[0].set(val[0])
                    v[1].set(val[1])
                elif v is not None:
                    v.set(val)
            except Exception:
                pass


class Collapsible(ttk.Frame):
    """눌러서 펼치고 접는 칸 (고급 옵션)"""

    def __init__(self, master, title):
        super().__init__(master)
        self.title = title
        self.open = tk.BooleanVar(value=False)
        self.btn = ttk.Button(self, text="▶ " + title, command=self.toggle, style="Link.TButton")
        self.btn.pack(anchor="w")
        self.body = ttk.Frame(self, padding=(16, 4, 0, 4))

    def toggle(self, value=None):
        self.open.set(not self.open.get() if value is None else bool(value))
        if self.open.get():
            self.body.pack(fill="x")
            self.btn.configure(text="▼ " + self.title)
        else:
            self.body.pack_forget()
            self.btn.configure(text="▶ " + self.title)


class Preview(ttk.Frame):
    """오른쪽 미리보기: 큰 글씨 요약 + 안내 한 줄 + 결과 그림"""

    def __init__(self, master, big_font):
        super().__init__(master, padding=6)
        self.summary = ttk.Label(self, text="", font=big_font, wraplength=420, justify="left")
        self.summary.pack(anchor="w", fill="x")
        self.hint = ttk.Label(self, text="", foreground="#555", wraplength=420, justify="left")
        self.hint.pack(anchor="w", fill="x")
        self.caption = ttk.Label(self, text="", foreground="#777")
        self.caption.pack(anchor="w")
        self.image_box = ttk.Label(self, anchor="center")
        self.image_box.pack(fill="both", expand=True)
        self.path = None
        self._img = None
        self._job = None
        self.image_box.bind("<Configure>", self._schedule)
        self.bind("<Configure>", self._rewrap)

    def _rewrap(self, e):
        w = max(200, e.width - 20)
        self.summary.configure(wraplength=w)
        self.hint.configure(wraplength=w)

    def show(self, path=None, summary="", hint=""):
        self.path = path if path and os.path.exists(path) else None
        self.summary.configure(text=summary)
        self.hint.configure(text=hint)
        self.caption.configure(text=rel(self.path) if self.path else "")
        self._render()

    def _schedule(self, _e=None):
        if self._job:
            self.after_cancel(self._job)
        self._job = self.after(150, self._render)

    def _render(self):
        self._job = None
        if not self.path:
            self._img = None
            self.image_box.configure(image="", text="" if self.summary.cget("text") else "(결과 그림이 여기에 보여요)")
            return
        try:
            img = tk.PhotoImage(file=self.path)
        except tk.TclError:
            self._img = None
            self.image_box.configure(image="", text="그림을 열 수 없어요: " + os.path.basename(self.path))
            return
        aw = max(100, self.image_box.winfo_width())
        ah = max(100, self.image_box.winfo_height())
        fit = min(aw / img.width(), ah / img.height(), 1.0)  # 비율 유지하며 줄이기
        # PhotoImage는 정수배만 되므로 (2배 키움 ÷ k)와 (÷ k) 중 칸에 더 꽉 차는 쪽을 고름
        k1 = max(1, math.ceil(1 / fit))
        k2 = max(2, math.ceil(2 / fit))
        if 2 / k2 > 1 / k1 and img.width() * img.height() <= 4_000_000:
            self._img = img.zoom(2).subsample(k2)
        else:
            self._img = img.subsample(k1) if k1 > 1 else img
        self.image_box.configure(image=self._img, text="")


# ---------------------------------------------------------------- 메인 창
class App:
    def __init__(self, root):
        self.root = root
        self.settings = load_settings()
        self.q = queue.Queue()
        self.proc = None
        self.live_proc = None   # 실시간 지도 프로그램 (켜져 있는 동안)
        self.live_open_browser = False
        self.pi_busy = False
        self.closing = False
        self.live_mode_cache = "live"
        self.pi_host_cache = PI_HOST
        self.busy = False
        self._quiet_fail = False
        self.run_lines = []
        self.run_buttons = []
        self.tab_preview = {}  # 탭마다 마지막 미리보기 (path, summary, hint)

        root.title("청미프 라이다 도구")
        root.geometry(self.settings.get("geometry") or "1200x800")
        root.minsize(900, 600)
        self._fonts()

        # 스크립트 옵션 읽기 (실패해도 창은 띄움: 업데이트 버튼으로 고칠 수 있게)
        self.opts, self.opt_err = {}, {}
        for key, script in SCRIPTS.items():
            path = absp(script)
            try:
                if not os.path.exists(path):
                    raise FileNotFoundError(f"{script} 파일이 없어요 (예전 ZIP일 수 있어요)")
                self.opts[key] = gui_options.script_options(path)
            except BaseException as e:  # SystemExit 포함
                self.opt_err[key] = f"{type(e).__name__}: {e}"

        self._build()
        self._load_tab_settings()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(100, self._poll)
        self.pi_host.trace_add("write", lambda *_: setattr(self, "pi_host_cache", self.pi_host.get().strip()))
        self.pi_host_cache = self.pi_host.get().strip()
        threading.Thread(target=self._pi_poll_loop, daemon=True).start()
        for key, err in self.opt_err.items():
            self.log(f"{SCRIPTS[key]}를 읽지 못했어요 — {err}", "err")
            if "No module named" in err:
                self.log("  필요한 패키지 설치: pip install -r requirements_laptop.txt", "err")
            else:
                self.log("  오른쪽 위 [업데이트] 버튼으로 최신 코드를 받아 보세요", "err")

    # ------------------------------------------------ 모양
    def _fonts(self):
        fam = None
        if sys.platform == "win32":
            fam = "Malgun Gothic"
        elif sys.platform == "darwin":
            fam = "Apple SD Gothic Neo"
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
            f = tkfont.nametofont(name)
            if fam:
                f.configure(family=fam)
            f.configure(size=10)
        base = tkfont.nametofont("TkDefaultFont").actual()
        self.big_font = tkfont.Font(family=base["family"], size=13, weight="bold")
        self.bold_font = tkfont.Font(family=base["family"], size=10, weight="bold")
        self.log_font = tkfont.Font(family=base["family"], size=10)
        st = ttk.Style()
        st.configure("Link.TButton", relief="flat")
        st.configure("Run.TButton", font=self.bold_font, padding=(14, 6))
        st.configure("Big.TButton", font=self.bold_font, padding=(18, 9))
        st.configure("Seg.Toolbutton", font=self.bold_font, padding=(14, 7))
        st.configure("Card.TLabelframe.Label", font=self.bold_font, foreground="#1a4fa0")

    def _build(self):
        top = ttk.Frame(self.root, padding=(8, 6))
        top.pack(fill="x")
        ttk.Label(top, text="청미프 라이다 도구", font=self.big_font).pack(side="left")
        self.update_btn = ttk.Button(top, text="업데이트", command=self.on_update)
        self.update_btn.pack(side="right")
        self.run_buttons.append(self.update_btn)
        self.status = ttk.Label(top, text="", foreground="#b05000", font=self.bold_font)
        self.status.pack(side="right", padx=12)

        vpane = ttk.PanedWindow(self.root, orient="vertical")
        vpane.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        hpane = ttk.PanedWindow(vpane, orient="horizontal")
        vpane.add(hpane, weight=3)

        self.nb = ttk.Notebook(hpane)
        hpane.add(self.nb, weight=3)
        pv = ttk.LabelFrame(hpane, text="미리보기")
        hpane.add(pv, weight=2)
        self.preview = Preview(pv, self.big_font)
        self.preview.pack(fill="both", expand=True)
        # 처음 칸 나누기: 왼쪽 입력 55%, 오른쪽 미리보기 45% (마우스로 경계를 끌어 바꿀 수 있음)
        self.root.after(200, lambda: hpane.sashpos(0, int(hpane.winfo_width() * 0.55)))

        logf = ttk.LabelFrame(vpane, text="실행 로그")
        vpane.add(logf, weight=1)
        bar = ttk.Frame(logf)
        bar.pack(fill="x")
        ttk.Button(bar, text="로그 지우기", command=self.clear_log).pack(side="right", padx=4, pady=2)
        self.logtext = tk.Text(logf, height=6, wrap="word", font=self.log_font, state="disabled")
        sb = ttk.Scrollbar(logf, command=self.logtext.yview)
        self.logtext.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.logtext.pack(fill="both", expand=True)
        self.logtext.tag_configure("cmd", font=self.bold_font, foreground="#1a4fa0")
        self.logtext.tag_configure("warn", background=WARN_BG)
        self.logtext.tag_configure("err", foreground=ERR_FG)
        self.logtext.tag_configure("ok", foreground="#1b7a1b")

        self.imu_fields = {}
        self.anchors = {}
        self.pair_phone = None
        self.phone_state = tk.StringVar(value="센서 연결 전")
        self.tablive = self._tab_live()
        self.tab2d = self._tab_2d()
        self.tab3d = self._tab_3d()
        self.tabres = self._tab_results()
        self.tabphone = self._tab_phone()
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab)

    # ------------------------------------------------ 공용: 파일 고르기 줄
    def _file_row(self, parent, row, label, var, values_fn, filetypes, on_pick=None):
        ttk.Label(parent, text=label, font=self.bold_font).grid(row=row, column=0, sticky="w", pady=3)
        cb = ttk.Combobox(parent, textvariable=var, values=values_fn(), width=40)
        cb.grid(row=row, column=1, sticky="we", pady=3)
        cb.configure(postcommand=lambda: cb.configure(values=values_fn()))

        def browse():
            start = os.path.dirname(absp(var.get())) if var.get() else self.settings.get("last_dir") or ROOT
            p = filedialog.askopenfilename(parent=self.root, initialdir=start, filetypes=filetypes)
            if p:
                var.set(rel(p))
                self.settings["last_dir"] = os.path.dirname(p)
                if on_pick:
                    on_pick()

        ttk.Button(parent, text="찾아보기…", command=browse).grid(row=row, column=2, padx=4)
        if on_pick:
            cb.bind("<<ComboboxSelected>>", lambda e: on_pick())
            cb.bind("<FocusOut>", lambda e: on_pick())
        return cb

    def _recordings(self):
        # a1처럼 walk로 시작하지 않는 이름도 자동 연결 파일이 있으면 보여 준다.
        names = set(find_files(is_recording, self.settings.get("last_dir")))
        for link in (Path(ROOT) / "data").glob("*.imu.json"):
            csv = link.with_suffix("").with_suffix(".csv")
            if csv.is_file():
                names.add(rel(str(csv)))
        return sorted(names)

    def _trajs(self):
        return find_files(lambda f: f.lower().endswith("_traj.csv"), self.settings.get("last_dir"))

    def _error_tab(self, key, title):
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text=title)
        ttk.Label(sf.inner, text=f"{SCRIPTS[key]}를 읽지 못해서 이 탭을 쓸 수 없어요.\n\n{self.opt_err[key]}\n\n"
                  "오른쪽 위 [업데이트] 버튼으로 최신 코드를 받은 뒤 GUI를 다시 켜 보세요.\n"
                  "패키지가 없다는 오류면: pip install -r requirements_laptop.txt",
                  foreground=ERR_FG, wraplength=600, justify="left").pack(anchor="w")
        return sf

    # ------------------------------------------------ 실시간 지도 탭
    def _card(self, parent, title):
        return ttk.LabelFrame(parent, text=title, style="Card.TLabelframe", padding=(12, 6, 12, 10))

    def _hint(self, parent, text, wrap=540):
        return ttk.Label(parent, text=text, foreground="#666", wraplength=wrap, justify="left")

    # ------------------------------------------------ 스마트폰 센서 탭
    def _tab_phone(self):
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="스마트폰 센서")
        self.phone_stop = None
        self.phone_dir = Path(ROOT) / "data" / "phone"
        self.phone_addr = tk.StringVar(value=self.settings.get("phone_address", ""))
        self.phone_path = tk.StringVar()
        self.phone_values = tk.StringVar()
        c = self._card(sf.inner, "①  phyphox 원격 접속")
        c.pack(fill="x", pady=(0, 8))
        self._hint(c, "폰을 노트북 핫스팟에 연결하고 phyphox에서 새 실험을 열어요.\n"
                   "원격 접속을 켜고 폰에 뜬 주소를 포트 번호까지 입력해요.", 445).pack(anchor="w")
        self.phone_entry = ttk.Entry(c, textvariable=self.phone_addr, width=32)
        self.phone_entry.pack(anchor="w", fill="x", pady=6)
        bar = ttk.Frame(c)
        bar.pack(anchor="w")
        self.phone_start_btn = ttk.Button(bar, text="연결 및 저장 시작", command=self._phone_start)
        self.phone_start_btn.pack(side="left")
        self.phone_end_btn = ttk.Button(bar, text="센서 저장 끝", command=self._phone_end, state="disabled")
        self.phone_end_btn.pack(side="left", padx=8)
        c = self._card(sf.inner, "②  센서 수신 확인")
        c.pack(fill="x")
        ttk.Label(c, textvariable=self.phone_state, wraplength=420, font=self.bold_font).pack(anchor="w")
        ttk.Label(c, textvariable=self.phone_values, justify="left").pack(anchor="w", pady=5)
        ttk.Label(c, textvariable=self.phone_path, wraplength=420).pack(anchor="w")
        self.phone_folder_btn = ttk.Button(c, text="저장 폴더 열기", command=lambda: open_path(str(self.phone_dir)),
                                           state="normal" if self.phone_dir.is_dir() else "disabled")
        self.phone_folder_btn.pack(anchor="w", pady=4)
        self._hint(c, "폰을 라이다와 평행하게 고정하고 화면은 위로, 윗변은 숙일 쪽으로 맞춰요. "
                   "3D는 LiDAR IMU에서 gyro와 accel이 모두 필요해요.", 445).pack(anchor="w")
        self._set_preview(sf, None, "핸드폰 센서 기록",
                          "처음에는 phyphox의 자이로스코프 실험으로 확인해요. 두 센서를 같이 쓰려면 "
                          "docs/LiDAR.phyphox를 폰에서 열어요.\n\n"
                          "연결 후 폰에서 ▶를 누르고 숫자가 바뀌는지 확인하세요. "
                          "라이다는 [실시간 지도]에서 녹화해요.\n\n"
                          "gyro는 각속도, accel은 가속도예요. 센서 값이 보이면 라이다 녹화를 시작해요. 녹화 후 2D나 3D 탭에서 보정을 선택해요.\n\n"
                          "끝나면 폰에서 측정과 원격 접속을 꺼 주세요.")
        return sf

    def _phone_start(self):
        raw = self.phone_addr.get().strip()
        stop = threading.Event()
        self.phone_stop = stop
        self.phone_start_btn.configure(state="disabled")
        self.phone_entry.configure(state="disabled")
        self.phone_end_btn.configure(state="normal")
        self.phone_values.set("")
        self.phone_path.set("")
        self.phone_state.set("연결 중…")

        def send(key, value):
            self.q.put(("ui", self._phone_event, (key, value)))

        self._bg(lambda: phyphox.record(raw, stop, send, self.phone_dir), self._phone_done)

    def _phone_event(self, event):
        key, value = event
        if key == "path":
            self.settings["phone_address"] = self.phone_addr.get().strip()
            self.phone_path.set(rel(str(value)))
            self.phone_folder_btn.configure(state="normal")
            self.log(f"[스마트폰] 파일 열기 · {self.phone_path.get()}")
        elif key == "values":
            self.phone_values.set(value)
        elif not self.phone_stop.is_set():
            self.phone_state.set(value)

    def _phone_end(self):
        self.phone_stop.set()
        self.phone_state.set("저장 마치는 중…")
        self.phone_end_btn.configure(state="disabled")

    def _phone_done(self, result):
        self.phone_stop = None
        self.phone_entry.configure(state="normal")
        self.phone_start_btn.configure(state="normal")
        self.phone_end_btn.configure(state="disabled")
        if isinstance(result, Exception):
            if isinstance(result, phyphox.ResponseError):
                self.phone_state.set(str(result))
            else:
                self.phone_state.set("수신 중단 · 폰 주소와 원격 접속을 확인해 주세요.")
            if self.phone_path.get() and not self.phone_values.get():
                self.log("[스마트폰] 센서 값 저장을 확인하지 못했어요. 파일에 열 이름만 있을 수 있어요.", "warn")
            self.log(f"[스마트폰] {result}", "err")
        else:
            msg = f"저장 완료 · 센서 값 {result}개" if result else "저장 종료 · 받은 값이 없어요."
            self.phone_state.set(msg)
            self.log(f"[스마트폰] {msg} {self.phone_path.get()}")

    def _tab_live(self):
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="실시간 지도")
        f = sf.inner
        f.columnconfigure(0, weight=1)

        # 맨 위: 제목 + 처음 설정
        head = ttk.Frame(f)
        head.grid(row=0, column=0, sticky="we")
        ttk.Label(head, text="걸으면서 지도가 그려지는 걸 노트북·핸드폰으로 봐요", font=self.bold_font).pack(side="left")
        ttk.Button(head, text="처음 설정 (한 번만)…", command=self.open_setup).pack(side="right")

        # 모드: 두 버튼 중 하나
        self.live_mode = tk.StringVar(value="live")
        self._mode_prev = "live"
        mb = ttk.Frame(f)
        mb.grid(row=1, column=0, sticky="w", pady=(10, 6))
        for val, text in (("live", "라즈베리파이로 측정"), ("replay", "녹화 재생 (라이다 없이 시연)")):
            ttk.Radiobutton(mb, text=text, value=val, variable=self.live_mode, style="Seg.Toolbutton",
                            command=self._on_mode_click).pack(side="left", padx=(0, 6))

        # ---- 라즈베리파이 모드
        self.live_pi = ttk.Frame(f)
        self.live_pi.grid(row=2, column=0, sticky="we")
        self.live_pi.columnconfigure(0, weight=1)
        self.pi_host = tk.StringVar(value=PI_HOST)
        self.pi_user = tk.StringVar(value=PI_USER)

        c1 = self._card(self.live_pi, "①  파이 연결")
        c1.grid(row=0, column=0, sticky="we", pady=(0, 8))
        self.pi_conn = ttk.Label(c1, text="● 확인 중…", foreground="#777", font=self.big_font)
        self.pi_conn.grid(row=0, column=0, sticky="w")
        self.pi_conn_hint = self._hint(c1, "")
        self.pi_conn_hint.grid(row=1, column=0, sticky="w")

        c2 = self._card(self.live_pi, "②  녹화")
        c2.grid(row=1, column=0, sticky="we", pady=(0, 8))
        nr = ttk.Frame(c2)
        nr.grid(row=0, column=0, sticky="w")
        ttk.Label(nr, text="녹화 이름").pack(side="left")
        self.live_name = tk.StringVar(value="walk20")
        ttk.Entry(nr, textvariable=self.live_name, width=14, font=self.bold_font).pack(side="left", padx=6)
        self._hint(nr, "영어·숫자만. 끝나면 번호가 저절로 1 올라가요").pack(side="left")
        pb = ttk.Frame(c2)
        pb.grid(row=1, column=0, sticky="w", pady=(8, 4))
        self.pi_start_btn = ttk.Button(pb, text="●  녹화 시작", style="Big.TButton", command=self.pi_start,
                                       state="disabled")
        self.pi_start_btn.pack(side="left")
        self.pi_stop_btn = ttk.Button(pb, text="■  녹화 끝", style="Big.TButton", command=self.pi_stop,
                                      state="disabled")
        self.pi_stop_btn.pack(side="left", padx=8)
        self.pi_state = ttk.Label(c2, text="", font=self.big_font, foreground="#777")
        self.pi_state.grid(row=2, column=0, sticky="w")
        self._hint(c2, "첫 점이 뜬 뒤 3초까지 정지 → 천천히 걷기. 2D는 수평, 3D는 처음부터 기울여요. "
                   "실시간 지도와 브라우저는 저절로 켜져요.").grid(row=3, column=0, sticky="w")

        phone = ttk.Frame(c2)
        phone.grid(row=4, column=0, sticky="w", pady=(4, 0))
        ttk.Button(phone, text="스마트폰 센서", command=lambda: self.nb.select(self.tabphone)).pack(side="left")
        ttk.Label(phone, textvariable=self.phone_state, wraplength=290).pack(side="left", padx=6)

        c3 = self._card(self.live_pi, "③  녹화 파일")
        c3.grid(row=2, column=0, sticky="we", pady=(0, 8))
        self.pi_saved = ttk.Label(c3, text="[녹화 끝]을 누르면 녹화 파일이 노트북 data/ 로 저절로 들어와요.",
                                  foreground="#666")
        self.pi_saved.grid(row=0, column=0, sticky="w")
        fb = ttk.Frame(c3)
        fb.grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.go2d_btn = ttk.Button(fb, text="이 파일로 깨끗한 2D 지도 만들기 →", command=self.go_2d, state="disabled")
        self.go2d_btn.pack(side="left")
        self.go3d_btn = ttk.Button(c3, text="한 번 걸은 녹화로 3D 만들기 →",
                                   command=self.go_3d, state="disabled")
        self.go3d_btn.grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.pi_files_btn = ttk.Button(fb, text="파이에 있는 다른 녹화 가져오기…", command=self.pi_pick_files,
                                       state="disabled")
        self.pi_files_btn.pack(side="left", padx=8)

        self.live_picmd = tk.StringVar()
        self.live_name.trace_add("write", lambda *_: self._update_picmd())
        self._update_picmd()
        self.pi_since = 0
        self.pi_note = ""
        self.pi_recording = False
        self.pi_ok = False

        # ---- 녹화 재생 모드
        self.live_rp = ttk.Frame(f)
        self.live_rp.grid(row=3, column=0, sticky="we")
        self.live_rp.columnconfigure(0, weight=1)
        r1 = self._card(self.live_rp, "①  재생할 녹화")
        r1.grid(row=0, column=0, sticky="we", pady=(0, 8))
        r1.columnconfigure(1, weight=1)
        self.live_file = tk.StringVar(value="recordings/walk17.csv")
        self._file_row(r1, 0, "녹화 파일", self.live_file, self._recordings,
                       [("녹화 파일", "*.csv"), ("모든 파일", "*.*")])
        opt = ttk.Frame(r1)
        opt.grid(row=1, column=1, columnspan=2, sticky="w")
        self.live_loop = tk.BooleanVar(value=True)
        ttk.Checkbutton(opt, text="끝나면 처음부터 반복 (부스용)", variable=self.live_loop).pack(side="left")
        ttk.Label(opt, text="     재생 속도 ×").pack(side="left")
        self.live_speed = tk.StringVar(value="1")
        ttk.Entry(opt, textvariable=self.live_speed, width=5).pack(side="left")
        self.live_start_btn = ttk.Button(r1, text="▶  재생 시작", style="Big.TButton", command=self.live_start)
        self.live_start_btn.grid(row=2, column=0, columnspan=3, sticky="w", pady=(10, 0))
        self._hint(r1, "장비에 문제가 있을 때 예전 녹화를 실제 속도로 다시 재생해서 같은 화면을 보여줘요.").grid(
            row=3, column=0, columnspan=3, sticky="w", pady=(4, 0))

        # ---- 공통: 화면 보기
        cv = self._card(f, "화면 보기 (노트북·핸드폰)")
        cv.grid(row=4, column=0, sticky="we", pady=(0, 8))
        cv.columnconfigure(1, weight=1)
        self.live_state = ttk.Label(cv, text="실시간 지도 꺼져 있음", font=self.bold_font, foreground="#777")
        self.live_state.grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(cv, text="핸드폰 주소").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.live_url = tk.StringVar(value="(켜면 나와요)")
        ttk.Entry(cv, textvariable=self.live_url, state="readonly", font=self.big_font).grid(
            row=1, column=1, sticky="we", padx=6, pady=(6, 0))
        ttk.Button(cv, text="복사", command=lambda: self._copy(self.live_url.get())).grid(row=1, column=2, pady=(6, 0))
        self.live_url_more = self._hint(cv, "")
        self.live_url_more.grid(row=2, column=1, columnspan=2, sticky="w")
        vb = ttk.Frame(cv)
        vb.grid(row=3, column=0, columnspan=3, sticky="w", pady=(8, 0))
        self.live_browser_btn = ttk.Button(vb, text="노트북 브라우저로 보기", state="disabled",
                                           command=lambda: webbrowser.open(self.live_local_url))
        self.live_browser_btn.pack(side="left")
        self.live_stop_btn = ttk.Button(vb, text="실시간 지도 끄기", command=self.live_stop, state="disabled")
        self.live_stop_btn.pack(side="left", padx=8)
        self._hint(cv, "핸드폰은 노트북 핫스팟에 연결한 뒤(모바일 데이터 말고) 이 주소를 브라우저에 입력해요.").grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(6, 0))

        # ---- 고급 옵션
        adv = Collapsible(f, "고급 옵션")
        adv.grid(row=5, column=0, sticky="we")
        bl = ttk.Frame(adv.body)
        bl.pack(anchor="w")
        ttk.Label(bl, text="몸에 가린 각도 (°)").pack(side="left")
        self.live_blind = (tk.StringVar(), tk.StringVar())
        ttk.Entry(bl, textvariable=self.live_blind[0], width=6).pack(side="left", padx=(6, 0))
        ttk.Label(bl, text=" ~ ").pack(side="left")
        ttk.Entry(bl, textvariable=self.live_blind[1], width=6).pack(side="left")
        self._hint(bl, "   가슴 앞에 들었을 때 예: 150, 210. 비워도 돼요").pack(side="left")

        self.live_local_url = "http://localhost:8000"
        self.setup_win = None
        self._live_mode_changed()
        return sf

    def _on_mode_click(self):
        """모드를 바꿀 때: 켜져 있는 것이 있으면 먼저 끌지 물어봄 (재생이 켜진 채로 헷갈리지 않게)"""
        new = self.live_mode.get()
        if new == self._mode_prev:
            return
        if self.pi_recording:
            messagebox.showwarning("모드 바꾸기", "파이가 녹화 중이에요. 먼저 [■ 녹화 끝]을 눌러 주세요.", parent=self.root)
            self.live_mode.set(self._mode_prev)
            return
        if self.live_proc is not None:
            what = "녹화 재생" if self._mode_prev == "replay" else "실시간 지도"
            if not messagebox.askyesno("모드 바꾸기", f"지금 켜져 있는 {what}을(를) 끄고 바꿀까요?", parent=self.root):
                self.live_mode.set(self._mode_prev)
                return
            self.live_stop()
        self._mode_prev = new
        self._live_mode_changed()

    def go_3d(self):
        self.single3d.set(True)
        self._switch_3d()
        self.file3d.set(self.pi_note)
        self.nb.select(self.tab3d)

    def go_2d(self):
        if self.form2d_main is None:
            return
        self.nb.select(self.tab2d)
        enabled, phone, _ = self.imu_fields["2d"]
        if phone.get() and not enabled.get():
            use = messagebox.askyesnocancel("2D 지도", "연결된 스마트폰 기록으로 회전을 보정할까요?\n"
                                           "수평 녹화에서만 사용하세요. 아니요를 고르면 기존 방식으로 만들어요.",
                                           parent=self.root)
            if use is None:
                return
            enabled.set(use)
        self.run_2d()

    def open_setup(self):
        """처음 한 번 할 일을 단계별로 보여주는 창"""
        if self.setup_win is not None and self.setup_win.winfo_exists():
            self.setup_win.lift()
            return
        w = tk.Toplevel(self.root)
        self.setup_win = w
        w.title("처음 설정 (한 번만)")
        w.transient(self.root)
        w.geometry("640x720")
        sf = ScrollFrame(w)
        sf.pack(fill="both", expand=True)
        f = sf.inner
        f.columnconfigure(0, weight=1)
        ttk.Label(f, text="처음 한 번만 하면 돼요. 그 뒤로는 파이를 켜고 [녹화 시작]만 누르면 돼요.",
                  font=self.bold_font).grid(row=0, column=0, sticky="w", pady=(0, 8))

        s1 = self._card(f, "1  노트북 핫스팟 켜기")
        s1.grid(row=1, column=0, sticky="we", pady=(0, 8))
        self._hint(s1, "윈도우 설정 → 네트워크 및 인터넷 → 모바일 핫스팟 → 켜기.\n"
                   "노트북이 인터넷(와이파이·유선)에 연결된 상태여야 파이가 코드를 받을 수 있어요.", 560).pack(anchor="w")

        s2 = self._card(f, "2  파이 전원 켜기 · 주소 확인")
        s2.grid(row=2, column=0, sticky="we", pady=(0, 8))
        g = ttk.Frame(s2)
        g.pack(anchor="w")
        ttk.Label(g, text="파이 주소").grid(row=0, column=0, sticky="w")
        ttk.Entry(g, textvariable=self.pi_host, width=18).grid(row=0, column=1, sticky="w", padx=6, pady=2)
        ttk.Label(g, text="사용자").grid(row=1, column=0, sticky="w")
        ttk.Entry(g, textvariable=self.pi_user, width=18).grid(row=1, column=1, sticky="w", padx=6, pady=2)
        self.setup_conn = ttk.Label(s2, text=self.pi_conn.cget("text"), font=self.bold_font,
                                    foreground=self.pi_conn.cget("foreground"))
        self.setup_conn.pack(anchor="w", pady=(4, 0))
        self._hint(s2, "파이를 켜고 30초~1분 기다려요. 주소는 핫스팟 화면의 '연결된 장치'에서 확인해요 (보통 192.168.137.x).\n"
                   "아직 조종 프로그램을 설치 안 했으면 여기는 '연결 안 됨'이 정상이에요 → 3번으로.", 560).pack(anchor="w")

        s3 = self._card(f, "3  파이에 조종 프로그램 설치")
        s3.grid(row=3, column=0, sticky="we", pady=(0, 8))
        ttk.Button(s3, text="설치 시작 (검은 창이 열려요)", style="Big.TButton", command=self.pi_setup).pack(anchor="w")
        self._hint(s3, "검은 창에서:  ① yes 입력 → 엔터 (처음 접속일 때만)   ② 파이 비밀번호 → 엔터 "
                   "(글자가 안 보이는 게 정상, 두 번 물을 수 있음)   ③ '✔ 설치 끝'이 나오면 엔터로 닫기.\n"
                   "끝나면 2번의 상태가 '● 파이 연결됨'으로 바뀌어요.", 560).pack(anchor="w", pady=(6, 0))

        s4 = self._card(f, "4  윈도우 방화벽 허용")
        s4.grid(row=4, column=0, sticky="we", pady=(0, 8))
        ttk.Button(s4, text="실시간 지도 잠깐 켜 보기 (10초 뒤 저절로 꺼짐)", command=self._firewall_test).pack(anchor="w")
        self._hint(s4, "'Windows 보안 경고' 창이 뜨면 개인·공용 네트워크를 모두 체크하고 [액세스 허용].\n"
                   "안 뜨면 이미 허용된 거예요. 허용 안 하면 파이 측정값과 핸드폰 접속이 막혀요.", 560).pack(
            anchor="w", pady=(6, 0))

        s5 = self._card(f, "5  핸드폰 연결")
        s5.grid(row=5, column=0, sticky="we", pady=(0, 8))
        self._hint(s5, "핸드폰 와이파이를 노트북 핫스팟에 연결해요. 모바일 데이터는 꺼 두면 헷갈리지 않아요.\n"
                   "주소는 실시간 지도를 켜면 '화면 보기' 칸에 나와요.", 560).pack(anchor="w")

        s6 = self._card(f, "파이 관리 (필요할 때만)")
        s6.grid(row=6, column=0, sticky="we", pady=(0, 8))
        s6.columnconfigure(1, weight=1)
        self.pi_update_btn = ttk.Button(s6, text="파이 코드 업데이트", command=self.pi_update,
                                        state="normal" if (self.pi_ok and not self.pi_recording) else "disabled")
        self.pi_update_btn.grid(row=0, column=0, columnspan=3, sticky="w")
        self._hint(s6, "노트북 코드를 [업데이트]한 뒤 파이도 맞춰요. 파이가 인터넷에 연결돼 있어야 해요.", 560).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(2, 8))
        ttk.Label(s6, text="직접 명령").grid(row=2, column=0, sticky="w")
        ttk.Entry(s6, textvariable=self.live_picmd, state="readonly").grid(row=2, column=1, sticky="we", padx=6)
        ttk.Button(s6, text="복사", command=lambda: self._copy(self.live_picmd.get())).grid(row=2, column=2)
        ttk.Button(s6, text="실시간 지도만 켜기", command=self._live_only).grid(row=3, column=0, columnspan=3,
                                                                       sticky="w", pady=(6, 0))
        self._hint(s6, "버튼이 안 될 때: [실시간 지도만 켜기] → ssh로 파이에 접속해서 직접 명령을 붙여 넣기 → "
                   "끝낼 때 Ctrl + C. 녹화 파일은 메인 화면 ③의 [파이에 있는 다른 녹화 가져오기…]나 scp로 가져와요.",
                   560).grid(row=4, column=0, columnspan=3, sticky="w", pady=(2, 0))

        ttk.Button(f, text="닫기", command=w.destroy).grid(row=7, column=0, sticky="e", pady=(4, 0))

    def _live_only(self):
        if self.live_mode.get() != "live":
            self.live_mode.set("live")
            self._on_mode_click()
            if self.live_mode.get() != "live":
                return
        self.live_start()

    def _firewall_test(self):
        if self.live_proc is None:
            self.live_start()
            self.root.after(10000, lambda: (not self.pi_recording) and self.live_stop())

    # ---------------- 파이 조종 (rpi/pi_agent.py, 포트 8100)
    def _pi_url(self, path):
        return f"http://{self.pi_host_cache}:{PI_PORT}{path}"

    def _pi_call(self, method, path, timeout=5.0):
        req = urllib.request.Request(self._pi_url(path), method=method, data=b"" if method == "POST" else None)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))

    def _bg(self, func, done):
        """func()를 별도 스레드에서 → done(결과 또는 예외)를 화면 스레드에서"""
        def work():
            try:
                res = func()
            except Exception as e:
                res = e
            self.q.put(("ui", done, res))
        threading.Thread(target=work, daemon=True).start()

    def _pi_poll_loop(self):
        """1.5초마다 파이 상태 확인 (실시간 지도 탭이 '라즈베리파이'일 때만)"""
        import time
        while not self.closing:
            if self.live_mode_cache == "live":
                try:
                    st = self._pi_call("GET", f"/status?since={self.pi_since}", timeout=1.5)
                except Exception:
                    st = None
                self.q.put(("ui", self._pi_status, st))
            time.sleep(1.5)

    def _pi_buttons(self, start, stop, files, update):
        self.pi_start_btn.configure(state="normal" if start else "disabled")
        self.pi_stop_btn.configure(state="normal" if stop else "disabled")
        self.pi_files_btn.configure(state="normal" if files else "disabled")
        b = getattr(self, "pi_update_btn", None)
        if b is not None and b.winfo_exists():
            b.configure(state="normal" if update else "disabled")

    def _set_conn(self, text, color, hint):
        self.pi_conn.configure(text=text, foreground=color)
        self.pi_conn_hint.configure(text=hint)
        if self.setup_win is not None and self.setup_win.winfo_exists():
            self.setup_conn.configure(text=text, foreground=color)

    def _pi_status(self, st):
        host = self.pi_host_cache
        if st is None:
            self.pi_ok = False
            self._set_conn("● 파이 연결 안 됨", ERR_FG,
                           f"파이 전원과 핫스팟 연결을 확인하세요 (주소 {host}). "
                           "처음이면 오른쪽 위 [처음 설정 (한 번만)…]을 눌러요.")
            self.pi_state.configure(text="")
            self._pi_buttons(False, False, False, False)
            return
        self.pi_ok = True
        self._set_conn("● 파이 연결됨", "#1b7a1b", f"주소 {host} · 조종 프로그램 응답함")
        if st["n_line"] < self.pi_since:  # 파이 조종 프로그램이 다시 켜짐
            self.pi_since = 0
        else:
            self.pi_since = st["n_line"]
            for ln in st["lines"]:
                if ln.strip():
                    self.log("[파이] " + ln)
        self.pi_recording = st["recording"]
        busy = st.get("updating") or self.pi_busy
        self._pi_buttons(start=not (self.pi_recording or busy), stop=self.pi_recording and not self.pi_busy,
                         files=not busy, update=not (self.pi_recording or busy))
        if self.pi_recording:
            el = int(st.get("elapsed") or 0)
            self.pi_state.configure(text=f"● 녹화 중  {el // 60}분 {el % 60:02d}초  —  {st.get('name')}",
                                    foreground=ERR_FG)
        elif not self.pi_busy:
            self.pi_state.configure(text="녹화 준비됨", foreground="#1b7a1b")

    def pi_start(self):
        name = self.live_name.get().strip()
        if not re.match(r"^[A-Za-z0-9_\-]{1,40}$", name):
            messagebox.showwarning("녹화 이름", "녹화 이름은 영어·숫자·_만 써 주세요 (예: walk20).", parent=self.root)
            return
        if self.live_proc is None:
            self.live_start()  # 실시간 지도도 같이 켬
            if self.live_proc is None:
                return
        self.pi_busy = True
        self.pi_note = ""
        self.anchors = {}
        self.pair_phone = None
        if self.phone_stop and not self.phone_stop.is_set() and self.phone_values.get():
            self.pair_phone = self.phone_path.get()
        if self.pair_phone:
            self.log("[스마트폰] 시간 맞추는 중 · 지금부터 첫 점이 뜬 뒤 3초까지 멈춰 주세요.")
        self.pi_start_btn.configure(state="disabled")
        self.pi_state.configure(text="녹화 시작하는 중… (첫 점이 뜬 뒤 3초까지 가만히)", foreground="#b05000")
        self.log(f"[파이] 녹화 시작 요청: {name}", "cmd")
        self._bg(lambda: self._pi_call("POST", f"/start?name={name}", timeout=8), self._pi_started)

    def _pi_started(self, res):
        self.pi_busy = False
        if isinstance(res, Exception):
            self.log(f"파이에 녹화 시작을 보내지 못했어요: {res}", "err")
            messagebox.showwarning("녹화 시작", "파이와 연결이 안 돼요. 파이 전원과 핫스팟 연결을 확인하세요.",
                                   parent=self.root)
        elif not res.get("ok"):
            messagebox.showwarning("녹화 시작", res.get("msg", "녹화를 시작하지 못했어요"), parent=self.root)

    def pi_stop(self):
        self.pi_busy = True
        self.pi_stop_btn.configure(state="disabled")
        self.pi_state.configure(text="녹화 끝내는 중…", foreground="#b05000")
        self._bg(lambda: self._pi_call("POST", "/stop", timeout=25), self._pi_stopped)

    def _pi_stopped(self, res):
        if isinstance(res, Exception) or not res.get("ok"):
            self.pi_busy = False
            msg = str(res) if isinstance(res, Exception) else res.get("msg")
            self.log(f"녹화 끝내기 실패: {msg}", "err")
            messagebox.showwarning("녹화 끝", f"녹화를 끝내지 못했어요: {msg}", parent=self.root)
            return
        name = res.get("last_saved")
        m = re.match(r"^(.*?)(\d+)$", self.live_name.get().strip())
        if m:  # walk20 → walk21
            self.live_name.set(f"{m.group(1)}{int(m.group(2)) + 1:0{len(m.group(2))}d}")
        if not name:
            self.pi_busy = False
            self.log("파이에서 저장된 파일 이름을 못 찾았어요 — [파이 녹화 파일 가져오기…]로 가져오세요", "warn")
            return
        self.pi_download(name, pairing=(self.pair_phone, self.anchors))
        self.pair_phone = None

    def pi_download(self, name, after=None, pairing=None):
        self.pi_busy = True
        self.pi_state.configure(text=f"{name} 노트북으로 가져오는 중…", foreground="#b05000")

        def work():
            import time
            os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
            tmp = os.path.join(ROOT, "data", name + ".part")
            with urllib.request.urlopen(self._pi_url("/file/" + urllib.parse.quote(name)), timeout=30) as r, \
                    open(tmp, "wb") as f:
                shutil.copyfileobj(r, f)
            target = os.path.join(ROOT, "data", name)
            if os.path.exists(target):  # 녹화 파일은 덮어쓰지 않음
                if os.path.getsize(target) == os.path.getsize(tmp):
                    os.remove(tmp)
                    return target, "이미 같은 파일이 있어요"
                stem, ext = os.path.splitext(name)
                target = os.path.join(ROOT, "data", f"{stem}_{time.strftime('%H%M%S')}{ext}")
            os.replace(tmp, target)
            return target, ""

        def done(res):
            if pairing and pairing[0] and not isinstance(res, Exception) and not res[1]:
                try:
                    phyphox.pair(res[0], *pairing)
                    self.log(f"[스마트폰] 시간 연결 완료 · {pairing[0]} · 지도 탭에서 보정을 선택하세요.", "ok")
                except (OSError, ValueError, KeyError, TypeError) as e:
                    self.log(f"[스마트폰] 자동 시간 연결 실패 · {e}", "warn")
            self._pi_downloaded(res)
            if after and not isinstance(res, Exception):
                after()
        self._bg(work, done)

    def _pi_downloaded(self, res):
        self.pi_busy = False
        if isinstance(res, Exception):
            self.log(f"녹화 파일을 가져오지 못했어요: {res}", "err")
            messagebox.showwarning("파일 가져오기", f"녹화 파일을 가져오지 못했어요.\n{res}", parent=self.root)
            return
        path, note = res
        self.log(f"✔ 녹화 파일: {rel(path)} {note}".rstrip(), "ok")
        self.pi_note = rel(path)
        self.pi_state.configure(text="녹화 준비됨", foreground="#1b7a1b")
        self.pi_saved.configure(text=f"방금 저장: {rel(path)}", foreground="#1b7a1b", font=self.bold_font)
        self.go3d_btn.configure(state="normal" if self.form3d_adv is not None else "disabled")
        self.go2d_btn.configure(state="normal" if self.form2d_main is not None else "disabled")
        if self.form2d_main is not None:
            self.file2d.set(rel(path))
            self.log("2D 지도 탭에 이 파일을 채웠어요 → [2D 지도 만들기]로 깨끗한 지도를 만들 수 있어요", "ok")

    def pi_pick_files(self):
        def got(res):
            if isinstance(res, Exception):
                messagebox.showwarning("파일 가져오기", "파이와 연결이 안 돼요.", parent=self.root)
                return
            files = [x for x in res.get("files", []) if not x["name"].endswith(".part")]
            if not files:
                messagebox.showinfo("파일 가져오기", "파이 data/ 에 녹화 파일이 없어요.", parent=self.root)
                return
            import time
            win = tk.Toplevel(self.root)
            win.title("파이 녹화 파일")
            win.transient(self.root)
            ttk.Label(win, text="가져올 파일을 고르세요 (최신이 위, 여러 개 선택 가능)", padding=6).pack(anchor="w")
            lb = tk.Listbox(win, selectmode="extended", width=52, height=min(15, len(files)), font=self.log_font)
            for x in files:
                lb.insert("end", f"{x['name']}   {x['size'] / 1e6:.1f} MB   "
                                 f"{time.strftime('%m-%d %H:%M', time.localtime(x['mtime']))}")
            lb.pack(fill="both", expand=True, padx=6)
            lb.selection_set(0)

            def ok():
                names = [files[i]["name"] for i in lb.curselection()]
                win.destroy()
                self._download_many(names)
            ttk.Button(win, text="노트북으로 가져오기", command=ok).pack(pady=6)

        self._bg(lambda: self._pi_call("GET", "/status?since=999999999", timeout=3), got)

    def _download_many(self, names):
        """파일을 하나씩 차례로 가져옴"""
        if names:
            self.pi_download(names[0], after=lambda: self._download_many(names[1:]))

    def pi_update(self):
        if not messagebox.askyesno("파이 코드 업데이트", "파이에서 git pull로 최신 코드를 받아요.\n"
                                   "파이가 인터넷에 연결돼 있어야 해요. 계속할까요?", parent=self.root):
            return
        self.pi_busy = True
        self.pi_state.configure(text="파이 코드 업데이트 중…", foreground="#b05000")

        def done(res):
            self.pi_busy = False
            if isinstance(res, Exception):
                messagebox.showwarning("파이 코드 업데이트", f"파이와 연결이 안 돼요.\n{res}", parent=self.root)
            else:
                (messagebox.showinfo if res.get("ok") else messagebox.showwarning)(
                    "파이 코드 업데이트", res.get("msg", ""), parent=self.root)
        self._bg(lambda: self._pi_call("POST", "/update", timeout=150), done)

    def pi_setup(self):
        host, user = self.pi_host.get().strip(), self.pi_user.get().strip()
        remote = (f"cd ~/{PI_REPO} && git pull && bash rpi/install_agent.sh; echo; "
                  "read -p '엔터를 누르면 창이 닫혀요 '")
        sshcmd = f'ssh -t {user}@{host} "{remote}"'
        if sys.platform != "win32":
            self._copy(sshcmd)
            messagebox.showinfo("파이 처음 설정", "터미널에 붙여 넣어 실행하세요 (명령을 복사했어요):\n\n" + sshcmd,
                                parent=self.root)
            return
        if not messagebox.askokcancel(
                "파이 처음 설정 (한 번만)",
                "검은 창이 열려요. 그 창에서:\n\n"
                "1. 'Are you sure you want to continue connecting' 이 나오면 yes 입력 → 엔터\n"
                "2. password 를 물으면 파이 비밀번호 입력 → 엔터 (입력해도 글자가 안 보이는 게 정상)\n"
                "3. 한 번 더 물으면 같은 비밀번호\n"
                "4. '✔ 설치 끝'이 나오면 엔터로 창 닫기\n\n"
                "파이가 인터넷에 연결돼 있어야 최신 코드를 받아요 (노트북 핫스팟이 인터넷에 연결된 상태).",
                parent=self.root):
            return
        self.log("> " + sshcmd, "cmd")
        subprocess.Popen(f"cmd /k chcp 65001 >nul & {sshcmd}",
                         creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0))

    def _update_picmd(self):
        name = self.live_name.get().strip() or "walk20"
        self.live_picmd.set(f"cd ~/{PI_REPO} && source .venv/bin/activate && python rpi/record_2d.py --name {name} --live")

    def _copy(self, text):
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.log(f"복사했어요: {text}", "ok")

    def _live_mode_changed(self):
        self.live_mode_cache = self.live_mode.get()
        if self.live_mode.get() == "live":
            self.live_rp.grid_remove()
            self.live_pi.grid()
        else:
            self.live_pi.grid_remove()
            self.live_rp.grid()
        if self.live_mode.get() == "live":
            steps = ("1. 노트북 핫스팟 켜기 → 파이 전원 켜기\n"
                     "2. ① 파이 연결이 '● 파이 연결됨'인지 확인\n"
                     "3. ② [● 녹화 시작] → 첫 점이 뜬 뒤 3초까지 가만히 → 천천히 걷기\n"
                     "4. 핸드폰은 '화면 보기'의 주소로 접속\n"
                     "5. [■ 녹화 끝] → 파일이 data/ 로 들어옴\n"
                     "6. ③ [깨끗한 2D 지도 만들기]\n\n"
                     "처음이면 탭 오른쪽 위 [처음 설정 (한 번만)…]부터 하세요.\n"
                     "와이파이가 끊겨도 파이 녹화 파일은 그대로 저장돼요.")
        else:
            steps = ("1. 재생할 녹화 고르기 (walk17이 가장 잘 된 녹화)\n"
                     "2. [▶ 재생 시작] → 노트북 브라우저가 열려요\n"
                     "3. 핸드폰은 '화면 보기'의 주소로 접속\n"
                     "4. 다른 녹화로 바꾸려면 [실시간 지도 끄기] 후 다시 시작")
        self._set_preview(self.tablive if hasattr(self, "tablive") else None, None, "오늘 순서", steps)

    def live_start(self):
        if self.live_proc is not None:
            return
        if not os.path.exists(absp(LIVE_SCRIPT)):
            messagebox.showwarning("실시간 지도", f"{LIVE_SCRIPT} 파일이 없어요. [업데이트]로 최신 코드를 받아 주세요.",
                                   parent=self.root)
            return
        cmd = [sys.executable, LIVE_SCRIPT, "--no-browser", "--stdin-stop"]
        if self.live_mode.get() == "replay":
            p = self.live_file.get().strip()
            if not p or not os.path.isfile(absp(p)):
                messagebox.showwarning("녹화 파일", "재생할 녹화 파일을 골라 주세요.", parent=self.root)
                return
            try:
                sp = float(self.live_speed.get())
                if sp <= 0:
                    raise ValueError
            except ValueError:
                messagebox.showwarning("입력 확인", "재생 속도에는 0보다 큰 숫자를 넣어 주세요 (예: 1).",
                                       parent=self.root)
                return
            cmd += ["--replay", p]
            if sp != 1:
                cmd += ["--speed", self.live_speed.get().strip()]
            if self.live_loop.get():
                cmd.append("--loop")
        a, b = (v.get().strip() for v in self.live_blind)
        if a or b:
            try:
                float(a), float(b)
            except ValueError:
                messagebox.showwarning("입력 확인", "'몸에 가린 각도'에는 숫자 두 개를 넣어 주세요 (예: 150, 210).",
                                       parent=self.root)
                return
            cmd += ["--blind", a, b]
        self.save_settings()
        self.log("")
        self.log(show_cmd([c for c in cmd if c not in ("--no-browser", "--stdin-stop")]), "cmd")
        env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1", MPLBACKEND="Agg")
        try:
            proc = subprocess.Popen(
                cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.PIPE,
                text=True, encoding="utf-8", errors="replace", env=env,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except OSError as e:
            self.log(f"실행할 수 없어요: {e}", "err")
            return
        self.live_proc = proc
        self.live_open_browser = True
        self.live_url.set("(준비 중…)")
        self.live_url_more.configure(text="")
        self.live_urls = []
        self._live_buttons(True)
        self.live_state.configure(text="켜는 중…", foreground="#b05000")

        def read():
            for line in proc.stdout:
                self.q.put(("live", line.rstrip("\r\n")))
            self.q.put(("live_end", proc.wait()))

        threading.Thread(target=read, daemon=True).start()

    def _live_buttons(self, on):
        self.live_start_btn.configure(state="disabled" if on else "normal")
        self.live_stop_btn.configure(state="normal" if on else "disabled")
        self.live_browser_btn.configure(state="normal" if on else "disabled")

    def _live_line(self, line):
        if line.startswith("IMU_SYNC "):
            if self.pair_phone:
                _, session, n, t, received = line.split()
                if not self.anchors:
                    self.anchor_session = session
                if self.anchor_session == session:
                    self.anchors.setdefault(int(n), (float(t), float(received)))
            return
        self.log(line)
        m = re.search(r"노트북: (http://\S+)", line)
        if m:
            self.live_local_url = m.group(1)
            src = "● 녹화 재생 중" if self.live_mode.get() == "replay" else "● 실시간 지도 켜짐 — 파이 측정값 기다리는 중"
            self.live_state.configure(text=src, foreground="#1b7a1b")
            if self.live_open_browser:
                self.live_open_browser = False
                webbrowser.open(self.live_local_url)
        m = re.search(r"핸드폰: (http://\S+)", line)
        if m:
            self.live_urls.append(m.group(1))
            self.live_url.set(self.live_urls[0])
            if len(self.live_urls) > 1:
                self.live_url_more.configure(text="안 되면: " + ", ".join(self.live_urls[1:]))
        if "새 녹화 받는 중" in line:
            self.live_state.configure(text="● 파이에서 받는 중 — 지도 그리는 중", foreground="#1b7a1b")

    def _live_end(self, code):
        self.live_proc = None
        self._live_buttons(False)
        self.live_state.configure(text="실시간 지도 꺼져 있음", foreground="#777")
        self.live_url.set("(켜면 나와요)")
        self.live_url_more.configure(text="")
        if code not in (0, None) and code > 0:
            self.log(f"✘ 실시간 지도가 오류로 꺼졌어요 (종료 코드 {code}) — 위 로그를 확인하세요", "err")
        else:
            self.log("✔ 실시간 지도 꺼짐", "ok")

    def live_stop(self, wait=False):
        proc = self.live_proc
        if proc is None:
            return
        self.live_state.configure(text="끄는 중…", foreground="#b05000")

        def stop():
            try:
                proc.stdin.close()  # live2d.py --stdin-stop → 저장 파일을 닫고 끝냄
            except OSError:
                pass
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.terminate()

        if wait:
            stop()
        else:
            threading.Thread(target=stop, daemon=True).start()

    # ------------------------------------------------ 2D 탭
    def _imu_box(self, parent, row, mode, walk):
        box = self._card(parent, "스마트폰 보정 · 선택")
        box.grid(row=row, column=0, columnspan=3, sticky="we", pady=(8, 0))
        box.columnconfigure(1, weight=1)
        enabled = tk.BooleanVar()
        phone = tk.StringVar()
        start = tk.StringVar()
        self.imu_fields[mode] = (enabled, phone, start)
        title = "자이로로 회전과 위치 추정 보완" if mode == "2d" else "폰으로 앞뒤·좌우 기울기 보정"
        toggle = ttk.Checkbutton(box, text=title, variable=enabled)
        toggle.grid(row=0, column=0, columnspan=3, sticky="w")
        if mode == "3d":
            self.imu_toggle3d = toggle
            self.imu_box3d = box
        self._file_row(box, 1, "폰 CSV", phone, lambda: find_files(lambda n: n.startswith("phone_")
                       and n.endswith(".csv")), [("센서 기록", "*.csv")])
        ttk.Label(box, text="시작 시차(초)").grid(row=2, column=0, sticky="w")
        entry = ttk.Frame(box)
        entry.grid(row=2, column=1, columnspan=2, sticky="w")
        ttk.Entry(entry, textvariable=start, width=8).pack(side="left")
        self._hint(entry, "  자동 연결 시 비워 두세요.").pack(side="left")
        hint = "라이다 0초일 때의 폰 경과 시간이에요. 보정 결과는 따로 저장해요."
        if mode == "3d":
            hint += " 폰 윗변을 숙인 쪽에 맞춰요. 고정 각도 대신 센서 값을 써요."
            def change_tilt(*_):
                self._mode_changed()
                self._picked_3d()
            enabled.trace_add("write", change_tilt)
        self._hint(box, hint, 445).grid(row=3, column=0, columnspan=3, sticky="w")

        def select_pair(*_):
            phone.set("")
            start.set("")
            enabled.set(mode == "3d" and self.single3d.get())
            if not walk.get().strip():
                return
            try:
                path = Path(absp(walk.get().strip())).with_suffix(".imu.json")
                name = json.loads(path.read_text(encoding="utf-8"))["phone"]
                candidate = path.parent / "phone" / Path(name).name
                if candidate.is_file():
                    phone.set(rel(str(candidate)))
            except (OSError, ValueError, KeyError, TypeError):
                pass

        walk.trace_add("write", select_pair)

    def _imu_args(self, mode, walk):
        enabled, phone, start = self.imu_fields[mode]
        if not enabled.get():
            return []
        path = phone.get().strip()
        if not path or not os.path.isfile(absp(path)):
            if mode == "3d":
                raise ValueError("같이 측정한 LiDAR IMU 폰 CSV를 골라 주세요. gyro와 accel이 모두 필요해요.")
            raise ValueError("같이 측정한 스마트폰 센서 CSV를 골라 주세요.")
        args = ["--imu", path]
        if start.get().strip():
            self._float(start.get(), "시작 시차")
            args += ["--imu-start", start.get().strip()]
        elif not Path(absp(walk)).with_suffix(".imu.json").is_file():
            raise ValueError("시간 연결 파일이 없어요. 라이다 0초일 때의 폰 경과 시간을 넣어 주세요.")
        return args

    def _tab_2d(self):
        if "2d" not in self.opts:
            self.form2d_main = self.form2d_adv = None
            return self._error_tab("2d", "2D 지도")
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="2D 지도")
        f = sf.inner
        f.columnconfigure(1, weight=1)
        ttk.Label(f, text="수평으로 들고 걸은 녹화로 2D 지도와 걸어간 경로를 만들어요 (laptop/slam2d.py).",
                  foreground="#555").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))
        self.file2d = tk.StringVar()
        self._file_row(f, 1, "녹화 파일", self.file2d, self._recordings,
                       [("녹화 파일", "walk*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_2d)

        opts = self.opts["2d"]
        main = [o for o in opts if o["dest"] in MAIN_OPTIONS["2d"]]
        adv = [o for o in opts if o["dest"] not in MAIN_OPTIONS["2d"] and o["dest"] not in HIDDEN["2d"]]
        self.form2d_main = OptionForm(f, main, MAIN_OPTIONS["2d"], MAIN_HINTS)
        self.form2d_main.grid(row=2, column=0, columnspan=3, sticky="we", pady=(6, 0))
        self._imu_box(f, 3, "2d", self.file2d)
        self.adv2d = Collapsible(f, "고급 옵션")
        self.adv2d.grid(row=4, column=0, columnspan=3, sticky="we", pady=(8, 0))
        self.form2d_adv = OptionForm(self.adv2d.body, adv)
        self.form2d_adv.pack(fill="x")

        btns = ttk.Frame(f)
        btns.grid(row=5, column=0, columnspan=3, sticky="w", pady=12)
        b = ttk.Button(btns, text="2D 지도 만들기", style="Run.TButton", command=self.run_2d)
        b.pack(side="left")
        self._compare_button(btns, "2d")
        self.run_buttons.append(b)
        return sf

    def _map_png(self, csv_path):
        base = os.path.splitext(absp(csv_path))[0]
        name = os.path.basename(base)
        for p in (base + "_map.png", os.path.join(os.path.dirname(base), "results", name + "_map.png")):
            if os.path.exists(p):
                return p
        return None

    def _picked_2d(self):
        p = self.file2d.get().strip()
        png = self._map_png(p) if p else None
        if png:
            self._set_preview(self.tab2d, png, "", "이미 만든 지도예요. 다시 만들려면 [2D 지도 만들기]를 누르세요.")

    def _compare(self, mode):
        self.imu_fields[mode][0].set(True)
        if mode == "2d":
            self.run_2d(compare=True)
        else:
            self.run_3d(compare=True)

    def _compare_button(self, parent, mode):
        button = ttk.Button(parent, text="보정 전후 비교", command=lambda: self._compare(mode))
        button.pack(side="left", padx=5)
        self.run_buttons.append(button)

    def run_2d(self, compare=False):
        p = self.file2d.get().strip()
        if not p or not os.path.isfile(absp(p)):
            messagebox.showwarning("녹화 파일", "녹화 파일을 골라 주세요 (walk*.csv).", parent=self.root)
            return
        try:
            args = self.form2d_main.args() + self.form2d_adv.args() + self._imu_args("2d", p)
        except ValueError as e:
            messagebox.showwarning("입력 확인", str(e), parent=self.root)
            return
        cmd = [sys.executable, SCRIPTS["2d"], p] + args + ["--no-show"]
        self.save_settings()
        base = os.path.splitext(absp(p))[0] + ("_imu" if "--imu" in args else "")
        if compare:
            cmd.append("--compare")
        self.run_command(cmd, lambda code, lines: self._done_2d(code, lines, base, compare))

    def _done_2d(self, code, lines, base, compare=False):
        if code != 0:
            return
        summary = next((ln.strip() for ln in lines if "걸은 거리" in ln and "시작-끝 거리" in ln), "")
        warn = [ln.strip() for ln in lines if ln.strip().startswith("⚠")]
        self._set_preview(self.tab2d, base + "_map.png", summary.replace(" | ", "\n"), "\n".join(warn))
        if compare:
            open_in_browser(base + "_compare.html")
        traj = base + "_traj.csv"
        if os.path.exists(traj) and hasattr(self, "poses3d"):
            self.poses3d.set(rel(traj))  # 3D 탭 경로 파일 기본값 = 마지막으로 만든 경로
            self.log(f"3D의 [기존 2D 경로 사용]에서 {rel(traj)}를 쓸 수 있어요.", "ok")

    # ------------------------------------------------ 3D 탭
    def _tab_3d(self):
        if "3d" not in self.opts:
            self.form3d_adv = None
            return self._error_tab("3d", "3D")
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="3D")
        f = sf.inner
        f.columnconfigure(1, weight=1)
        self.single3d = tk.BooleanVar(value=True)
        modes = ttk.Frame(f)
        modes.grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))
        for single, name in [(True, "한 번 걷기 · 폰 + 라이다"), (False, "기존 2D 경로 사용")]:
            ttk.Radiobutton(modes, text=name, variable=self.single3d, value=single,
                            command=self._switch_3d).pack(side="left", padx=3)
        self.file3d = tk.StringVar()
        self.poses3d = tk.StringVar()
        self._file_row(f, 1, "기울인 녹화", self.file3d, self._recordings,
                       [("녹화 파일", "walk*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_3d)
        self.route_box = ttk.Frame(f)
        self.route_box.grid(row=2, column=0, columnspan=3, sticky="we")
        self.route_box.columnconfigure(1, weight=1)
        self._file_row(self.route_box, 0, "위치(경로) 파일", self.poses3d, self._trajs,
                       [("경로 파일", "*_traj.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")])
        self.single_hint = self._hint(f, "수평 녹화 없이 기울인 파일과 같은 때의 LiDAR IMU 기록으로 "
                                      "경로를 추정해요. 폰 윗변을 숙인 방향에 맞추세요.", 460)
        self.single_hint.grid(row=3, column=0, columnspan=3, sticky="w")

        # 높이 정하는 방법
        self.mode3d = tk.StringVar(value="ceiling")
        box = ttk.LabelFrame(f, text="높이 정하는 방법", padding=8)
        box.grid(row=4, column=0, columnspan=3, sticky="we", pady=(10, 0))
        box.columnconfigure(3, weight=1)
        ttk.Radiobutton(box, text="천장 높이로 계산", value="ceiling", variable=self.mode3d,
                        command=self._mode_changed).grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(box, text="천장 높이").grid(row=1, column=1, sticky="w", padx=(20, 6))
        self.ceiling3d = tk.StringVar()
        self.ceil_entry = ttk.Entry(box, textvariable=self.ceiling3d, width=8)
        self.ceil_entry.grid(row=1, column=2, sticky="w")
        ttk.Label(box, text="m  — 바닥과 천장까지의 거리로 높이를 추정해요",
                  foreground="#555").grid(row=1, column=3, sticky="w", padx=4)
        ttk.Radiobutton(box, text="높이·기울기 직접 입력", value="direct", variable=self.mode3d,
                        command=self._mode_changed).grid(row=2, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(box, text="라이다 높이").grid(row=3, column=1, sticky="w", padx=(20, 6))
        self.height3d = tk.StringVar(value="2.0")
        self.height_entry = ttk.Entry(box, textvariable=self.height3d, width=8)
        self.height_entry.grid(row=3, column=2, sticky="w")
        ttk.Label(box, text="m  — 바닥에서 라이다까지", foreground="#555").grid(row=3, column=3, sticky="w", padx=4)
        ttk.Label(box, text="기울기").grid(row=4, column=1, sticky="w", padx=(20, 6))
        self.tilt3d = tk.StringVar()
        self.tilt_entry = ttk.Entry(box, textvariable=self.tilt3d, width=8)
        self.tilt_entry.grid(row=4, column=2, sticky="w")
        self.angle_hint = ttk.Label(box, foreground="#b05000", font=self.bold_font)
        self.angle_hint.grid(row=4, column=3, sticky="w", padx=4)

        # 숙인 방향
        self.down3d = tk.StringVar(value="0")
        dbox = ttk.LabelFrame(f, text="아래로 숙인 쪽", padding=8)
        dbox.grid(row=5, column=0, columnspan=3, sticky="we", pady=(10, 0))
        ttk.Radiobutton(dbox, text="라이다 0° 표시(삼각형) 쪽  (--down 0)", value="0",
                        variable=self.down3d).pack(anchor="w")
        ttk.Radiobutton(dbox, text="반대쪽  (--down 180)", value="180", variable=self.down3d).pack(anchor="w")
        ttk.Label(dbox, text="3D가 거꾸로 보이거나 천장 높이가 이상하면 이것을 바꿔 보세요.",
                  foreground="#555").pack(anchor="w")

        # 위치 맞추기
        self.align_box = abox = ttk.Frame(f)
        abox.grid(row=6, column=0, columnspan=3, sticky="we", pady=(10, 0))
        ttk.Label(abox, text="위치 맞추기", font=self.bold_font).pack(side="left", padx=(0, 8))
        align_opt = next((o for o in self.opts["3d"] if o["dest"] == "align"), None)
        choices = (align_opt or {}).get("choices") or ["stretch", "time"]
        self.align_values = [ALIGN_TEXT.get(c, c) for c in choices]
        self.align3d = tk.StringVar(value=ALIGN_TEXT.get("stretch", self.align_values[0]))
        ttk.Combobox(abox, textvariable=self.align3d, values=self.align_values, state="readonly",
                     width=34).pack(side="left")

        # 고급 옵션 (자동)
        adv = [o for o in self.opts["3d"] if o["dest"] not in MAIN_OPTIONS["3d"] and o["dest"] not in HIDDEN["3d"]]
        self._imu_box(f, 7, "3d", self.file3d)
        self.adv3d = Collapsible(f, "고급 옵션 (거리 범위와 점 간격 등)")
        self.adv3d.grid(row=8, column=0, columnspan=3, sticky="we", pady=(10, 0))
        self.form3d_adv = OptionForm(self.adv3d.body, adv)
        self.form3d_adv.pack(fill="x")
        self.legacy_widgets = [widget for row, option in enumerate(adv)
                               if option["dest"] not in SINGLE_OPTIONS
                               for widget in self.form3d_adv.grid_slaves(row=row)]

        btns = ttk.Frame(f)
        btns.grid(row=9, column=0, columnspan=3, sticky="w", pady=12)
        b = ttk.Button(btns, text="3D 만들기", style="Run.TButton", command=self.run_3d)
        b.pack(side="left")
        self.run_buttons.append(b)
        self._compare_button(btns, "3d")
        self.viewer_btn = ttk.Button(btns, text="3D 뷰어 열기", command=self.open_viewer, state="disabled")
        self.viewer_btn.pack(side="left", padx=8)
        self._mode_changed()
        return sf

    def _switch_3d(self):
        single = self.single3d.get()
        for box in (self.route_box, self.align_box):
            box.grid_remove() if single else box.grid()
        self.single_hint.grid() if single else self.single_hint.grid_remove()
        self.imu_box3d.configure(text="스마트폰 센서 · 필수" if single else "스마트폰 보정 · 선택")
        self.imu_toggle3d.configure(state="disabled" if single else "normal",
                                    text="폰과 라이다로 경로와 기울기 추정" if single else "폰으로 앞뒤·좌우 기울기 보정")
        for widget in self.legacy_widgets:
            widget.grid_remove() if single else widget.grid()
        self.imu_fields["3d"][0].set(single)
        self._mode_changed()
        self._picked_3d()

    def _mode_changed(self):
        ceil = self.mode3d.get() == "ceiling"
        self.ceil_entry.configure(state="normal" if ceil else "disabled")
        self.height_entry.configure(state="disabled" if ceil else "normal")
        use_phone = self.imu_fields["3d"][0].get()
        self.angle_hint.configure(text="폰으로 자동 측정해요." if use_phone else
                                  "°  수평 기준 (수직에서 25°면 65°). 비우면 자동 계산")
        self.tilt_entry.configure(state="disabled" if ceil or use_phone else "normal")

    def _html_3d(self):
        p = self.file3d.get().strip()
        suffix = "_single" if self.single3d.get() else "_imu" if self.imu_fields["3d"][0].get() else ""
        return os.path.splitext(absp(p))[0] + suffix + "_3d.html" if p else None

    def _picked_3d(self):
        html = self._html_3d()
        has = bool(html and os.path.exists(html))
        self.viewer_btn.configure(state="normal" if has else "disabled")
        png = html[:-5] + ".png" if html else None
        if png and os.path.exists(png):
            self._set_preview(self.tab3d, png, "", "이미 만든 3D예요. [3D 뷰어 열기]로 돌려 볼 수 있어요.")

    def open_viewer(self):
        html = self._html_3d()
        if html and os.path.exists(html):
            open_in_browser(html)
        else:
            messagebox.showinfo("3D 뷰어", "아직 3D를 만들지 않았어요. [3D 만들기]를 먼저 누르세요.", parent=self.root)

    def _float(self, text, name):
        try:
            return float(text)
        except ValueError:
            raise ValueError(f"'{name}' 칸에는 숫자를 넣어 주세요 (지금: {text})")

    def run_3d(self, compare=False):
        p, poses = self.file3d.get().strip(), self.poses3d.get().strip()
        if not p or not os.path.isfile(absp(p)):
            messagebox.showwarning("기울인 녹화", "기울여서 찍은 녹화 파일을 골라 주세요.", parent=self.root)
            return
        single = self.single3d.get()
        if not single and (not poses or not os.path.isfile(absp(poses))):
            messagebox.showwarning("위치(경로) 파일",
                                   "위치(경로) 파일(*_traj.csv)을 골라 주세요.\n"
                                   "없으면 2D 탭에서 같은 코스를 수평으로 걸은 녹화로 먼저 지도를 만드세요.",
                                   parent=self.root)
            return
        try:
            args = [] if single else ["--poses", poses]
            if self.mode3d.get() == "ceiling":
                c = self.ceiling3d.get().strip()
                if not c:
                    raise ValueError("천장 높이(m)를 넣어 주세요. 모르면 '높이·기울기 직접 입력'을 고르세요.")
                if self._float(c, "천장 높이") <= 0:
                    raise ValueError("천장 높이는 0보다 커야 해요.")
                args += ["--ceiling", c]  # --height/--tilt와 같이 넘기지 않음
            else:
                h = self.height3d.get().strip() or "2.0"
                if self._float(h, "라이다 높이") <= 0:
                    raise ValueError("라이다 높이는 0보다 커야 해요.")
                t = "" if self.imu_fields["3d"][0].get() else self.tilt3d.get().strip()
                if t:
                    tv = self._float(t, "기울기")
                    if not 0 < tv < 90:
                        raise ValueError("기울기는 수평 기준 0~90° 사이로 넣어 주세요.\n"
                                         "(수직에서 25°라면 90 − 25 = 65°)")
                args += ["--height", h, "--tilt", t or "auto"]
            args += ["--down", self.down3d.get()]
            align = next((c for c, txt in ALIGN_TEXT.items() if txt == self.align3d.get()), self.align3d.get())
            if not single and align != "stretch":
                args += ["--align", align]
            allowed = SINGLE_OPTIONS if single else None
            args += self.form3d_adv.args(allowed) + self._imu_args("3d", p)
            if "--imu" in args and "--phone" in args:
                raise ValueError("고급 옵션의 이전 핸드폰 각도 파일을 비워 주세요.")
        except ValueError as e:
            messagebox.showwarning("입력 확인", str(e), parent=self.root)
            return
        cmd = [sys.executable, SCRIPTS["3d"], p] + args
        self.save_settings()
        self.viewer_btn.configure(state="disabled")
        base = os.path.splitext(absp(p))[0] + ("_single" if single else "_imu" if "--imu" in args else "")
        if compare:
            cmd.append("--compare")
        self.run_command(cmd, lambda code, lines: self._done_3d(code, lines, base, compare))

    def _done_3d(self, code, lines, base, compare=False):
        self._picked_3d()
        if code != 0:
            return
        main = next((ln.strip() for ln in lines if ln.startswith("높이 ") and "기울기" in ln), "")
        m = next((re.search(r"천장 높이 약 [\d.]+ ?m", ln) for ln in lines if ln.startswith("확인용:")), None)
        summary = "\n".join(x for x in [main.split(", 숙인")[0], m.group(0) if m else ""] if x)
        warn = [ln.strip() for ln in lines if ln.strip().startswith("⚠")]
        hint = "실제 천장과 많이 다르면 '아래로 숙인 쪽'을 바꿔 보세요."
        base += "_3d"
        if compare:
            open_in_browser(base + "_compare.html")
        self._set_preview(self.tab3d, base + ".png", summary, "\n".join([hint] + warn))

    # ------------------------------------------------ 결과 탭
    def _tab_results(self):
        f = ttk.Frame(self.nb, padding=8)
        self.nb.add(f, text="결과")
        ttk.Label(f, text="팀원과 3D를 공유하려면 _3d.html을 깃허브 docs/3d 폴더에 올리세요 "
                  "(Add file → Upload files).", foreground="#555", wraplength=600).pack(anchor="w")
        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=6)
        ttk.Button(bar, text="새로 고침", command=self.refresh_results).pack(side="left")
        ttk.Button(bar, text="폴더 열기", command=self.open_result_folder).pack(side="left", padx=6)
        ttk.Label(bar, text="두 번 누르기: 그림은 미리보기, html은 브라우저, csv는 탐색기", foreground="#555").pack(
            side="left", padx=6)
        cols = ("name", "kind", "time", "folder")
        tv = ttk.Treeview(f, columns=cols, show="headings", selectmode="browse")
        for c, t, w in zip(cols, ("파일 이름", "종류", "수정 시각", "폴더"), (200, 100, 140, 180)):
            tv.heading(c, text=t)
            tv.column(c, width=w, anchor="w")
        sb = ttk.Scrollbar(f, command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        tv.pack(fill="both", expand=True)
        tv.bind("<Double-1>", self._open_result)
        self.results = tv
        return f

    def refresh_results(self):
        import time
        tv = self.results
        tv.delete(*tv.get_children())
        items = []
        for d in SEARCH_DIRS:
            for dirpath, _, files in os.walk(os.path.join(ROOT, d)):
                for fn in files:
                    kind = next((k for suf, k in RESULT_KINDS if fn.lower().endswith(suf)), None)
                    if kind:
                        p = os.path.join(dirpath, fn)
                        items.append((os.path.getmtime(p), p, fn, kind))
        for mt, p, fn, kind in sorted(items, reverse=True):  # 최신이 위
            tv.insert("", "end", iid=p, values=(fn, kind, time.strftime("%Y-%m-%d %H:%M", time.localtime(mt)),
                                                rel(os.path.dirname(p))))

    def _open_result(self, _e=None):
        sel = self.results.selection()
        if not sel:
            return
        p = sel[0]
        if not os.path.exists(p):
            self.refresh_results()
            return
        if p.lower().endswith(".png"):
            self._set_preview(self.tabres, p, os.path.basename(p), "")
        elif p.lower().endswith(".html"):
            open_in_browser(p)
        else:
            reveal_file(p)

    def open_result_folder(self):
        sel = self.results.selection()
        folder = os.path.dirname(sel[0]) if sel else os.path.join(ROOT, "recordings")
        if not os.path.isdir(folder):
            folder = ROOT
        open_path(folder)

    # ------------------------------------------------ 미리보기
    def _set_preview(self, tab, path, summary, hint):
        if tab is None:
            return
        self.tab_preview[str(tab)] = (path, summary, hint)
        if self.nb.select() == str(tab):
            self.preview.show(path, summary, hint)

    def _on_tab(self, _e=None):
        cur = self.nb.select()
        if cur == str(self.tabres):
            self.refresh_results()
        self.preview.show(*self.tab_preview.get(cur, (None, "", "")))

    # ------------------------------------------------ 로그
    def log(self, text, tag=None):
        if tag is None and text.lstrip().startswith("⚠"):
            tag = "warn"
        t = self.logtext
        t.configure(state="normal")
        t.insert("end", text + "\n", tag or ())
        t.see("end")
        t.configure(state="disabled")

    def clear_log(self):
        self.logtext.configure(state="normal")
        self.logtext.delete("1.0", "end")
        self.logtext.configure(state="disabled")

    # ------------------------------------------------ 실행기 (별도 스레드)
    def _set_busy(self, busy, text=""):
        self.busy = busy
        for b in self.run_buttons:
            b.configure(state="disabled" if busy else "normal")
        self.status.configure(text=text)

    def run_task(self, title, func, done):
        """func(emit) → 종료 코드. 별도 스레드에서 돌리고, 출력은 한 줄씩 로그로."""
        if self.busy:
            return
        self.run_lines = []
        self._set_busy(True, "실행 중…")

        def emit(line):
            self.q.put(("line", line))

        def work():
            try:
                code = func(emit)
            except Exception:
                emit(traceback.format_exc().rstrip())
                code = 1
            self.q.put(("done", code, done))

        if title:
            self.log("")
            self.log(title, "cmd")
        threading.Thread(target=work, daemon=True).start()

    def run_command(self, cmd, done=None):
        def func(emit):
            env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1", MPLBACKEND="Agg")
            try:
                self.proc = subprocess.Popen(
                    cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                    text=True, encoding="utf-8", errors="replace", env=env,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            except OSError as e:
                emit(f"실행할 수 없어요: {e}")
                return 1
            for line in self.proc.stdout:
                line = line.rstrip("\r\n")
                if "\r" in line:  # 진행 표시가 \r로 덮어쓰는 경우 마지막 것만
                    line = line.split("\r")[-1]
                emit(line)
            code = self.proc.wait()
            self.proc = None
            return code

        self.run_task(show_cmd(cmd), func, done)

    def _poll(self):
        try:
            while True:
                item = self.q.get_nowait()
                if item[0] == "ui":
                    item[1](item[2])
                elif item[0] == "live":
                    self._live_line(item[1])
                elif item[0] == "live_end":
                    self._live_end(item[1])
                elif item[0] == "line":
                    self.run_lines.append(item[1])
                    self.log(item[1])
                else:
                    self._finish(item[1], item[2])
        except queue.Empty:
            pass
        self.root.after(80, self._poll)

    def _finish(self, code, done):
        self._set_busy(False)
        lines = list(self.run_lines)
        if code == 0:
            self.log("✔ 끝 (성공)", "ok")
        elif code != NO_INTERNET:
            self.log(f"✘ 실패 (종료 코드 {code}) — 마지막 20줄:", "err")
            for ln in lines[-20:]:
                self.log(ln, "err")
        if done:
            try:
                done(code, lines)
            except Exception:
                self.log(traceback.format_exc().rstrip(), "err")
        if code != 0 and code != NO_INTERNET and not self._quiet_fail:
            messagebox.showerror("실행 실패", "실행 실패 — 로그를 확인하세요", parent=self.root)
        self._quiet_fail = False

    # ------------------------------------------------ 업데이트
    def on_update(self):
        if self.busy:
            return
        if self.phone_stop is not None:
            messagebox.showinfo("업데이트", "[스마트폰 센서]에서 센서 저장을 먼저 끝내 주세요.", parent=self.root)
            return
        use_git = os.path.isdir(os.path.join(ROOT, ".git")) and shutil.which("git")
        how = "git pull로" if use_git else "깃허브 ZIP을 받아서"
        if not messagebox.askyesno(
                "업데이트", f"{how} 최신 코드를 받아요.\n\n"
                "코드(laptop, rpi, chungmi, docs 등)만 바뀌고,\n"
                "녹화 파일(data/, recordings/)과 config.yaml은 그대로예요.\n\n계속할까요?", parent=self.root):
            return
        if use_git:
            self.run_command(["git", "pull"], self._done_git)
        else:
            self.run_task("> 업데이트 (ZIP 내려받기)", zip_update, self._done_zip)

    def _done_git(self, code, lines):
        text = "\n".join(lines)
        if code != 0:
            if re.search(r"resolve host|unable to access|Could not read from remote|timed out", text, re.I):
                self._quiet_fail = True
                messagebox.showwarning("업데이트", "인터넷 연결을 확인하세요.", parent=self.root)
            return
        if re.search(r"Already up to date|이미 업데이트", text, re.I):
            messagebox.showinfo("업데이트", "이미 최신 코드예요.", parent=self.root)
        else:
            messagebox.showinfo("업데이트", "업데이트 완료 — GUI를 다시 켜 주세요", parent=self.root)

    def _done_zip(self, code, lines):
        if code == NO_INTERNET:
            messagebox.showwarning("업데이트", "인터넷 연결을 확인하세요.\n(아무 파일도 바꾸지 않았어요)",
                                   parent=self.root)
        elif code == 0:
            messagebox.showinfo("업데이트", "업데이트 완료 — GUI를 다시 켜 주세요", parent=self.root)

    # ------------------------------------------------ 설정 기억
    def _load_tab_settings(self):
        s = self.settings
        tl = s.get("live") or {}
        if tl.get("mode") in ("live", "replay"):
            self.live_mode.set(tl["mode"])
            self._mode_prev = tl["mode"]
        for key, var in (("name", self.live_name), ("file", self.live_file), ("speed", self.live_speed),
                         ("pi_host", self.pi_host), ("pi_user", self.pi_user)):
            if tl.get(key):
                var.set(tl[key])
        self.live_loop.set(tl.get("loop", True))
        for v, val in zip(self.live_blind, tl.get("blind") or ["", ""]):
            v.set(val)
        self._live_mode_changed()
        t2 = s.get("2d") or {}
        if self.form2d_main is not None:
            self.file2d.set(t2.get("file", ""))
            self.form2d_main.set_values(t2.get("main"))
            self.form2d_adv.set_values(t2.get("adv"))
            self.adv2d.toggle(t2.get("adv_open", False))
            self._picked_2d()
        t3 = s.get("3d") or {}
        if self.form3d_adv is not None:
            self.file3d.set(t3.get("file", ""))
            self.poses3d.set(t3.get("poses", ""))
            if t3.get("mode") in ("ceiling", "direct"):
                self.mode3d.set(t3["mode"])
            self.ceiling3d.set(t3.get("ceiling", ""))
            self.height3d.set(t3.get("height", "2.0"))
            self.tilt3d.set(t3.get("tilt", ""))
            if t3.get("down") in ("0", "180"):
                self.down3d.set(t3["down"])
            if t3.get("align") in self.align_values:
                self.align3d.set(t3["align"])
            self.form3d_adv.set_values(t3.get("adv"))
            self.adv3d.toggle(t3.get("adv_open", False))
            self.single3d.set(t3.get("single", True))
            self._switch_3d()
        self._on_tab()

    def save_settings(self):
        s = self.settings
        s["geometry"] = self.root.geometry()
        s["live"] = {"mode": self.live_mode.get(), "name": self.live_name.get(), "file": self.live_file.get(),
                     "speed": self.live_speed.get(), "loop": self.live_loop.get(),
                     "pi_host": self.pi_host.get(), "pi_user": self.pi_user.get(),
                     "blind": [v.get() for v in self.live_blind]}
        if self.form2d_main is not None:
            s["2d"] = {"file": self.file2d.get(), "main": self.form2d_main.values(),
                       "adv": self.form2d_adv.values(), "adv_open": self.adv2d.open.get()}
        if self.form3d_adv is not None:
            s["3d"] = {"single": self.single3d.get(), "file": self.file3d.get(), "poses": self.poses3d.get(), "mode": self.mode3d.get(),
                       "ceiling": self.ceiling3d.get(), "height": self.height3d.get(), "tilt": self.tilt3d.get(),
                       "down": self.down3d.get(), "align": self.align3d.get(),
                       "adv": self.form3d_adv.values(), "adv_open": self.adv3d.open.get()}
        try:
            with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
                json.dump(s, f, ensure_ascii=False, indent=2)
        except OSError:
            pass

    def on_close(self):
        if self.pi_recording and self.pi_ok:
            ans = messagebox.askyesnocancel("닫기", "파이가 아직 녹화 중이에요.\n녹화를 끝내고 닫을까요?\n\n"
                                            "(아니요: 녹화는 파이에서 계속돼요. 나중에 GUI를 다시 켜서 [녹화 끝])",
                                            parent=self.root)
            if ans is None:
                return
            if ans:
                try:
                    self._pi_call("POST", "/stop", timeout=25)
                except Exception:
                    pass
        if self.phone_stop is not None:
            self.phone_stop.set()
        self.closing = True
        self.live_stop(wait=True)
        proc = self.proc
        if proc is not None and proc.poll() is None:  # 실행 중이면 끝내고 닫기
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.save_settings()
        self.root.destroy()


def main():
    if sys.platform == "win32":
        try:  # 고해상도 화면에서 글씨가 흐리지 않게
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
