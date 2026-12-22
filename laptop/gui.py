"""
청미프 라이다 도구 — 실시간 지도 → 2D 지도 만들기 → 3D 만들기 → 결과 보기 → 코드 업데이트를 한 창에서 (노트북)

  python laptop/gui.py        (또는 저장소 폴더의 run_gui.bat 더블클릭)

하는 일
  - 스마트폰 센서 화면에서 phyphox 측정값을 별도 CSV로 기록한다.
  - 지도 계산은 하지 않는다. laptop/slam2d.py, laptop/tilt3d.py, laptop/live2d.py를 "실행만" 한다.
  - 실행할 때 로그 첫 줄에 실제 명령어를 찍는다 → GUI 없이도 같은 결과를 낼 수 있음 (보고서에 그대로 옮기기)
  - 옵션 칸은 각 스크립트의 build_parser()를 읽어 자동으로 만든다 (laptop/gui_options.py)
  - 녹화 파일(장소_센서_기울기_날짜시간_회차.csv, walk*.csv), data/, recordings/, config.yaml은 지우거나 덮어쓰지 않는다

설계서: docs/GUI_DESIGN.md
"""
import io
import json
import math
import os
import queue
import re
import filecmp
import shutil
import subprocess
import sys
import threading
import time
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

try:
    import numpy as np  # 3D 실시간 지도 그리기에만 씀 (없어도 GUI는 켜져서 설치 안내를 보여줌)
except ImportError:
    np = None
import tkinter.font as tkfont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)
import phyphox
import github_upload  # noqa: E402
import github_download  # noqa: E402
import gui_options  # noqa: E402
try:
    from chungmi import naming  # noqa: E402
except Exception:  # pyyaml이 없으면 GUI는 켜지게 (이름 규칙만 못 씀)
    naming = None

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
    "start": "녹화 초반을 뺄 때",
    "end": "",
    "blind": "가슴 앞에 들었을 때 예: 150, 210",
}
# 화면에 칸을 만들지 않는 옵션 (GUI가 알아서 정함)
HIDDEN = {"2d": {"file", "no_show", "imu", "imu_start", "compare"}, "3d": {"file", "show", "imu", "imu_start", "compare", "auto_height"}}

SINGLE_OPTIONS = {"min_range", "max_range", "voxel"}
ALIGN_TEXT = {"stretch": "stretch — 다른 녹화에서 경로를 빌려옴", "time": "time — 같은 순간 기록"}

RESULT_KINDS = [("_compare.html", "보정 전후 비교"), ("_map.png", "2D 지도 그림"), ("_3d.html", "3D 뷰어"), ("_3d.png", "3D 그림"), ("_traj.csv", "경로")]

# 업데이트(ZIP)할 때 복사하는 것. config.yaml, data/, recordings/, gui_settings.json은 복사 안 함
UPDATE_DIRS = ("laptop", "rpi", "chungmi", "docs")
UPDATE_FILES = ("README.md", "CLAUDE.md", "AGENTS.md", "run_gui.bat", "run_live.bat")

WARN_BG = "#fff3b0"
ERR_FG = "#c00000"
# 녹화 화면의 실시간 지도 색 (핸드폰 화면 live_view.html과 비슷하게)
HEIGHT_LUT = None if np is None else np.array([[48, 18, 59], [70, 107, 227], [41, 187, 236], [49, 242, 153], [163, 253, 61],
                       [237, 208, 58], [251, 128, 34], [208, 47, 5], [122, 4, 3]], dtype=float)


def height_colors(f):
    """0~1 높이 비율 → RGB (바닥 보라·파랑 → 천장 빨강)"""
    f = np.clip(np.asarray(f, float), 0, 1) * (len(HEIGHT_LUT) - 1)
    i = np.minimum(f.astype(int), len(HEIGHT_LUT) - 2)
    w = (f - i)[:, None]
    return (HEIGHT_LUT[i] * (1 - w) + HEIGHT_LUT[i + 1] * w).astype(np.uint8)


MAP_BG, MAP_PT, MAP_PATH, MAP_DIM, MAP_BAD = "#15181D", "#5FB3FF", "#FFB547", "#C9CED6", "#FF6B5E"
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
    """걸으면서 녹화한 파일인지 (옛 walk*.csv + 새 장소_센서_기울기_날짜시간_회차, 결과 제외)"""
    if naming is not None:
        return naming.is_walk_recording(name)
    n = name.lower()
    return n.startswith("walk") and n.endswith(".csv") and not re.search(r"_(map|traj|3d|features)\.csv$", n)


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
    if naming is not None and naming.is_any_recording(parts[-1]):  # 새 이름 녹화도 안 건드림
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

        self.gh_auto = tk.BooleanVar(value=bool(self.settings.get("github_auto", True)))
        self.gh_results = tk.BooleanVar(value=bool(self.settings.get("github_results", False)))
        self.gh_busy = self.gh_again = False
        self.gh_live_path = None
        self.gh_cancel = threading.Event()
        self.gh_getting = False
        self.gh_files = (0, None)  # 깃허브 파일 목록 (받은 시각, 목록)
        self._build()
        self._load_tab_settings()
        root.after(5000, self._gh_tick)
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
        self.title_font = tkfont.Font(family=base["family"], size=17, weight="bold")
        st = ttk.Style()
        st.layout("Hidden.TNotebook.Tab", [])  # 탭 글자 숨김: 화면은 버튼으로 바꿈
        st.configure("Rec.Treeview", rowheight=34, font=self.log_font)
        st.configure("Rec.Treeview.Heading", font=self.bold_font)
        st.configure("Link.TButton", relief="flat")
        st.configure("Run.TButton", font=self.bold_font, padding=(14, 6))
        st.configure("Big.TButton", font=self.bold_font, padding=(18, 9))
        st.configure("Seg.Toolbutton", font=self.bold_font, padding=(14, 7))
        st.configure("Card.TLabelframe.Label", font=self.bold_font, foreground="#1a4fa0")

    def _build(self):
        top = ttk.Frame(self.root, padding=(12, 8))
        top.pack(fill="x")
        ttk.Label(top, text="청미프 라이다 도구", font=self.big_font).pack(side="left")
        self.hdr_pi = ttk.Label(top, text="● 파이 확인 중", foreground="#777")
        self.hdr_pi.pack(side="left", padx=(18, 0))
        self.hdr_phone = ttk.Label(top, text="○ 핸드폰 센서 안 씀", foreground="#666")
        self.hdr_phone.pack(side="left", padx=(14, 0))
        self.update_btn = ttk.Button(top, text="업데이트", command=self.on_update)
        self.update_btn.pack(side="right")
        self.run_buttons.append(self.update_btn)
        ttk.Button(top, text="처음 설정…", command=self.open_setup).pack(side="right", padx=6)
        self.status = ttk.Label(top, text="", foreground="#b05000", font=self.bold_font)
        self.status.pack(side="right", padx=12)
        ttk.Separator(self.root).pack(fill="x")
        self._build_log()

        self.body = ttk.Frame(self.root)
        self.body.pack(fill="both", expand=True)
        self.imu_fields = {}
        self.anchors = {}
        self.pair_phone = None
        self.phone_state = tk.StringVar(value="센서 연결 전")
        self.guide = self.anchor_session = None
        self.readings = {}
        self.signal_time = None

        # 작업 화면 (2D·3D·결과·스마트폰): 탭 글자는 숨기고 버튼으로 오감
        self.page_work = ttk.Frame(self.body, padding=(12, 8, 12, 0))
        wbar = ttk.Frame(self.page_work)
        wbar.pack(fill="x", pady=(0, 8))
        self.work_back_btn = ttk.Button(wbar, text="← 녹화 목록", command=self._work_back)
        self.work_back_btn.pack(side="left")
        self.work_title = ttk.Label(wbar, text="", font=self.big_font)
        self.work_title.pack(side="left", padx=12)
        hpane = ttk.PanedWindow(self.page_work, orient="horizontal")
        hpane.pack(fill="both", expand=True)
        self.nb = ttk.Notebook(hpane, style="Hidden.TNotebook")
        hpane.add(self.nb, weight=3)
        pv = ttk.LabelFrame(hpane, text="미리보기")
        hpane.add(pv, weight=2)
        self.preview = Preview(pv, self.big_font)
        self.preview.pack(fill="both", expand=True)

        def first_split(_e):  # 처음 보일 때 한 번: 왼쪽 입력 55%, 오른쪽 미리보기 45%
            hpane.unbind("<Map>")
            self.root.after(50, lambda: hpane.sashpos(0, int(hpane.winfo_width() * 0.55)))
        hpane.bind("<Map>", first_split)

        self.page_rec = self._page_record(self.body)
        self.tab2d = self._tab_2d()
        self.tab3d = self._tab_3d()
        self.tabres = self._tab_results()
        self.tabphone = self._tab_phone()
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab)
        self.page_home = self._page_home(self.body)
        self.page = None
        self.work_back = "home"
        self.show_page("home")
        self.root.after(500, self._map_tick)

    def _build_log(self):
        """맨 아래 실행 기록: 평소에는 마지막 한 줄만, 펼치면 전체"""
        foot = ttk.Frame(self.root, padding=(12, 4))
        foot.pack(side="bottom", fill="x")
        self.log_toggle = ttk.Button(foot, text="실행 기록 펼치기", command=self.toggle_log)
        self.log_toggle.pack(side="left")
        self.log_clear_btn = ttk.Button(foot, text="로그 지우기", command=self.clear_log)  # 기록을 펼쳤을 때만 보임
        self.log_last = ttk.Label(foot, text="", foreground="#555")
        self.log_last.pack(side="left", padx=10, fill="x", expand=True)
        self.logbox = ttk.Frame(self.root, padding=(12, 0))
        self.logtext = tk.Text(self.logbox, height=9, wrap="word", font=self.log_font, state="disabled")
        sb = ttk.Scrollbar(self.logbox, command=self.logtext.yview)
        self.logtext.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.logtext.pack(fill="both", expand=True)
        self.logtext.tag_configure("cmd", font=self.bold_font, foreground="#1a4fa0")
        self.logtext.tag_configure("warn", background=WARN_BG)
        self.logtext.tag_configure("err", foreground=ERR_FG)
        self.logtext.tag_configure("ok", foreground="#1b7a1b")
        self.log_open = False

    def toggle_log(self, show=None):
        self.log_open = (not self.log_open) if show is None else show
        if self.log_open:
            self.logbox.pack(side="bottom", fill="x", before=self.body)
            self.log_toggle.configure(text="실행 기록 접기")
            self.log_clear_btn.pack(side="right")
            self.logtext.see("end")
        else:
            self.logbox.pack_forget()
            self.log_toggle.configure(text="실행 기록 펼치기")
            self.log_clear_btn.pack_forget()

    # ------------------------------------------------ 화면 바꾸기
    def show_page(self, name):
        pages = {"home": self.page_home, "record": self.page_rec, "work": self.page_work}
        for p in pages.values():
            p.pack_forget()
        pages[name].pack(fill="both", expand=True)
        self.page = name
        if name == "home":
            self.refresh_home()
        elif name == "record":
            self._map_redraw(refit=True)

    def goto(self, tab):
        """2D·3D·결과·스마트폰 화면으로 (돌아가기 버튼은 온 곳으로)"""
        if self.page != "work":
            self.work_back = self.page or "home"
        self.show_page("work")
        self.nb.select(tab)
        self._on_tab()

    def _work_back(self):
        self.show_page(self.work_back)

    # ------------------------------------------------ 공용: 파일 고르기 줄
    def _file_row(self, parent, row, label, var, values_fn, filetypes, on_pick=None, width=40,
                  kinds=github_download.RECORDING_KINDS):
        ttk.Label(parent, text=label, font=self.bold_font).grid(row=row, column=0, sticky="w", pady=3)
        cb = ttk.Combobox(parent, textvariable=var, values=values_fn(), width=width)
        cb.grid(row=row, column=1, sticky="we", pady=3)
        cb.configure(postcommand=lambda: cb.configure(values=values_fn()))

        def picked(p):
            var.set(rel(p))
            if on_pick:
                on_pick()

        def browse():
            self.gh_pick(kinds, picked, ext=".csv", filetypes=filetypes)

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
        # 깃허브에서 받거나 직접 고른 녹화는 이름이 규칙과 달라도(ptest5, live_…) 계속 보여 준다.
        names.update(p for p in self.settings.get("picked_recordings", []) if os.path.isfile(absp(p)))
        return sorted(names)

    def _remember_recording(self, path):
        seen = self.settings.setdefault("picked_recordings", [])
        if rel(path) not in seen:
            seen.append(rel(path))

    def _trajs(self):
        return find_files(lambda f: f.lower().endswith("_traj.csv"), self.settings.get("last_dir"))

    def _error_tab(self, key, title):
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text=title)
        ttk.Label(sf.inner, text=f"{SCRIPTS[key]}를 읽지 못해서 이 화면을 쓸 수 없어요.\n\n{self.opt_err[key]}\n\n"
                  "오른쪽 위 [업데이트] 버튼으로 최신 코드를 받은 뒤 GUI를 다시 켜 보세요.\n"
                  "패키지가 없다는 오류면: pip install -r requirements_laptop.txt",
                  foreground=ERR_FG, wraplength=600, justify="left").pack(anchor="w")
        return sf

    # ------------------------------------------------ 공용: 카드·안내 글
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
        self._hint(c, "폰·태블릿은 화면을 위로, 라이다와 평행하게 고정해요. 네 변 중 한쪽을 숙이면 돼요. "
                   "3D는 LiDAR IMU에서 gyro와 accel이 모두 필요해요.", 445).pack(anchor="w")
        self._set_preview(sf, None, "핸드폰 센서 기록",
                          "처음에는 phyphox의 자이로스코프 실험으로 확인해요. 두 센서를 같이 쓰려면 "
                          "docs/LiDAR.phyphox를 폰에서 열어요.\n\n"
                          "연결 후 폰에서 ▶를 누르고 숫자가 바뀌는지 확인하세요. "
                          "라이다는 첫 화면의 [새 녹화 시작]에서 녹화해요.\n\n"
                          "gyro는 각속도, accel은 가속도예요. 센서 값이 보이면 라이다 녹화를 시작해요. 녹화 후 녹화 목록에서 2D나 3D를 만들 때 보정을 선택해요.\n\n"
                          "끝나면 폰에서 측정과 원격 접속을 꺼 주세요.")
        return sf

    def _phone_start(self):
        raw = self.phone_addr.get().strip()
        stop = threading.Event()
        self.phone_stop = stop
        self.readings.clear()
        self._sensor_display()
        self.phone_start_btn.configure(state="disabled")
        self.phone_entry.configure(state="disabled")
        self.phone_end_btn.configure(state="normal")
        self.phone_values.set("")
        self.phone_path.set("")
        self.phone_state.set("연결 중…")
        self.hdr_phone.configure(text="● 핸드폰 센서 받는 중", foreground="#1b7a1b")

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
        elif key == "samples":
            _, end, measuring, batch = value
            if not measuring:
                self.readings.clear()
            else:
                for kind, rows in batch.items():
                    if rows:
                        self.readings[kind] = (end, rows[-1][1:])
            if self.guide and self.pair_phone == self.phone_path.get():
                self.guide.add(*value)
            self._sensor_display()
        elif key == "values":
            self.phone_values.set(value)
        elif not self.phone_stop.is_set():
            self.phone_state.set(value)

    def _phone_end(self):
        self.phone_stop.set()
        self._sensor_display()
        self.phone_state.set("저장 마치는 중…")
        self.phone_end_btn.configure(state="disabled")

    def _phone_done(self, result):
        self.phone_stop = None
        self._sensor_display()
        self.gh_upload(None, quiet=True)
        self.hdr_phone.configure(text="○ 핸드폰 센서 안 씀", foreground="#666")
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

    # ------------------------------------------------ 첫 화면: 녹화 목록
    def _page_home(self, parent):
        page = ttk.Frame(parent, padding=(12, 10, 12, 0))
        head = ttk.Frame(page)
        head.pack(fill="x", pady=(0, 10))
        ttk.Label(head, text="녹화 파일", font=self.big_font).pack(side="left")
        ttk.Button(head, text="●  새 녹화 시작", style="Big.TButton",
                   command=lambda: self.show_page("record")).pack(side="right")

        pane = ttk.PanedWindow(page, orient="horizontal")
        pane.pack(fill="both", expand=True)
        left = ttk.Frame(pane)
        pane.add(left, weight=1)
        lb = ttk.Frame(left)
        lb.pack(side="bottom", fill="x", pady=8)
        lb.columnconfigure((0, 1), weight=1, uniform="lb")
        ttk.Button(lb, text="깃허브에서 가져오기…", command=self.gh_pick_files).grid(
            row=0, column=0, columnspan=2, sticky="we")
        ttk.Button(lb, text="모든 결과 파일 보기", command=lambda: self.goto(self.tabres)).grid(
            row=1, column=0, columnspan=2, sticky="we", pady=(6, 0))
        tv = ttk.Treeview(left, columns=("info",), show="tree headings", selectmode="browse", style="Rec.Treeview")
        tv.heading("#0", text="이름", anchor="w")
        tv.heading("info", text="만든 것", anchor="w")
        tv.column("#0", width=170, stretch=True)
        tv.column("info", width=150, stretch=True)
        tv.tag_configure("rec", foreground=ERR_FG)
        sb = ttk.Scrollbar(left, command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        tv.pack(fill="both", expand=True)
        tv.bind("<<TreeviewSelect>>", self._home_select)
        self.home_tv = tv

        right = ttk.Frame(pane, padding=(18, 0, 0, 0))
        pane.add(right, weight=3)

        def first_split(_e):  # 처음 보일 때 한 번: 목록 칸 너비
            pane.unbind("<Map>")
            self.root.after(50, lambda: pane.sashpos(0, 330))
        pane.bind("<Map>", first_split)
        right.columnconfigure(0, weight=1, uniform="home")
        right.columnconfigure(1, weight=1, uniform="home")
        right.rowconfigure(0, weight=1)
        det = ttk.Frame(right)
        det.grid(row=0, column=0, sticky="nsew", padx=(0, 16))
        self.home_title = ttk.Label(det, text="", font=self.title_font)
        self.home_title.pack(anchor="w")
        self.home_sub = self._hint(det, "", 420)
        self.home_sub.pack(anchor="w", pady=(2, 6))
        self.home_replay_btn = ttk.Button(det, text="▶  시간 순서로 다시 보기", command=self._home_replay)
        self.home_replay_btn.pack(anchor="w", pady=(0, 10))
        self.home_cards = ttk.Frame(det)
        self.home_cards.pack(fill="x")
        wrap = []  # 칸 너비에 맞춰 줄바꿈할 글

        c = self._card(self.home_cards, "2D 지도")
        c.pack(fill="x", pady=(0, 10))
        self.home_2d_state = ttk.Label(c, text="", wraplength=400, justify="left")
        self.home_2d_state.pack(anchor="w")
        wrap.append(self.home_2d_state)
        b = ttk.Frame(c)
        b.pack(anchor="w", pady=(8, 0))
        self.home_2d_run = ttk.Button(b, text="2D 지도 만들기", style="Run.TButton", command=lambda: self._home_2d(True))
        self.home_2d_run.pack(side="left")
        self.run_buttons.append(self.home_2d_run)
        ttk.Button(b, text="설정 바꿔서…", command=lambda: self._home_2d(False)).pack(side="left", padx=6)
        self.home_2d_open = ttk.Button(b, text="지도 그림 열기", command=lambda: self._home_open("map"))
        self.home_2d_open.pack(side="left")

        c = self._card(self.home_cards, "3D 지도")
        c.pack(fill="x", pady=(0, 10))
        self.home_3d_state = ttk.Label(c, text="", wraplength=400, justify="left")
        self.home_3d_state.pack(anchor="w")
        wrap.append(self.home_3d_state)
        b = ttk.Frame(c)
        b.pack(anchor="w", pady=(8, 0))
        ttk.Button(b, text="3D 만들기…", command=self._home_3d).pack(side="left")
        self.home_3d_open = ttk.Button(b, text="3D 뷰어 열기", command=lambda: self._home_open("html"))
        self.home_3d_open.pack(side="left", padx=6)

        c = self.home_phone_card = self._card(self.home_cards, "핸드폰 보정 · 선택")  # 폰 센서가 연결된 녹화에서만 보임
        self.home_phone_state = ttk.Label(c, text="같이 기록한 폰 센서가 연결돼 있어요. 2D·3D 화면에서 보정을 고를 수 있어요.",
                                          wraplength=400, justify="left")
        self.home_phone_state.pack(anchor="w")
        wrap.append(self.home_phone_state)
        self.home_folder_btn = ttk.Button(self.home_cards, text="폴더에서 보기",
                                          command=lambda: self.home_path and reveal_file(self.home_path))
        self.home_folder_btn.pack(anchor="w")

        def rewrap(e):
            for lab in wrap:
                lab.configure(wraplength=max(200, e.width - 40))
            self.home_sub.configure(wraplength=max(200, e.width))
        self.home_cards.bind("<Configure>", rewrap)

        self.home_preview = Preview(right, self.big_font)
        self.home_preview.grid(row=0, column=1, sticky="nsew")
        self.home_path = None
        return page

    def _rec_info(self, path):
        """녹화 파일 옆(또는 results/)에 이미 만든 결과가 있는지"""
        stem = os.path.splitext(os.path.basename(path))[0]
        folder = os.path.dirname(path)

        def newest(sufs):
            found = [os.path.join(d, stem + s) for d in (folder, os.path.join(folder, "results")) for s in sufs]
            found = [p for p in found if os.path.exists(p)]
            return max(found, key=os.path.getmtime) if found else None

        info = {"map": newest(("_map.png", "_imu_map.png")),
                "html": newest(("_3d.html", "_single_3d.html", "_imu_3d.html")),
                "png3d": newest(("_3d.png", "_single_3d.png", "_imu_3d.png")),
                "imu": os.path.exists(os.path.splitext(path)[0] + ".imu.json")}
        made = [k for k, ok in (("2D", info["map"]), ("3D", info["html"])) if ok]
        label = " · ".join(made) + " 만듦" if made else "아직 안 만듦"
        info["label"] = label + (", 폰 연결" if info["imu"] else "")
        return info

    def refresh_home(self, select=None):
        tv = self.home_tv
        cur = select or self.home_path
        tv.delete(*tv.get_children())
        if self.pi_recording:
            tv.insert("", "end", iid="__rec__", text="● 녹화 중", values=("눌러서 녹화 화면으로",), tags=("rec",))
        paths = [absp(p) for p in self._recordings() if os.path.isfile(absp(p))]
        paths.sort(key=os.path.getmtime, reverse=True)  # 최신이 위
        names = [os.path.basename(p) for p in paths]
        for p, n in zip(paths, names):
            tv.insert("", "end", iid=p, text=n if names.count(n) == 1 else rel(p), values=(self._rec_info(p)["label"],))
        if cur and cur != "__rec__" and tv.exists(cur):
            tv.selection_set(cur)
            tv.see(cur)
        elif paths:
            tv.selection_set(paths[0])
        else:
            self._home_show(None)

    def _home_select(self, _e=None):
        sel = self.home_tv.selection()
        if not sel:
            return
        if sel[0] == "__rec__":
            self.home_tv.selection_remove("__rec__")
            self.show_page("record")
            return
        self._home_show(sel[0])

    def _home_show(self, path):
        import time
        self.home_path = path
        self.home_replay_btn.configure(state="normal" if path and os.path.isfile(path) else "disabled")
        if path is None or not os.path.isfile(path):
            self.home_title.configure(text="아직 녹화 파일이 없어요")
            self.home_sub.configure(text="오른쪽 위 [● 새 녹화 시작]을 누르거나, 왼쪽 아래 [깃허브에서 가져오기…]로 받아요.")
            self.home_cards.pack_forget()
            self.home_preview.show(None, "", "")
            return
        self.home_cards.pack(fill="x")
        info = self._rec_info(path)
        self.home_title.configure(text=os.path.basename(path))
        when = time.strftime("%m월 %d일 %H:%M", time.localtime(os.path.getmtime(path)))
        self.home_sub.configure(text=f"{rel(os.path.dirname(path)) or '.'} 폴더 · {when} 저장")
        if info["map"]:
            self.home_2d_state.configure(text=f"만듦 · {os.path.basename(info['map'])}", foreground="#1b7a1b")
        else:
            self.home_2d_state.configure(text="아직 안 만들었어요. 수평으로 들고 걸은 녹화면 바로 만들 수 있어요.",
                                         foreground="")
        if info["html"]:
            self.home_3d_state.configure(text=f"만듦 · {os.path.basename(info['html'])}", foreground="#1b7a1b")
        else:
            self.home_3d_state.configure(text="아직 안 만들었어요. 기울여 들고 걸은 녹화로 만들어요.", foreground="")
        if info["imu"]:
            self.home_phone_card.pack(fill="x", pady=(0, 10), before=self.home_folder_btn)
        else:
            self.home_phone_card.pack_forget()
        self.home_2d_open.configure(state="normal" if info["map"] else "disabled")
        self.home_3d_open.configure(state="normal" if info["html"] else "disabled")
        pic = info["map"] or info["png3d"]
        if info["map"] and info["png3d"] and os.path.getmtime(info["png3d"]) > os.path.getmtime(info["map"]):
            pic = info["png3d"]
        self.home_preview.show(pic, "", "")

    def _home_open(self, kind):
        p = self.home_path and self._rec_info(self.home_path)[kind]
        if p and kind == "html":
            open_in_browser(p)
        elif p:
            open_path(p)

    def _home_2d(self, run):
        p = self.home_path
        if not p:
            return
        if self.form2d_main is None:
            self.goto(self.tab2d)
            return
        self.file2d.set(rel(p))
        self._picked_2d()
        if run:
            self.go_2d()
        else:
            self.goto(self.tab2d)

    def _home_3d(self):
        p = self.home_path
        if p and self.form3d_adv is not None:
            self.file3d.set(rel(p))
            self._picked_3d()
        self.goto(self.tab3d)

    def _home_replay(self):
        """고른 녹화를 녹화 화면에서 시간 순서대로 재생 (일시정지·시간 막대로 살펴보기)"""
        p = self.home_path
        if not p:
            return
        if self.pi_recording:
            messagebox.showwarning("다시 보기", "파이가 녹화 중이에요. 먼저 [■ 녹화 끝]을 눌러 주세요.", parent=self.root)
            return
        if self.live_proc is not None and not messagebox.askyesno(
                "다시 보기", "켜져 있는 실시간 지도를 끄고 이 녹화를 재생할까요?", parent=self.root):
            return
        self.live_file.set(rel(p))
        self.live_mode.set("replay")
        self._mode_prev = "replay"
        self._live_mode_changed()
        self.show_page("record")
        if self.live_proc is not None:
            self.pending_replay = True  # 끈 뒤 _live_end에서 다시 켬
            self.live_stop()
        else:
            self.live_start()

    # ------------------------------------------------ 녹화 화면 (실시간 지도)
    def _page_record(self, parent):
        page = ttk.Frame(parent, padding=(12, 8, 12, 0))
        page.columnconfigure(0, weight=1)
        page.rowconfigure(3, weight=1)

        bar = ttk.Frame(page)
        bar.grid(row=0, column=0, columnspan=2, sticky="we", pady=(0, 8))
        ttk.Button(bar, text="← 녹화 목록", command=lambda: self.show_page("home")).pack(side="left")
        ttk.Label(bar, text="측정 방법", foreground="#555").pack(side="left", padx=(18, 6))
        self.live_mode = tk.StringVar(value="live")
        self._mode_prev = "live"
        for val, text in (("live", "라즈베리파이로 측정"), ("replay", "녹화 재생 (라이다 없이)")):
            ttk.Radiobutton(bar, text=text, value=val, variable=self.live_mode, style="Seg.Toolbutton",
                            command=self._on_mode_click).pack(side="left", padx=(0, 6))
        ttk.Label(bar, text="지도", foreground="#555").pack(side="left", padx=(18, 6))
        self.live_kind = tk.StringVar(value="2d")
        self._kind_prev = "2d"
        for val, text in (("2d", "2D (수평으로 들기)"), ("3d", "3D (기울여 들기)")):
            ttk.Radiobutton(bar, text=text, value=val, variable=self.live_kind, style="Seg.Toolbutton",
                            command=self._on_kind_click).pack(side="left", padx=(0, 6))
        # 3D일 때만 보이는 보기 방법 (오른쪽 끝)
        self.view_bar = ttk.Frame(bar)
        self.map_view3 = tk.StringVar(value="3d")
        self.map_hide_ceil = tk.BooleanVar(value=True)
        ttk.Checkbutton(self.view_bar, text="천장 숨기기", variable=self.map_hide_ceil,
                        command=lambda: self._map_redraw(refit=True)).pack(side="right", padx=(8, 0))
        for val, text in (("3d", "비스듬히"), ("top", "위에서")):
            ttk.Radiobutton(self.view_bar, text=text, value=val, variable=self.map_view3, style="Seg.Toolbutton",
                            command=lambda: self._map_redraw(refit=True)).pack(side="right", padx=(6, 0))
        ttk.Label(self.view_bar, text="보기", foreground="#555").pack(side="right")

        # 상태 세 칸: 파이 · 실시간 지도 · 핸드폰 센서
        tiles = ttk.Frame(page)
        tiles.grid(row=1, column=0, columnspan=2, sticky="we", pady=(0, 8))
        for i in range(3):
            tiles.columnconfigure(i, weight=1, uniform="tile")
        self.pi_host = tk.StringVar(value=PI_HOST)
        self.pi_user = tk.StringVar(value=PI_USER)
        t1 = self._card(tiles, "라즈베리파이")
        t1.grid(row=0, column=0, sticky="nswe", padx=(0, 6))
        self.pi_conn = ttk.Label(t1, text="● 확인 중…", foreground="#777", font=self.bold_font)
        self.pi_conn.pack(anchor="w")
        self.pi_conn_hint = self._hint(t1, "", 330)
        self.pi_conn_hint.pack(anchor="w")

        t2 = self._card(tiles, "핸드폰으로 지도 보기")
        t2.grid(row=0, column=1, sticky="nswe", padx=6)
        self.live_state = ttk.Label(t2, text="꺼져 있음", font=self.bold_font, foreground="#777")
        self.live_state.pack(anchor="w")
        ur = ttk.Frame(t2)
        ur.pack(fill="x", pady=(4, 0))
        self.live_url = tk.StringVar(value="(켜면 나와요)")
        ttk.Entry(ur, textvariable=self.live_url, state="readonly", width=22).pack(side="left", fill="x", expand=True)
        ttk.Button(ur, text="복사", width=5, command=lambda: self._copy(self.live_url.get())).pack(side="left", padx=4)
        self.live_browser_btn = ttk.Button(ur, text="노트북에서", state="disabled",
                                           command=lambda: webbrowser.open(self.live_local_url))
        self.live_browser_btn.pack(side="left")
        self.live_url_more = self._hint(t2, "", 330)
        self.live_url_more.pack(anchor="w")

        t3 = self._card(tiles, "핸드폰 센서 · 선택")
        t3.grid(row=0, column=2, sticky="nswe", padx=(6, 0))
        ttk.Label(t3, textvariable=self.phone_state, wraplength=300, justify="left").pack(anchor="w")
        ttk.Button(t3, text="센서 연결…", command=lambda: self.goto(self.tabphone)).pack(anchor="w", pady=(4, 0))

        # 연결 화면을 닫아도 두 센서의 마지막 수신값과 출발 안내를 한눈에 본다.
        self.sensor_strip = ttk.Frame(page)
        self.sensor_strip.grid(row=2, column=0, columnspan=2, sticky="we", pady=(0, 8))
        self.sensor_strip.columnconfigure(4, weight=1)
        self.axes_labels = {}
        for i, (kind, title) in enumerate((("gyro", "자이로  rad/s"), ("accel", "가속도  m/s²"))):
            ttk.Label(self.sensor_strip, text=title, font=self.bold_font).grid(row=i, column=0, sticky="w", padx=6)
            self.axes_labels[kind] = []
            for j, axis in enumerate("XYZ"):
                cell = ttk.Label(self.sensor_strip, text=axis + "   —", width=12, anchor="w")
                cell.grid(row=i, column=j+1, sticky="w", padx=3)
                self.axes_labels[kind].append(cell)
        self.cue = tk.Label(self.sensor_strip, font=self.bold_font, padx=8, pady=4, wraplength=390)
        self.cue.grid(row=0, column=4, rowspan=2, sticky="nsew", padx=(8, 0))
        self.sensor_strip.grid_remove()

        # 가운데: 실시간 지도 + 아래 녹화 버튼
        mapf = ttk.Frame(page)
        mapf.grid(row=3, column=0, sticky="nsew")
        mapf.rowconfigure(0, weight=1)
        mapf.columnconfigure(0, weight=1)
        self.live_ready = False
        self.map_busy = False
        self._map_reset()
        self.map_cv = tk.Canvas(mapf, background=MAP_BG, highlightthickness=0, height=300)
        self.map_cv.grid(row=0, column=0, sticky="nsew")
        self.map_cv.bind("<Configure>", lambda e: self._map_redraw(refit=True))
        self.map_cv.bind("<ButtonPress-1>", self._map_press)
        self.map_cv.bind("<B1-Motion>", self._map_drag)
        self.map_az, self.map_el = -30.0, 35.0  # 3D 보기 방향 (도)
        self.map_drag_at = None
        self.map_redraw_wait = False

        self.rec_bar_pi = ttk.Frame(mapf, padding=(0, 8))
        self.rec_bar_pi.grid(row=1, column=0, sticky="we")
        # 파일 이름 = 장소_추가센서_기울기조건_날짜시간_회차 (날짜시간·회차는 자동)
        ttk.Label(self.rec_bar_pi, text="장소").pack(side="left")
        self.rec_place = tk.StringVar(value="")
        ttk.Entry(self.rec_bar_pi, textvariable=self.rec_place, width=10).pack(side="left", padx=(2, 6))
        ttk.Label(self.rec_bar_pi, text="추가센서").pack(side="left")
        self.rec_sensor = tk.StringVar(value="없음")
        ttk.Combobox(self.rec_bar_pi, textvariable=self.rec_sensor, values=["없음", "폰IMU"],
                     width=7, state="readonly").pack(side="left", padx=(2, 6))
        ttk.Label(self.rec_bar_pi, text="기울기").pack(side="left")
        self.rec_tilt = tk.StringVar(value="수평")
        ttk.Combobox(self.rec_bar_pi, textvariable=self.rec_tilt,
                     values=["수평", "기울기30도", "기울기65도", "기울임"],
                     width=10, state="readonly").pack(side="left", padx=(2, 6))
        self.pi_start_btn = ttk.Button(self.rec_bar_pi, text="●  녹화 시작", style="Big.TButton", command=self.pi_start,
                                       state="disabled")
        self.pi_start_btn.pack(side="left", padx=(6, 0))
        self.pi_stop_btn = ttk.Button(self.rec_bar_pi, text="■  녹화 끝", style="Big.TButton", command=self.pi_stop,
                                      state="disabled")
        self.pi_stop_btn.pack(side="left", padx=8)
        self.pi_state = ttk.Label(self.rec_bar_pi, text="", font=self.big_font, foreground="#777")
        self.pi_state.pack(side="left", padx=8)
        self.rec_name_row = ttk.Frame(mapf, padding=(0, 0))
        self.rec_name_row.grid(row=2, column=0, sticky="we")
        ttk.Label(self.rec_name_row, text="파일 이름").pack(side="left")
        self.live_name = tk.StringVar(value="")
        ttk.Entry(self.rec_name_row, textvariable=self.live_name, width=52, font=self.bold_font).pack(side="left", padx=6)
        ttk.Label(self.rec_name_row, text="직접 고쳐도 돼요", foreground="#777").pack(side="left")

        self.rec_bar_rp = ttk.Frame(mapf, padding=(0, 8))
        self.rec_bar_rp.grid(row=1, column=0, sticky="we")
        self.live_start_btn = ttk.Button(self.rec_bar_rp, text="▶  재생 시작", style="Big.TButton",
                                         command=self.live_start)
        self.live_start_btn.pack(side="left")
        self.live_stop_btn = ttk.Button(self.rec_bar_rp, text="■  재생 끝", style="Big.TButton", command=self.live_stop,
                                        state="disabled")
        self.live_stop_btn.pack(side="left", padx=8)
        self.rp_pause_btn = ttk.Button(self.rec_bar_rp, text="일시정지", width=10, command=self._rp_pause,
                                       state="disabled")
        self.rp_pause_btn.pack(side="left")
        self.rp_time = ttk.Label(self.rec_bar_rp, text="0:00 / 0:00", font=self.bold_font, width=12, anchor="e")
        self.rp_time.pack(side="right")
        self.rp_scale = ttk.Scale(self.rec_bar_rp, from_=0, to=1, orient="horizontal", command=self._rp_drag,
                                  state="disabled")
        self.rp_scale.pack(side="left", fill="x", expand=True, padx=(12, 8))
        self.rp_scale.bind("<ButtonPress-1>", lambda e: setattr(self, "rp_dragging", True))
        self.rp_scale.bind("<ButtonRelease-1>", self._rp_seek)
        self.rp_dragging = False
        self.rp_dur = 0.0
        self.pending_replay = False

        # 오른쪽 칸
        side = ttk.Frame(page, width=300)
        side.grid(row=3, column=1, sticky="ns", padx=(12, 0))
        self.live_pi = self._card(side, "방금 녹화한 파일")
        self.live_pi.pack(fill="x")
        self.pi_saved = ttk.Label(self.live_pi, text="[■ 녹화 끝]을 누르면 녹화 파일이 노트북 data/ 로 저절로 들어와요.",
                                  foreground="#666", wraplength=270, justify="left")
        self.pi_saved.pack(anchor="w")
        self.go2d_btn = ttk.Button(self.live_pi, text="깨끗한 2D 지도 만들기", style="Run.TButton", command=self.go_2d,
                                   state="disabled")
        self.go2d_btn.pack(fill="x", pady=(8, 0))
        self.go3d_btn = ttk.Button(self.live_pi, text="한 번 걸은 녹화로 3D 만들기", command=self.go_3d, state="disabled")
        self.go3d_btn.pack(fill="x", pady=(6, 0))

        self.live_rp = self._card(side, "재생할 녹화")
        self.live_rp.pack(fill="x")
        self.live_rp.columnconfigure(1, weight=1)
        self.live_file = tk.StringVar(value="recordings/walk17.csv")
        self._file_row(self.live_rp, 0, "파일", self.live_file, self._recordings,
                       [("녹화 파일", "*.csv"), ("모든 파일", "*.*")], width=16)
        self.live_loop = tk.BooleanVar(value=True)
        ttk.Checkbutton(self.live_rp, text="끝나면 처음부터 반복 (부스용)", variable=self.live_loop).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))
        sp = ttk.Frame(self.live_rp)
        sp.grid(row=2, column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Label(sp, text="재생 속도 ×").pack(side="left")
        self.live_speed = tk.StringVar(value="1")
        ttk.Entry(sp, textvariable=self.live_speed, width=5).pack(side="left")
        self._hint(self.live_rp, "장비에 문제가 있을 때 예전 녹화를 실제 속도로 다시 보여줘요.", 270).grid(
            row=3, column=0, columnspan=3, sticky="w", pady=(6, 0))

        self.live_3d = self._card(side, "3D 설정")
        self.live_3d.columnconfigure(1, weight=1)
        self.live_ceiling = tk.StringVar()
        self.live_height = tk.StringVar(value="1.5")
        self.live_down180 = tk.BooleanVar(value=False)
        ttk.Label(self.live_3d, text="천장 높이 (m)").grid(row=0, column=0, sticky="w")
        ttk.Entry(self.live_3d, textvariable=self.live_ceiling, width=7).grid(row=0, column=1, sticky="w", padx=6)
        ttk.Label(self.live_3d, text="라이다 높이 (m)").grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Entry(self.live_3d, textvariable=self.live_height, width=7).grid(row=1, column=1, sticky="w", padx=6,
                                                                            pady=(4, 0))
        ttk.Checkbutton(self.live_3d, text="반대쪽으로 숙임 (3D가 거꾸로면 체크)",
                        variable=self.live_down180).grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))
        self._hint(self.live_3d, "폰 보정은 녹화 전에 LiDAR IMU 센서 저장을 켜고 라이다 높이를 입력해요. "
                   "폰 보정은 출발 신호까지 정지해요. 폰 없이 찍거나 재생하면 기울기는 고정돼요.", 270).grid(
            row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))

        self.rec_steps = self._hint(side, "", 280)
        self.rec_steps.pack(anchor="w", pady=(12, 0))
        self.live_off_btn = ttk.Button(side, text="실시간 지도 끄기", command=self.live_stop, state="disabled")
        self.live_off_btn.pack(anchor="w", pady=(10, 0))
        adv = Collapsible(side, "고급 옵션")
        adv.pack(fill="x", pady=(8, 0))
        ttk.Label(adv.body, text="몸에 가린 각도 (°)").pack(anchor="w")
        bl = ttk.Frame(adv.body)
        bl.pack(anchor="w")
        self.live_blind = (tk.StringVar(), tk.StringVar())
        ttk.Entry(bl, textvariable=self.live_blind[0], width=6).pack(side="left")
        ttk.Label(bl, text=" ~ ").pack(side="left")
        ttk.Entry(bl, textvariable=self.live_blind[1], width=6).pack(side="left")
        self._hint(adv.body, "가슴 앞에 들었을 때 예: 150, 210. 비워도 돼요", 260).pack(anchor="w")

        self.live_picmd = tk.StringVar()
        self.live_name.trace_add("write", lambda *_: self._update_picmd())
        self._rec_manual = False
        self._rec_setting = False
        self.live_name.trace_add("write", lambda *_: (not self._rec_setting) and setattr(self, "_rec_manual", True))
        for _v in (self.rec_place, self.rec_sensor, self.rec_tilt):
            _v.trace_add("write", lambda *_: self._refresh_rec_name())
        self._refresh_rec_name()
        self._update_picmd()
        self.pi_since = 0
        self.pi_note = ""
        self.pi_recording = False
        self.pi_ok = False
        self.live_local_url = "http://localhost:8000"
        self.setup_win = None
        self._live_mode_changed()
        return page

    # ---------------- 녹화 재생: 일시정지 · 시간 막대 (live2d.py의 /pause, /play, /seek)
    @staticmethod
    def _mmss(t):
        return f"{int(t // 60)}:{int(t % 60):02d}"

    def _live_post(self, path):
        url = self.live_local_url + path

        def post():
            req = urllib.request.Request(url, data=b"", method="POST")
            with urllib.request.urlopen(req, timeout=3) as r:
                return r.read()
        self._bg(post, lambda res: isinstance(res, Exception) and self.log(f"재생 조종 실패: {res}", "warn"))

    def _rp_sync(self, st):
        dur = st.get("duration")
        if not dur:
            return
        self.rp_dur = dur
        t = st.get("t") or 0
        self.rp_scale.configure(to=dur)
        if not self.rp_dragging:
            self.rp_scale.set(t)
            self.rp_time.configure(text=f"{self._mmss(t)} / {self._mmss(dur)}")
        self.rp_pause_btn.configure(text="▶ 처음부터" if st.get("ended") else "▶ 계속" if st.get("paused")
                                    else "일시정지")

    def _rp_drag(self, value):
        if self.rp_dragging:
            self.rp_time.configure(text=f"{self._mmss(float(value))} / {self._mmss(self.rp_dur)}")

    def _rp_seek(self, _e=None):
        self.rp_dragging = False
        if self.live_proc is not None and self.live_ready:
            self._live_post(f"/seek?t={float(self.rp_scale.get()):.2f}")

    def _rp_pause(self):
        if self.live_proc is None or not self.live_ready:
            return
        st = self.map_last or {}
        if st.get("ended"):
            self._live_post("/seek?t=0")
            self._live_post("/play")
            text = "일시정지"
        elif st.get("paused"):
            self._live_post("/play")
            text = "일시정지"
        else:
            self._live_post("/pause")
            text = "▶ 계속"
        self.rp_pause_btn.configure(text=text)
        if self.map_last is not None:  # 다음 상태가 올 때까지 버튼이 되돌아가지 않게
            self.map_last["paused"] = text == "▶ 계속"
            self.map_last["ended"] = False

    # ---------------- 녹화 화면의 지도 그리기 (live2d.py의 /state.json을 0.5초마다 받아 옴)
    def _map_reset(self):
        self.map_sid = 0
        self.map_pts = []
        self.map_traj = []
        self.map_last = None
        self.map_view = None
        self.map_fail = 0
        self.map_np = None if np is None else np.zeros((0, 3))  # numpy가 없어도 GUI는 켜지게
        self.map_img = None

    def _phone_cue(self, state, text):
        if self.guide and self.live_proc and self.anchor_session:
            try:
                self.live_proc.stdin.write("CUE " + json.dumps([self.anchor_session, state, text]) + "\n")
                self.live_proc.stdin.flush()
            except (OSError, ValueError):
                pass  # 지도 종료 중에는 노트북 안내만 남긴다.

    def _cue(self, state, text):
        self._phone_cue(state, text)
        bg, fg = {"wait": ("#fff0ce", "#804500"), "signal": ("#087044", "white"),
                  "go": ("#d9f5e6", "#125637"), "error": ("#ffe2e1", "#9e221b")}[state]
        self.cue.configure(text=text, bg=bg, fg=fg)

    def _sensor_display(self):
        active = self.phone_stop is not None and not self.phone_stop.is_set()
        if self.live_mode.get() != "live" or not (active or self.guide):
            self.sensor_strip.grid_remove()
            return
        self.sensor_strip.grid()
        fresh = set()
        for kind, labels in self.axes_labels.items():
            stamp, xyz = self.readings.get(kind, (0, ()))
            if active and 0 <= time.time() - stamp < 1:
                fresh.add(kind)
            for i, label in enumerate(labels):
                value = f"{xyz[i]:+.3f}" if kind in fresh else "—"
                label.configure(text=f"{'XYZ'[i]}  {value}")
        if not self.guide:
            if self.pi_recording:
                self._cue("wait", "센서 출발 안내는 다음 녹화부터 적용돼요")
            elif "gyro" not in fresh or (self.live_kind.get() == "3d" and "accel" not in fresh):
                self._cue("wait", "센서 수신 대기 · 폰에서 측정 ▶ 확인")
            else:
                self._cue("wait", "녹화 시작 후 출발 안내를 기다리세요")
        elif not active or self.pair_phone != self.phone_path.get():
            self._cue("error", "센서 저장 중단 · 다시 연결하고 새 녹화를 시작하세요")
        elif not fresh.issuperset(self.guide.required):
            self._cue("error", "센서 수신 대기 · 폰에서 측정 ▶ 확인")
        elif not self.live_proc or self.map_fail or not self.pi_ok:
            self._cue("error", "파이와 실시간 지도 연결을 확인하세요")

    def _check_departure(self, st):
        if (not self.guide or not self.pi_recording or not self.pi_ok or self.pi_busy
                or not self.phone_stop or self.phone_stop.is_set()
                or self.pair_phone != self.phone_path.get() or self.live_mode.get() != "live"):
            return
        status, text = self.guide.check(st, self.anchors, self.anchor_session, time.time())
        if status == "signal":
            self.signal_time = time.monotonic()
            self.log("[스마트폰] 영점 확인 · 출발하세요!")
            self.root.bell()
        elif status == "go" and self.signal_time and time.monotonic() - self.signal_time < 8:
            status, text = "signal", self.guide.SIGNAL
        self._cue(status, text)

    def _clear_guide(self):
        self._phone_cue(None, "")
        self.guide = self.signal_time = None
        self._sensor_display()

    def _map_tick(self):
        if self.closing:
            return
        self._sensor_display()
        watch = self.page == "record" or self.guide is not None
        if self.live_proc is not None and self.live_ready and not self.map_busy and watch:
            self.map_busy = True
            url = (f"{self.live_local_url}/state.json?sid={self.map_sid}"
                   f"&m={len(self.map_pts)}&p={len(self.map_traj)}")

            def fetch():
                with urllib.request.urlopen(url, timeout=2) as r:
                    return json.loads(r.read().decode("utf-8"))
            self._bg(fetch, self._map_update)
        self.root.after(500, self._map_tick)

    def _map_update(self, st):
        self.map_busy = False
        if self.live_proc is None:
            return
        if isinstance(st, Exception):
            self.map_fail += 1
            if self.map_fail == 4:
                self._map_status("노트북 실시간 지도와 연결이 안 돼요 — 녹화는 파이에서 계속돼요", MAP_DIM, "")
            return
        self.map_fail = 0
        refit = False
        if st.get("sid") != self.map_sid:
            self._map_reset()
            self.map_sid = st.get("sid")
            refit = True
        new = []
        if st.get("map0") == len(self.map_pts):
            new = [tuple(p) for p in st.get("map") or []]
            self.map_pts.extend(new)
        else:
            self.map_pts, refit = [], True
        if st.get("traj0") == len(self.map_traj):
            self.map_traj.extend(st.get("traj") or [])
        else:
            self.map_traj, refit = [], True
        self.map_last = st
        self._check_departure(st)
        self._rp_sync(st)
        if self._is3d():
            self._map_redraw(refit=refit)
            return
        if refit or self.map_view is None or self._map_outside(new + [tuple(p[:2]) for p in self.map_traj[-3:]]):
            self._map_redraw(refit=True)
        else:
            self._map_draw_points(new)
            self._map_draw_path()
            self._map_draw_status()

    def _map_xy(self, x, y):
        cx, cy, k = self.map_view
        w, h = self.map_cv.winfo_width(), self.map_cv.winfo_height()
        return w / 2 + (x - cx) * k, h / 2 + 16 - (y - cy) * k

    def _map_outside(self, pts):
        w, h = self.map_cv.winfo_width(), self.map_cv.winfo_height()
        for x, y in pts:
            sx, sy = self._map_xy(x, y)
            if not (10 < sx < w - 10 and 52 < sy < h - 10):
                return True
        return False

    def _map_fit(self):
        w, h = max(self.map_cv.winfo_width(), 60), max(self.map_cv.winfo_height(), 60)
        pts = self.map_pts + [tuple(p[:2]) for p in self.map_traj]
        if not pts:
            self.map_view = (0.0, 0.0, min(w, h) / 800)  # 처음에는 8 m 정도 보이게
            return
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        dx, dy = max(max(xs) - min(xs), 300), max(max(ys) - min(ys), 300)
        k = 0.85 * min((w - 40) / dx, (h - 80) / dy)  # 조금 여유를 둬서 자주 다시 맞추지 않게
        self.map_view = ((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, k)

    def _map_redraw(self, refit=False):
        if not hasattr(self, "map_cv"):
            return
        cv = self.map_cv
        cv.delete("all")
        w, h = cv.winfo_width(), cv.winfo_height()
        if self.live_proc is None:
            msg = ("[▶ 재생 시작]을 누르면 지도가 그려져요" if self.live_mode.get() == "replay"
                   else "실시간 지도가 꺼져 있어요\n[● 녹화 시작]을 누르면 저절로 켜져요")
            cv.create_text(w / 2, h / 2, text=msg, fill=MAP_DIM, font=self.big_font, justify="center")
            return
        if self._is3d() and np is None:
            cv.create_text(w / 2, h / 2, fill="#ffb4ab", font=self.big_font, justify="center",
                           text="3D 지도에는 numpy가 필요해요\n명령 프롬프트에서: py -m pip install -r requirements_laptop.txt")
            return
        if self._is3d():
            self._map_draw3d(refit)
        else:
            if refit or self.map_view is None:
                self._map_fit()
            self._map_draw_points(self.map_pts)
        self._map_draw_path()
        self._map_draw_status()

    # 3D 지도: 점이 많아서 캔버스 도형 대신 그림 한 장(numpy → PPM)으로 그려요
    def _is3d(self):
        return np is not None and bool(self.map_last and self.map_last.get("mode") == "3d")

    def _map_proj(self, P):
        """[x, y, z](cm) 배열 → 화면 평면 (u, v)와 깊이 (큰 값 = 멀리)"""
        if self.map_view3.get() == "top":
            return P[:, 0], P[:, 1], -P[:, 2]
        az, el = math.radians(self.map_az), math.radians(self.map_el)
        x = P[:, 0] * math.cos(az) - P[:, 1] * math.sin(az)
        y = P[:, 0] * math.sin(az) + P[:, 1] * math.cos(az)
        return x, y * math.sin(el) + P[:, 2] * math.cos(el), y * math.cos(el) - P[:, 2] * math.sin(el)

    def _map_ceil_cut(self):
        st = self.map_last or {}
        if st.get("ceiling"):
            return st["ceiling"] * 100 - 25
        return ((st.get("height") or 1.5) + 0.9) * 100

    def _map_draw3d(self, refit):
        cv = self.map_cv
        if len(self.map_np) != len(self.map_pts):
            new = self.map_pts[len(self.map_np):]
            self.map_np = np.vstack([self.map_np, np.array(new, dtype=float).reshape(-1, 3)])
        P = self.map_np
        if self.map_hide_ceil.get() and len(P):
            P = P[P[:, 2] < self._map_ceil_cut()]
        st = self.map_last or {}
        h_lidar = (st.get("height") or 1.5) * 100
        tr = np.array([[p[0], p[1], h_lidar] for p in self.map_traj], dtype=float).reshape(-1, 3)
        u, v, depth = self._map_proj(P)
        tu, tv, _ = self._map_proj(tr)
        w, h = max(cv.winfo_width(), 60), max(cv.winfo_height(), 60)
        allu, allv = np.r_[u, tu], np.r_[v, tv]
        if refit or self.map_view is None or self.map_view3.get() != "top":
            self.map_view = None
        elif len(allu):
            cx, cy, k = self.map_view
            sx, sy = w / 2 + (allu - cx) * k, h / 2 + 16 - (allv - cy) * k
            if ((sx < 10) | (sx > w - 10) | (sy < 52) | (sy > h - 10)).any():
                self.map_view = None
        if self.map_view is None:
            if len(allu):
                lo_u, hi_u = np.percentile(allu, [1, 99]) if len(allu) > 200 else (allu.min(), allu.max())
                lo_v, hi_v = np.percentile(allv, [1, 99]) if len(allv) > 200 else (allv.min(), allv.max())
                du, dv = max(hi_u - lo_u, 300), max(hi_v - lo_v, 300)
                k = 0.85 * min((w - 40) / du, (h - 80) / dv)
                self.map_view = ((hi_u + lo_u) / 2, (hi_v + lo_v) / 2, k)
            else:
                self.map_view = (0.0, 0.0, min(w, h) / 800)
        cx, cy, k = self.map_view
        img = np.empty((h, w, 3), np.uint8)
        img[:] = (0x15, 0x18, 0x1D)
        if len(P):
            order = np.argsort(-depth)  # 먼 점부터 칠해서 가까운 점이 위에 보이게
            sx = (w / 2 + (u[order] - cx) * k).astype(int)
            sy = (h / 2 + 16 - (v[order] - cy) * k).astype(int)
            top = max(self._map_ceil_cut() if self.map_hide_ceil.get() else (st.get("ceiling") or 3.0) * 100, 100)
            col = height_colors(P[order, 2] / top)
            ok = (sx >= 0) & (sx < w - 1) & (sy >= 0) & (sy < h - 1)
            sx, sy, col = sx[ok], sy[ok], col[ok]
            for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
                img[sy + dy, sx + dx] = col
        self.map_img = tk.PhotoImage(data=b"P6 %d %d 255\n" % (w, h) + img.tobytes(), format="PPM")
        cv.delete("all")
        cv.create_image(0, 0, anchor="nw", image=self.map_img, tags="pt")

    def _map_press(self, e):
        self.map_drag_at = (e.x, e.y)

    def _map_drag(self, e):
        if not self._is3d() or self.map_view3.get() != "3d" or self.map_drag_at is None:
            return
        x0, y0 = self.map_drag_at
        self.map_drag_at = (e.x, e.y)
        self.map_az = (self.map_az - (e.x - x0) * 0.5) % 360
        self.map_el = min(85.0, max(5.0, self.map_el + (e.y - y0) * 0.4))
        if not self.map_redraw_wait:  # 끄는 동안 너무 자주 다시 그리지 않게
            self.map_redraw_wait = True

            def go():
                self.map_redraw_wait = False
                self._map_redraw(refit=True)
            self.root.after(30, go)

    def _map_draw_points(self, pts):
        cv = self.map_cv
        for x, y in pts:
            sx, sy = self._map_xy(x, y)
            cv.create_rectangle(sx - 1, sy - 1, sx + 1, sy + 1, fill=MAP_PT, outline="", tags="pt")
        cv.tag_raise("path")
        cv.tag_raise("status")

    def _map_draw_path(self):
        cv = self.map_cv
        cv.delete("path")
        if self._is3d():
            hz = ((self.map_last or {}).get("height") or 1.5) * 100
            tr = np.array([[p[0], p[1], hz] for p in self.map_traj], dtype=float).reshape(-1, 3)
            u, v, _ = self._map_proj(tr)
            to_xy = lambda x, y: self._map_xy(*(float(c[0]) for c in self._map_proj(np.array([[x, y, hz]]))[:2]))  # noqa: E731
            xy = [c for a, b in zip(u, v) for c in self._map_xy(a, b)]
        else:
            to_xy = self._map_xy
            xy = [c for p in self.map_traj for c in self._map_xy(p[0], p[1])]
        if len(xy) >= 4:
            cv.create_line(*xy, fill=MAP_PATH, width=2, tags="path")
        pose = self.map_last and self.map_last.get("pose")
        if pose:
            x, y = pose[0] * 100, pose[1] * 100
            a = math.radians(pose[2])
            sx, sy = to_xy(x, y)
            ex, ey = to_xy(x + 35 * math.cos(a), y + 35 * math.sin(a))
            n = math.hypot(ex - sx, ey - sy) or 1
            cv.create_line(sx, sy, sx + 18 * (ex - sx) / n, sy + 18 * (ey - sy) / n, fill=MAP_PATH, width=3, tags="path")
            cv.create_oval(sx - 6, sy - 6, sx + 6, sy + 6, fill=MAP_PATH, outline="", tags="path")

    def _map_draw_status(self):
        st = self.map_last
        if not st:
            self._map_status("실시간 지도 켜는 중…", MAP_DIM, "")
            return
        replay = st.get("source") == "replay"
        age = st.get("rx_age")
        t = st.get("t") or 0
        if replay and st.get("paused"):
            msg, col = f"일시정지 · {int(t // 60)}:{int(t % 60):02d} — 아래 시간 막대로 옮겨 볼 수 있어요", MAP_DIM
        elif replay and st.get("ended"):
            msg, col = "재생 끝 — 시간 막대를 끌거나 [▶ 처음부터]", MAP_DIM
        elif age is None:
            msg, col = ("재생 준비 중" if replay else "라이다 기다리는 중 — [● 녹화 시작]을 눌러요"), MAP_DIM
        elif age > 2:
            msg, col = ("재생 끝" if replay else "측정값이 안 와요 — 파이 녹화가 멈췄거나 와이파이가 끊겼어요"), MAP_DIM
        elif st.get("mode") == "3d" and st.get("error3d"):
            msg, col = st["error3d"], MAP_BAD
        elif st.get("mode") == "3d" and st.get("tilt") is None:
            msg = ("폰 시간·기울기 맞추는 중 — 기울인 채로 가만히" if st.get("imu3d") else
                   f"고정 기울기 재는 중 — 가만히 ({st.get('warmup', 0)}/{st.get('warmup_need', 15)})")
            col = MAP_PATH
        elif (st.get("lost_run") or 0) >= 10:
            msg, col = "위치를 놓쳤어요 — 왔던 길로 천천히 돌아가 보세요", MAP_BAD
        else:
            score = st.get("score") or 0
            msg = (f"{'3D' if st.get('mode') == '3d' else '지도'} 그리는 중 · {int(t // 60)}:{int(t % 60):02d}"
                   f" · 일치율 {round(score * 100)}%")
            col = "#7BD88F" if score >= 0.7 else MAP_PATH if score >= 0.35 else MAP_BAD
            if score < 0.7:
                msg += " — 천천히"
        src = f"녹화 재생: {st.get('replay_name')}" if replay else "실시간 (파이에서 받는 중)"
        sub = f"{src} · 지도 점 {st.get('n_map', 0)}개 · 위치 놓친 바퀴 {st.get('n_lost', 0)}개"
        if st.get("mode") == "3d" and st.get("tilt") is not None:
            angle = (f"폰 보정 · 앞뒤 {st['tilt']:.1f}° · 좌우 {st['roll']:.1f}°"
                     if st.get("imu3d") and st.get("roll") is not None else f"고정 기울기 {st['tilt']:.1f}°")
            sub = (f"{angle} · 높이 {st.get('height')} m · 3D 점 {st.get('n_map', 0)}개"
                   + (" · 끌면 돌아가요" if self.map_view3.get() == "3d" else ""))
        self._map_status(msg, col, sub)

    def _map_status(self, msg, color, sub):
        cv = self.map_cv
        cv.delete("status")
        cv.create_text(16, 12, anchor="nw", text=msg, fill=color, font=self.big_font, tags="status")
        if sub:
            cv.create_text(16, 38, anchor="nw", text=sub, fill=MAP_DIM, tags="status")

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

    def _on_kind_click(self):
        """2D/3D 지도 바꾸기: 켜져 있으면 끄고 바꿀지 물어봄"""
        new = self.live_kind.get()
        if new == self._kind_prev:
            return
        if self.pi_recording:
            messagebox.showwarning("지도 바꾸기", "파이가 녹화 중이에요. 먼저 [■ 녹화 끝]을 눌러 주세요.", parent=self.root)
            self.live_kind.set(self._kind_prev)
            return
        if self.live_proc is not None:
            if not messagebox.askyesno("지도 바꾸기", "지금 켜져 있는 지도를 끄고 바꿀까요?", parent=self.root):
                self.live_kind.set(self._kind_prev)
                return
            self.live_stop()
        self._kind_prev = new
        self._live_mode_changed()

    def go_3d(self):
        self.single3d.set(True)
        self._switch_3d()
        self.file3d.set(self.pi_note)
        self.goto(self.tab3d)

    def go_2d(self):
        if self.form2d_main is None:
            return
        self.goto(self.tab2d)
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
                   "주소는 녹화 화면의 '핸드폰으로 지도 보기' 칸에 나와요.", 560).pack(anchor="w")

        s7 = self._card(f, "6  깃허브 자동 기록 (선택)")
        s7.grid(row=6, column=0, sticky="we", pady=(0, 8))
        s7.columnconfigure(1, weight=1)
        choices = ttk.Frame(s7)
        choices.grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(choices, text="공개 저장소예요. 실내 구조와 측정 시각을 누구나 볼 수 있어요.",
                  foreground="#a04000").pack(anchor="w")
        ttk.Checkbutton(choices, text="녹화 원본과 연결된 폰 기록 자동 올리기", variable=self.gh_auto,
                        command=self._gh_changed).pack(anchor="w")
        ttk.Checkbutton(choices, text="2D·3D 결과와 실시간 예비 녹화도 함께 올리기", variable=self.gh_results,
                        command=self._gh_changed).pack(anchor="w")
        ttk.Label(s7, text="토큰").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.gh_token = tk.StringVar(value=github_upload.load_token())
        ttk.Entry(s7, textvariable=self.gh_token, show="•", width=40).grid(row=1, column=1, sticky="we", padx=6,
                                                                         pady=(6, 0))
        ttk.Button(s7, text="저장하고 연결 확인", command=self.gh_check).grid(row=1, column=2, sticky="w", pady=(6, 0))
        self.gh_state = ttk.Label(s7, text="", foreground="#555", wraplength=540)
        self.gh_state.grid(row=2, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.gh_retry_btn = ttk.Button(s7, text="못 올린 파일 다시 올리기", command=lambda: self.gh_upload(None))
        self.gh_retry_btn.grid(row=3, column=0, columnspan=2, sticky="w", pady=(4, 0))
        ttk.Button(s7, text="깃허브 기록 보기", command=self._gh_open).grid(row=3, column=2, sticky="w")
        self._hint(s7, f"올리는 곳: 깃허브 저장소의 '{github_upload.BRANCH}' 브랜치 → {github_upload.FOLDER}/날짜/ "
                   "폴더예요. 두 칸을 모두 체크하면 새로 만든 지도, 경로, 3D 점과 비교 화면도 올라가요.\n"
                   "본인 계정에서 토큰 만들기 · github.com → Settings → Developer settings → "
                   "Fine-grained tokens → Generate new token → Repository access: 이 저장소만 → "
                   "Permissions: Contents = Read and write → 만든 토큰을 위에 붙여넣기.\n"
                   "토큰은 github_token.txt에 평문으로 저장돼요. 이 파일과 토큰은 공유하지 마세요. "
                   "인터넷이 없으면 기억해 뒀다가 다음에 올려요.", 560).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self._gh_show_state()

        s6 = self._card(f, "파이 관리 (필요할 때만)")
        s6.grid(row=7, column=0, sticky="we", pady=(0, 8))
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
                   "끝낼 때 Ctrl + C. 녹화 파일은 scp로 가져와요.",
                   560).grid(row=4, column=0, columnspan=3, sticky="w", pady=(2, 0))

        ttk.Button(f, text="닫기", command=w.destroy).grid(row=8, column=0, sticky="e", pady=(4, 0))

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
        """1.5초마다 파이 상태 확인 (녹화 화면이 '라즈베리파이로 측정'일 때만)"""
        import time
        while not self.closing:
            if self.live_mode_cache == "live":
                try:
                    st = self._pi_call("GET", f"/status?since={self.pi_since}", timeout=1.5)
                except Exception:
                    st = None
                self.q.put(("ui", self._pi_status, st))
            time.sleep(1.5)

    def _pi_buttons(self, start, stop, update):
        self.pi_start_btn.configure(state="normal" if start else "disabled")
        self.pi_stop_btn.configure(state="normal" if stop else "disabled")
        b = getattr(self, "pi_update_btn", None)
        if b is not None and b.winfo_exists():
            b.configure(state="normal" if update else "disabled")

    def _set_conn(self, text, color, hint):
        self.pi_conn.configure(text=text, foreground=color)
        self.hdr_pi.configure(text=text, foreground=color)
        self.pi_conn_hint.configure(text=hint)
        if self.setup_win is not None and self.setup_win.winfo_exists():
            self.setup_conn.configure(text=text, foreground=color)

    def _pi_status(self, st):
        host = self.pi_host_cache
        if st is None:
            self.pi_ok = False
            self._set_conn("● 파이 연결 안 됨", ERR_FG,
                           f"파이 전원과 핫스팟 연결을 확인하세요 (주소 {host}). "
                           "처음이면 맨 위 [처음 설정…]을 눌러요.")
            self.pi_state.configure(text="")
            self._pi_buttons(False, False, False)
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
        if self.pi_recording and not st["recording"]:
            self._clear_guide()
        if st["recording"] != self.pi_recording and self.page == "home":
            self.pi_recording = st["recording"]
            self.refresh_home()
        self.pi_recording = st["recording"]
        busy = st.get("updating") or self.pi_busy
        self._pi_buttons(start=not (self.pi_recording or busy), stop=self.pi_recording and not self.pi_busy,
                         update=not (self.pi_recording or busy))
        if self.pi_recording:
            el = int(st.get("elapsed") or 0)
            self.pi_state.configure(text=f"● 녹화 중  {el // 60}분 {el % 60:02d}초  —  {st.get('name')}",
                                    foreground=ERR_FG)
        elif not self.pi_busy:
            self.pi_state.configure(text="녹화 준비됨", foreground="#1b7a1b")

    def pi_start(self):
        if not self._rec_manual and naming is not None:
            self._refresh_rec_name()  # 시작 누른 시각으로 날짜시간·회차를 다시 정함
        name = self.live_name.get().strip()
        if not re.match(r"^[\w\-]{1,80}$", name, re.UNICODE):
            messagebox.showwarning("녹화 이름", "녹화 이름은 한글·영어·숫자·_·-만 써 주세요 (예: 교실1_폰IMU_수평_20261217_143022_01).", parent=self.root)
            return
        with_phone = self.phone_stop and not self.phone_stop.is_set()
        if with_phone:
            required = {"gyro", "accel"} if self.live_kind.get() == "3d" else {"gyro"}
            if (not self.phone_path.get() or not required.issubset(self.readings)
                    or any(time.time() - stamp >= 1 for stamp, _ in self.readings.values())):
                messagebox.showwarning("폰 보정 준비 중", "폰에서 ▶를 누르고 자이로 값이 바뀌면 녹화하세요. "
                                       "3D는 LiDAR IMU에서 가속도도 필요해요.", parent=self.root)
                return
        if self.live_proc is None:
            self.live_start()  # 실시간 지도도 같이 켬
            if self.live_proc is None:
                return
        self.pi_busy = True
        self.pi_note = ""
        self.anchors = {}
        self.anchor_session = None
        self._clear_guide()
        self.pair_phone = self.phone_path.get() if with_phone else None
        if self.live_kind.get() == "3d":
            try:
                self.live_proc.stdin.write("IMU " + json.dumps(self.pair_phone) + "\n")
                self.live_proc.stdin.flush()
            except (OSError, ValueError):
                self.pi_busy = False
                messagebox.showwarning("3D 설정", "실시간 지도를 껐다가 다시 시작하세요.", parent=self.root)
                return
            self.log("[3D] " + ("시각별 폰 보정 준비" if self.pair_phone else "폰 없이 고정 기울기 사용"))
        if self.pair_phone:
            from imu import CALIBRATION_LIMIT as imu_limit
            from start_guide import StartGuide
            self.guide = StartGuide(self.live_kind.get(), self.readings)
            self._cue("wait", "라이다 준비 중 · 가만히 계세요")
            self.log(f"[스마트폰] 라이다 기준 6초부터 최대 {imu_limit:.0f}초까지 영점 확인 · 출발 신호까지 멈춰 주세요.")
        self.pi_start_btn.configure(state="disabled")
        self.pi_state.configure(text="녹화 시작하는 중…", foreground="#b05000")
        self.log(f"[파이] 녹화 시작 요청: {name}", "cmd")
        self._bg(lambda: self._pi_call("POST", f"/start?name={urllib.parse.quote(name)}", timeout=8), self._pi_started)

    def _pi_started(self, res):
        self.pi_busy = False
        if isinstance(res, Exception) or not res.get("ok"):
            self._clear_guide()
        if isinstance(res, Exception):
            self.log(f"파이에 녹화 시작을 보내지 못했어요: {res}", "err")
            messagebox.showwarning("녹화 시작", "파이와 연결이 안 돼요. 파이 전원과 핫스팟 연결을 확인하세요.",
                                   parent=self.root)
        elif not res.get("ok"):
            messagebox.showwarning("녹화 시작", res.get("msg", "녹화를 시작하지 못했어요"), parent=self.root)

    def pi_stop(self):
        self._clear_guide()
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
        if naming is not None and naming.parse_name(self.live_name.get().strip()):
            self._refresh_rec_name()  # 다음 녹화는 회차+1, 날짜시간은 그때 다시 정함
        else:
            m = re.match(r"^(.*?)(\d+)$", self.live_name.get().strip())
            if m:  # walk20 → walk21 (옛 이름)
                self.live_name.set(f"{m.group(1)}{int(m.group(2)) + 1:0{len(m.group(2))}d}")
        if not name:
            self.pi_busy = False
            self.log("파이에서 저장된 파일 이름을 못 찾았어요 — scp로 가져오세요 (처음 설정 → 파이 관리)", "warn")
            return
        self.pi_download(name, pairing=(self.pair_phone, self.anchors))
        self.pair_phone = None

    def pi_download(self, name, after=None, pairing=None):
        if not re.fullmatch(r"[\w\-]+[.]csv", name, re.UNICODE):
            self.pi_busy = False
            self.log("파이 녹화 파일 이름을 확인해 주세요.", "err")
            return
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
                if filecmp.cmp(target, tmp, shallow=False):
                    os.remove(tmp)
                    return target, "이미 같은 파일이 있어요"
                stem, ext = os.path.splitext(name)
                tag = time.strftime("%H%M%S")
                target = os.path.join(ROOT, "data", f"{stem}_{tag}{ext}")
                number = 1
                while os.path.exists(target):
                    target = os.path.join(ROOT, "data", f"{stem}_{tag}_{number}{ext}")
                    number += 1
            os.replace(tmp, target)
            return target, ""

        def done(res):
            if pairing and pairing[0] and not isinstance(res, Exception) and not res[1]:
                try:
                    phyphox.pair(res[0], *pairing)
                    self.log(f"[스마트폰] 시간 연결 완료 · {pairing[0]} · 2D·3D를 만들 때 보정을 선택하세요.", "ok")
                except (OSError, ValueError, KeyError, TypeError) as e:
                    self.log(f"[스마트폰] 자동 시간 연결 실패 · {e}", "warn")
            self._pi_downloaded(res)
            if not isinstance(res, Exception) and not res[1]:
                self.gh_upload(res[0])
            if after and not isinstance(res, Exception):
                after()
        self._bg(work, done)

    # ---------------- 깃허브 자동 기록 (laptop/github_upload.py)
    def _gh_open(self):
        webbrowser.open(f"https://github.com/{github_upload.REPO}/tree/{github_upload.BRANCH}/{github_upload.FOLDER}")

    def _gh_changed(self):
        self.gh_cancel.set()
        self.save_settings()
        self._gh_show_state()
        self.gh_upload(None, quiet=True)

    def _gh_tick(self):
        if not self.closing:
            self.root.after(60000, self._gh_tick)
            if not self.gh_busy:
                self.gh_upload(None, quiet=True)

    def _gh_show_state(self, text=None, color="#555"):
        if not (self.setup_win is not None and self.setup_win.winfo_exists() and hasattr(self, "gh_state")):
            return
        if text is None:
            raw = len(github_upload.pending())
            results = len(github_upload.pending_results())
            if not github_upload.load_token():
                text, color = "토큰을 입력하고 저장하세요.", "#b05000"
            elif not self.gh_auto.get():
                text, color = "○ 자동 기록 꺼짐 · 첫 번째 칸을 체크하면 켜져요.", "#777"
            elif self.gh_busy:
                text, color = "깃허브에 올리는 중…", "#b05000"
            else:
                text = "● 자동 기록 켜짐 · " + ("원본과 결과" if self.gh_results.get() else "원본만")
                color = "#1b7a1b"
            if raw or results:
                text += f" · 대기 중인 원본 {raw}건, 결과 {results}건"
        self.gh_state.configure(text=text, foreground=color)

    def gh_check(self):
        tok = self.gh_token.get().strip()
        if not tok:
            messagebox.showwarning("깃허브", "토큰을 붙여넣어 주세요.", parent=self.setup_win or self.root)
            return
        self._gh_show_state("확인하는 중…", "#b05000")

        def done(res):
            if isinstance(res, Exception):
                self._gh_show_state(f"✖ {res}", ERR_FG)
                self.log(f"[깃허브] 연결 안 됨: {res}", "err")
            else:
                try:
                    github_upload.save_token(tok)
                except OSError as e:
                    self._gh_show_state(f"토큰 저장 실패 · {e}", ERR_FG)
                    return
                self.save_settings()
                self._gh_show_state(f"● {res}", "#1b7a1b")
                self.log(f"[깃허브] {res}", "ok")
                self.gh_upload(None, quiet=True)
        self._bg(lambda: github_upload.check(tok), done)

    def _gh_result(self, kind, base, compare=False, lines=()):
        if not (self.gh_auto.get() and self.gh_results.get() and github_upload.load_token()):
            return
        try:
            # 구간 번호만 받아 현재 녹화 옆에서 만든 경로를 구성한다.
            parts = [m[1] for line in lines
                     if (m := re.fullmatch(r"  별도 구간 저장 · .+_part([0-9]+)_3d[.]html", line))]
            files = [Path(base)] if kind == "live" else github_upload.result_files(kind, base, compare, parts)
            github_upload.queue_results(kind, files)
            self.log(f"[깃허브] {kind} 결과 {len(files)}개 대기 · {files[0].name}")
            self.gh_upload(None, quiet=True)
        except (OSError, ValueError, github_upload.UploadError) as e:
            self.log(f"[깃허브] 결과를 대기 목록에 저장하지 못했어요 · {e}", "err")

    def gh_upload(self, path, quiet=False):
        """기록을 먼저 남긴 뒤 한 번에 하나의 작업자만 업로드한다."""
        if not self.gh_auto.get() or not github_upload.load_token():
            if not quiet:
                self._gh_show_state()
            return
        include = self.gh_results.get()
        try:
            if path is not None:
                github_upload.enqueue(path)
                self.log(f"[깃허브] 녹화 대기 · {os.path.basename(path)}")
            if self.gh_busy:
                self.gh_again = True
                return
            if not github_upload.pending() and not (include and github_upload.pending_results()):
                if not quiet:
                    self._gh_show_state()
                return
        except (OSError, ValueError) as e:
            self.log(f"[깃허브] 대기 목록 확인 실패 · {e}", "err")
            return
        self.gh_busy = True
        self._gh_show_state()
        self.gh_cancel = cancel = threading.Event()
        phone = absp(self.phone_path.get()) if self.phone_stop and self.phone_path.get() else None
        last = self.pi_note

        def work():
            msgs = []
            n, left = github_upload.upload_with_queue(None, emit=msgs.append, results=include,
                                                      active_phone=phone, enabled=lambda: not cancel.is_set(), gui=True)
            return n, left, msgs

        def done(res):
            self.gh_busy = False
            if isinstance(res, Exception):
                self.log(f"[깃허브] 오류 · {res}", "err")
            else:
                n, left, msgs = res
                for m in msgs:
                    self.log("[깃허브]" + m.replace("  깃허브:", ""), "warn" if "못 올" in m else "ok")
                if last and self.pi_note == last and n and not left and any(
                        f" {os.path.basename(last)} · 녹화 " in m for m in msgs):
                    self.pi_saved.configure(text=f"방금 저장: {last}  · 깃허브 ✔")
                if n:
                    self.log(f"[깃허브] {n}건 확인 완료 · 남은 작업 {left}건", "ok")
            self._gh_show_state()
            if self.gh_again:
                self.gh_again = False
                self.gh_upload(None, quiet=True)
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
            self.log("[깨끗한 2D 지도 만들기]를 누르거나 녹화 목록에서 이 파일을 골라요", "ok")
        self.home_path = path  # 목록으로 돌아가면 방금 받은 파일이 골라져 있게
        if self.page == "home":
            self.refresh_home(select=path)

    def gh_pick_files(self):
        """녹화 목록 화면: 여러 개를 골라 받고, 받은 녹화를 목록에서 골라 둔다"""
        def got(path):
            if github_download.kind_of(path) in github_download.RECORDING_KINDS:
                self.home_path = path
            if self.page == "home":
                self.refresh_home()
        self.gh_pick(None, got, multi=True, first="녹화 원본", filetypes=[("녹화 파일", "*.csv"), ("모든 파일", "*.*")])

    def gh_pick_results(self):
        self.gh_pick(("2D 지도", "경로", "3D"), lambda _p: self.refresh_results(), multi=True)

    def gh_pick(self, kinds, on_pick, multi=False, first=None, ext=None, filetypes=(("모든 파일", "*.*"),)):
        """깃허브 파일 고르기 창 (토큰 필요 없음). 받은 뒤 on_pick(노트북 경로)를 부른다.
        kinds: 고를 수 있는 종류 (None = 전부), first: 처음에 골라 둘 종류"""
        if self.gh_getting:
            self.log("[깃허브] 아직 받는 중이에요. 끝난 뒤 다시 눌러 주세요.", "warn")
            return
        when, files = self.gh_files
        if files and time.monotonic() - when < 300:  # 5분 안에는 받아 둔 목록을 쓴다 (한 시간 60번 제한)
            self._gh_window(files, kinds, on_pick, multi, first, ext, filetypes)
            return
        self.gh_getting = True
        self.log("[깃허브] 파일 목록 받는 중…")

        def got(res):
            self.gh_getting = False
            if isinstance(res, Exception):
                self.log(f"[깃허브] 목록을 받지 못했어요 · {res}", "warn")
                if messagebox.askyesno("깃허브에서 가져오기", f"목록을 받지 못했어요.\n{res}\n\n"
                                       "대신 이 노트북에 있는 파일에서 고를까요?", parent=self.root):
                    self._local_pick(on_pick, filetypes)
                return
            self.gh_files = (time.monotonic(), res)
            self._gh_window(res, kinds, on_pick, multi, first, ext, filetypes)
        self._bg(github_download.list_files, got)

    def _local_pick(self, on_pick, filetypes):
        start = self.settings.get("last_dir") or os.path.join(ROOT, "data")
        p = filedialog.askopenfilename(parent=self.root, initialdir=start, filetypes=list(filetypes))
        if p:
            self.settings["last_dir"] = os.path.dirname(p)
            self._picked_file(p, on_pick)

    def _picked_file(self, path, on_pick):
        if path.lower().endswith(".csv") and github_download.kind_of(path) in github_download.RECORDING_KINDS:
            self._remember_recording(path)
        on_pick(path)

    def _gh_window(self, files, kinds, on_pick, multi, first, ext, filetypes):
        win = tk.Toplevel(self.root)
        win.title("깃허브에서 가져오기")
        win.transient(self.root)
        win.geometry("760x520")
        asked, kinds = kinds, kinds or github_download.KINDS
        counts = {k: len(github_download.search(files, (k,), ext=ext)) for k in kinds}
        kinds = [k for k in kinds if counts[k]]
        kind = tk.StringVar(value=first if first in kinds else "전체")
        text = tk.StringVar()

        top = ttk.Frame(win, padding=(8, 8, 8, 4))
        top.pack(fill="x")
        ttk.Label(top, text="종류", font=self.bold_font).pack(side="left", padx=(0, 6))
        for k in (["전체"] if len(kinds) != 1 else []) + kinds:
            n = sum(counts.values()) if k == "전체" else counts[k]
            ttk.Radiobutton(top, text=f"{k} {n}", value=k if len(kinds) != 1 else "전체", variable=kind).pack(
                side="left", padx=3)
        row = ttk.Frame(win, padding=(8, 0, 8, 6))
        row.pack(fill="x")
        ttk.Label(row, text="검색", font=self.bold_font).pack(side="left", padx=(0, 6))
        entry = ttk.Entry(row, textvariable=text)
        entry.pack(side="left", fill="x", expand=True)
        ttk.Label(row, text="이름이나 날짜 (예: walk 12-16)", foreground="#555").pack(side="left", padx=(8, 0))

        foot = ttk.Frame(win, padding=8)
        foot.pack(side="bottom", fill="x")
        state = ttk.Label(foot, text="", foreground="#555")
        state.pack(side="left")
        box = ttk.Frame(win, padding=(8, 0))
        box.pack(fill="both", expand=True)
        cols = ("name", "kind", "date", "size")
        tv = ttk.Treeview(box, columns=cols, show="headings", selectmode="extended" if multi else "browse")
        for c, t, w in zip(cols, ("이름", "종류", "날짜", "크기"), (360, 110, 110, 90)):
            tv.heading(c, text=t, anchor="w")
            tv.column(c, width=w, anchor="w", stretch=c == "name")
        sb = ttk.Scrollbar(box, command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        tv.pack(fill="both", expand=True)

        def fill(*_):
            tv.delete(*tv.get_children())
            want = kinds if kind.get() == "전체" else (kind.get(),)
            names = github_download.search(files, want, text.get(), ext) if kinds else []
            for n in names:
                tv.insert("", "end", iid=n, values=(os.path.basename(n), github_download.kind_of(n),
                                                    n.split("/")[0], f"{files[n] / 1e6:.1f} MB"))
            if names:
                tv.selection_set(names[0])
            get_btn.configure(state="normal" if names else "disabled")
            state.configure(text=f"{len(names)}개" + (" · Ctrl을 누르고 여러 개 선택" if multi and names else ""))

        def ok(*_):
            picked = list(tv.selection())
            if picked:
                win.destroy()
                self._gh_download(picked, files, on_pick)

        def reload():
            win.destroy()
            self.gh_files = (0, None)
            self.gh_pick(asked, on_pick, multi, first, ext, filetypes)

        def local():
            win.destroy()
            self._local_pick(on_pick, filetypes)

        get_btn = ttk.Button(foot, text="가져오기", command=ok)
        get_btn.pack(side="right")
        ttk.Button(foot, text="이 노트북에서 찾기…", command=local).pack(side="right", padx=6)
        ttk.Button(foot, text="목록 새로 고침", command=reload).pack(side="right")
        kind.trace_add("write", fill)
        text.trace_add("write", fill)
        tv.bind("<Double-1>", lambda e: ok() if tv.identify_row(e.y) else None)
        entry.bind("<Return>", ok)
        win.bind("<Escape>", lambda _e: win.destroy())
        fill()
        entry.focus_set()

    def _gh_download(self, names, files, on_pick):
        self.gh_getting = True
        self.log(f"[깃허브] {len(names)}개 가져오는 중…")

        def work():
            msgs, paths, error = [], [], None
            for n in names:
                msgs.append(f"가져오는 중 · {n}")
                try:
                    paths.append(github_download.download(n, files, emit=msgs.append))
                except (OSError, github_download.DownloadError) as e:  # 앞에서 받은 파일은 그대로 쓴다
                    error = e
                    break
            return paths, msgs, error

        def done(res):
            self.gh_getting = False
            paths, msgs, error = ([], [], res) if isinstance(res, Exception) else res
            for m in msgs:
                self.log("[깃허브] " + m.strip(), "ok" if "✔" in m else None)
            for p in paths:
                self._picked_file(p, on_pick)
            if error:
                self.log(f"[깃허브] 가져오지 못했어요 · {error}", "err")
                messagebox.showwarning("깃허브에서 가져오기", f"가져오지 못했어요.\n{error}", parent=self.root)
            else:
                self.log(f"[깃허브] 가져오기 끝 · {len(paths)}개", "ok")
        self._bg(work, done)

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

    def _refresh_rec_name(self):
        """장소·센서·기울기 칸으로 파일 이름을 다시 만든다 (날짜시간은 지금, 회차는 다음 번호)."""
        if naming is None:
            return
        self._rec_manual = False
        when = time.localtime()
        # 노트북 data/에 이미 있는 같은 조건 녹화를 보고 다음 회차를 정한다 (파이에만 있는 건 파이에서 올려줌)
        n = naming.next_round(os.path.join(ROOT, "data"), self.rec_place.get(),
                              self.rec_sensor.get(), self.rec_tilt.get(), when)
        name = naming.make_name(self.rec_place.get(), self.rec_sensor.get(),
                                self.rec_tilt.get(), when, n)
        self._rec_setting = True
        try:
            self.live_name.set(name)
        finally:
            self._rec_setting = False

    def _update_picmd(self):
        name = self.live_name.get().strip() or "walk20"
        self.live_picmd.set(f"cd ~/{PI_REPO} && source .venv/bin/activate && python rpi/record_2d.py --name {name} --live")

    def _copy(self, text):
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.log(f"복사했어요: {text}", "ok")

    def _live_mode_changed(self):
        self.live_mode_cache = self.live_mode.get()
        live = self.live_mode.get() == "live"
        for w in (self.live_pi, self.live_rp):
            w.pack_forget()
        (self.live_pi if live else self.live_rp).pack(fill="x", before=self.rec_steps)
        self.live_3d.pack_forget()
        self.view_bar.pack_forget()
        if self.live_kind.get() == "3d":
            self.live_3d.pack(fill="x", pady=(8, 0), before=self.rec_steps)
            self.view_bar.pack(side="right")
        (self.rec_bar_rp if live else self.rec_bar_pi).grid_remove()
        (self.rec_bar_pi if live else self.rec_bar_rp).grid()
        if live:
            self.rec_name_row.grid()
        else:
            self.rec_name_row.grid_remove()
        if live:
            steps = ("순서\n"
                     "1. [● 녹화 시작] → 폰 사용 시 출발 신호까지 정지. 폰 없이 찍으면 첫 점이 뜬 뒤 3초 정지\n"
                     "2. [■ 녹화 끝]\n\n"
                     "와이파이가 끊겨도 파이 녹화 파일은 그대로 저장돼요.")
        else:
            self._set_conn("○ 파이 안 씀 (녹화 재생)", "#777", "라이다 없이 예전 녹화를 다시 보여줘요.")
            steps = ("순서\n"
                     "1. 재생할 녹화 고르기 (walk17이 가장 잘 된 녹화)\n"
                     "2. [▶ 재생 시작]\n"
                     "3. [일시정지]로 멈추고, 시간 막대를 끌어 원하는 순간으로 가요\n"
                     "4. 다른 녹화로 바꾸려면 [■ 재생 끝] 후 다시 시작")
        if self.live_kind.get() == "3d":
            steps = steps.split("\n\n")[0]  # 3D 설정 칸이 있어서 자리가 모자라요. 순서만 보여줘요
        self.rec_steps.configure(text=steps)
        self._map_redraw()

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
        if self.live_kind.get() == "3d":
            cmd.append("--3d")
            if (self.live_mode.get() != "replay" and self.phone_stop and not self.phone_stop.is_set()
                    and self.phone_path.get()):
                cmd += ["--live-imu", self.phone_path.get()]
            ceil, hgt = self.live_ceiling.get().strip(), self.live_height.get().strip()
            try:
                if any(v and not 0 < float(v) < math.inf for v in (ceil, hgt)):
                    raise ValueError
            except ValueError:
                messagebox.showwarning("입력 확인", "천장 높이와 라이다 높이에는 0보다 큰 숫자(m)를 넣어 주세요 (예: 3.0).",
                                       parent=self.root)
                return
            if ceil:
                cmd += ["--ceiling", ceil]
            if hgt:
                cmd += ["--height", hgt]
            if self.live_down180.get():
                cmd += ["--down", "180"]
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
        self.live_open_browser = False  # 지도는 녹화 화면 안에 그려요. 브라우저는 [노트북에서] 버튼으로
        self.live_ready = False
        self._map_reset()
        self._map_redraw()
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
        self.rp_pause_btn.configure(state="normal" if on else "disabled", text="일시정지")
        self.rp_scale.configure(state="normal" if on else "disabled")
        if not on:
            self.rp_scale.set(0)
            self.rp_time.configure(text="0:00 / 0:00")
        self.live_off_btn.configure(state="normal" if on else "disabled")
        self.live_browser_btn.configure(state="normal" if on else "disabled")

    def _live_line(self, line):
        started = re.fullmatch(r"  새 녹화 받는 중 → 예비 저장 data[/\\](live_[0-9_]+[.]csv)", line)
        if started:
            self.gh_live_path = os.path.join(ROOT, "data", started[1])
        saved = re.match(r"  저장됨: data[/\\](live_[0-9_]+[.]csv)  →", line)
        if saved:
            self.gh_live_path = None
            self._gh_result("live", os.path.join(ROOT, "data", saved[1]))
        if line.startswith("IMU_SYNC "):
            if self.pair_phone:
                _, session, n, t, received = line.split()
                if not self.anchors:
                    self.anchor_session = session
                if self.anchor_session == session:
                    self.anchors.setdefault(int(n), (float(t), float(received)))
            return
        if "Ctrl + C" in line and "끝내려면" in line:  # 명령 창용 안내라 GUI에서는 빼요
            return
        self.log(line)
        m = re.search(r"노트북: (http://\S+)", line)
        if m:
            self.live_local_url = m.group(1)
            self.live_ready = True
            src = "● 녹화 재생 중" if self.live_mode.get() == "replay" else "● 켜짐 — 파이 측정값 기다리는 중"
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
            self.live_state.configure(text="● 파이에서 받는 중", foreground="#1b7a1b")

    def _live_end(self, code):
        self.live_proc = None
        self._clear_guide()
        self.live_ready = False
        self._live_buttons(False)
        self._map_redraw()
        self.live_state.configure(text="꺼져 있음", foreground="#777")
        self.live_url.set("(켜면 나와요)")
        self.live_url_more.configure(text="")
        if code not in (0, None) and code > 0:
            self.log(f"✘ 실시간 지도가 오류로 꺼졌어요 (종료 코드 {code}) — 위 로그를 확인하세요", "err")
        else:
            self.log("✔ 실시간 지도 꺼짐", "ok")
        if self.pending_replay and not self.closing:
            self.pending_replay = False
            self.live_start()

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
        self._file_row(box, 1, "폰 CSV", phone, lambda: find_files(lambda n: n.endswith(".csv")
                       and (n.startswith("phone_") or n.endswith(".phone.csv"))), [("센서 기록", "*.csv")],
                       kinds=("폰 기록",))
        ttk.Label(box, text="시작 시차(초)").grid(row=2, column=0, sticky="w")
        entry = ttk.Frame(box)
        entry.grid(row=2, column=1, columnspan=2, sticky="w")
        ttk.Entry(entry, textvariable=start, width=8).pack(side="left")
        self._hint(entry, "  자동 연결 시 비워 두세요.").pack(side="left")
        hint = "라이다 0초일 때의 폰 경과 시간이에요. 보정 결과는 따로 저장해요."
        if mode == "3d":
            hint += " 폰·태블릿의 낮은 쪽은 센서로 자동 감지해요."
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
        ttk.Label(f, text="아래 칸은 모두 비워도 돼요.", foreground="#555").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))
        self.file2d = tk.StringVar()
        self._file_row(f, 1, "녹화 파일", self.file2d, self._recordings,
                       [("녹화 파일", "*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_2d)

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
            messagebox.showwarning("녹화 파일", "녹화 파일을 골라 주세요 (장소_센서_기울기_날짜시간_회차.csv 또는 walk*.csv).", parent=self.root)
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
        self._gh_result("2D", base, compare)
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
                       [("녹화 파일", "*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_3d)
        self.route_box = ttk.Frame(f)
        self.route_box.grid(row=2, column=0, columnspan=3, sticky="we")
        self.route_box.columnconfigure(1, weight=1)
        self._file_row(self.route_box, 0, "위치(경로) 파일", self.poses3d, self._trajs,
                       [("경로 파일", "*_traj.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], kinds=("경로",))
        self.single_hint = self._hint(f, "수평 녹화 없이 기울인 파일과 같은 때의 LiDAR IMU 기록으로 "
                                      "경로를 추정해요. 태블릿을 가로로 고정한 녹화도 쓸 수 있어요.", 460)
        self.single_hint.grid(row=3, column=0, columnspan=3, sticky="w")

        self.floor_map = tk.StringVar()
        self.file3d.trace_add("write", lambda *_: self.floor_map.set(""))
        self.floor_box = ttk.LabelFrame(f, text="3D 아래에 2D 지도 깔기 · 선택", padding=8)
        self.floor_box.grid(row=8, column=0, columnspan=3, sticky="we", pady=(10, 0))
        self.floor_box.columnconfigure(1, weight=1)
        self._file_row(self.floor_box, 0, "2D 지도", self.floor_map,
                       lambda: find_files(lambda n: n.lower().endswith("_map.csv"), self.settings.get("last_dir")),
                       [("2D 지도", "*_map.csv"), ("CSV", "*.csv")], width=24, kinds=("2D 지도",))
        ttk.Button(self.floor_box, text="비우기", command=lambda: self.floor_map.set("")).grid(row=0, column=3)
        self._hint(self.floor_box, "같은 공간의 *_map.csv가 있으면 골라요. 비워도 3D를 만들 수 있어요. "
                   "벽에 맞춰 배치하고 3D 뷰어에서 조절할 수 있어요.", 440).grid(
                       row=1, column=0, columnspan=4, sticky="w")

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

        self.auto_height = ttk.Radiobutton(box, text="폰 기울기와 라이다로 높이 자동 추정", value="auto",
                                           variable=self.mode3d, command=self._mode_changed)
        self.auto_height.grid(row=5, column=0, columnspan=4, sticky="w", pady=(8, 0))
        self.auto_hint = self._hint(box, "평평한 바닥이 여러 각도에서 보일 때 사용해요. "
                                    "녹화 전체에 한 높이를 적용해요.", 420)
        self.auto_hint.grid(row=6, column=0, columnspan=4, sticky="w", padx=(20, 0))

        # 숙인 방향
        self.down3d = tk.StringVar(value="0")
        dbox = ttk.LabelFrame(f, text="아래로 숙인 쪽", padding=8)
        dbox.grid(row=5, column=0, columnspan=3, sticky="we", pady=(10, 0))
        ttk.Radiobutton(dbox, text="라이다 0° 표시(삼각형) 쪽", value="0",
                        variable=self.down3d).pack(anchor="w")
        ttk.Radiobutton(dbox, text="반대쪽", value="180", variable=self.down3d).pack(anchor="w")
        ttk.Label(dbox, text="라이다 본체의 삼각형을 기준으로 골라요. 폰·태블릿은 자동 감지해요.",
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
        self.adv3d.grid(row=9, column=0, columnspan=3, sticky="we", pady=(10, 0))
        self.form3d_adv = OptionForm(self.adv3d.body, adv)
        self.form3d_adv.pack(fill="x")
        self.legacy_widgets = [widget for row, option in enumerate(adv)
                               if option["dest"] not in SINGLE_OPTIONS
                               for widget in self.form3d_adv.grid_slaves(row=row)]

        btns = ttk.Frame(f)
        btns.grid(row=10, column=0, columnspan=3, sticky="w", pady=12)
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
        for box in (self.single_hint, self.floor_box, self.auto_height, self.auto_hint):
            box.grid() if single else box.grid_remove()
        if not single and self.mode3d.get() == "auto":
            self.mode3d.set("direct")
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
        self.height_entry.configure(state="normal" if self.mode3d.get() == "direct" else "disabled")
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
                                   "없으면 2D 지도 화면에서 같은 코스를 수평으로 걸은 녹화로 먼저 지도를 만드세요.",
                                   parent=self.root)
            return
        try:
            args = [] if single else ["--poses", poses]
            if single and self.floor_map.get().strip():
                floor = self.floor_map.get().strip()
                if not os.path.isfile(absp(floor)):
                    raise ValueError("2D 지도 파일이 없어요. 다시 선택하거나 [비우기]를 누르세요.")
                args += ["--map", floor]
            if single and self.mode3d.get() == "auto":
                args += ["--auto-height"]
            elif self.mode3d.get() == "ceiling":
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
        self._gh_result("3D", base, compare, lines)
        main = next((ln.strip() for ln in lines if ln.startswith("높이 ") and "기울기" in ln), "")
        m = next((re.search(r"천장 높이 약 [\d.]+ ?m", ln) for ln in lines if ln.startswith("확인용:")), None)
        route = next((ln.strip() for ln in lines if ln.startswith("추정 경로 ·")), "")
        angles = next((ln.strip() for ln in lines if ln.startswith("점마다 측정 시각")), "")
        summary = "\n".join(x for x in [main.split(", 숙인")[0], angles, m.group(0) if m else "", route] if x)
        warn = [ln.strip() for ln in lines if ln.strip().startswith("⚠")]
        hint = "실제 천장과 많이 다르면 '아래로 숙인 쪽'을 바꿔 보세요."
        if any(ln.startswith("높이 자동 추정 ·") for ln in lines):
            hint = "자동 추정한 높이를 확인하세요. 바닥이 잘 안 보인다면 높이를 직접 넣어 보세요."
        if any(ln.startswith("2D 바닥 지도 ·") for ln in lines):
            hint += " [3D 뷰어 열기]에서 바닥 지도를 조절할 수 있어요."
        base += "_3d"
        if compare:
            open_in_browser(base + "_compare.html")
        self._set_preview(self.tab3d, base + ".png", summary, "\n".join([hint] + warn))

    # ------------------------------------------------ 결과 탭
    def _tab_results(self):
        f = ttk.Frame(self.nb, padding=8)
        self.nb.add(f, text="결과")
        ttk.Label(f, text="처음 설정 → 6 깃허브 자동 기록에서 두 칸을 체크하면 앞으로 만든 결과도 올라가요.",
                  foreground="#555", wraplength=600).pack(anchor="w")
        ttk.Button(f, text="깃허브 기록 보기", command=self._gh_open).pack(anchor="w")
        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=6)
        ttk.Button(bar, text="새로 고침", command=self.refresh_results).pack(side="left")
        ttk.Button(bar, text="깃허브에서 가져오기…", command=self.gh_pick_results).pack(side="left", padx=(6, 0))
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
        titles = {str(self.tab2d): "2D 지도 만들기", str(self.tab3d): "3D 만들기",
                  str(self.tabres): "모든 결과 파일", str(self.tabphone): "스마트폰 센서"}
        self.work_title.configure(text=titles.get(cur, ""))
        self.work_back_btn.configure(text="← 녹화 화면" if self.work_back == "record" else "← 녹화 목록")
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
        if text.strip():
            self.log_last.configure(text=text.strip()[:140], foreground=ERR_FG if tag == "err" else "#555")
        if tag == "err" and not self.log_open:
            self.toggle_log(True)

    def clear_log(self):
        self.logtext.configure(state="normal")
        self.logtext.delete("1.0", "end")
        self.logtext.configure(state="disabled")
        self.log_last.configure(text="")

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
        self.toggle_log(True)  # 진행 상황이 보이게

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
        for key, var in (("file", self.live_file), ("speed", self.live_speed),
                         ("pi_host", self.pi_host), ("pi_user", self.pi_user)):
            if tl.get(key):
                var.set(tl[key])
        if tl.get("place") is not None or tl.get("sensor") is not None or tl.get("tilt") is not None:
            # 새 칸이 저장돼 있으면 그걸로 새 이름을 만든다 (날짜시간은 지금으로 다시 정함)
            if tl.get("place") is not None:
                self.rec_place.set(tl["place"])
            if tl.get("sensor") in ("없음", "폰IMU"):
                self.rec_sensor.set(tl["sensor"])
            if tl.get("tilt"):
                self.rec_tilt.set(tl["tilt"])
        elif tl.get("name"):
            self.live_name.set(tl["name"])  # 옛 이름(walk20 등)은 그대로
        self.live_loop.set(tl.get("loop", True))
        for v, val in zip(self.live_blind, tl.get("blind") or ["", ""]):
            v.set(val)
        if tl.get("kind") in ("2d", "3d"):
            self.live_kind.set(tl["kind"])
            self._kind_prev = tl["kind"]
        self.live_ceiling.set(tl.get("ceiling", ""))
        self.live_height.set(tl.get("height", "1.5"))
        self.live_down180.set(bool(tl.get("down180", False)))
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
            if t3.get("mode") in ("ceiling", "direct", "auto"):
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
        s["github_auto"] = self.gh_auto.get()
        s["github_results"] = self.gh_results.get()
        s["live"] = {"mode": self.live_mode.get(), "name": self.live_name.get(), "file": self.live_file.get(),
                     "speed": self.live_speed.get(), "loop": self.live_loop.get(),
                     "pi_host": self.pi_host.get(), "pi_user": self.pi_user.get(),
                     "place": self.rec_place.get(), "sensor": self.rec_sensor.get(), "tilt": self.rec_tilt.get(),
                     "blind": [v.get() for v in self.live_blind], "kind": self.live_kind.get(),
                     "ceiling": self.live_ceiling.get(), "height": self.live_height.get(),
                     "down180": self.live_down180.get()}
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
        # 창을 닫는 동안에는 마지막 저장 알림이 화면에 전달되지 않는다.
        if self.gh_live_path and self.gh_auto.get() and self.gh_results.get() and github_upload.load_token():
            try:
                github_upload.queue_results("live", [self.gh_live_path])
            except (OSError, github_upload.UploadError) as e:
                messagebox.showwarning("예비 녹화", f"깃허브 대기 사본 저장 실패 · {e}", parent=self.root)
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
