"""녹화 파일 이름 규칙 — 장소_추가센서_기울기조건_날짜시간_회차

  예: 교실1_폰IMU_수평_20261217_143022_01.csv
      교실1_없음_기울기30도_20261217_143055_02.csv
      교실1위치1_없음_스윕0-90_20261217_144010_01.csv

- 장소: 측정한 곳 (예: 교실1, 복도, 체육관). 비우면 장소없음
- 추가센서: 라이다에 같이 기록한 센서 (없음, 폰IMU). 비우면 없음
- 기울기조건: 수평, 기울기30도, 기울기65도, 기울임, 스윕0-90(멈춰서 스캔)
- 날짜시간: 녹화 시작 시각 YYYYMMDD_HHMMSS (로컬 시간, 정렬하면 시간순)
- 회차: 같은 날 같은 장소·센서·기울기로 몇 번째인지 (01, 02 ...)

옛 이름(walk01.csv, pos01.csv)도 계속 읽을 수 있게 is_recording()이 둘 다 알아봐요.
"""
import os
import re
import time

# 파일명에 쓸 수 없는 글자 (윈도우·깃허브 공통)
_BAD = re.compile(r'[/\\:*?"<>|\s_]+')
_DASHES = re.compile(r"-{2,}")
_RESULT_SUFFIX = re.compile(r"_(map|traj|3d|features|single|part\d+)(_.*)?$", re.I)
# 장소_센서_기울기_YYYYMMDD_HHMMSS_NN (NN은 2~3자리)
_NEW_RE = re.compile(
    r"^(?P<place>.+?)_(?P<sensor>.+?)_(?P<tilt>.+?)_"
    r"(?P<date>\d{8})_(?P<time>\d{6})_(?P<round>\d{2,3})$"
)
# 파이·GUI 이름 검증: 한글·영어·숫자·_·- 만 (확장자 없음)
NAME_OK = re.compile(r"^[\w\-]{1,80}$", re.UNICODE)

DEFAULT_PLACE = "장소없음"
DEFAULT_SENSOR = "없음"
DEFAULT_TILT = "수평"


def sanitize_part(text, default, max_len):
    """이름 한 칸을 파일명에 안전하게 바꾼다. _는 구분자라 -로 바꾼다."""
    s = "" if text is None else str(text).strip()
    s = _BAD.sub("-", s).strip("-")
    s = _DASHES.sub("-", s).strip("-")
    if not s:
        s = default
    return s[:max_len].strip("-") or default


def make_name(place=None, sensor=None, tilt=None, when=None, round_no=1):
    """파일 이름(확장자 없음)을 만든다. when은 time.struct_time 또는 None(지금)."""
    p = sanitize_part(place, DEFAULT_PLACE, 20)
    s = sanitize_part(sensor, DEFAULT_SENSOR, 12)
    t = sanitize_part(tilt, DEFAULT_TILT, 16)
    if when is None:
        when = time.localtime()
    date = time.strftime("%Y%m%d", when)
    clock = time.strftime("%H%M%S", when)
    try:
        n = int(round_no)
    except (TypeError, ValueError):
        n = 1
    n = max(1, n)
    return f"{p}_{s}_{t}_{date}_{clock}_{n:02d}"


def make_filename(place=None, sensor=None, tilt=None, when=None, round_no=1):
    return make_name(place, sensor, tilt, when, round_no) + ".csv"


def parse_name(name):
    """새 이름이면 {place, sensor, tilt, date, time, round, partial}을, 아니면 None."""
    if not name:
        return None
    stem = os.path.basename(str(name))
    if stem.lower().endswith(".csv"):
        stem = stem[:-4]
    partial = False
    if stem.endswith("_partial"):
        partial = True
        stem = stem[: -len("_partial")]
    m = _NEW_RE.match(stem)
    if not m:
        return None
    d = m.groupdict()
    # 날짜·시간이 말이 되는지 대충만 확인 (01~12월, 00~23시 등)
    try:
        month, day = int(d["date"][4:6]), int(d["date"][6:8])
        hour, minute, sec = int(d["time"][:2]), int(d["time"][2:4]), int(d["time"][4:6])
        if not (1 <= month <= 12 and 1 <= day <= 31 and hour <= 23 and minute <= 59 and sec <= 59):
            return None
    except ValueError:
        return None
    d["round"] = int(d["round"])
    d["partial"] = partial
    return d


def is_valid_name(name):
    """파이·GUI가 받아도 되는지 (확장자 없는 이름 기준)."""
    return bool(name) and bool(NAME_OK.match(str(name).strip()))


def is_new_recording(name):
    """새 형식 녹화 원본인지 (결과 파일 _map 등은 제외)."""
    if not name:
        return False
    stem = os.path.basename(str(name))
    if stem.lower().endswith(".csv"):
        stem = stem[:-4]
    if _RESULT_SUFFIX.search(stem):
        return False
    return parse_name(stem) is not None


def is_old_walk(name):
    """옛 walk*.csv 녹화 원본인지 (결과 _map 등은 제외)."""
    n = os.path.basename(str(name)).lower() if name else ""
    return n.startswith("walk") and n.endswith(".csv") and not re.search(
        r"_(map|traj|3d|features)\.csv$", n)


def is_walk_recording(name):
    """걸으면서 녹화한 파일인지 (옛 walk + 새 형식 중 스윕이 아닌 것)."""
    if is_old_walk(name):
        return True
    info = parse_name(name)
    if info is None:
        return False
    if _RESULT_SUFFIX.search(os.path.basename(str(name))[:-4] if str(name).lower().endswith(".csv") else os.path.basename(str(name))):
        return False
    return not info["tilt"].startswith("스윕")


def is_any_recording(name):
    """녹화 원본이면 무엇이든 (옛 walk/pos + 새 형식). 업데이트 때 덮어쓰기 금지용."""
    if is_old_walk(name):
        return True
    n = os.path.basename(str(name)).lower() if name else ""
    if n.startswith("pos") and n.endswith(".csv") and not re.search(r"_(map|traj|3d|features)\.csv$", n):
        return True
    return is_new_recording(name)


def next_round(out_dir, place, sensor, tilt, when=None):
    """같은 날 같은 장소·센서·기울기로 이미 몇 번 찍었는지 보고 다음 회차를 준다."""
    if when is None:
        when = time.localtime()
    date = time.strftime("%Y%m%d", when)
    prefix = "_".join([
        sanitize_part(place, DEFAULT_PLACE, 20),
        sanitize_part(sensor, DEFAULT_SENSOR, 12),
        sanitize_part(tilt, DEFAULT_TILT, 16),
        date,
    ]) + "_"
    best = 0
    try:
        names = os.listdir(out_dir)
    except OSError:
        return 1
    for f in names:
        if not f.startswith(prefix):
            continue
        info = parse_name(f)
        if info is not None:
            best = max(best, info["round"])
    return best + 1


def unique_name(out_dir, place, sensor, tilt, when=None, round_no=None):
    """이미 있는 파일이면 회차를 올려서 겹치지 않는 이름을 준다."""
    if when is None:
        when = time.localtime()
    n = round_no if round_no is not None else next_round(out_dir, place, sensor, tilt, when)
    try:
        n = int(n)
    except (TypeError, ValueError):
        n = 1
    n = max(1, n)
    while True:
        name = make_name(place, sensor, tilt, when, n)
        if not os.path.exists(os.path.join(out_dir, name + ".csv")):
            return name
        n += 1


def tilt_label_sweep(start_deg, end_deg):
    """멈춰서 스캔의 기울기 조건 이름 (예: 스윕0-90, 기울기0도)."""
    s, e = float(start_deg), float(end_deg)
    fmt = lambda v: str(int(v)) if float(v).is_integer() else f"{v:g}"
    if s == e:
        return f"기울기{fmt(s)}도"
    return f"스윕{fmt(s)}-{fmt(e)}"
