"""
녹화 파일을 깃허브에 자동으로 기록 (노트북, git 없이 웹 API로)

  python laptop/github_upload.py --check              # 토큰과 저장소 연결 확인
  python laptop/github_upload.py data/walk20.csv      # 녹화 하나 올리기 (폰 기록이 연결돼 있으면 같이)
  python laptop/github_upload.py --pending            # 인터넷이 없어서 못 올린 것 다시 올리기
  python laptop/github_upload.py --list               # 깃허브에 올라간 녹화 목록
  python laptop/github_upload.py --get walk20.csv     # 깃허브에서 노트북 data/로 가져오기 (다른 컴퓨터에서)

- 올리는 곳: 저장소의 `recordings` 브랜치, `recordings/auto/날짜/` 폴더. main에는 올리지 않아요
  (코드는 PR로만 합치는 약속). 필요하면 나중에 PR로 main에 합쳐요.
- 같이 올리는 것: walkNN.csv, walkNN.imu.json(폰 시간 연결), 그 폰 기록 CSV.
  그리고 `recordings/auto/목록.csv`에 한 줄 (날짜, 이름, 바퀴 수, 길이, 폰 여부).
- 한 녹화 = 커밋 하나. 같은 이름이 이미 있고 내용도 같으면 건너뛰고, 내용이 다르면 시각을 붙여 따로 올려요.
- 토큰은 저장소 맨 위 `github_token.txt`에 저장 (깃허브에는 안 올라감, .gitignore).
  GUI [처음 설정…] → "깃허브 자동 기록"에서 넣어요.
- 인터넷이 안 되면 `data/github_queue.json`에 적어 두고, 다음 녹화 때나 GUI를 켤 때 다시 올려요.
"""
import argparse
import base64
import hashlib
import json
import os
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = "kimdduramy/rplidar-3d-pointcloud"
BRANCH = "recordings"
FOLDER = "recordings/auto"
INDEX = FOLDER + "/목록.csv"
INDEX_HEAD = "올린 시각,녹화 날짜,이름,바퀴 수,길이(초),핸드폰 기록,파일\n"
TOKEN_PATH = os.path.join(ROOT, "github_token.txt")
QUEUE_PATH = os.path.join(ROOT, "data", "github_queue.json")
API = os.environ.get("CHUNGMI_GITHUB_API", "https://api.github.com")  # 시험할 때만 바꿈
MAX_BYTES = 50 * 1024 * 1024


class UploadError(Exception):
    pass


# ---------------------------------------------------------------- 토큰
def load_token():
    tok = os.environ.get("CHUNGMI_GITHUB_TOKEN", "").strip()
    if tok:
        return tok
    try:
        with open(TOKEN_PATH, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def save_token(token):
    with open(TOKEN_PATH, "w", encoding="utf-8") as f:
        f.write(token.strip() + "\n")


# ---------------------------------------------------------------- 웹 API
def _call(token, method, path, body=None, ok404=False):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(API + path, data=data, method=method, headers={
        "Authorization": f"Bearer {token}",
        "Accept": "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
        "User-Agent": "chungmi-lidar-gui",
        **({"Content-Type": "application/json"} if data else {}),
    })
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            raw = r.read()
            return json.loads(raw) if raw else {}
    except urllib.error.HTTPError as e:
        if ok404 and e.code == 404:
            return None
        try:
            msg = json.loads(e.read()).get("message", "")
        except Exception:
            msg = ""
        if e.code == 401:
            raise UploadError("토큰이 틀렸거나 만료됐어요. 새 토큰을 만들어 넣어 주세요.") from None
        if e.code in (403, 404):
            raise UploadError(f"저장소에 쓸 권한이 없어요 ({e.code} {msg}). 토큰에 이 저장소의 "
                              "'Contents: Read and write' 권한을 주세요.") from None
        raise UploadError(f"깃허브 오류 {e.code} {msg}") from None
    except (urllib.error.URLError, OSError) as e:
        raise UploadError(f"인터넷 연결이 안 돼요 ({getattr(e, 'reason', e)})") from None


def check(token):
    """연결 확인. 반환: 안내 문장"""
    if not token:
        raise UploadError("토큰이 없어요.")
    info = _call(token, "GET", f"/repos/{REPO}")
    if info is None or not (info.get("permissions") or {}).get("push", True):
        raise UploadError("이 토큰으로는 저장소에 쓸 수 없어요. 'Contents: Read and write' 권한을 주세요.")
    # 저장소 정보의 권한은 사람 기준이라, 토큰으로 실제로 써 봐야 알 수 있음 (빈 조각 하나, 어디에도 안 붙음)
    _call(token, "POST", f"/repos/{REPO}/git/blobs", {"content": "", "encoding": "utf-8"})
    _branch_head(token)
    return f"연결됨 · {REPO} 의 {BRANCH} 브랜치에 올려요"


def _branch_head(token):
    """recordings 브랜치의 마지막 커밋. 없으면 main에서 새로 만든다."""
    ref = _call(token, "GET", f"/repos/{REPO}/git/ref/heads/{BRANCH}", ok404=True)
    if ref is None:
        info = _call(token, "GET", f"/repos/{REPO}")
        base = _call(token, "GET", f"/repos/{REPO}/git/ref/heads/{info.get('default_branch', 'main')}")
        ref = _call(token, "POST", f"/repos/{REPO}/git/refs",
                    {"ref": f"refs/heads/{BRANCH}", "sha": base["object"]["sha"]})
    return ref["object"]["sha"]


def blob_sha(data):
    return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


# ---------------------------------------------------------------- 무엇을 올릴지
def recording_files(walk_path):
    """녹화 하나에 딸린 파일들: [(노트북 경로, 저장소 안 이름)]"""
    files = [walk_path]
    stem = os.path.splitext(walk_path)[0]
    pair = stem + ".imu.json"
    phone = None
    if os.path.isfile(pair):
        files.append(pair)
        try:
            with open(pair, encoding="utf-8") as f:
                info = json.load(f)
            name = info.get("phone") or info.get("phone_file") or info.get("file")
            if name:
                for cand in (name, os.path.join(ROOT, name), os.path.join(ROOT, "data", "phone", os.path.basename(name))):
                    if os.path.isfile(cand):
                        phone = cand
                        break
        except (OSError, ValueError):
            pass
    if phone:
        files.append(phone)
    return files, phone is not None


def summary(walk_path):
    """(바퀴 수, 길이 초) — 첫 열 = 바퀴 번호, 둘째 열 = 시간"""
    first = last = None
    scans = set()
    try:
        with open(walk_path, encoding="utf-8", errors="replace") as f:
            next(f, None)
            for line in f:
                p = line.split(",", 2)
                if len(p) < 2:
                    continue
                try:
                    t = float(p[1])
                except ValueError:
                    continue
                scans.add(p[0])
                first = t if first is None else first
                last = t
    except OSError:
        return 0, 0.0
    return len(scans), (last - first) if first is not None else 0.0


# ---------------------------------------------------------------- 올리기
def upload_recording(walk_path, token=None, emit=print):
    """녹화 하나(와 딸린 파일)를 커밋 하나로 올린다. 반환: 저장소 안 폴더 경로 또는 None(이미 있음)"""
    token = token or load_token()
    if not token:
        raise UploadError("토큰이 없어요. GUI [처음 설정…] → 깃허브 자동 기록에서 넣어 주세요.")
    if not os.path.isfile(walk_path):
        raise UploadError(f"파일이 없어요: {walk_path}")
    files, has_phone = recording_files(walk_path)
    blobs = []
    for p in files:
        with open(p, "rb") as f:
            data = f.read()
        if len(data) > MAX_BYTES:
            raise UploadError(f"{os.path.basename(p)}이(가) 너무 커요 ({len(data) // 2**20} MB). 50 MB까지만 올려요.")
        blobs.append((p, data))
    mtime = time.localtime(os.path.getmtime(walk_path))
    day = time.strftime("%Y-%m-%d", mtime)
    folder = f"{FOLDER}/{day}"
    n_scans, seconds = summary(walk_path)
    name = os.path.basename(walk_path)

    for attempt in range(4):  # 다른 노트북이 동시에 올리면 다시 시도
        head = _branch_head(token)
        commit = _call(token, "GET", f"/repos/{REPO}/git/commits/{head}")
        entries, uploaded = [], []
        suffix = ""
        main_target = f"{folder}/{name}"
        old = _call(token, "GET", f"/repos/{REPO}/contents/{_q(main_target)}?ref={BRANCH}", ok404=True)
        if old is not None:
            if old.get("sha") == blob_sha(blobs[0][1]):
                emit(f"  깃허브: {name}은(는) 이미 올라가 있어요")
                return None
            suffix = time.strftime("_%H%M%S")  # 같은 이름, 다른 내용 → 따로 보관 (덮어쓰지 않음)
        for p, data in blobs:
            stem, ext = _split(os.path.basename(p))
            target = f"{folder}/{stem}{suffix}{ext}"
            b = _call(token, "POST", f"/repos/{REPO}/git/blobs",
                      {"content": base64.b64encode(data).decode(), "encoding": "base64"})
            entries.append({"path": target, "mode": "100644", "type": "blob", "sha": b["sha"]})
            uploaded.append(target)
        idx = _call(token, "GET", f"/repos/{REPO}/contents/{_q(INDEX)}?ref={BRANCH}", ok404=True)
        text = base64.b64decode(idx["content"]).decode("utf-8") if idx and idx.get("content") else INDEX_HEAD
        if not text.endswith("\n"):
            text += "\n"
        text += (f"{time.strftime('%Y-%m-%d %H:%M')},{day},{name},{n_scans},{seconds:.0f},"
                 f"{'있음' if has_phone else '없음'},{' '.join(os.path.basename(u) for u in uploaded)}\n")
        b = _call(token, "POST", f"/repos/{REPO}/git/blobs",
                  {"content": base64.b64encode(text.encode("utf-8")).decode(), "encoding": "base64"})
        entries.append({"path": INDEX, "mode": "100644", "type": "blob", "sha": b["sha"]})
        tree = _call(token, "POST", f"/repos/{REPO}/git/trees", {"base_tree": commit["tree"]["sha"], "tree": entries})
        msg = (f"녹화 자동 기록: {name} ({day}, {seconds:.0f}초, {n_scans}바퀴"
               f"{', 핸드폰 기록 포함' if has_phone else ''})")
        new = _call(token, "POST", f"/repos/{REPO}/git/commits", {"message": msg, "tree": tree["sha"], "parents": [head]})
        try:
            _call(token, "PATCH", f"/repos/{REPO}/git/refs/heads/{BRANCH}", {"sha": new["sha"], "force": False})
        except UploadError as e:
            if "422" in str(e) and attempt < 3:  # 그 사이 다른 기록이 올라감 → 처음부터 다시
                continue
            raise
        emit(f"  깃허브: {', '.join(os.path.basename(u) for u in uploaded)} → {BRANCH} 브랜치 {folder}/")
        return folder
    raise UploadError("다른 기록과 동시에 올라가서 실패했어요. 잠시 뒤 다시 올려 주세요.")


def _q(path):
    return urllib.request.quote(path)


def _split(base):
    for ext in (".imu.json",):
        if base.endswith(ext):
            return base[:-len(ext)], ext
    return os.path.splitext(base)


# ---------------------------------------------------------------- 못 올린 것 기억
def _read_queue():
    try:
        with open(QUEUE_PATH, encoding="utf-8") as f:
            q = json.load(f)
        return [p for p in q if isinstance(p, str)]
    except (OSError, ValueError):
        return []


def _write_queue(q):
    os.makedirs(os.path.dirname(QUEUE_PATH), exist_ok=True)
    with open(QUEUE_PATH, "w", encoding="utf-8") as f:
        json.dump(q, f, ensure_ascii=False, indent=1)


def pending():
    return [p for p in _read_queue() if os.path.isfile(_abs(p))]


def _abs(p):
    return p if os.path.isabs(p) else os.path.join(ROOT, p)


def _rel(p):
    try:
        return os.path.relpath(os.path.abspath(p), ROOT).replace(os.sep, "/")
    except ValueError:
        return os.path.abspath(p)


def upload_with_queue(walk_path, token=None, emit=print):
    """올리고, 실패하면 대기 목록에 넣는다. 그 전에 밀린 것도 같이 올린다. 반환: (성공 수, 실패 수)"""
    q = pending()
    if walk_path and _rel(walk_path) not in q:
        q.append(_rel(walk_path))
    done, left = 0, []
    for i, p in enumerate(q):
        try:
            upload_recording(_abs(p), token, emit)
            done += 1
        except UploadError as e:
            emit(f"  깃허브에 못 올림 ({os.path.basename(p)}): {e}")
            left.append(p)
            if "인터넷" in str(e) or "토큰" in str(e) or "권한" in str(e):
                left += [x for x in q[i + 1:]]  # 같은 이유로 나머지도 실패하니 기다림
                break
    _write_queue(left)
    if left:
        emit(f"  못 올린 녹화 {len(left)}개는 기억해 둬요 — 인터넷이 되면 다음 녹화 때나 [다시 올리기]로 올라가요")
    return done, len(left)


# ---------------------------------------------------------------- 가져오기 (다른 컴퓨터에서)
def _call_read(token, path):
    """읽기는 토큰 없이도 됨 (공개 저장소). 토큰이 있으면 같이 보내서 횟수 제한을 넉넉하게."""
    if token:
        return _call(token, "GET", path, ok404=True)
    req = urllib.request.Request(API + path, headers={
        "Accept": "application/vnd.github+json", "User-Agent": "chungmi-lidar-gui"})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        if e.code == 404:
            return None
        if e.code == 403:
            raise UploadError("깃허브 읽기 횟수 제한에 걸렸어요. 한 시간 뒤에 하거나 토큰을 넣어 주세요.") from None
        raise UploadError(f"깃허브 오류 {e.code}") from None
    except (urllib.error.URLError, OSError) as e:
        raise UploadError(f"인터넷 연결이 안 돼요 ({getattr(e, 'reason', e)})") from None


def _blob(token, sha):
    b = _call_read(token, f"/repos/{REPO}/git/blobs/{sha}")
    if b is None:
        raise UploadError("파일을 찾지 못했어요.")
    return base64.b64decode(b["content"])


def list_remote(token=None):
    """깃허브 recordings 브랜치에 올라간 녹화들 (최신이 위).
    반환: [{"name", "day", "uploaded", "scans", "seconds", "phone", "files": {파일 이름: (경로, sha)}, "local"}]"""
    token = token if token is not None else load_token()
    tree = _call_read(token, f"/repos/{REPO}/git/trees/{BRANCH}?recursive=1")
    if tree is None:
        return []  # 아직 아무것도 안 올라감
    paths = {e["path"]: e["sha"] for e in tree.get("tree", []) if e.get("type") == "blob"}
    rows = []
    if INDEX in paths:
        text = _blob(token, paths[INDEX]).decode("utf-8", errors="replace")
        for line in text.splitlines()[1:]:
            p = line.split(",")
            if len(p) < 7:
                continue
            day, files = p[1], p[6].split()
            got = {f: (f"{FOLDER}/{day}/{f}", paths[f"{FOLDER}/{day}/{f}"])
                   for f in files if f"{FOLDER}/{day}/{f}" in paths}
            walk = next((f for f in files if f.endswith(".csv") and not f.startswith("phone")), None)
            if not walk or walk not in got:
                continue
            rows.append({"name": walk, "day": day, "uploaded": p[0], "scans": p[3], "seconds": p[4],
                         "phone": p[5] == "있음", "files": got})
    for r in rows:
        r["local"] = local_state(r)
    return rows[::-1]


def local_state(row):
    """이 컴퓨터 data/에: "같음"(이미 있음) / "다름"(같은 이름, 다른 내용) / "" (없음)"""
    path = os.path.join(ROOT, "data", row["name"])
    if not os.path.isfile(path):
        return ""
    with open(path, "rb") as f:
        return "같음" if blob_sha(f.read()) == row["files"][row["name"]][1] else "다름"


def download(row, token=None, emit=print):
    """녹화 하나(와 폰 기록)를 data/로. 녹화 파일은 덮어쓰지 않는다. 반환: 녹화 파일 경로"""
    token = token if token is not None else load_token()
    data_dir = os.path.join(ROOT, "data")
    os.makedirs(os.path.join(data_dir, "phone"), exist_ok=True)
    name = row["name"]
    stem, ext = os.path.splitext(name)
    target = os.path.join(data_dir, name)
    walk_sha = row["files"][name][1]
    if os.path.isfile(target):
        with open(target, "rb") as f:
            if blob_sha(f.read()) == walk_sha:
                emit(f"  {name}은(는) 이미 이 컴퓨터에 있어요")
                return target
        target = os.path.join(data_dir, f"{stem}_github{ext}")  # 같은 이름, 다른 녹화 → 이름을 바꿔 받음
        n = 2
        while os.path.exists(target):
            target = os.path.join(data_dir, f"{stem}_github{n}{ext}")
            n += 1
    got = []
    for f, (_, sha) in row["files"].items():
        data = _blob(token, sha)
        if f == name:
            dest = target
        elif f.endswith(".imu.json"):
            dest = os.path.splitext(target)[0] + ".imu.json"  # 녹화 이름과 맞춤
        else:
            dest = os.path.join(data_dir, "phone", f)
            if os.path.exists(dest):
                got.append(f)
                continue  # 같은 폰 기록이 이미 있음
        tmp = dest + ".part"
        with open(tmp, "wb") as out:
            out.write(data)
        os.replace(tmp, dest)
        got.append(f)
    emit(f"  깃허브에서 가져옴: {', '.join(got)} → {_rel(target)}")
    return target


def main(argv=None):
    ap = argparse.ArgumentParser(description="녹화 파일을 깃허브 recordings 브랜치에 기록")
    ap.add_argument("files", nargs="*", help="올릴 walk CSV")
    ap.add_argument("--check", action="store_true", help="토큰과 저장소 연결만 확인")
    ap.add_argument("--pending", action="store_true", help="못 올린 녹화 다시 올리기")
    ap.add_argument("--list", action="store_true", help="깃허브에 올라간 녹화 목록 보기")
    ap.add_argument("--get", nargs="+", metavar="이름", help="깃허브에서 data/로 가져오기 (예: walk20.csv)")
    a = ap.parse_args(argv)
    try:
        if a.list or a.get:
            rows = list_remote()
            if a.list:
                for r in rows:
                    print(f"{r['day']}  {r['name']:16s} {r['scans']:>5}바퀴 {r['seconds']:>4}초"
                          f"  폰 {'있음' if r['phone'] else '없음'}  {('이 컴퓨터에 ' + r['local']) if r['local'] else ''}")
                if not rows:
                    print("아직 깃허브에 올라간 녹화가 없어요")
            for want in a.get or []:
                r = next((r for r in rows if r["name"] == want or r["name"] == want + ".csv"), None)
                if r is None:
                    print(f"깃허브에 {want}이(가) 없어요")
                else:
                    download(r)
            return
        if a.check:
            print(check(load_token()))
            return
        if a.pending and not a.files:
            n, left = upload_with_queue(None)
            print(f"올림 {n}개, 남음 {left}개")
            return
        for p in a.files:
            upload_with_queue(p)
    except UploadError as e:
        sys.exit(f"깃허브: {e}")


if __name__ == "__main__":
    main()
