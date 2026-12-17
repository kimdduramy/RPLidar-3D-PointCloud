"""
녹화 파일을 깃허브에 자동으로 기록 (노트북, git 없이 웹 API로)

  python laptop/github_upload.py --check              # 토큰과 저장소 연결 확인
  python laptop/github_upload.py data/walk20.csv      # 녹화 하나 올리기 (폰 기록이 연결돼 있으면 같이)
  python laptop/github_upload.py --pending            # 인터넷이 없어서 못 올린 것 다시 올리기

- 올리는 곳: 저장소의 `recordings` 브랜치, `recordings/auto/날짜/` 폴더. main에는 올리지 않아요
  (코드는 PR로만 합치는 약속). 필요하면 나중에 PR로 main에 합쳐요.
- 같이 올리는 것: walkNN.csv, walkNN.imu.json(폰 시간 연결), 그 폰 기록 CSV.
  폰 기록은 깃허브에서 **라이다 이름을 따라가요**: 노트북의 phone_날짜_시각.csv → walkNN.phone.csv
  (올릴 때만 바꿔요. 노트북의 원래 파일 이름은 그대로예요. 올라가는 .imu.json 사본은 새 이름을 가리키고,
  원래 이름은 phone_original에 적어요.)
  그리고 `recordings/auto/목록.csv`에 한 줄 (날짜, 이름, 바퀴 수, 길이, 폰 여부).
- 한 녹화 = 커밋 하나. 이름과 내용이 같으면 건너뛰고, 내용이 다르면 이름에 내용 식별값을 붙인 폴더에 따로 올려요.
- 토큰은 저장소 맨 위 `github_token.txt`에 저장 (깃허브에는 안 올라감, .gitignore).
  GUI [처음 설정…] → "깃허브 자동 기록"에서 넣어요.
- 결과는 GUI에서 따로 켠다. 이번 계산에서 만든 파일만 묶어 data/.github_results에 보관한다.
- 인터넷이 안 되면 `data/github_queue.json`에 적어 두고, 다음 녹화 때나 GUI를 켤 때 다시 올려요.
"""
import argparse
import base64
import csv
import hashlib
import io
from pathlib import Path
import re
import shutil
import tempfile
import threading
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
    walk_path = Path(walk_path)
    files = [str(walk_path)]
    pair = walk_path.with_suffix(".imu.json")
    if pair.is_file() and not pair.is_symlink():
        try:
            with pair.open(encoding="utf-8") as f:
                info = json.load(f)
        except (OSError, ValueError):
            return files, False
        if not isinstance(info, dict) or set(info) - {"phone", "phone_file", "file", "lidar_unix_s", "matched"}:
            return files, False
        name = info.get("phone") or info.get("phone_file") or info.get("file")
        # 연결 파일에 적힌 경로를 그대로 따라가면 다른 문서까지 공개될 수 있다.
        if isinstance(name, str) and re.fullmatch(r"phone_[0-9_]+[.]csv", name):
            files.append(str(pair))
            phone = Path(ROOT) / "data" / "phone" / name
            if phone.is_file() and phone.resolve() == Path(ROOT).resolve() / "data" / "phone" / name:
                files.append(str(phone))
    return files, len(files) == 3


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
def repo_names(walk_path, files, tmp):
    """깃허브에 올릴 이름 정하기. 폰 기록은 라이다 이름을 따라간다 (ptest6.csv → ptest6.phone.csv).
    올라가는 .imu.json 사본은 새 폰 이름을 가리키게 고쳐서 tmp 폴더에 만든다. 노트북의 원본은 안 바꾼다."""
    walk_path = Path(walk_path)
    stem = walk_path.stem
    if len(files) != 3:
        return files
    link, phone = Path(files[1]), Path(files[2])
    new_phone = f"{stem}.phone.csv"
    with link.open(encoding="utf-8") as f:
        meta = json.load(f)
    meta["phone_original"] = phone.name
    key = next(k for k in ("phone", "phone_file", "file") if meta.get(k))
    meta[key] = new_phone
    copy = Path(tmp) / link.name
    copy.write_text(json.dumps(meta, ensure_ascii=False, sort_keys=True), encoding="utf-8")
    return [files[0], (copy, link.name), (phone, new_phone)]


def upload_recording(walk_path, token=None, emit=print):
    """녹화 하나(와 딸린 파일)를 커밋 하나로 올린다. 반환: 저장소 안 폴더 경로 또는 None(이미 있음)"""
    token = token or load_token()
    if not token:
        raise UploadError("토큰이 없어요. GUI [처음 설정…] → 깃허브 자동 기록에서 넣어 주세요.")
    if not os.path.isfile(walk_path):
        raise UploadError(f"파일이 없어요: {walk_path}")
    files, has_phone = recording_files(walk_path)
    day = time.strftime("%Y-%m-%d", time.localtime(os.path.getmtime(walk_path)))
    n_scans, seconds = summary(walk_path)
    name = os.path.basename(walk_path)
    with tempfile.TemporaryDirectory() as tmp:
        files = repo_names(walk_path, files, tmp)
        return _publish(token, files, day, name, n_scans, round(seconds), has_phone, emit)


def _blob(token, data):
    return _call(token, "POST", f"/repos/{REPO}/git/blobs",
                 {"content": base64.b64encode(data).decode(), "encoding": "base64"})["sha"]


def _remote(token, path):
    return _call(token, "GET", f"/repos/{REPO}/contents/{_q(path)}?ref={BRANCH}", ok404=True)


def _pieces(files):
    """큰 파일도 메모리에 통째로 올리지 않는다. 조각 번호 순서로 이어 붙이면 원본이다.
    files의 항목은 경로이거나 (경로, 깃허브에 올릴 이름)이다."""
    pieces = {}
    for file in files:
        path, label = file if isinstance(file, tuple) else (Path(file), Path(file).name)
        path = Path(path)
        if path.is_symlink() or not path.is_file():
            raise UploadError(f"{path.name} 원본을 확인하세요.")
        size = path.stat().st_size
        with path.open("rb") as f:
            for i, start in enumerate(range(0, max(size, 1), MAX_BYTES), 1):
                name = label if size <= MAX_BYTES else f"{label}.part{i:04d}"
                pieces[name] = (path, start, blob_sha(f.read(MAX_BYTES)))
    return pieces


def _publish(token, files, day, name, scans, seconds, phone, emit, kind=None):
    # 원본 이름을 유지해야 HTML의 구간 링크와 센서 연결이 계속 동작한다.
    root = f"{FOLDER}/{day}"
    pieces = _pieces(files)
    hashes = {k: v[2] for k, v in pieces.items()}
    digest = hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()[:16]
    version = f"{Path(name).stem}_{digest}"
    folder = f"{root}/결과/{kind}/{version}" if kind else root
    if len(pieces) > len(files):
        emit("  큰 파일은 .part0001부터 번호를 붙여 50 MiB씩 나눠 올려요.")
        if not kind:
            folder = f"{root}/{version}"
    sent = {}
    for attempt in range(4):
        head = _branch_head(token)
        commit = _call(token, "GET", f"/repos/{REPO}/git/commits/{head}")
        # 같은 CSV가 있어도 뒤늦게 생긴 연결 파일·결과 파일은 확인한다.
        existing = {k: _remote(token, f"{folder}/{k}") for k in pieces}
        if folder == root and any(old and old.get("sha") != hashes[k] for k, old in existing.items()):
            folder = f"{root}/{version}"
            existing = {k: _remote(token, f"{folder}/{k}") for k in pieces}
        entries = []
        uploaded = []
        for key, (path, offset, sha) in pieces.items():
            dest = f"{folder}/{key}"
            uploaded.append(dest[len(root) + 1:])
            if existing[key]:
                if existing[key].get("sha") != sha:
                    raise UploadError(f"기존 파일과 이름이 겹쳐요. {key}")
                continue
            if key not in sent:
                with path.open("rb") as f:
                    f.seek(offset)
                    data = f.read(MAX_BYTES)
                if blob_sha(data) != sha:
                    raise UploadError(f"{key}을 저장하는 중이에요. 잠시 후 다시 올려요.")
                sent[key] = _blob(token, data)
            entries.append({"path": dest, "mode": "100644", "type": "blob", "sha": sent[key]})
        if not entries:
            emit(f"  깃허브: {name} · {kind or '녹화'} 이미 올라가 있어요")
            return None
        idx = _remote(token, INDEX)
        if idx and not idx.get("content"):
            idx = _call(token, "GET", f"/repos/{REPO}/git/blobs/{idx['sha']}")
        text = base64.b64decode(idx["content"]).decode("utf-8") if idx else INDEX_HEAD
        row = io.StringIO()
        csv.writer(row, lineterminator="\n").writerow([
            time.strftime("%Y-%m-%d %H:%M"), day, name, scans, seconds,
            "있음" if phone else ("해당 없음" if kind else "없음"), " ".join(uploaded)])
        text = text.rstrip("\n") + "\n" + row.getvalue()
        entries.append({"path": INDEX, "mode": "100644", "type": "blob", "sha": _blob(token, text.encode())})
        tree = _call(token, "POST", f"/repos/{REPO}/git/trees", {"base_tree": commit["tree"]["sha"], "tree": entries})
        msg = f"{kind or '녹화'} 자동 기록 · {name} ({day}, {len(files)}개 파일)"
        new = _call(token, "POST", f"/repos/{REPO}/git/commits", {"message": msg, "tree": tree["sha"], "parents": [head]})
        try:
            _call(token, "PATCH", f"/repos/{REPO}/git/refs/heads/{BRANCH}", {"sha": new["sha"], "force": False})
        except UploadError as e:
            if attempt < 3 and ("422" in str(e) or "409" in str(e)):
                continue
            raise
        emit(f"  깃허브: {name} · {kind or '녹화'} {len(files)}개 → {BRANCH} 브랜치 {folder}/")
        return folder


def _q(path):
    return urllib.request.quote(path)


# 결과는 다시 계산하면 같은 이름에 새 내용이 저장된다. 만든 순간의 사본을 묶음별로 보관한다.
def result_files(kind, base, compare=False, parts=()):
    """이번 계산에서 쓴 이름만 고른다. 예전 비교 화면이나 다른 녹화의 구간은 포함하지 않는다."""
    base = str(base)
    if kind == "2D":
        return [Path(base + ext) for ext in
                ["_map.csv", "_traj.csv", "_map.png"] + (["_compare.html"] if compare else [])]
    if kind != "3D":
        raise ValueError("지도 종류를 확인하세요.")
    paths = [Path(base + "_3d" + ext) for ext in [".html", ".ply", ".png"]]
    if compare:
        paths.append(Path(base + "_3d_compare.html"))
    if base.endswith("_single"):
        paths.append(Path(base + "_traj.csv"))
        for index in sorted(set(parts)):
            prefix = f"{base[:-7]}_part{int(index):02d}"
            paths.extend(Path(prefix + ext) for ext in ("_3d.html", "_3d.ply", "_traj.csv"))
    return paths


def _spool():
    return Path(QUEUE_PATH).parent / ".github_results"


def pending_results():
    if _spool().is_symlink():
        return []
    return sorted(p for p in _spool().glob("*") if p.is_dir() and not p.is_symlink()
                  and re.fullmatch(r"(2D|3D|live)_[0-9-]{10}_[a-zA-Z0-9_-]+", p.name))


def _allowed(kind, name):
    if kind == "live":
        return bool(re.fullmatch(r"live_[0-9_]+[.]csv", name))
    return name.endswith(("_map.csv", "_traj.csv", "_map.png", "_3d.png",
                          "_3d.ply", "_3d.html", "_compare.html"))


def queue_results(kind, files):
    if not files or kind not in ("2D", "3D", "live"):
        raise UploadError("결과 파일 목록을 확인하세요.")
    root = _spool()
    root.mkdir(exist_ok=True, parents=True)
    if root.is_symlink():
        raise UploadError("대기 폴더 위치를 확인하세요.")
    tmp = Path(tempfile.mkdtemp(prefix=".saving_", dir=root))
    try:
        for path in map(Path, files):
            if not _allowed(kind, path.name) or path.is_symlink() or not path.is_file():
                raise UploadError(f"결과 파일 확인 필요 · {path.name}")
            shutil.copyfile(path, tmp / path.name)
        day = time.strftime("%Y-%m-%d")
        tmp.rename(root / f"{kind}_{day}_{tmp.name[8:]}")
    except Exception:
        shutil.rmtree(tmp, ignore_errors=True)
        raise


def _send_result(job, token, emit):
    kind, day, _ = job.name.split("_", 2)
    files = sorted(job.iterdir(), key=lambda p: ("_part" in p.name, p.name))
    if not files or any(not _allowed(kind, f.name) for f in files):
        raise UploadError("대기 중인 결과 파일을 확인하세요.")
    if not token:
        raise UploadError("깃허브 토큰이 없어요.")
    _publish(token, files, day, files[0].name, "", "", False, emit, kind)
    # GitHub에 반영된 뒤에만 대기 사본을 치운다. 원래 결과는 그대로 둔다.
    sent = job.with_name(".sent_" + job.name)
    job.rename(sent)
    shutil.rmtree(sent, ignore_errors=True)


# ---------------------------------------------------------------- 못 올린 것 기억
_queue_lock = threading.RLock()


def _read_queue():
    try:
        with open(QUEUE_PATH, encoding="utf-8") as f:
            q = json.load(f)
        return [p for p in q if isinstance(p, str)]
    except (FileNotFoundError, ValueError):
        return []


def _write_queue(q):
    path = Path(QUEUE_PATH)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(q, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def pending():
    with _queue_lock:
        return [p for p in _read_queue() if os.path.isfile(_abs(p))]


def _abs(p):
    return p if os.path.isabs(p) else os.path.join(ROOT, p)


def _rel(p):
    try:
        return os.path.relpath(os.path.abspath(p), ROOT).replace(os.sep, "/")
    except ValueError:
        return os.path.abspath(p)


def enqueue(walk_path):
    with _queue_lock:
        q = _read_queue()
        if _rel(walk_path) not in q:
            _write_queue(q + [_rel(walk_path)])


def upload_with_queue(walk_path, token=None, emit=print, *, results=True, active_phone=None,
                      enabled=lambda: True, gui=False):
    """업로드 중에 추가된 항목도 남기도록 성공한 건만 하나씩 지운다."""
    if walk_path:
        enqueue(walk_path)
    token = token or load_token()
    jobs = pending_results() if results else []
    done = 0
    for p in pending() + jobs:
        if not enabled():
            break
        try:
            if not token:
                raise UploadError("깃허브 토큰이 없어요.")
            if isinstance(p, Path):
                _send_result(p, token, emit)
            else:
                path = Path(_abs(p))
                if gui and (path.resolve().parent != Path(ROOT).resolve() / "data"
                            or path.suffix.lower() != ".csv" or path.is_symlink()):
                    raise UploadError("자동 업로드는 data 안의 라이다 CSV만 가능해요.")
                if active_phone and Path(active_phone) in map(Path, recording_files(path)[0]):
                    emit(f"  {path.name} · 폰 센서 저장이 끝나면 함께 올려요.")
                    continue
                upload_recording(path, token, emit)
                with _queue_lock:
                    _write_queue([v for v in _read_queue() if v != p])
            done += 1
        except (UploadError, OSError, ValueError) as e:
            emit(f"  깃허브에 못 올림 ({os.path.basename(p)}): {e}")
            if any(word in str(e) for word in ("인터넷", "토큰", "권한")):
                break
    left = len(pending()) + (len(pending_results()) if results else 0)
    if left:
        emit(f"  대기 중 {left}건 · 다음 자동 기록 또는 [다시 올리기]에서 재시도해요.")
    return done, left


def main(argv=None):
    ap = argparse.ArgumentParser(description="녹화 파일을 깃허브 recordings 브랜치에 기록")
    ap.add_argument("files", nargs="*", help="올릴 walk CSV")
    ap.add_argument("--check", action="store_true", help="토큰과 저장소 연결만 확인")
    ap.add_argument("--pending", action="store_true", help="못 올린 녹화 다시 올리기")
    a = ap.parse_args(argv)
    try:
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
