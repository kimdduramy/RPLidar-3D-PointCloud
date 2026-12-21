"""
깃허브에 올라간 녹화를 노트북으로 가져오기 (토큰 없이, 공개 저장소라서)

  python laptop/github_download.py                         # 깃허브에 있는 녹화 목록 보기
  python laptop/github_download.py 2026-12-16/ptest10.csv  # 하나 가져오기 (폰 기록이 연결돼 있으면 같이)

- 가져오는 곳: 저장소의 `recordings` 브랜치, `recordings/auto/` 폴더 (github_upload.py가 올리던 곳).
- 저장하는 곳: 녹화와 .imu.json은 노트북 `data/`, 연결된 폰 기록은 `data/phone/`.
- 이미 같은 이름의 파일이 있으면 덮어쓰지 않아요. 내용이 같으면 건너뛰고, 다르면 이름 뒤에 시각을 붙여요.
"""
import argparse
import filecmp
import json
import os
import shutil
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = "kimdduramy/rplidar-3d-pointcloud"
BRANCH = "recordings"
FOLDER = "recordings/auto"
API = os.environ.get("CHUNGMI_GITHUB_API", "https://api.github.com")  # 시험할 때만 바꿈
RAW = os.environ.get("CHUNGMI_GITHUB_RAW", "https://raw.githubusercontent.com")
SKIP = {"README.md", "files.csv", "목록.csv"}


class DownloadError(Exception):
    pass


def _open(url, timeout=60):
    req = urllib.request.Request(url, headers={"User-Agent": "chungmi-lidar-gui",
                                               "Accept": "application/vnd.github+json"})
    try:
        return urllib.request.urlopen(req, timeout=timeout)
    except urllib.error.HTTPError as e:
        if e.code == 403:
            raise DownloadError("깃허브가 잠깐 막았어요 (한 시간에 받을 수 있는 횟수 초과). 조금 뒤에 다시 해 주세요.") from None
        if e.code == 404:
            raise DownloadError("깃허브에서 파일을 찾지 못했어요.") from None
        raise DownloadError(f"깃허브 오류 {e.code}") from None
    except (urllib.error.URLError, OSError) as e:
        raise DownloadError(f"인터넷 연결이 안 돼요 ({getattr(e, 'reason', e)})") from None


def _is_phone(name):
    return name.startswith("phone_") or name.endswith(".phone.csv")


def list_files():
    """깃허브에 있는 파일 전체: {저장소 안 경로(recordings/auto/ 뒤): 크기}"""
    with _open(f"{API}/repos/{REPO}/git/trees/{BRANCH}?recursive=1") as r:
        tree = json.load(r)
    pre = FOLDER + "/"
    return {t["path"][len(pre):]: t.get("size", 0) for t in tree.get("tree", [])
            if t.get("type") == "blob" and t["path"].startswith(pre)
            and os.path.basename(t["path"]) not in SKIP}


def recordings(files):
    """고를 수 있는 녹화 목록 (최신 날짜가 위). 폰 기록과 .imu.json은 녹화를 고르면 같이 와요."""
    out = [p for p in files if p.endswith(".csv") and not _is_phone(os.path.basename(p))
           and not p.endswith(("_map.csv", "_traj.csv"))]  # 결과 파일은 빼고 녹화 원본만
    return sorted(out, key=lambda p: (p.split("/")[0], p), reverse=True)


def _fetch(path, dest_dir):
    """깃허브 파일 하나를 dest_dir에 받기. 반환: (노트북 경로, 안내)"""
    url = f"{RAW}/{REPO}/{BRANCH}/" + urllib.parse.quote(f"{FOLDER}/{path}")
    os.makedirs(dest_dir, exist_ok=True)
    name = os.path.basename(path)
    fd, tmp = tempfile.mkstemp(dir=dest_dir, suffix=".part")
    try:
        with os.fdopen(fd, "wb") as f, _open(url, timeout=120) as r:
            shutil.copyfileobj(r, f)
        target = os.path.join(dest_dir, name)
        if os.path.exists(target):  # 녹화 파일은 덮어쓰지 않음
            if filecmp.cmp(target, tmp, shallow=False):
                os.remove(tmp)
                return target, "이미 같은 파일이 있어요"
            stem, ext = (name[:-9], ".imu.json") if name.endswith(".imu.json") else os.path.splitext(name)
            tag = time.strftime("%H%M%S")
            target = os.path.join(dest_dir, f"{stem}_{tag}{ext}")
            n = 1
            while os.path.exists(target):
                target = os.path.join(dest_dir, f"{stem}_{tag}_{n}{ext}")
                n += 1
        os.replace(tmp, target)
        return target, ""
    except BaseException:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise


def download(path, files=None, emit=print):
    """녹화 하나와 딸린 파일(.imu.json, 폰 기록)을 받기. 반환: 받은 녹화의 노트북 경로"""
    files = list_files() if files is None else files
    if path not in files:
        raise DownloadError(f"깃허브에 {path} 이(가) 없어요.")
    data = os.path.join(ROOT, "data")
    walk, note = _fetch(path, data)
    emit(f"  ✔ {os.path.relpath(walk, ROOT)} {note}".rstrip())
    link = path[:-4] + ".imu.json"
    if link in files:
        if os.path.basename(walk) != os.path.basename(path):  # 새 이름으로 받았으면 연결이 어긋남
            emit("  같은 이름의 다른 녹화가 있어서 폰 연결(.imu.json)은 받지 않았어요.")
            return walk
        lpath, lnote = _fetch(link, data)
        emit(f"  ✔ {os.path.relpath(lpath, ROOT)} {lnote}".rstrip())
        try:
            with open(lpath, encoding="utf-8") as f:
                phone = json.load(f).get("phone")
        except (OSError, ValueError):
            phone = None
        folder = os.path.dirname(link)
        remote = f"{folder}/{phone}" if folder and phone else phone
        if phone and remote in files:
            ppath, pnote = _fetch(remote, os.path.join(data, "phone"))
            emit(f"  ✔ {os.path.relpath(ppath, ROOT)} {pnote}".rstrip())
        elif phone:
            emit(f"  폰 기록 {phone} 은(는) 깃허브에 없어요.")
    return walk


def main(argv=None):
    ap = argparse.ArgumentParser(description="깃허브에 올라간 녹화를 노트북 data/ 로 가져오기")
    ap.add_argument("names", nargs="*", help="가져올 녹화 (예: 2026-12-16/ptest10.csv). 비우면 목록만 보여요")
    a = ap.parse_args(argv)
    try:
        files = list_files()
        if not a.names:
            for p in recordings(files):
                print(f"{p}   {files[p] / 1e6:.1f} MB")
            return 0
        for name in a.names:
            print(f"가져오는 중 · {name}")
            download(name, files)
    except DownloadError as e:
        print(f"✖ {e}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
