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
import re
import shutil
import sys
import tempfile
import time
import unicodedata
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


# 고르는 창의 종류 (이 순서로 보여요)
KINDS = ("녹화 원본", "실시간 녹화", "폰 기록", "2D 지도", "경로", "3D", "기타")
RECORDING_KINDS = KINDS[:2]


def kind_of(path):
    """파일 종류. 고를 필요가 없는 파일(.imu.json, 50 MiB씩 나눈 조각)은 None"""
    name = os.path.basename(path).lower()
    if name.endswith(".imu.json") or re.search(r"[.]part[0-9]+$", name):
        return None
    if _is_phone(name):
        return "폰 기록"
    if name.endswith("_traj.csv"):
        return "경로"
    if "_3d" in name or name.endswith(".ply"):
        return "3D"
    if re.search(r"_map[.](csv|png)$|_compare[.]html$", name):
        return "2D 지도"
    if name.endswith(".csv"):
        return "실시간 녹화" if name.startswith("live_") else "녹화 원본"
    return "기타"


def search(files, kinds=None, text="", ext=None):
    """종류와 검색어로 거르기 (최신 날짜가 위). 검색어는 띄어 쓰면 모두 들어간 것만, 날짜·폴더 이름으로도 찾아요."""
    words = unicodedata.normalize("NFC", text).lower().split()
    out = []
    for p in files:
        kind = kind_of(p)
        if kind is None or (kinds and kind not in kinds) or (ext and not p.lower().endswith(ext)):
            continue
        hay = unicodedata.normalize("NFC", f"{p} {kind}").lower()
        if all(w in hay for w in words):
            out.append(p)
    # 날짜는 최신이 위, 같은 날짜 안에서는 이름순 (ptest9 다음 ptest10)
    out.sort(key=lambda p: [(0, int(x), "") if x.isdigit() else (1, 0, x)
                            for x in re.split(r"([0-9]+)", os.path.basename(p).lower()) if x])
    out.sort(key=lambda p: p.split("/")[0], reverse=True)
    return out


def recordings(files):
    """고를 수 있는 녹화 목록 (최신 날짜가 위). 폰 기록과 .imu.json은 녹화를 고르면 같이 와요."""
    return search(files, RECORDING_KINDS)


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
            # 시각은 _map.csv 같은 끝 이름 앞에 넣는다 (끝 이름으로 종류를 알아보기 때문)
            m = re.search(r"([.]imu[.]json|[.]phone[.]csv|(_3d)?_compare[.]html|_(map|traj|3d)[.][a-z]+|[.][^.]+)$", name)
            stem, ext = (name[:m.start()], m[0]) if m else (name, "")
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
    """파일 하나를 받기. 녹화면 딸린 파일(.imu.json, 폰 기록)도 같이. 반환: 받은 파일의 노트북 경로"""
    files = list_files() if files is None else files
    if path not in files:
        raise DownloadError(f"깃허브에 {path} 이(가) 없어요.")
    data = os.path.join(ROOT, "data")
    kind = kind_of(path)
    walk, note = _fetch(path, os.path.join(data, "phone") if kind == "폰 기록" else data)
    emit(f"  ✔ {os.path.relpath(walk, ROOT)} {note}".rstrip())
    if kind not in RECORDING_KINDS:
        return walk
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
