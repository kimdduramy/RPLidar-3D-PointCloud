"""
녹화가 끝나면 깃허브에 같이 올릴 미리보기(시각화)를 자동으로 만든다.

  python laptop/auto_view.py data/walk20.csv --kind 2d
  python laptop/auto_view.py data/walk21.csv --kind 3d --down 180

- 2D: slam2d.py로 지도를 만들고 그림을 walkNN_view.png로 복사해요.
- 3D: 같은 녹화의 폰 기록(walkNN.imu.json)이 있으면 tilt3d.py 한 번 걷기로 만들고
  그림과 3D 뷰어를 walkNN_view.png, walkNN_view.html로 복사해요. 폰 기록이 없으면 만들지 않아요.
- 녹화 원본(walk*.csv)은 읽기만 해요. 원래 결과 파일(_map.png, _single_3d.html 등)도 그대로 남아요.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SUFFIXES = ("_view.png", "_view.html")


def outputs(walk_path):
    """미리보기 파일 경로 (그림, 3D 뷰어)"""
    stem = str(Path(walk_path).with_suffix(""))
    return [Path(stem + s) for s in SUFFIXES]


def _phone(walk_path):
    pair = Path(walk_path).with_suffix(".imu.json")
    try:
        name = json.loads(pair.read_text(encoding="utf-8")).get("phone")
    except (OSError, ValueError, AttributeError):
        return None
    if not isinstance(name, str) or Path(name).name != name:
        return None
    for folder in (Path(walk_path).parent / "phone", Path(ROOT) / "data" / "phone", Path(walk_path).parent):
        if (folder / name).is_file():
            return folder / name
    return None


def command(walk_path, kind, down=0):
    """만들 명령과 복사할 (원본 → 미리보기) 목록. 만들 수 없으면 ValueError."""
    walk = str(walk_path)
    stem = str(Path(walk).with_suffix(""))
    png, html = outputs(walk)
    if kind == "2d":
        return ([sys.executable, os.path.join(HERE, "slam2d.py"), walk, "--no-show"],
                [(Path(stem + "_map.png"), png)])
    if kind == "3d":
        phone = _phone(walk)
        if phone is None:
            raise ValueError("이 녹화와 연결된 폰 기록이 없어 3D 미리보기를 만들 수 없어요")
        return ([sys.executable, os.path.join(HERE, "tilt3d.py"), walk, "--imu", str(phone),
                 "--auto-height", "--down", str(int(down))],
                [(Path(stem + "_single_3d.png"), png), (Path(stem + "_single_3d.html"), html)])
    raise ValueError("지도 종류는 2d 또는 3d예요")


def make(walk_path, kind, down=0, timeout=900):
    """미리보기를 만들고 (성공 여부, 한 줄 설명)을 돌려준다. 실패해도 녹화 올리기는 계속한다."""
    try:
        cmd, copies = command(walk_path, kind, down)
    except ValueError as exc:
        return False, str(exc)
    for _, dst in copies:
        if dst.exists():
            dst.unlink()  # 예전 미리보기가 이번 녹화 것처럼 올라가지 않게 지운다.
    env = dict(os.environ, PYTHONIOENCODING="utf-8", MPLBACKEND="Agg")
    try:
        run = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True, encoding="utf-8",
                             errors="replace", timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, f"미리보기 계산 실패 · {exc}"
    lines = (run.stdout + run.stderr).strip().splitlines()
    if run.returncode != 0:
        return False, "미리보기 계산 실패 · " + (lines[-1] if lines else f"종료 코드 {run.returncode}")
    made = []
    for src, dst in copies:
        if src.is_file():
            shutil.copyfile(src, dst)
            made.append(dst.name)
    if not made:
        return False, "미리보기 파일이 만들어지지 않았어요"
    route = next((m.group(0) for ln in lines if (m := re.search(r"시작-끝 거리 [0-9.]+ m", ln))), "")
    return True, " · ".join(made) + (f" · {route}" if route else "")


def main(argv=None):
    ap = argparse.ArgumentParser(description="녹화 미리보기(그림, 3D 뷰어)를 자동으로 만들기")
    ap.add_argument("file", help="walk*.csv 녹화 파일")
    ap.add_argument("--kind", choices=["2d", "3d"], default="2d", help="녹화할 때 고른 지도 종류")
    ap.add_argument("--down", type=float, default=0.0, help="(3D) 아래로 숙인 쪽의 라이다 각도(°)")
    a = ap.parse_args(argv)
    ok, msg = make(a.file, a.kind, a.down)
    print(("미리보기 완료 · " if ok else "미리보기 못 만듦 · ") + msg)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
