"""핸드폰에서 측정한 각속도와 가속도를 읽어 저장한다. 폰의 측정 상태는 바꾸지 않는다."""

from collections import deque
import csv
import datetime
import http.client
import ipaddress
import json
import math
import time
from urllib.parse import urlsplit, urlencode


def address(raw):
    raw = raw.strip()
    url = urlsplit(raw if "://" in raw else "http://" + raw)
    try:
        ip = ipaddress.ip_address(url.hostname or "")
    except ValueError:
        raise ValueError("폰에 표시된 숫자 주소와 포트 번호를 입력해 주세요.") from None
    if url.scheme != "http" or not (ip.is_private or ip.is_link_local) or url.username is not None:
        raise ValueError("폰에 표시된 로컬 HTTP 주소를 입력해 주세요.")
    if url.path not in ("", "/") or url.query or url.fragment:
        raise ValueError("폰의 주소와 포트까지만 입력해 주세요.")
    return str(ip), url.port or 80


# 최초 접속에는 폰에 남은 실험 전체가 온다. 잘린 응답은 JSON으로 해석하지 않는다.
MAX_RESPONSE = 64 * 1024 * 1024


class ResponseError(ValueError):
    """폰에 남은 기록을 보존한 채 수신 문제를 안내한다."""


def get(addr, path):
    conn = http.client.HTTPConnection(*addr, timeout=15 if "full" in path else 3)
    try:
        conn.request("GET", path)
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f"HTTP {response.status} · 폰에서 원격 접속을 확인해 주세요.")
        too_large = "기록이 64 MiB를 넘어요. 폰에서 실험 데이터를 먼저 내보내고 새 실험으로 연결하세요."
        if response.length is not None and response.length > MAX_RESPONSE:
            raise ResponseError(too_large)
        try:
            data = response.read(MAX_RESPONSE + 1)
            if len(data) > MAX_RESPONSE:
                raise ResponseError(too_large)
            if response.length:
                raise http.client.IncompleteRead(b"", response.length)
            return json.loads(data)
        except (http.client.IncompleteRead, json.JSONDecodeError, UnicodeDecodeError) as exc:
            raise ResponseError("응답을 온전히 읽지 못했어요. 폰 기록을 지우지 말고 다시 연결해 주세요.") from exc
    finally:
        conn.close()


def channels(config):
    found = {}
    for item in config.get("inputs", []):
        name = item["source"].lower()
        if "gyro" in name:
            kind = "gyro"
        elif "accel" in name:
            kind = "accel"
        elif "gravity" in name:
            kind = "gravity"
        else:
            continue
        out = item["outputs"]
        if isinstance(out, list):
            out = {k: v for row in out for k, v in row.items()}
        if all(k in out for k in "txyz"):
            found[kind] = [out[k] for k in "txyz"]
    names = {b["name"] for b in config.get("buffers", [])}
    for kind, prefix in [("gyro", "gyr"), ("gyro", "gyro"), ("accel", "acc")]:
        keys = [prefix + k for k in "TXYZ"]
        if prefix + "_time" in names:
            keys[0] = prefix + "_time"
        if set(keys) <= names:
            found.setdefault(kind, keys)
    if not found:
        raise ValueError("폰에서 자이로스코프 또는 LiDAR IMU 실험을 열어 주세요.")
    return found


def record(raw, stop, send, directory):
    """별도 스레드에서 수신하고 화면 갱신은 send로 요청한다."""
    addr = address(raw)
    sensors = channels(get(addr, "/config"))
    last = {kind: None for kind in sensors}
    counts = dict.fromkeys(sensors, 0)
    session = None
    latest = {}
    recent = {}
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / datetime.datetime.now().strftime("phone_%Y%m%d_%H%M%S_%f.csv")
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(
            ["phone_s", "sensor", "x", "y", "z", "unit", "pc_request_unix_s", "pc_response_unix_s"]
        )
        file.flush()
        send("path", path)
        send("state", "폰에 남은 센서 기록을 불러오는 중…")
        while not stop.is_set():
            # 각 센서의 시간 열을 기준으로 지난 요청 뒤에 생긴 값만 받는다.
            query = {}
            for kind, keys in sensors.items():
                for key in keys:
                    query[key] = "full" if last[kind] is None else str(last[kind]) + "|" + keys[0]
            start = time.time()
            packet = get(addr, "/get?" + urlencode(query))
            end = time.time()
            status = packet.get("status", {})
            if session is not None and status.get("session") != session:
                raise ValueError("폰 실험이 바뀌었어요. 다시 연결해 주세요.")
            session = status.get("session")
            changed = False
            # 처음 연결할 때 오래된 실험 전체가 와도 화면에는 최근 묶음만 보낸다.
            batch = {kind: deque(maxlen=4096) for kind in sensors}
            for kind, keys in sensors.items():
                cols = [packet["buffer"][key]["buffer"] for key in keys]
                if len(set(map(len, cols))) != 1:
                    raise ValueError("센서 축과 시간 개수가 달라요. 실험을 다시 열어 주세요.")
                unit = "rad/s" if kind == "gyro" else "m/s²"
                for row in zip(*cols):
                    if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in row):
                        continue
                    t, x, y, z = row
                    if last[kind] is not None and t <= last[kind]:
                        continue
                    writer.writerow([t, kind, x, y, z, unit, start, end])
                    last[kind] = t
                    counts[kind] += 1
                    changed = True
                    recent[kind] = row
                    batch[kind].append(row)
                if counts[kind]:
                    t, x, y, z = recent[kind]
                    latest[kind] = (
                        f"{kind}  {t:.2f}초  ·  {counts[kind]}개\nX {x:.3f}   Y {y:.3f}   Z {z:.3f}  {unit}"
                    )
            file.flush()
            send("samples", (start, end, status.get("measuring") is not False, batch))
            if changed:
                send("values", "\n".join(latest.values()))
            state = "수신 중 · CSV 저장 중" if changed else "새 값 대기 중 · 폰에서 ▶ 버튼을 확인해 주세요."
            if status.get("measuring") is False:
                count = sum(counts.values())
                state = (f"폰 일시정지 · {count:,}개 저장됨 · 저장을 마치려면 [센서 저장 끝]" if count
                         else "연결됨 · 폰에서 ▶ 버튼을 눌러 주세요.")
            send("state", state)
            stop.wait(0.2)
    return sum(counts.values())


def pair(walk, phone, anchors):
    """노트북에 도착한 바퀴와 파이 원본의 번호·시각을 대조하고 시간 기준을 남긴다."""
    from pathlib import Path

    offsets = []
    with open(walk, encoding="utf-8-sig", newline="") as f:
        seen = set()
        for r in csv.DictReader(f):
            n = int(r["scan"])
            if n >= 20:
                break
            if n in seen or n not in anchors:
                continue
            seen.add(n)
            t, received = anchors[n]
            if abs(float(r["t_s"]) - t) <= 0.00051:
                offsets.append(received - t)
    if len(offsets) < 3:
        raise ValueError("원본과 맞는 실시간 바퀴가 부족해요. 시작 시차를 직접 넣어 주세요.")
    # 전송 지연은 양수다. 가장 덜 늦은 패킷을 기준으로 한다.
    meta = {"phone": Path(phone).name, "lidar_unix_s": min(offsets), "matched": len(offsets)}
    with Path(walk).with_suffix(".imu.json").open("x", encoding="utf-8") as f:
        json.dump(meta, f)
