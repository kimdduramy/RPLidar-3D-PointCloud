"""QR 코드 만들기 (추가 설치 없이). 핸드폰 카메라로 찍으면 지도 주소가 바로 열리게 GUI가 씀.

  from qr import make
  m = make("http://192.168.137.1:8000")   # m[y][x] = True(검은 칸), 바깥 여백은 안 붙음

글자(바이트) 방식, 오류 복구 M(약 15%), 버전 1~9 (최대 180바이트)만 지원 — 주소·와이파이 정보에는 충분.
계산 순서는 QR 표준(ISO/IEC 18004)을 따름.
"""

# 버전별 (블록당 오류 복구 바이트 수, [(블록 수, 블록당 데이터 바이트)]) — 오류 복구 M
_BLOCKS = {
    1: (10, [(1, 16)]), 2: (16, [(1, 28)]), 3: (26, [(1, 44)]), 4: (18, [(2, 32)]),
    5: (24, [(2, 43)]), 6: (16, [(4, 27)]), 7: (18, [(4, 31)]), 8: (22, [(2, 38), (2, 39)]),
    9: (22, [(3, 36), (2, 37)]),
}
_ALIGN = {1: [], 2: [6, 18], 3: [6, 22], 4: [6, 26], 5: [6, 30], 6: [6, 34],
          7: [6, 22, 38], 8: [6, 24, 42], 9: [6, 26, 46]}
_REMAINDER = {1: 0, 2: 7, 3: 7, 4: 7, 5: 7, 6: 7, 7: 0, 8: 0, 9: 0}


def _gf_mul(x, y):
    z = 0
    for i in reversed(range(8)):
        z = (z << 1) ^ ((z >> 7) * 0x11D)
        z ^= ((y >> i) & 1) * x
    return z


def _rs_divisor(degree):
    result = [0] * (degree - 1) + [1]
    root = 1
    for _ in range(degree):
        for j in range(degree):
            result[j] = _gf_mul(result[j], root)
            if j + 1 < degree:
                result[j] ^= result[j + 1]
        root = _gf_mul(root, 0x02)
    return result


def _rs_remainder(data, divisor):
    result = [0] * len(divisor)
    for b in data:
        factor = b ^ result.pop(0)
        result.append(0)
        for i, coef in enumerate(divisor):
            result[i] ^= _gf_mul(coef, factor)
    return result


def _codewords(text_bytes, version):
    ec_len, groups = _BLOCKS[version]
    capacity = sum(n * k for n, k in groups)
    bits = []

    def put(val, n):
        bits.extend((val >> i) & 1 for i in reversed(range(n)))
    put(0b0100, 4)                 # 바이트 방식
    put(len(text_bytes), 8)        # 버전 1~9는 길이 8비트
    for b in text_bytes:
        put(b, 8)
    put(0, min(4, capacity * 8 - len(bits)))
    put(0, (-len(bits)) % 8)
    data = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)]
    pad = 0xEC
    while len(data) < capacity:
        data.append(pad)
        pad ^= 0xEC ^ 0x11
    # 블록으로 나눠 오류 복구 바이트를 붙이고, 열 순서로 섞음
    blocks, pos = [], 0
    div = _rs_divisor(ec_len)
    for n, k in groups:
        for _ in range(n):
            d = data[pos:pos + k]
            pos += k
            blocks.append((d, _rs_remainder(d, div)))
    out = []
    for i in range(max(len(d) for d, _ in blocks)):
        out += [d[i] for d, _ in blocks if i < len(d)]
    for i in range(ec_len):
        out += [e[i] for _, e in blocks]
    return out


def _penalty(m):
    n = len(m)
    score = 0
    for lines in (m, [list(c) for c in zip(*m)]):
        for row in lines:
            run, prev = 0, None
            for v in row:
                if v == prev:
                    run += 1
                else:
                    if run >= 5:
                        score += run - 2
                    run, prev = 1, v
            if run >= 5:
                score += run - 2
            s = "".join("1" if v else "0" for v in row)
            score += 40 * (s.count("10111010000") + s.count("00001011101"))
    for y in range(n - 1):
        for x in range(n - 1):
            if m[y][x] == m[y][x + 1] == m[y + 1][x] == m[y + 1][x + 1]:
                score += 3
    dark = sum(map(sum, m))
    score += 10 * (abs(dark * 20 - n * n * 10) // (n * n))
    return score


_MASKS = [
    lambda x, y: (x + y) % 2 == 0,
    lambda x, y: y % 2 == 0,
    lambda x, y: x % 3 == 0,
    lambda x, y: (x + y) % 3 == 0,
    lambda x, y: (x // 3 + y // 2) % 2 == 0,
    lambda x, y: x * y % 2 + x * y % 3 == 0,
    lambda x, y: (x * y % 2 + x * y % 3) % 2 == 0,
    lambda x, y: ((x + y) % 2 + x * y % 3) % 2 == 0,
]


def make(text, version=None):
    """text → QR 칸 배열 m[y][x] (True = 검은 칸)"""
    data = text.encode("utf-8")
    if version is None:
        version = next((v for v in range(1, 10)
                        if sum(n * k for n, k in _BLOCKS[v][1]) >= len(data) + 2), None)
        if version is None:
            raise ValueError("QR에 넣기에는 글이 너무 길어요 (180바이트까지)")
    size = 17 + 4 * version
    mod = [[False] * size for _ in range(size)]
    func = [[False] * size for _ in range(size)]

    def setf(x, y, dark):
        mod[y][x] = dark
        func[y][x] = True

    for i in range(size):  # 시간 맞춤 줄
        setf(6, i, i % 2 == 0)
        setf(i, 6, i % 2 == 0)
    for cx, cy in ((3, 3), (size - 4, 3), (3, size - 4)):  # 세 모서리 위치 찾기 무늬
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                x, y = cx + dx, cy + dy
                if 0 <= x < size and 0 <= y < size:
                    setf(x, y, max(abs(dx), abs(dy)) not in (2, 4))
    al = _ALIGN[version]
    for i, ay in enumerate(al):
        for j, ax in enumerate(al):
            if (i, j) in ((0, 0), (0, len(al) - 1), (len(al) - 1, 0)):
                continue
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    setf(ax + dx, ay + dy, max(abs(dx), abs(dy)) != 1)

    def draw_format(mask):
        bits5 = (0 << 3) | mask  # 오류 복구 M = 00
        rem = bits5
        for _ in range(10):
            rem = (rem << 1) ^ ((rem >> 9) * 0x537)
        bits = ((bits5 << 10) | rem) ^ 0x5412
        b = [(bits >> i) & 1 == 1 for i in range(15)]
        for i in range(6):
            setf(8, i, b[i])
        setf(8, 7, b[6])
        setf(8, 8, b[7])
        setf(7, 8, b[8])
        for i in range(9, 15):
            setf(14 - i, 8, b[i])
        for i in range(8):
            setf(size - 1 - i, 8, b[i])
        for i in range(8, 15):
            setf(8, size - 15 + i, b[i])
        setf(8, size - 8, True)  # 항상 검은 칸

    draw_format(0)  # 자리 잡기 (나중에 진짜 값으로 다시 씀)
    if version >= 7:
        rem = version
        for _ in range(12):
            rem = (rem << 1) ^ ((rem >> 11) * 0x1F25)
        bits = (version << 12) | rem
        for i in range(18):
            dark = (bits >> i) & 1 == 1
            a, b = size - 11 + i % 3, i // 3
            setf(a, b, dark)
            setf(b, a, dark)

    words = _codewords(data, version)
    total_bits = len(words) * 8 + _REMAINDER[version]
    i = 0
    right = size - 1
    while right >= 1:  # 오른쪽 아래에서 두 칸씩 지그재그
        if right == 6:
            right = 5
        for vert in range(size):
            for j in range(2):
                x = right - j
                upward = ((right + 1) & 2) == 0
                y = size - 1 - vert if upward else vert
                if not func[y][x] and i < total_bits:
                    if i < len(words) * 8:
                        mod[y][x] = (words[i >> 3] >> (7 - (i & 7))) & 1 == 1
                    i += 1
        right -= 2

    best = None
    for k, fn in enumerate(_MASKS):
        m = [row[:] for row in mod]
        for y in range(size):
            for x in range(size):
                if not func[y][x] and fn(x, y):
                    m[y][x] = not m[y][x]
        saved = [row[:] for row in mod]
        mod[:] = m
        draw_format(k)
        p = _penalty(mod)
        if best is None or p < best[0]:
            best = (p, [row[:] for row in mod])
        mod[:] = saved
    return best[1]


def wifi_text(ssid, password):
    """핸드폰 카메라로 찍으면 와이파이에 바로 연결되는 QR 글 (WPA)"""
    def esc(s):
        return "".join("\\" + c if c in '\\;,":' else c for c in s)
    if password:
        return f"WIFI:T:WPA;S:{esc(ssid)};P:{esc(password)};;"
    return f"WIFI:T:nopass;S:{esc(ssid)};;"
