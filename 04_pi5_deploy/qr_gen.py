"""Pure-Python zero-dependency ISO/IEC 18004 QR Code generator (Byte mode, ECC-L, Versions 1..6).

Supports up to 134 UTF-8 bytes — more than enough for LAN/Hotspot URLs like:
    http://192.168.137.2:8080
    http://HuyPham.local:8080

Renders crisp SVG for browsers/PWA modals and compact Unicode half-block ASCII for terminal output.
"""

from __future__ import annotations

# (version, size, total_codewords, ec_per_block, num_blocks, alignment_centers)
# All ECC Level L tables from ISO/IEC 18004 Table 9 & Annex E
_VERSION_SPECS = [
    (1, 21, 26, 7, 1, []),
    (2, 25, 44, 10, 1, [6, 18]),
    (3, 29, 70, 15, 1, [6, 22]),
    (4, 33, 100, 20, 1, [6, 26]),
    (5, 37, 134, 26, 1, [6, 30]),
    (6, 41, 172, 18, 2, [6, 34]),
]

# GF(256) with primitive polynomial 0x11d (x^8 + x^4 + x^3 + x^2 + 1)
_EXP = [0] * 512
_LOG = [0] * 256
_x = 1
for _i in range(255):
    _EXP[_i] = _x
    _LOG[_x] = _i
    _x <<= 1
    if _x & 0x100:
        _x ^= 0x11D
for _i in range(255, 512):
    _EXP[_i] = _EXP[_i - 255]


def _gf_mul(a: int, b: int) -> int:
    if a == 0 or b == 0:
        return 0
    return _EXP[_LOG[a] + _LOG[b]]


def _rs_generator(degree: int) -> list[int]:
    poly = [1]
    for i in range(degree):
        root = _EXP[i]
        nxt = [0] * (len(poly) + 1)
        for j, c in enumerate(poly):
            nxt[j] ^= c
            nxt[j + 1] ^= _gf_mul(c, root)
        poly = nxt
    return poly


def _rs_remainder(data: list[int], ec_count: int) -> list[int]:
    gen = _rs_generator(ec_count)
    res = list(data) + [0] * ec_count
    for i in range(len(data)):
        coef = res[i]
        if coef != 0:
            for j in range(1, len(gen)):
                res[i + j] ^= _gf_mul(gen[j], coef)
    return res[len(data):]


def _format_bits(mask: int) -> int:
    # ECC Level L = 01 (2 bits), mask = 3 bits
    data = (0b01 << 3) | (mask & 0b111)
    rem = data << 10
    for i in range(4, -1, -1):
        if rem & (1 << (i + 10)):
            rem ^= 0x537 << i
    bits = ((data << 10) | rem) ^ 0x5412
    return bits


def _encode_data(payload: bytes) -> tuple[int, int, list[int], list[int]]:
    n = len(payload)
    spec = None
    for s in _VERSION_SPECS:
        ver, size, total_cw, ec_per, nblk, align = s
        data_cw = total_cw - ec_per * nblk
        # Byte mode: 4 bits mode + 8 bits len (for versions 1..9) + 8*n bits + up to 4 bits terminator
        if (4 + 8 + 8 * n) <= data_cw * 8:
            spec = s
            break
    if spec is None:
        raise ValueError(f"QR payload too long ({n} bytes, max 134 bytes)")

    ver, size, total_cw, ec_per, nblk, align = spec
    data_cw = total_cw - ec_per * nblk

    bits: list[int] = []

    def push(val: int, width: int):
        for shift in range(width - 1, -1, -1):
            bits.append((val >> shift) & 1)

    push(0b0100, 4)  # Byte mode
    push(n, 8)
    for b in payload:
        push(b, 8)

    cap_bits = data_cw * 8
    term = min(4, cap_bits - len(bits))
    push(0, term)
    while len(bits) % 8 != 0:
        bits.append(0)

    cw = []
    for i in range(0, len(bits), 8):
        v = 0
        for j in range(8):
            v = (v << 1) | bits[i + j]
        cw.append(v)

    pad_bytes = (0xEC, 0x11)
    idx = 0
    while len(cw) < data_cw:
        cw.append(pad_bytes[idx & 1])
        idx += 1

    # Split into blocks and interleave (for versions 1..6 ECC-L all blocks have equal length)
    blk_len = data_cw // nblk
    data_blocks = [cw[i * blk_len : (i + 1) * blk_len] for i in range(nblk)]
    ec_blocks = [_rs_remainder(b, ec_per) for b in data_blocks]

    final_cw: list[int] = []
    for i in range(blk_len):
        for b in data_blocks:
            final_cw.append(b[i])
    for i in range(ec_per):
        for eb in ec_blocks:
            final_cw.append(eb[i])

    return ver, size, align, final_cw


def _build_base_matrix(size: int, align: list[int]) -> tuple[list[list[int]], list[list[bool]]]:
    mat = [[0] * size for _ in range(size)]
    func = [[False] * size for _ in range(size)]

    def set_fn(r: int, c: int, val: int):
        if 0 <= r < size and 0 <= c < size:
            mat[r][c] = val
            func[r][c] = True

    # Finder patterns + separators
    def draw_finder(r0: int, c0: int):
        for dr in range(-1, 8):
            for dc in range(-1, 8):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < size and 0 <= c < size:
                    in_outer = 0 <= dr <= 6 and 0 <= dc <= 6
                    on_border = dr in (0, 6) or dc in (0, 6)
                    in_center = 2 <= dr <= 4 and 2 <= dc <= 4
                    val = 1 if (in_outer and (on_border or in_center)) else 0
                    set_fn(r, c, val)

    draw_finder(0, 0)
    draw_finder(0, size - 7)
    draw_finder(size - 7, 0)

    # Timing patterns
    for i in range(8, size - 8):
        bit = 1 if (i % 2 == 0) else 0
        set_fn(6, i, bit)
        set_fn(i, 6, bit)

    # Alignment patterns
    for ar in align:
        for ac in align:
            # Skip overlap with 3 finders
            if (ar == 6 and ac == 6) or (ar == 6 and ac == size - 7) or (ar == size - 7 and ac == 6):
                continue
            for dr in range(-2, 3):
                for dc in range(-2, 3):
                    dist = max(abs(dr), abs(dc))
                    set_fn(ar + dr, ac + dc, 1 if dist in (0, 2) else 0)

    # Dark module
    set_fn(size - 8, 8, 1)

    # Reserve format info cells
    for i in range(9):
        if i != 6:
            func[8][i] = True
            func[i][8] = True
    for i in range(8):
        func[8][size - 1 - i] = True
        func[size - 1 - i][8] = True

    return mat, func


def _place_codewords(mat: list[list[int]], func: list[list[bool]], codewords: list[int]):
    size = len(mat)
    bits = []
    for cw in codewords:
        for s in range(7, -1, -1):
            bits.append((cw >> s) & 1)
    bi = 0
    upward = True
    col = size - 1
    while col > 0:
        if col == 6:
            col -= 1
        rows = range(size - 1, -1, -1) if upward else range(size)
        for r in rows:
            for dc in (0, -1):
                c = col + dc
                if not func[r][c]:
                    mat[r][c] = bits[bi] if bi < len(bits) else 0
                    bi += 1
        upward = not upward
        col -= 2


def _apply_format(mat: list[list[int]], mask: int):
    size = len(mat)
    fb = _format_bits(mask)
    # Bit 14 (MSB) .. Bit 0 (LSB)
    b = [(fb >> i) & 1 for i in range(15)]

    # Top-left around finder
    coords_a = [
        (8, 0), (8, 1), (8, 2), (8, 3), (8, 4), (8, 5), (8, 7), (8, 8),
        (7, 8), (5, 8), (4, 8), (3, 8), (2, 8), (1, 8), (0, 8),
    ]
    for i, (r, c) in enumerate(coords_a):
        mat[r][c] = b[14 - i]

    # Bottom-left & top-right
    coords_b = [
        (size - 1, 8), (size - 2, 8), (size - 3, 8), (size - 4, 8),
        (size - 5, 8), (size - 6, 8), (size - 7, 8),
        (8, size - 8), (8, size - 7), (8, size - 6), (8, size - 5),
        (8, size - 4), (8, size - 3), (8, size - 2), (8, size - 1),
    ]
    for i, (r, c) in enumerate(coords_b):
        mat[r][c] = b[14 - i]


def _mask_cond(mask: int, r: int, c: int) -> bool:
    if mask == 0:
        return (r + c) % 2 == 0
    if mask == 1:
        return r % 2 == 0
    if mask == 2:
        return c % 3 == 0
    if mask == 3:
        return (r + c) % 3 == 0
    if mask == 4:
        return ((r // 2) + (c // 3)) % 2 == 0
    if mask == 5:
        return ((r * c) % 2) + ((r * c) % 3) == 0
    if mask == 6:
        return (((r * c) % 2) + ((r * c) % 3)) % 2 == 0
    return (((r + c) % 2) + ((r * c) % 3)) % 2 == 0


def _penalty(mat: list[list[int]]) -> int:
    size = len(mat)
    score = 0
    # Rule 1: runs of >= 5 same color in rows/cols
    for r in range(size):
        run = 1
        for c in range(1, size):
            if mat[r][c] == mat[r][c - 1]:
                run += 1
            else:
                if run >= 5:
                    score += 3 + (run - 5)
                run = 1
        if run >= 5:
            score += 3 + (run - 5)
    for c in range(size):
        run = 1
        for r in range(1, size):
            if mat[r][c] == mat[r - 1][c]:
                run += 1
            else:
                if run >= 5:
                    score += 3 + (run - 5)
                run = 1
        if run >= 5:
            score += 3 + (run - 5)
    # Rule 2: 2x2 blocks
    for r in range(size - 1):
        for c in range(size - 1):
            v = mat[r][c]
            if v == mat[r][c + 1] == mat[r + 1][c] == mat[r + 1][c + 1]:
                score += 3
    # Rule 4: dark ratio balance
    dark = sum(sum(row) for row in mat)
    total = size * size
    k = abs(dark * 20 - total * 10) // total
    score += k * 10
    return score


def make_qr_matrix(text: str) -> list[list[int]]:
    """Return 2D matrix of 0/1 modules (without quiet zone)."""
    payload = text.encode("utf-8")
    _, size, align, codewords = _encode_data(payload)
    base, func = _build_base_matrix(size, align)
    _place_codewords(base, func, codewords)

    best_mat = None
    best_score = 10**9
    for mask in range(8):
        cand = [row[:] for row in base]
        for r in range(size):
            for c in range(size):
                if not func[r][c] and _mask_cond(mask, r, c):
                    cand[r][c] ^= 1
        _apply_format(cand, mask)
        sc = _penalty(cand)
        if sc < best_score:
            best_score = sc
            best_mat = cand
    return best_mat  # type: ignore[return-value]


def qr_to_svg(text: str, box_size: int = 8, border: int = 4, fg: str = "#0f172a", bg: str = "#ffffff") -> str:
    """Render scannable crisp SVG QR code."""
    mat = make_qr_matrix(text)
    n = len(mat)
    dim = (n + border * 2) * box_size
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {dim} {dim}" '
        f'width="{dim}" height="{dim}" shape-rendering="crispEdges">',
        f'<rect width="100%" height="100%" fill="{bg}"/>',
        f'<path fill="{fg}" d="',
    ]
    d_cmds = []
    for r, row in enumerate(mat):
        y = (r + border) * box_size
        c = 0
        while c < n:
            if row[c]:
                start = c
                while c < n and row[c]:
                    c += 1
                x = (start + border) * box_size
                w = (c - start) * box_size
                d_cmds.append(f"M{x} {y}h{w}v{box_size}h-{w}z")
            else:
                c += 1
    parts.append("".join(d_cmds))
    parts.append('"/></svg>')
    return "".join(parts)


def qr_to_ascii(text: str, border: int = 2) -> str:
    """Render compact scannable QR code in terminal using Unicode half-block characters."""
    mat = make_qr_matrix(text)
    n = len(mat)
    full_w = n + border * 2
    padded = [[0] * full_w for _ in range(border)]
    for row in mat:
        padded.append([0] * border + row + [0] * border)
    padded.extend([[0] * full_w for _ in range(border)])
    if len(padded) % 2 == 1:
        padded.append([0] * full_w)

    # Dark terminal background -> invert so white cells are light blocks and dark modules are empty
    lines = []
    for r in range(0, len(padded), 2):
        top = padded[r]
        bot = padded[r + 1]
        chars = []
        for t, b in zip(top, bot):
            # 0 = light (white), 1 = dark (black)
            if t == 0 and b == 0:
                chars.append("█")
            elif t == 0 and b == 1:
                chars.append("▀")
            elif t == 1 and b == 0:
                chars.append("▄")
            else:
                chars.append(" ")
        lines.append("".join(chars))
    return "\n".join(lines)
