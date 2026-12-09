"""Safe host-side decoders for JDY-33 Classic SPP telemetry over USART2.

No serial, GUI, firmware, or Bluetooth dependency: can replay saved logs offline.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import re
import zlib


WALL_N, WALL_E, WALL_S, WALL_W = 1, 2, 4, 8
WALL_EDIT_DIGITS = "0123456789#$%&()*+,-./:<=>@"
NUMERIC = re.compile(r"([A-Za-z_][A-Za-z_0-9]*)=(-?(?:\d+(?:\.\d*)?|\.\d+))(?=,|\s|$)")


def kv_fields(line: str) -> dict[str, str]:
    result: dict[str, str] = {}
    for item in line.split(",")[1:]:
        key, sep, value = item.partition("=")
        if sep:
            result[key.strip()] = value.strip()
    return result


def numeric_fields(line: str) -> dict[str, float]:
    """Extract only explicitly named numeric values; never guess units."""
    return {key: float(value) for key, value in NUMERIC.findall(line)}


def encode_wall_edits(n: int, map_crc: int, edits: dict[tuple[int, int, int], bool]) -> bytes:
    """Encode three ternary edge states per character, internal N/E edges only."""
    digits = [f"{map_crc:010d}"]
    packed, place = 0, 1
    for y in range(n):
        for x in range(n):
            for d in (0, 1):
                if (d == 0 and y == n - 1) or (d == 1 and x == n - 1):
                    continue
                wall = edits.get((x, y, d))
                if wall is not None:
                    packed += place * (2 if wall else 1)
                place *= 3
                if place == 27:
                    digits.append(WALL_EDIT_DIGITS[packed])
                    packed, place = 0, 1
    if place != 1:
        digits.append(WALL_EDIT_DIGITS[packed])
    body = "".join(digits).encode("ascii")
    return b"w" + body + f"{zlib.crc32(body):010d};".encode("ascii")


def decode_wall_edits(n: int, frame: bytes) -> tuple[int, dict[tuple[int, int, int], bool]]:
    """Inverse of encode_wall_edits: verify length/CRC32 and unpack ternary N/E edge edits."""
    if not (2 <= n <= 16):
        raise ValueError(f"Invalid maze size n={n}")
    if not frame.startswith(b"w") or not frame.endswith(b";"):
        raise ValueError("Invalid wall edit framing")
    inner = frame[1:-1].decode("ascii")
    edges = 2 * n * (n - 1)
    body_len = 10 + (edges + 2) // 3
    if len(inner) != body_len + 10:
        raise ValueError(f"Unexpected frame length {len(inner)} != {body_len + 10}")
    body_str = inner[:body_len]
    base_crc_str = body_str[:10]
    frame_crc_str = inner[body_len:]
    if not (base_crc_str.isdigit() and frame_crc_str.isdigit()):
        raise ValueError("Non-digit CRC in wall edit frame")
    if (zlib.crc32(body_str.encode("ascii")) & 0xFFFFFFFF) != int(frame_crc_str):
        raise ValueError("Frame CRC32 mismatch")
    edits: dict[tuple[int, int, int], bool] = {}
    idx = 0
    packed = 0
    for y in range(n):
        for x in range(n):
            for d in (0, 1):
                if (d == 0 and y == n - 1) or (d == 1 and x == n - 1):
                    continue
                if idx % 3 == 0:
                    ch = body_str[10 + idx // 3]
                    pos = WALL_EDIT_DIGITS.find(ch)
                    if pos < 0:
                        raise ValueError(f"Invalid ternary digit {ch!r}")
                    packed = pos
                val = packed % 3
                packed //= 3
                idx += 1
                if val == 1:
                    edits[(x, y, d)] = False
                elif val == 2:
                    edits[(x, y, d)] = True
    if packed != 0:
        raise ValueError("Non-zero padding in final ternary digit")
    return int(base_crc_str), edits


def compute_map1_crc(n: int, walls: list[list[int]]) -> int:
    """Compute STM32 MAP1 CRC32 over header + row-major low-nibble wall bits."""
    raw = b"MAP1" + bytes((n, n, 0, 0)) + bytes((walls[y][x] & 0x0F) for y in range(n) for x in range(n))
    return zlib.crc32(raw) & 0xFFFFFFFF


def apply_wall_edits_to_grid(
    n: int, walls: list[list[int]], edits: dict[tuple[int, int, int], bool]
) -> list[list[int]]:
    """Return updated walls grid applying internal N/E edge edits symmetrically."""
    out = [row[:] for row in walls]
    for (x, y, d), wall in edits.items():
        if not (0 <= x < n and 0 <= y < n) or d not in (0, 1):
            continue
        if (d == 0 and y == n - 1) or (d == 1 and x == n - 1):
            continue
        bit = WALL_N if d == 0 else WALL_E
        opp = WALL_S if d == 0 else WALL_W
        nx, ny = (x, y + 1) if d == 0 else (x + 1, y)
        if wall:
            out[y][x] |= bit
            out[ny][nx] |= opp
        else:
            out[y][x] &= ~bit
            out[ny][nx] &= ~opp
    return out


def check_ascii_maze_reachable(
    n: int, walls: list[list[int]], goal_rect: tuple[int, int, int, int]
) -> bool:
    """BFS from Start (0,0) to any cell in goal_rect across symmetric open edges."""
    gx1, gy1, gx2, gy2 = goal_rect
    if gx1 <= 0 <= gx2 and gy1 <= 0 <= gy2:
        return True
    seen = {(0, 0)}
    q = deque([(0, 0)])
    while q:
        x, y = q.popleft()
        w = walls[y][x]
        for dx, dy, bit, opp in (
            (0, 1, WALL_N, WALL_S),
            (1, 0, WALL_E, WALL_W),
            (0, -1, WALL_S, WALL_N),
            (-1, 0, WALL_W, WALL_E),
        ):
            nx, ny = x + dx, y + dy
            if 0 <= nx < n and 0 <= ny < n and (nx, ny) not in seen:
                if not (w & bit) and not (walls[ny][nx] & opp):
                    if gx1 <= nx <= gx2 and gy1 <= ny <= gy2:
                        return True
                    seen.add((nx, ny))
                    q.append((nx, ny))
    return False


def wall_edits_from_walls(n: int, walls: list[list[int]]) -> dict[tuple[int, int, int], bool]:
    """Return internal N/E edge states for all cells so STM32 marks every edge known."""
    edits: dict[tuple[int, int, int], bool] = {}
    for y in range(n):
        for x in range(n):
            if y < n - 1:
                edits[(x, y, 0)] = bool(walls[y][x] & WALL_N)
            if x < n - 1:
                edits[(x, y, 1)] = bool(walls[y][x] & WALL_E)
    return edits


def build_mzp1_bytes(
    n: int,
    gx1: int,
    gy1: int,
    gx2: int,
    gy2: int,
    end_mode: int,
    walls: list[list[int]],
    known: list[list[int]],
    solved: int = 0,
    explore_runs: int = 0,
) -> bytes:
    """Build exact 16 + 2*N*N byte MZP1 payload matching Maze_SerializePersist."""
    if not (2 <= n <= 16 and 0 <= gx1 <= gx2 < n and 0 <= gy1 <= gy2 < n and (gx2 or gy2) and end_mode in (0, 1, 2)):
        raise ValueError("Invalid MZP1 parameters")
    header = bytes((
        ord("M"), ord("Z"), ord("P"), ord("1"),
        1, n, gx1, gy1, gx2, gy2, end_mode, 1 if solved else 0,
        explore_runs & 0xFF, (explore_runs >> 8) & 0xFF, 0, 0,
    ))
    w_bytes = bytes((walls[y][x] & 0x0F) for y in range(n) for x in range(n))
    k_bytes = bytes((known[y][x] & 0x0F) for y in range(n) for x in range(n))
    return header + w_bytes + k_bytes


def encode_map_restore(mzp_bytes: bytes) -> bytes:
    """Encode MZP1 bytes as atomic restore command x<HEX><CRC10>;."""
    hex_body = mzp_bytes.hex().upper().encode("ascii")
    crc = zlib.crc32(hex_body) & 0xFFFFFFFF
    return b"x" + hex_body + f"{crc:010d};".encode("ascii")


def decode_map_restore(frame: bytes) -> dict:
    """Decode and verify atomic restore command x<HEX><CRC10>;."""
    if not frame.startswith(b"x") or not frame.endswith(b";"):
        raise ValueError("Invalid restore frame delimiters")
    inner = frame[1:-1].decode("ascii")
    if len(inner) < 58:
        raise ValueError("Restore frame too short")
    hex_str, crc_str = inner[:-10], inner[-10:]
    if len(hex_str) % 2 != 0 or not crc_str.isdigit():
        raise ValueError("Invalid restore frame length or CRC")
    if (zlib.crc32(hex_str.encode("ascii")) & 0xFFFFFFFF) != int(crc_str):
        raise ValueError("Restore frame CRC32 mismatch")
    raw = bytes.fromhex(hex_str)
    if len(raw) < 16 or raw[:4] != b"MZP1" or raw[4] != 1:
        raise ValueError("Invalid MZP1 header")
    n = raw[5]
    if not (2 <= n <= 16) or len(raw) != 16 + 2 * n * n:
        raise ValueError("Invalid MZP1 size")
    nn = n * n
    walls = [[raw[16 + y * n + x] for x in range(n)] for y in range(n)]
    known = [[raw[16 + nn + y * n + x] for x in range(n)] for y in range(n)]
    return {
        "n": n,
        "goal_rect": (raw[6], raw[7], raw[8], raw[9]),
        "end_mode": raw[10],
        "solved": raw[11],
        "explore_runs": raw[12] | (raw[13] << 8),
        "walls": walls,
        "known": known,
        "raw": raw,
    }


def export_ascii_maze(maze: "MazeState", draft: dict[tuple[int, int, int], bool] | None = None) -> str:
    """Render MazeState (with optional wall draft) as ASCII V3 (---/|/space/???/?)."""
    n = maze.n
    walls = apply_wall_edits_to_grid(n, maze.walls, draft) if draft else [row[:] for row in maze.walls]
    has_known = bool(maze.known_complete and len(maze.known) == n)
    known = [row[:] for row in maze.known] if has_known else [[15 for _ in range(n)] for _ in range(n)]
    if draft and has_known:
        for (x, y, d), _ in draft.items():
            if not (0 <= x < n and 0 <= y < n) or d not in (0, 1):
                continue
            if (d == 0 and y == n - 1) or (d == 1 and x == n - 1):
                continue
            bit = WALL_N if d == 0 else WALL_E
            opp = WALL_S if d == 0 else WALL_W
            nx, ny = (x, y + 1) if d == 0 else (x + 1, y)
            known[y][x] |= bit
            known[ny][nx] |= opp

    gx1, gy1, gx2, gy2 = maze.goal_rect or maze._center_goal(n)
    end_mode = maze.config.get("end_mode", 1)
    synced = maze.map_crc is not None and maze.pending_map is None and maze.source != "WAITING"
    known_cells = maze.config.get("known_cells") if maze.config.get("size") == n else None
    header_parts = [
        f"# size={n}",
        f"goal={gx1},{gy1},{gx2},{gy2}",
        f"end_mode={end_mode}",
        f"source={maze.source}",
    ]
    if not synced:
        header_parts.extend(["complete=0", "synced=0", "WARNING=UNSYNCED_MAP"])
    elif has_known:
        kc = sum(1 for y in range(n) for x in range(n) if (known[y][x] & 15) == 15)
        header_parts.extend([
            f"complete={1 if kc == n * n else 0}",
            f"known_cells={kc}/{n * n}",
            "format=ascii_v3",
        ])
    elif known_cells is not None and known_cells < n * n:
        header_parts.extend(["complete=0", f"known_cells={known_cells}/{n * n}", "WARNING=MAP1_OMITS_UNKNOWN"])
    elif known_cells is not None and known_cells >= n * n and not draft:
        header_parts.extend(["complete=1", f"known_cells={known_cells}/{n * n}"])
    else:
        header_parts.append("complete=0")

    def h_seg(x: int, y: int, bit: int) -> str:
        if has_known and not (known[y][x] & bit):
            return "???+"
        return "---+" if (walls[y][x] & bit) else "   +"

    def v_ch(x: int, y: int, bit: int) -> str:
        if has_known and not (known[y][x] & bit):
            return "?"
        return "|" if (walls[y][x] & bit) else " "

    lines = [" ".join(header_parts)]
    lines.append("+" + "".join(h_seg(x, n - 1, WALL_N) for x in range(n)))
    for y in range(n - 1, -1, -1):
        row_cells = [v_ch(0, y, WALL_W)]
        for x in range(n):
            if gx1 <= x <= gx2 and gy1 <= y <= gy2:
                marker = " G "
            elif x == 0 and y == 0:
                marker = " S "
            elif (x, y) in maze.visited:
                marker = " . "
            else:
                marker = "   "
            row_cells.append(marker)
            row_cells.append(v_ch(x, y, WALL_E))
        lines.append("".join(row_cells))
        lines.append("+" + "".join(h_seg(x, y, WALL_S) for x in range(n)))
    return "\n".join(lines) + "\n"


def parse_ascii_maze(text: str) -> dict:
    """Parse and validate a human-editable ASCII grid (.map/.txt)."""
    clean_text = text.lstrip("\ufeff")
    meta: dict[str, str] = {}
    grid_lines: list[str] = []
    for raw in clean_text.splitlines():
        stripped = raw.rstrip()
        if not stripped:
            continue
        if stripped.lstrip().startswith("#"):
            for token in stripped.lstrip()[1:].split():
                if "=" in token:
                    k, v = token.split("=", 1)
                    meta[k.strip().lower()] = v.strip()
            continue
        grid_lines.append(stripped)

    if len(grid_lines) < 5 or len(grid_lines) % 2 == 0:
        raise ValueError(f"Số dòng lưới không hợp lệ ({len(grid_lines)} dòng; cần 2*N + 1).")
    n = (len(grid_lines) - 1) // 2
    if not (2 <= n <= 16):
        raise ValueError(f"Kích thước mê cung N={n} ngoài phạm vi 2..16.")
    if "size" in meta:
        try:
            meta_n = int(meta["size"])
        except ValueError as exc:
            raise ValueError("Giá trị # size=... không hợp lệ.") from exc
        if meta_n != n:
            raise ValueError(f"Header size={meta_n} không khớp lưới {n}x{n}.")

    width = 4 * n + 1
    h_states: list[list[str]] = []
    for r in range(n + 1):
        line = grid_lines[2 * r].ljust(width)
        if len(line) > width:
            raise ValueError(f"Dòng ngang {2 * r + 1} quá dài (mong đợi {width} ký tự).")
        row_h: list[str] = []
        for c in range(n + 1):
            if line[4 * c] != "+":
                raise ValueError(f"Dòng ngang {2 * r + 1}, cột {4 * c + 1}: thiếu dấu '+'.")
            if c < n:
                seg = line[4 * c + 1:4 * c + 4]
                if seg == "---":
                    row_h.append("W")
                elif seg == "   ":
                    row_h.append("O")
                elif seg == "???":
                    row_h.append("U")
                else:
                    raise ValueError(
                        f"Dòng ngang {2 * r + 1}, ô {c}: '{seg}' không hợp lệ (chỉ dùng '---', '   ' hoặc '???')."
                    )
        h_states.append(row_h)

    v_states: list[list[str]] = []
    goal_cells: list[tuple[int, int]] = []
    for r in range(n):
        y = n - 1 - r
        line = grid_lines[2 * r + 1].ljust(width)
        if len(line) > width:
            raise ValueError(f"Dòng ô {2 * r + 2} quá dài (mong đợi {width} ký tự).")
        row_v: list[str] = []
        for c in range(n + 1):
            ch = line[4 * c]
            if ch == "|":
                row_v.append("W")
            elif ch == " ":
                row_v.append("O")
            elif ch == "?":
                row_v.append("U")
            else:
                raise ValueError(
                    f"Dòng ô {2 * r + 2}, cột {4 * c + 1}: '{ch}' không hợp lệ (chỉ dùng '|', ' ' hoặc '?')."
                )
            if c < n:
                cell_raw = line[4 * c + 1:4 * c + 4]
                cell_tok = cell_raw.strip()
                if cell_tok == "":
                    pass
                elif cell_tok.upper() == "G":
                    goal_cells.append((c, y))
                elif cell_tok.upper() == "S":
                    if (c, y) != (0, 0):
                        raise ValueError(f"Ký tự 'S' (Start) chỉ được đặt ở (0,0), không hợp lệ tại ({c},{y}).")
                elif cell_tok == ".":
                    pass
                else:
                    raise ValueError(
                        f"Ký tự ô không hợp lệ '{cell_raw}' tại ({c},{y}); chỉ cho phép trống, 'S', 'G', '.'."
                    )
        v_states.append(row_v)

    for x in range(n):
        if h_states[0][x] != "W":
            raise ValueError(f"Thiếu tường biên Bắc tại ({x},{n - 1}).")
        if h_states[n][x] != "W":
            raise ValueError(f"Thiếu tường biên Nam tại ({x},0).")
    for r in range(n):
        y = n - 1 - r
        if v_states[r][0] != "W":
            raise ValueError(f"Thiếu tường biên Tây tại (0,{y}).")
        if v_states[r][n] != "W":
            raise ValueError(f"Thiếu tường biên Đông tại ({n - 1},{y}).")

    walls = [[0 for _ in range(n)] for _ in range(n)]
    known = [[0 for _ in range(n)] for _ in range(n)]
    has_unknown = False
    for y in range(n):
        r = n - 1 - y
        for x in range(n):
            w = 0
            k = 0
            for st, bit in (
                (h_states[r][x], WALL_N),
                (h_states[r + 1][x], WALL_S),
                (v_states[r][x], WALL_W),
                (v_states[r][x + 1], WALL_E),
            ):
                if st == "W":
                    w |= bit
                    k |= bit
                elif st == "O":
                    k |= bit
                else:
                    has_unknown = True
            walls[y][x] = w
            known[y][x] = k

    grid_goal: tuple[int, int, int, int] | None = None
    if goal_cells:
        xs = [p[0] for p in goal_cells]
        ys = [p[1] for p in goal_cells]
        gx1, gy1, gx2, gy2 = min(xs), min(ys), max(xs), max(ys)
        expected_area = (gx2 - gx1 + 1) * (gy2 - gy1 + 1)
        if len(set(goal_cells)) != expected_area:
            raise ValueError("Các ô 'G' trên lưới không tạo thành hình chữ nhật đặc liên tục.")
        if gx2 == 0 and gy2 == 0:
            raise ValueError("Goal không được chỉ nằm tại ô Start (0,0).")
        grid_goal = (gx1, gy1, gx2, gy2)

    header_goal: tuple[int, int, int, int] | None = None
    if "goal" in meta:
        parts = meta["goal"].split(",")
        if len(parts) != 4:
            raise ValueError("Header # goal=... phải có dạng gx1,gy1,gx2,gy2.")
        try:
            gx1, gy1, gx2, gy2 = (int(p) for p in parts)
        except ValueError as exc:
            raise ValueError("Header # goal=... chứa số không hợp lệ.") from exc
        if not (0 <= gx1 <= gx2 < n and 0 <= gy1 <= gy2 < n):
            raise ValueError("Header # goal=... nằm ngoài kích thước lưới.")
        if gx2 == 0 and gy2 == 0:
            raise ValueError("Goal trong header không được chỉ nằm tại ô Start (0,0).")
        header_goal = (gx1, gy1, gx2, gy2)

    warnings: list[str] = []
    if header_goal is not None and grid_goal is not None and header_goal != grid_goal:
        warnings.append(
            f"Goal trong header {header_goal} khác các ô 'G' trên lưới {grid_goal}; ưu tiên theo header."
        )
    if header_goal is not None:
        goal_rect = header_goal
        goal_source = "header"
    elif grid_goal is not None:
        goal_rect = grid_goal
        goal_source = "grid"
    else:
        goal_rect = MazeState._center_goal(n)
        goal_source = "default"

    end_mode = None
    if "end_mode" in meta:
        try:
            em = int(meta["end_mode"])
        except ValueError as exc:
            raise ValueError("Header # end_mode=... không hợp lệ.") from exc
        if em not in (0, 1, 2):
            raise ValueError(f"Header # end_mode={em} không hợp lệ (chỉ nhận 0, 1, 2).")
        end_mode = em

    warn_tag = meta.get("warning", "")
    if meta.get("complete") == "0" or "MAP1_OMITS_UNKNOWN" in warn_tag or "UNSYNCED_MAP" in warn_tag:
        warnings.append(
            "File có đánh dấu chưa hoàn chỉnh/chưa đồng bộ từ MAP1 (MAP1 không lưu trạng thái cạnh unknown)."
        )

    reachable = check_ascii_maze_reachable(n, walls, goal_rect)
    if not reachable:
        warnings.append("Không tìm thấy đường đi từ Start (0,0) tới Goal.")

    return {
        "n": n,
        "walls": walls,
        "known": known,
        "has_unknown": has_unknown,
        "goal_rect": goal_rect,
        "goal_source": goal_source,
        "end_mode": end_mode,
        "reachable": reachable,
        "warnings": warnings,
        "meta": meta,
    }


class LineFramer:
    """Byte fragmentation/reassembly, including CRLF; bounded input memory."""

    def __init__(self, max_pending: int = 8192):
        self.pending = bytearray()
        self.max_pending = max_pending
        self.discarded = 0

    def feed(self, data: bytes) -> list[str]:
        self.pending.extend(data)
        lines: list[str] = []
        while True:
            cut = self.pending.find(b"\n")
            if cut < 0:
                break
            record = bytes(self.pending[:cut]).rstrip(b"\r")
            del self.pending[:cut + 1]
            if record:
                lines.append(record.decode("utf-8", "replace").strip())
        if len(self.pending) > self.max_pending:
            self.pending.clear()
            self.discarded += 1
        return lines


@dataclass
class MazeState:
    """Web console's map convention: y=0 is bottom, NESW bits 1/2/4/8."""

    n: int = 16
    walls: list[list[int]] = field(default_factory=list)
    known: list[list[int]] = field(default_factory=list)
    known_complete: bool = False
    mapk_crc: int | None = None
    pending_mapk: dict | None = None
    explore_runs: int = 0
    solved_flag: int = 0
    visited: set[tuple[int, int]] = field(default_factory=set)
    x: int = 0
    y: int = 0
    direction: int = 0
    source: str = "WAITING"
    status: str = "Waiting for map"
    complete: bool = False
    map_crc: int | None = None
    pending_map: dict | None = None
    mz_chunks: dict[int, str] = field(default_factory=dict)
    goal_rect: tuple[int, int, int, int] | None = None
    config: dict[str, int] = field(default_factory=dict)

    def __post_init__(self):
        if not self.walls:
            self.walls = self._boundary(self.n)
        if not self.known:
            self.known = self._boundary(self.n)
        if self.goal_rect is None:
            self.goal_rect = self._center_goal(self.n)

    @staticmethod
    def _center_goal(n):
        return ((n-1)//2, (n-1)//2, n//2, n//2)

    @staticmethod
    def _boundary(n: int) -> list[list[int]]:
        return [[(WALL_N if y == n - 1 else 0)
                 | (WALL_S if y == 0 else 0)
                 | (WALL_E if x == n - 1 else 0)
                 | (WALL_W if x == 0 else 0)
                 for x in range(n)] for y in range(n)]

    def _position(self, x: int, y: int, d: int) -> None:
        if not (0 <= x < self.n and 0 <= y < self.n and 0 <= d < 4):
            raise ValueError("Robot position outside maze")
        self.x, self.y, self.direction = x, y, d

    def _neighbors(self, x: int, y: int, value: int) -> None:
        for dx, dy, bit, opposite in (
            (0, 1, WALL_N, WALL_S), (1, 0, WALL_E, WALL_W),
            (0, -1, WALL_S, WALL_N), (-1, 0, WALL_W, WALL_E),
        ):
            nx, ny = x + dx, y + dy
            if 0 <= nx < self.n and 0 <= ny < self.n:
                self.walls[ny][nx] = (
                    self.walls[ny][nx] | opposite if value & bit
                    else self.walls[ny][nx] & ~opposite
                )

    def _map_error(self, message: str) -> str:
        self.pending_map = None
        self.status = "MAP FAIL: " + message
        return self.status

    def apply(self, line: str) -> str | None:
        """Return status changes; never publish a partial/CRC-invalid MAP1."""
        if line.startswith("MAZE,VALUES,"):
            try:
                v = kv_fields(line)
                keys = ("size","gx1","gy1","gx2","gy2","end_mode","exp_pps","fast_pps")
                cfg = {k:int(v[k]) for k in keys}
                for opt in ("known_cells", "solved", "flash", "busy"):
                    if opt in v:
                        cfg[opt] = int(v[opt])
                n,a,b,c,d = (cfg[k] for k in keys[:5])
                if (not 2<=n<=16 or not 0<=a<=c<n or not 0<=b<=d<n or (c==0 and d==0)
                    or cfg["end_mode"] not in (0,1,2) or not 1200<=cfg["exp_pps"]<=6000
                    or not 2000<=cfg["fast_pps"]<=8000):
                    raise ValueError("config")
                self.config = cfg
                if n==self.n:
                    self.goal_rect=(a,b,c,d)
                self.status=f"MAZE {n}x{n} goal ({a},{b})–({c},{d}) / {cfg['exp_pps']} PPS"
                return self.status
            except (KeyError, ValueError):
                return "MAZE config ignored: invalid fields"
        if line.startswith("MAZE,POSE,"):
            try:
                v=kv_fields(line)
                self._position(int(v["x"]),int(v["y"]),int(v["dir"]))
                return f"Robot ({self.x},{self.y}) {'NESW'[self.direction]}"
            except (KeyError,ValueError):
                return "MAZE pose ignored: invalid fields"
        if line.startswith("MAPCFG,"):
            v = kv_fields(line)
            try:
                n = int(v["w"])
                if (v.get("fmt") != "1" or not 2 <= n <= 16
                    or int(v["h"]) != n or int(v["len"]) != 8 + n * n
                    or not re.fullmatch(r"[0-9a-fA-F]{8}", v["crc"])):
                    raise ValueError("bad header")
                self.pending_map = {"n": n, "crc": int(v["crc"], 16),
                                    "src": v.get("src", "UNKNOWN"), "rows": {}}
                self.pending_mapk = None
                self.known_complete = False
                self.mapk_crc = None
                self.status = "MAP receiving 0/" + str(n)
                return self.status
            except (KeyError, ValueError):
                return self._map_error("invalid MAPCFG")

        if line.startswith("MAPROW,"):
            if self.pending_map is None:
                return None
            v, p = kv_fields(line), self.pending_map
            try:
                y = int(v["y"])
                row = v["hex"].upper()
                if (not 0 <= y < p["n"] or len(row) != p["n"]
                    or not re.fullmatch(r"[0-9A-F]+", row)
                    or (y in p["rows"] and p["rows"][y] != row)):
                    raise ValueError("row")
                p["rows"][y] = row
                self.status = "MAP receiving %d/%d" % (len(p["rows"]), p["n"])
                return self.status
            except (KeyError, ValueError):
                return self._map_error("invalid MAPROW")

        if line.startswith("MAPEND,"):
            if self.pending_map is None:
                return None
            p, v = self.pending_map, kv_fields(line)
            try:
                n = p["n"]
                if (int(v["rows"]) != n or int(v["crc"], 16) != p["crc"]
                    or len(p["rows"]) != n):
                    raise ValueError("header/count")
                raw = b"MAP1" + bytes([n, n, 0, 0]) + bytes(
                    int(digit, 16) for y in range(n) for digit in p["rows"][y]
                )
                if zlib.crc32(raw) & 0xFFFFFFFF != p["crc"]:
                    raise ValueError("CRC32")
                # Commit only after complete validation.
                preserve = self.n == n and p["src"] == "MAZE"
                self.n = n
                self.walls = [[int(v, 16) for v in p["rows"][y]]
                              for y in range(n)]
                if not preserve:
                    self.visited.clear()  # wall nibble != visited state
                    self.x, self.y, self.direction = 0, 0, 0
                if self.config.get("size")==n:
                    self.goal_rect=tuple(self.config[k] for k in ("gx1","gy1","gx2","gy2"))
                else:
                    self.goal_rect=self._center_goal(n)
                self.source, self.complete = p["src"], True
                self.map_crc = p["crc"]
                self.known = self._boundary(n)
                self.known_complete = False
                self.mapk_crc = None
                self.status = "MAP PASS %dx%d CRC=%08X %s" % (
                    n, n, p["crc"], p["src"])
                self.pending_map = None
                return self.status
            except (ValueError, KeyError):
                return self._map_error("incomplete or CRC mismatch")

        if line.startswith("MAPKCFG,"):
            v = kv_fields(line)
            try:
                n = int(v["w"])
                if (v.get("fmt") != "2" or n != self.n or not 2 <= n <= 16
                    or int(v["len"]) != 16 + 2 * n * n
                    or not re.fullmatch(r"[0-9a-fA-F]{8}", v["crc"])
                    or not re.fullmatch(r"[0-9a-fA-F]{8}", v["map1"])
                    or self.map_crc is None or int(v["map1"], 16) != self.map_crc):
                    raise ValueError("bad MAPKCFG")
                gx1, gy1, gx2, gy2 = int(v["gx1"]), int(v["gy1"]), int(v["gx2"]), int(v["gy2"])
                end_mode = int(v["end_mode"])
                solved = int(v["solved"])
                runs = int(v["runs"])
                if not (0 <= gx1 <= gx2 < n and 0 <= gy1 <= gy2 < n and (gx2 or gy2) and end_mode in (0, 1, 2)):
                    raise ValueError("bad MAPKCFG goal/end_mode")
                self.pending_mapk = {
                    "n": n,
                    "crc": int(v["crc"], 16),
                    "map1": int(v["map1"], 16),
                    "goal_rect": (gx1, gy1, gx2, gy2),
                    "end_mode": end_mode,
                    "solved": solved,
                    "runs": runs,
                    "src": v.get("src", "UNKNOWN"),
                    "rows": {},
                }
                return f"MAPK receiving 0/{n}"
            except (KeyError, ValueError):
                self.pending_mapk = None
                return "MAPK FAIL: invalid MAPKCFG"

        if line.startswith("MAPKROW,"):
            if self.pending_mapk is None:
                return None
            v, p = kv_fields(line), self.pending_mapk
            try:
                y = int(v["y"])
                row = v["hex"].upper()
                if (not 0 <= y < p["n"] or len(row) != p["n"]
                    or not re.fullmatch(r"[0-9A-F]+", row)
                    or (y in p["rows"] and p["rows"][y] != row)):
                    raise ValueError("row")
                p["rows"][y] = row
                return "MAPK receiving %d/%d" % (len(p["rows"]), p["n"])
            except (KeyError, ValueError):
                self.pending_mapk = None
                return "MAPK FAIL: invalid MAPKROW"

        if line.startswith("MAPKEND,"):
            if self.pending_mapk is None:
                return None
            p, v = self.pending_mapk, kv_fields(line)
            try:
                n = p["n"]
                if (n != self.n or self.map_crc != p["map1"]
                    or int(v["rows"]) != n or int(v["crc"], 16) != p["crc"]
                    or len(p["rows"]) != n):
                    raise ValueError("header/count")
                known_grid = [[int(ch, 16) for ch in p["rows"][y]] for y in range(n)]
                raw = build_mzp1_bytes(
                    n, *p["goal_rect"], p["end_mode"], self.walls, known_grid,
                    solved=p["solved"], explore_runs=p["runs"],
                )
                if (zlib.crc32(raw) & 0xFFFFFFFF) != p["crc"]:
                    raise ValueError("MZP1 CRC32")
                self.known = known_grid
                self.known_complete = True
                self.mapk_crc = p["crc"]
                self.goal_rect = p["goal_rect"]
                self.solved_flag = p["solved"]
                self.explore_runs = p["runs"]
                self.pending_mapk = None
                return "MAPK PASS %dx%d CRC=%08X %s" % (n, n, p["crc"], p["src"])
            except (ValueError, KeyError):
                self.pending_mapk = None
                self.known_complete = False
                self.mapk_crc = None
                return "MAPK FAIL: incomplete or CRC mismatch"

        if line.startswith("CELL:"):
            try:
                parts = line[5:].split(",")
                x, y, d = int(parts[0]), int(parts[1]), int(parts[3])
                w = int(parts[2], 16)
                if not 0 <= w <= 15:
                    raise ValueError("wall nibble")
                self._position(x, y, d)
                self.walls[y][x] = w
                self._neighbors(x, y, w)
                self.visited.add((x, y))
                self.source, self.complete = "CELL", True
                self.map_crc = None
                self.status = "CELL (%d,%d) %s" % (x, y, "NESW"[d])
                return self.status
            except (ValueError, IndexError):
                return "CELL ignored: invalid fields"

        if line.startswith("MAZE:"):
            parts = line.split(":")
            try:
                pos = [int(x) for x in parts[1].split(",")]
                wh = parts[2]
                if len(wh) != 256 or not re.fullmatch("[0-9a-fA-F]{256}", wh):
                    raise ValueError("walls")
                self.n = 16
                self._position(*pos[:3])
                self.walls = [[int(wh[y * 16 + x], 16) for x in range(16)]
                              for y in range(16)]
                self.visited = {(x, y) for y in range(16) for x in range(16)
                                if self.walls[y][x] != 0}
                self.source, self.complete = "MAZE", True
                self.map_crc = None
                self.status = "MAZE 16x16"
                return self.status
            except (ValueError, IndexError, TypeError):
                return "MAZE ignored: invalid fields"

        if re.match(r"^MZ[0-7]:", line):
            idx = int(line[2])
            payload = line[4:].strip()
            if idx == 0:
                self.mz_chunks.clear()
                self.map_crc = None
                try:
                    pos, walls = payload.split(":", 1)
                    xyz = [int(x) for x in pos.split(",")]
                    self.walls = [[0] * 16 for _ in range(16)]
                    self.n = 16
                    self._position(*xyz[:3])
                    payload = walls
                except (ValueError, IndexError, TypeError):
                    return "MZ0 ignored: invalid header"
            self.mz_chunks[idx] = payload
            if all(i in self.mz_chunks for i in range(4)):
                wh = "".join(self.mz_chunks[i] for i in range(4))
                if len(wh) != 256 or not re.fullmatch("[0-9a-fA-F]{256}", wh):
                    self.mz_chunks.clear()
                    return "MZ ignored: invalid walls"
                self.walls = [[int(wh[y * 16 + x], 16) for x in range(16)]
                              for y in range(16)]
                self.visited = {(x, y) for y in range(16) for x in range(16)
                                if self.walls[y][x] != 0}
                self.source, self.complete = "MZ", True
                self.status = "MZ walls 16x16"
                self.mz_chunks.clear()
                return self.status
        return None


MOTION_STATE_NAMES = {
    0: "IDLE",
    1: "STRAIGHT",
    2: "VELOCITY",
    3: "TURN_PROFILE",
    4: "WHEEL_TEST",
    5: "QUICK_STEP",
    6: "SMOOTH_TURN",
}

MOTION_RESULT_NAMES = {
    0: "NONE",
    1: "SUCCESS",
    2: "TIMEOUT",
    3: "ABORTED",
    4: "FAULT",
}


def parse_motion_telemetry_line(line: str) -> dict[str, float | int] | None:
    """Parse 50Hz space-separated `t=... state=...` telemetry line (v1 & v2)."""
    s = line.strip()
    if not s.startswith("t="):
        return None
    fields = numeric_fields(s)
    if "t" not in fields or "state" not in fields or "encL" not in fields:
        return None
    v_ref_l = float(fields.get("vRefL", 0.0))
    v_ref_r = float(fields.get("vRefR", 0.0))
    v_l = float(fields.get("vL", 0.0))
    v_r = float(fields.get("vR", 0.0))
    p_l = int(round(fields.get("pL", 0.0)))
    p_r = int(round(fields.get("pR", 0.0)))
    return {
        "t_ms": int(round(fields["t"])),
        "state": int(round(fields["state"])),
        "phase": int(round(fields.get("ph", 0.0))),
        "enc_l": int(round(fields["encL"])),
        "enc_r": int(round(fields.get("encR", 0.0))),
        "meas_l_pps": v_l,
        "meas_r_pps": v_r,
        "ref_l_pps": v_ref_l,
        "ref_r_pps": v_ref_r,
        "error_l_pps": v_ref_l - v_l,
        "error_r_pps": v_ref_r - v_r,
        "pwm_cmd_l_pm": p_l,
        "pwm_cmd_r_pm": p_r,
        "pwm_app_l_pm": int(round(fields.get("aL", p_l))),
        "pwm_app_r_pm": int(round(fields.get("aR", p_r))),
        "yaw_deg": float(fields.get("yaw", 0.0)),
        "gyro_z_dps": float(fields.get("gz", 0.0)),
        "distance_mm": float(fields.get("d", 0.0)),
        "angle_error_deg": float(fields.get("e", 0.0)),
        "sat_flags": int(round(fields.get("sat", 0.0))),
    }


def parse_ext_telemetry_line(line: str) -> dict[str, float | int] | None:
    """Parse 10Hz `EXT,t=...,vR=...,wR=...,vM=...,wM=...,iL=...,iR=...,res=...`."""
    s = line.strip()
    if not s.startswith("EXT,"):
        return None
    fields = numeric_fields(s)
    if "t" not in fields:
        return None
    return {
        "t_ms": int(round(fields["t"])),
        "v_ref_mm_s": float(fields.get("vR", 0.0)),
        "w_ref_dps": float(fields.get("wR", 0.0)),
        "v_meas_mm_s": float(fields.get("vM", 0.0)),
        "w_meas_dps": float(fields.get("wM", 0.0)),
        "integral_l": float(fields.get("iL", 0.0)),
        "integral_r": float(fields.get("iR", 0.0)),
        "result": int(round(fields.get("res", 0.0))),
    }


def parse_spp_control_line(line: str) -> dict | None:
    """Parse ACK, NACK, GAINS, HGAINS, and EVENT lines from SPP."""
    s = line.strip()
    if not s:
        return None
    parts = [p.strip() for p in s.split(",")]
    tag = parts[0]

    if tag in ("ACK", "NACK") and len(parts) >= 4:
        try:
            cmd_id = int(parts[1])
        except ValueError:
            cmd_id = 0
        kv = {}
        for item in parts[3:]:
            if "=" in item:
                k, _, v = item.partition("=")
                kv[k.strip()] = v.strip()
        return {
            "kind": tag,
            "cmd_id": cmd_id,
            "verb": parts[2],
            "status": parts[3],
            "fields": kv,
            "raw": s,
        }

    if tag == "GAINS" and len(parts) >= 9:
        try:
            return {
                "kind": "GAINS",
                "side": parts[1],
                "kp": float(parts[2]),
                "ki": float(parts[3]),
                "ks": float(parts[4]),
                "kv": float(parts[5]),
                "ka": float(parts[6]),
                "integral_limit": float(parts[7]),
                "pwm_limit": float(parts[8]),
            }
        except ValueError:
            return None

    if tag == "HGAINS" and len(parts) >= 5:
        try:
            return {
                "kind": "HGAINS",
                "kp": float(parts[1]),
                "ki": float(parts[2]),
                "kd": float(parts[3]),
                "max_w_dps": float(parts[4]),
            }
        except ValueError:
            return None

    if tag == "EVENT" and len(parts) >= 3:
        kv = {}
        for item in parts[2:]:
            if "=" in item:
                k, _, v = item.partition("=")
                kv[k.strip()] = v.strip()
        return {
            "kind": "EVENT",
            "event": parts[1],
            "fields": kv,
            "raw": s,
        }

    return None


@dataclass
class MazeWriteSession:
    """Strict state machine for edit (w), two-step config+import (z+w), and atomic restore (x)."""

    state: str = "IDLE"
    verify_failed: bool = False
    last_error: str = ""
    expected_n: int | None = None
    expected_walls: list[list[int]] | None = None
    expected_known: list[list[int]] | None = None
    expected_crc: int | None = None
    expected_goal: tuple[int, int, int, int] | None = None
    expected_end_mode: int | None = None
    expected_known_cells: int | None = None
    expected_source: str | None = None
    require_mapk: bool = False
    pending_edits: dict[tuple[int, int, int], bool] | None = None
    target_cfg: tuple[int, int, int, int, int, int, int, int] | None = None
    cfg_flashed: bool = False
    cfg_values_ok: bool = False
    cfg_map_crc: int | None = None
    cfg_already_flashed: bool = False
    edit_flashed: bool | None = None
    readback_values_seen: bool = False
    readback_map1_seen: bool = False

    @property
    def busy(self) -> bool:
        return self.state != "IDLE"

    def clear_failure(self) -> None:
        if not self.busy:
            self.verify_failed = False
            self.last_error = ""

    def blocks_start(self) -> tuple[bool, str]:
        if self.busy:
            return True, f"Đang chờ ghi/xác minh Flash ({self.state}). Chưa thể Start."
        if self.verify_failed:
            return True, (
                f"Lần ghi/xác minh bản đồ gần nhất thất bại ({self.last_error}). "
                "Hãy kiểm tra, đồng bộ lại bản đồ hoặc ghi lại Flash trước khi Start."
            )
        return False, ""

    @staticmethod
    def build_config_frame(
        n: int, gx1: int, gy1: int, gx2: int, gy2: int, end_mode: int, exp_pps: int, fast_pps: int
    ) -> bytes:
        vals = (n, gx1, gy1, gx2, gy2, end_mode, exp_pps, fast_pps)
        return ("z" + "".join(f"{x:05d}" for x in vals) + ";").encode("ascii")

    def _reset_session(self) -> None:
        self.cfg_flashed = False
        self.cfg_values_ok = False
        self.cfg_map_crc = None
        self.cfg_already_flashed = False
        self.edit_flashed = None
        self.readback_values_seen = False
        self.readback_map1_seen = False
        self.verify_failed = False
        self.last_error = ""

    def begin_edit_only(self, maze: MazeState, edits: dict[tuple[int, int, int], bool]) -> bytes:
        if maze.map_crc is None:
            raise ValueError("Chưa có CRC bản đồ từ STM32.")
        self.expected_n = maze.n
        self.expected_walls = apply_wall_edits_to_grid(maze.n, maze.walls, edits)
        self.expected_known = None
        self.expected_crc = compute_map1_crc(maze.n, self.expected_walls)
        self.expected_goal = (
            (maze.config["gx1"], maze.config["gy1"], maze.config["gx2"], maze.config["gy2"])
            if "gx1" in maze.config
            else maze.goal_rect
        )
        self.expected_end_mode = maze.config.get("end_mode")
        self.expected_known_cells = None
        self.expected_source = "MAZE"
        self.require_mapk = False
        self.pending_edits = dict(edits)
        self.target_cfg = None
        self._reset_session()
        self.state = "WAIT_EDIT_ACK"
        return encode_wall_edits(maze.n, maze.map_crc, edits)

    def begin_import(
        self,
        maze: MazeState,
        target_n: int,
        target_walls: list[list[int]],
        target_goal: tuple[int, int, int, int] | None,
        target_end_mode: int | None,
        exp_pps: int,
        fast_pps: int,
        mark_all_known: bool = True,
    ) -> tuple[str, bytes]:
        cur_cfg = maze.config
        if not cur_cfg or "gx1" not in cur_cfg or "end_mode" not in cur_cfg:
            raise ValueError("Chưa nhận đủ MAZE,VALUES hợp lệ từ STM32 để đối chiếu Goal/End Mode.")
        cur_goal = (cur_cfg["gx1"], cur_cfg["gy1"], cur_cfg["gx2"], cur_cfg["gy2"])
        cur_end = cur_cfg["end_mode"]
        goal = target_goal if target_goal is not None else cur_goal
        end_mode = target_end_mode if target_end_mode is not None else cur_end

        edits = wall_edits_from_walls(target_n, target_walls)
        expected_walls = apply_wall_edits_to_grid(target_n, target_walls, edits)
        expected_crc = compute_map1_crc(target_n, expected_walls)

        self.expected_n = target_n
        self.expected_walls = expected_walls
        self.expected_known = None
        self.expected_crc = expected_crc
        self.expected_goal = goal
        self.expected_end_mode = end_mode
        self.expected_known_cells = target_n * target_n if mark_all_known else None
        self.expected_source = "MAZE"
        self.require_mapk = False
        self.pending_edits = dict(edits)
        self._reset_session()

        needs_cfg = (cur_cfg.get("size") != target_n or cur_goal != goal or cur_end != end_mode)
        if needs_cfg:
            self.target_cfg = (target_n, goal[0], goal[1], goal[2], goal[3], end_mode, exp_pps, fast_pps)
            self.state = "WAIT_CFG_ACK"
            return "CFG", self.build_config_frame(*self.target_cfg)

        if maze.map_crc is None:
            raise ValueError("Chưa có CRC bản đồ hiện tại từ STM32.")
        self.target_cfg = None
        self.state = "WAIT_EDIT_ACK"
        return "EDIT", encode_wall_edits(target_n, maze.map_crc, edits)

    def begin_restore(
        self,
        maze: MazeState,
        target_n: int,
        target_walls: list[list[int]],
        target_known: list[list[int]],
        target_goal: tuple[int, int, int, int],
        target_end_mode: int,
    ) -> bytes:
        """Start atomic MZP1 full-state restore (x...;) preserving unknown edges."""
        if not maze.config:
            raise ValueError("Chưa nhận MAZE,VALUES từ STM32.")
        mzp = build_mzp1_bytes(
            target_n, *target_goal, target_end_mode, target_walls, target_known, solved=0, explore_runs=0
        )
        self.expected_n = target_n
        self.expected_walls = [row[:] for row in target_walls]
        self.expected_known = [row[:] for row in target_known]
        self.expected_crc = compute_map1_crc(target_n, target_walls)
        self.expected_goal = target_goal
        self.expected_end_mode = target_end_mode
        self.expected_known_cells = sum(
            1 for y in range(target_n) for x in range(target_n) if (target_known[y][x] & 15) == 15
        )
        self.expected_source = "RESTORE"
        self.require_mapk = True
        self.pending_edits = None
        self.target_cfg = None
        self._reset_session()
        self.state = "WAIT_EDIT_ACK"
        return encode_map_restore(mzp)

    def _fail(self, reason: str, *, query_map: bool = False) -> dict:
        suffix = (
            " (CẢNH BÁO: Cấu hình Size/Goal/End Mode đã ghi Flash ở bước 1 nhưng giao dịch chưa hoàn tất — trạng thái Flash có thể không đồng bộ!)"
            if self.cfg_already_flashed
            else ""
        )
        msg = f"{reason}{suffix}"
        self.state = "IDLE"
        self.verify_failed = True
        self.last_error = msg
        self.cfg_already_flashed = False
        return {"event": "FAILED", "message": msg, "query_map": query_map}

    def _verify_readback(self, maze: MazeState) -> list[str]:
        errors: list[str] = []
        if maze.n != self.expected_n:
            errors.append(f"size nhận={maze.n} != kỳ vọng={self.expected_n}")
        if self.expected_source is not None and maze.source != self.expected_source:
            errors.append(f"nguồn bản đồ={maze.source} != {self.expected_source}")
        if maze.map_crc != self.expected_crc:
            got_crc = f"{maze.map_crc:08X}" if maze.map_crc is not None else "None"
            exp_crc = f"{self.expected_crc:08X}" if self.expected_crc is not None else "None"
            errors.append(f"CRC={got_crc} != kỳ vọng={exp_crc}")
        if self.expected_walls is not None and maze.n == len(self.expected_walls):
            diffs = [
                (x, y, maze.walls[y][x] & 15, self.expected_walls[y][x] & 15)
                for y in range(maze.n)
                for x in range(maze.n)
                if (maze.walls[y][x] & 15) != (self.expected_walls[y][x] & 15)
            ]
            if diffs:
                x0, y0, got_w, exp_w = diffs[0]
                errors.append(f"lệch {len(diffs)} ô tường (ô đầu ({x0},{y0}): {got_w:X} != {exp_w:X})")
        if self.expected_known is not None:
            if not maze.known_complete or maze.n != len(maze.known):
                errors.append("thiếu gói MAPK đọc lại bit known")
            else:
                kdiffs = [
                    (x, y, maze.known[y][x] & 15, self.expected_known[y][x] & 15)
                    for y in range(maze.n)
                    for x in range(maze.n)
                    if (maze.known[y][x] & 15) != (self.expected_known[y][x] & 15)
                ]
                if kdiffs:
                    x0, y0, got_k, exp_k = kdiffs[0]
                    errors.append(f"lệch {len(kdiffs)} ô known (ô đầu ({x0},{y0}): {got_k:X} != {exp_k:X})")

        cfg = maze.config
        if not self.readback_values_seen or not cfg:
            errors.append("thiếu gói MAZE,VALUES mới sau khi ghi Flash")
        else:
            if cfg.get("size") != self.expected_n:
                errors.append(f"MAZE,VALUES size={cfg.get('size')} != {self.expected_n}")
            if self.expected_goal is not None:
                got_goal = (cfg.get("gx1"), cfg.get("gy1"), cfg.get("gx2"), cfg.get("gy2"))
                if got_goal != self.expected_goal:
                    errors.append(f"Goal={got_goal} != {self.expected_goal}")
            if self.expected_end_mode is not None and cfg.get("end_mode") != self.expected_end_mode:
                errors.append(f"end_mode={cfg.get('end_mode')} != {self.expected_end_mode}")
            if cfg.get("flash") != 1:
                errors.append(f"flash={cfg.get('flash')} != 1")
            if self.expected_known_cells is not None:
                if cfg.get("known_cells") != self.expected_known_cells:
                    errors.append(f"known_cells={cfg.get('known_cells')} != {self.expected_known_cells}")
        return errors

    def on_line(self, line: str, maze: MazeState, changed: str | None) -> dict | None:
        if self.state == "IDLE":
            return None

        if self.state == "WAIT_CFG_ACK":
            if line.startswith("MAZE,FLASH,"):
                if kv_fields(line).get("status") == "OK":
                    self.cfg_flashed = True
                    self.cfg_already_flashed = True
                else:
                    return self._fail(f"Ghi Flash cấu hình thất bại ({kv_fields(line).get('code', 'ERR')}).")
            elif line.startswith("MAZE,REJECT,"):
                reason = kv_fields(line).get("reason", "REJECT")
                return self._fail(f"STM32 từ chối cấu hình ({reason}).")
            elif line.startswith("MAZE,VALUES,"):
                if (changed or "").startswith("MAZE config ignored") or not maze.config:
                    return self._fail("MAZE,VALUES bước cấu hình không hợp lệ.")
                if self.target_cfg is not None:
                    cfg = maze.config
                    got_goal = (cfg["gx1"], cfg["gy1"], cfg["gx2"], cfg["gy2"])
                    exp_goal = self.target_cfg[1:5]
                    if cfg["size"] != self.target_cfg[0] or got_goal != exp_goal or cfg["end_mode"] != self.target_cfg[5]:
                        return self._fail(
                            f"Cấu hình đọc lại không khớp (Goal={got_goal}, end_mode={cfg['end_mode']})."
                        )
                    if cfg.get("flash") != 1:
                        return self._fail(f"MAZE,VALUES báo flash={cfg.get('flash')} != 1 sau cấu hình.")
                    self.cfg_values_ok = True
            elif changed and changed.startswith("MAP PASS") and maze.map_crc is not None:
                self.cfg_map_crc = maze.map_crc
            elif changed and changed.startswith("MAP FAIL"):
                return self._fail(f"Bản đồ bước cấu hình lỗi truyền ({changed}).", query_map=True)

            if self.cfg_flashed and self.cfg_values_ok and self.cfg_map_crc is not None:
                self.state = "WAIT_EDIT_ACK"
                self.edit_flashed = None
                frame = encode_wall_edits(self.expected_n, self.cfg_map_crc, self.pending_edits or {})
                return {
                    "event": "SEND_EDIT",
                    "send_frame": frame,
                    "restart_timer": True,
                    "message": "Đã lưu cấu hình Goal/End Mode vào Flash. Đang gửi lưới tường…",
                }
            return None

        if self.state == "WAIT_EDIT_ACK":
            if line.startswith("MAZE,FLASH,"):
                if kv_fields(line).get("status") == "OK":
                    self.edit_flashed = True
                else:
                    self.edit_flashed = False
                    return self._fail(f"Ghi Flash bản đồ thất bại ({kv_fields(line).get('code', 'ERR')}).")
            elif line.startswith("MAZE,REJECT,"):
                reason = kv_fields(line).get("reason", "REJECT")
                return self._fail(f"STM32 từ chối lệnh ghi ({reason}).")
            elif line.startswith("MAZE,EDIT,") or line.startswith("MAZE,RESTORE,"):
                fields = kv_fields(line)
                if fields.get("status") == "OK":
                    if self.edit_flashed is not True:
                        return self._fail("STM32 báo ACK nhưng thiếu hoặc lỗi MAZE,FLASH=OK.")
                    self.state = "WAIT_READBACK"
                    self.readback_values_seen = False
                    self.readback_map1_seen = False
                    return {
                        "event": "ACK",
                        "clear_draft": True,
                        "restart_timer": True,
                        "message": "STM32 đã ACK ghi Flash. Đang đọc lại bản đồ để xác minh…",
                    }
                reason = fields.get("reason", "UNKNOWN")
                if reason == "STALE_MAP":
                    maze.map_crc = None
                return self._fail(f"STM32 từ chối lưu ({reason}).", query_map=(reason == "STALE_MAP"))
            return None

        if self.state == "WAIT_READBACK":
            if line.startswith("MAZE,VALUES,"):
                if (changed or "").startswith("MAZE config ignored") or not maze.config:
                    return self._fail("Đọc lại MAZE,VALUES không hợp lệ.")
                self.readback_values_seen = True
                if maze.config.get("flash") != 1:
                    return self._fail(f"Đọc lại MAZE,VALUES báo flash={maze.config.get('flash')} != 1.")
            elif changed and changed.startswith("MAP PASS"):
                self.readback_map1_seen = True
                if not self.require_mapk:
                    return self._finish_readback(maze)
            elif changed and changed.startswith("MAPK PASS"):
                if not self.readback_map1_seen:
                    return self._fail("Nhận MAPK PASS nhưng thiếu MAP PASS trước đó.")
                return self._finish_readback(maze)
            elif changed and (changed.startswith("MAP FAIL") or changed.startswith("MAPK FAIL")):
                return self._fail(f"Bản đồ đọc lại bị lỗi truyền ({changed}).", query_map=True)
            return None

        return None

    def _finish_readback(self, maze: MazeState) -> dict:
        errors = self._verify_readback(maze)
        if errors:
            return self._fail("Xác minh đọc lại THẤT BẠI: " + "; ".join(errors))
        known_txt = f", known={maze.config['known_cells']}/{self.expected_n * self.expected_n}"
        msg = f"Đã ghi Flash & xác minh đọc lại khớp 100% (CRC={self.expected_crc:08X}{known_txt})."
        self.state = "IDLE"
        self.verify_failed = False
        self.last_error = ""
        self.cfg_already_flashed = False
        return {"event": "VERIFIED", "message": msg}

    def on_timeout(self, maze: MazeState) -> dict:
        phase_label = {
            "WAIT_CFG_ACK": "Hết thời gian chờ ACK cấu hình (z...;).",
            "WAIT_EDIT_ACK": "Hết thời gian chờ STM32 ACK ghi Flash.",
            "WAIT_READBACK": "Đã nhận ACK nhưng hết thời gian chờ đọc lại bản đồ xác minh.",
        }.get(self.state, "Hết thời gian chờ ghi Flash.")
        maze.map_crc = None
        maze.known_complete = False
        maze.mapk_crc = None
        return self._fail(phase_label, query_map=True)

    def on_disconnect(self, maze: MazeState) -> dict | None:
        if self.state == "IDLE":
            return None
        phase_label = {
            "WAIT_CFG_ACK": "SPP ngắt khi đang chờ xác nhận cấu hình (z...;).",
            "WAIT_EDIT_ACK": "SPP ngắt trước khi nhận xác nhận ghi Flash.",
            "WAIT_READBACK": "SPP ngắt khi đang đọc lại bản đồ từ STM32 để xác minh.",
        }.get(self.state, "SPP ngắt giữa lúc ghi Flash.")
        maze.map_crc = None
        maze.known_complete = False
        maze.mapk_crc = None
        return self._fail(phase_label)
