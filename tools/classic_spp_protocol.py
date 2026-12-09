"""Safe host-side decoders for JDY-33 Classic SPP telemetry over USART2.

No serial, GUI, firmware, or Bluetooth dependency: can replay saved logs offline.
"""
from __future__ import annotations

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


def export_ascii_maze(maze: "MazeState", draft: dict[tuple[int, int, int], bool] | None = None) -> str:
    """Render MazeState (with optional wall draft) as a human-editable ASCII grid."""
    n = maze.n
    walls = [row[:] for row in maze.walls]
    if draft:
        for (x, y, d), wall in draft.items():
            if not (0 <= x < n and 0 <= y < n) or d not in (0, 1):
                continue
            bit = WALL_N if d == 0 else WALL_E
            opp = WALL_S if d == 0 else WALL_W
            nx, ny = (x, y + 1) if d == 0 else (x + 1, y)
            if wall:
                walls[y][x] |= bit
                if 0 <= nx < n and 0 <= ny < n:
                    walls[ny][nx] |= opp
            else:
                walls[y][x] &= ~bit
                if 0 <= nx < n and 0 <= ny < n:
                    walls[ny][nx] &= ~opp
    gx1, gy1, gx2, gy2 = maze.goal_rect or maze._center_goal(n)
    end_mode = maze.config.get("end_mode", 1)
    lines = [f"# size={n} goal={gx1},{gy1},{gx2},{gy2} end_mode={end_mode} source={maze.source}"]
    lines.append("+" + "".join("---+" if (walls[n - 1][x] & WALL_N) else "   +" for x in range(n)))
    for y in range(n - 1, -1, -1):
        row_cells = ["|" if (walls[y][0] & WALL_W) else " "]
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
            row_cells.append("|" if (walls[y][x] & WALL_E) else " ")
        lines.append("".join(row_cells))
        lines.append("+" + "".join("---+" if (walls[y][x] & WALL_S) else "   +" for x in range(n)))
    return "\n".join(lines) + "\n"


def parse_ascii_maze(text: str) -> dict:
    """Parse a human-editable ASCII grid (.map/.txt) into size, walls, goal_rect, end_mode."""
    meta: dict[str, str] = {}
    grid_lines: list[str] = []
    for raw in text.splitlines():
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
    h_walls: list[list[bool]] = []
    for r in range(n + 1):
        line = grid_lines[2 * r].ljust(width)
        if len(line) > width:
            raise ValueError(f"Dòng ngang {2 * r + 1} quá dài (mong đợi {width} ký tự).")
        row_h: list[bool] = []
        for c in range(n + 1):
            if line[4 * c] != "+":
                raise ValueError(f"Dòng ngang {2 * r + 1}, cột {4 * c + 1}: thiếu dấu '+'.")
            if c < n:
                seg = line[4 * c + 1:4 * c + 4]
                if seg == "---":
                    row_h.append(True)
                elif seg == "   ":
                    row_h.append(False)
                else:
                    raise ValueError(f"Dòng ngang {2 * r + 1}, ô {c}: '{seg}' không hợp lệ (chỉ dùng '---' hoặc '   ').")
        h_walls.append(row_h)

    v_walls: list[list[bool]] = []
    goal_cells: list[tuple[int, int]] = []
    for r in range(n):
        y = n - 1 - r
        line = grid_lines[2 * r + 1].ljust(width)
        if len(line) > width:
            raise ValueError(f"Dòng ô {2 * r + 2} quá dài (mong đợi {width} ký tự).")
        row_v: list[bool] = []
        for c in range(n + 1):
            ch = line[4 * c]
            if ch == "|":
                row_v.append(True)
            elif ch == " ":
                row_v.append(False)
            else:
                raise ValueError(f"Dòng ô {2 * r + 2}, cột {4 * c + 1}: '{ch}' không hợp lệ (chỉ dùng '|' hoặc ' ').")
            if c < n:
                cell_txt = line[4 * c + 1:4 * c + 4].strip().upper()
                if cell_txt == "G":
                    goal_cells.append((c, y))
        v_walls.append(row_v)

    walls = [[0 for _ in range(n)] for _ in range(n)]
    for y in range(n):
        r = n - 1 - y
        for x in range(n):
            w = 0
            if h_walls[r][x] or y == n - 1:
                w |= WALL_N
            if h_walls[r + 1][x] or y == 0:
                w |= WALL_S
            if v_walls[r][x] or x == 0:
                w |= WALL_W
            if v_walls[r][x + 1] or x == n - 1:
                w |= WALL_E
            walls[y][x] = w

    goal_rect = None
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
        goal_rect = (gx1, gy1, gx2, gy2)
    elif goal_cells:
        xs = [p[0] for p in goal_cells]
        ys = [p[1] for p in goal_cells]
        goal_rect = (min(xs), min(ys), max(xs), max(ys))
    else:
        goal_rect = MazeState._center_goal(n)

    end_mode = None
    if "end_mode" in meta:
        try:
            em = int(meta["end_mode"])
        except ValueError as exc:
            raise ValueError("Header # end_mode=... không hợp lệ.") from exc
        if em in (0, 1, 2):
            end_mode = em

    return {"n": n, "walls": walls, "goal_rect": goal_rect, "end_mode": end_mode}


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
                self.status = "MAP PASS %dx%d CRC=%08X %s" % (
                    n, n, p["crc"], p["src"])
                self.pending_map = None
                return self.status
            except (ValueError, KeyError):
                return self._map_error("incomplete or CRC mismatch")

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
