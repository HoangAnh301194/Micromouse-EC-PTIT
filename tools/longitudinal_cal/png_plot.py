"""Zero-dependency pure-Python PNG chart renderer for longitudinal calibration."""
from __future__ import annotations

import math
from pathlib import Path
import struct
import zlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .analyzer import ChannelCalibration, StaticMappingSummary

_FONT_5X7: dict[str, tuple[int, ...]] = {
    " ": (0, 0, 0, 0, 0, 0, 0),
    "0": (0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E),
    "1": (0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E),
    "2": (0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F),
    "3": (0x1F, 0x02, 0x04, 0x06, 0x01, 0x11, 0x0E),
    "4": (0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02),
    "5": (0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E),
    "6": (0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E),
    "7": (0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08),
    "8": (0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E),
    "9": (0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C),
    ".": (0, 0, 0, 0, 0, 0x0C, 0x0C),
    ",": (0, 0, 0, 0, 0x06, 0x04, 0x08),
    ":": (0, 0x0C, 0x0C, 0, 0x0C, 0x0C, 0),
    "-": (0, 0, 0, 0x1F, 0, 0, 0),
    "+": (0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0),
    "/": (0x01, 0x02, 0x04, 0x04, 0x08, 0x10, 0x00),
    "=": (0, 0, 0x1F, 0, 0x1F, 0, 0),
    "(": (0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02),
    ")": (0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08),
    "_": (0, 0, 0, 0, 0, 0, 0x1F),
    "A": (0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11),
    "B": (0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E),
    "C": (0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E),
    "D": (0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E),
    "E": (0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F),
    "F": (0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10),
    "G": (0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F),
    "H": (0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11),
    "I": (0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E),
    "K": (0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11),
    "L": (0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F),
    "M": (0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11),
    "N": (0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11),
    "O": (0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E),
    "P": (0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10),
    "R": (0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11),
    "S": (0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E),
    "T": (0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04),
    "U": (0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E),
    "V": (0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04),
    "W": (0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11),
    "X": (0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11),
    "Y": (0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04),
    "Z": (0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F),
}


class PngCanvas:
    """Lightweight RGB rasterizer producing compressed PNG without Pillow/matplotlib."""

    def __init__(self, width: int, height: int, bg: tuple[int, int, int] = (10, 15, 28)) -> None:
        self.w = width
        self.h = height
        self.buf = bytearray(bytes(bg) * (width * height))

    def set_px(self, x: int, y: int, col: tuple[int, int, int]) -> None:
        if 0 <= x < self.w and 0 <= y < self.h:
            i = (y * self.w + x) * 3
            self.buf[i] = col[0]
            self.buf[i + 1] = col[1]
            self.buf[i + 2] = col[2]

    def fill_rect(self, x0: int, y0: int, x1: int, y1: int, col: tuple[int, int, int]) -> None:
        x0_c, x1_c = max(0, x0), min(self.w, x1)
        y0_c, y1_c = max(0, y0), min(self.h, y1)
        if x1_c <= x0_c or y1_c <= y0_c:
            return
        row = bytes(col) * (x1_c - x0_c)
        for y in range(y0_c, y1_c):
            s = (y * self.w + x0_c) * 3
            self.buf[s : s + len(row)] = row

    def draw_rect(self, x0: int, y0: int, x1: int, y1: int, col: tuple[int, int, int]) -> None:
        self.draw_line(x0, y0, x1, y0, col, 1)
        self.draw_line(x1, y0, x1, y1, col, 1)
        self.draw_line(x1, y1, x0, y1, col, 1)
        self.draw_line(x0, y1, x0, y0, col, 1)

    def draw_line(
        self,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        col: tuple[int, int, int],
        thick: int = 2,
        dashed: bool = False,
    ) -> None:
        dx = x1 - x0
        dy = y1 - y0
        steps = max(abs(dx), abs(dy), 1)
        r = thick // 2
        for s in range(steps + 1):
            if dashed and (s // 6) % 2 == 1:
                continue
            x = int(round(x0 + dx * s / steps))
            y = int(round(y0 + dy * s / steps))
            if thick <= 1:
                self.set_px(x, y, col)
            else:
                for ox in range(-r, r + 1):
                    for oy in range(-r, r + 1):
                        self.set_px(x + ox, y + oy, col)

    def draw_text(self, x: int, y: int, text: str, col: tuple[int, int, int], scale: int = 2) -> None:
        cx = x
        for ch in text.upper():
            glyph = _FONT_5X7.get(ch, _FONT_5X7[" "])
            for ry, bits in enumerate(glyph):
                for rx in range(5):
                    if bits & (1 << (4 - rx)):
                        if scale <= 1:
                            self.set_px(cx + rx, y + ry, col)
                        else:
                            self.fill_rect(
                                cx + rx * scale,
                                y + ry * scale,
                                cx + (rx + 1) * scale,
                                y + (ry + 1) * scale,
                                col,
                            )
            cx += 6 * scale

    def save_png(self, path: Path) -> None:
        raw = bytearray()
        stride = self.w * 3
        for y in range(self.h):
            raw.append(0)
            s = y * stride
            raw.extend(self.buf[s : s + stride])

        def chunk(tag: bytes, data: bytes) -> bytes:
            return (
                struct.pack(">I", len(data))
                + tag
                + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
            )

        ihdr = struct.pack(">IIBBBBB", self.w, self.h, 8, 2, 0, 0, 0)
        idat = zlib.compress(bytes(raw), level=6)
        path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b""))


def _draw_channel_panel(
    canvas: PngCanvas,
    cal: ChannelCalibration,
    cell_length_mm: float,
    x0: int,
    y0: int,
    w: int,
    h: int,
) -> None:
    canvas.fill_rect(x0, y0, x0 + w, y0 + h, (17, 24, 39))
    canvas.draw_rect(x0, y0, x0 + w, y0 + h, (51, 65, 85))

    pad_l, pad_r, pad_t, pad_b = 58, 18, 46, 42
    px0, py0 = x0 + pad_l, y0 + pad_t
    pw, ph = w - pad_l - pad_r, h - pad_t - pad_b

    y_max = max(120.0, cal.peak_post, cal.peak_wall, float(cal.t_wall)) * 1.12
    x_max = max(1.0, cell_length_mm)

    def mx(v: float) -> int:
        return int(round(px0 + max(0.0, min(x_max, v)) / x_max * pw))

    def my(v: float) -> int:
        return int(round(py0 + ph - max(0.0, min(y_max, v)) / y_max * ph))

    step_y = 200 if y_max >= 500 else (100 if y_max >= 200 else 50)
    for ytick in range(0, int(math.ceil(y_max)) + 1, step_y):
        gy = my(float(ytick))
        canvas.draw_line(px0, gy, px0 + pw, gy, (30, 41, 59), 1)
        canvas.draw_text(x0 + 8, gy - 4, f"{ytick:3d}", (148, 163, 184), scale=1)

    for xtick in range(0, int(round(x_max)) + 1, 30):
        gx = mx(float(xtick))
        canvas.draw_line(gx, py0, gx, py0 + ph, (30, 41, 59), 1)
        canvas.draw_text(gx - 8, py0 + ph + 8, f"{xtick}", (148, 163, 184), scale=1)

    for tv, col in (
        (cal.t_wall, (245, 158, 11)),
        (cal.t_post, (56, 189, 248)),
        (cal.t_fall, (239, 68, 68)),
    ):
        ty = my(float(tv))
        canvas.draw_line(px0, ty, px0 + pw, ty, col, 1, dashed=True)

    if cal.x_edge_post_mm is not None:
        xp = mx(cal.x_edge_post_mm)
        canvas.draw_line(xp, py0, xp, py0 + ph, (34, 197, 94), 2, dashed=True)
    if cal.x_edge_wall_mm is not None:
        xw = mx(cal.x_edge_wall_mm)
        canvas.draw_line(xw, py0, xw, py0 + ph, (232, 121, 249), 2, dashed=True)

    for curve, col, dashed in (
        (cal.post_curve, (34, 197, 94), False),
        (cal.wall_curve, (168, 85, 247), True),
    ):
        for i in range(len(curve.x_centers) - 1):
            canvas.draw_line(
                mx(curve.x_centers[i]),
                my(curve.medians[i]),
                mx(curve.x_centers[i + 1]),
                my(curve.medians[i + 1]),
                col,
                3,
                dashed=dashed,
            )

    status = "OK" if cal.quality_ok else "CHECK"
    shift_str = f"{cal.dx_shift_mm:+.2f}MM" if cal.dx_shift_mm is not None else "NA"
    xp_str = f"{cal.x_edge_post_mm:.1f}" if cal.x_edge_post_mm is not None else "NA"
    xw_str = f"{cal.x_edge_wall_mm:.1f}" if cal.x_edge_wall_mm is not None else "NA"
    canvas.draw_text(x0 + 12, y0 + 8, f"{cal.channel} ({status}) T=({cal.t_fall},{cal.t_post},{cal.t_wall})", (226, 232, 240), scale=2)
    canvas.draw_text(x0 + 12, y0 + 26, f"X_POST={xp_str}MM  X_WALL={xw_str}MM  SHIFT={shift_str}", (250, 204, 21), scale=1)


def render_overlay_png(summary: StaticMappingSummary, out_path: Path) -> Path:
    """Render a multi-panel PNG comparing post-only vs wall+post curves per channel."""
    channels = list(summary.channels.values())
    n = max(1, len(channels))
    cols = 2 if n > 1 else 1
    rows = int(math.ceil(n / cols))
    panel_w, panel_h = 740, 350
    gap = 14
    margin = 22
    top_h = 62
    width = margin * 2 + cols * panel_w + (cols - 1) * gap
    height = top_h + rows * panel_h + (rows - 1) * gap + margin

    canvas = PngCanvas(width, height)
    canvas.draw_text(
        margin,
        14,
        f"STATIC OVERLAY (POST={summary.post_run_count} WALL={summary.wall_run_count} REC={summary.recommended_pair})",
        (241, 245, 249),
        scale=2,
    )
    legend = [
        ("POST_ONLY", (34, 197, 94)),
        ("WALL+POST", (168, 85, 247)),
        ("T_FALL", (239, 68, 68)),
        ("T_POST", (56, 189, 248)),
        ("T_WALL", (245, 158, 11)),
    ]
    lx = margin
    for lbl, col in legend:
        canvas.fill_rect(lx, 40, lx + 18, 48, col)
        canvas.draw_text(lx + 24, 38, lbl, col, scale=1)
        lx += 24 + len(lbl) * 6 + 24

    for idx, cal in enumerate(channels):
        r = idx // cols
        c = idx % cols
        px = margin + c * (panel_w + gap)
        py = top_h + r * (panel_h + gap)
        _draw_channel_panel(canvas, cal, summary.cell_length_mm, px, py, panel_w, panel_h)

    canvas.save_png(out_path)
    return out_path
