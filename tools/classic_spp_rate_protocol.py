"""Decode the Classic SPP benchmark's binary frames and text events."""
from __future__ import annotations

import time


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def _event_fields(line: str) -> dict:
    parts = line.strip().split(",")
    item = {"type": parts[0]}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            item[key] = int(value)
        except ValueError:
            item[key] = value
    return item


class Decoder:
    """Reassemble frames and resynchronize after corrupt or unexpected bytes.

    Binary frame: B5 62 01 D length session seq(u32) micros(u32) data crc16.
    Text events begin with ! and end with LF. Reads can split either format.
    """

    def __init__(self):
        self.pending = bytearray()
        self.frames = []
        self.events = []
        self.crc_failures = 0
        self.discarded = 0
        self.raw_bytes = 0

    def feed(self, data: bytes, time_ns: int | None = None):
        if time_ns is None:
            time_ns = time.perf_counter_ns()
        self.raw_bytes += len(data)
        self.pending.extend(data)
        while self.pending:
            # Preserve a single-byte magic prefix across reads.
            if len(self.pending) == 1 and self.pending[0] == 0xB5:
                break
            if self.pending.startswith(b"\xb5\x62"):
                if len(self.pending) < 16:
                    break
                size = self.pending[4]
                if not (16 <= size <= 128) or self.pending[2] != 1:
                    self.discarded += 1
                    del self.pending[0]
                    continue
                if len(self.pending) < size:
                    break
                frame = bytes(self.pending[:size])
                if crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                    self.crc_failures += 1
                    del self.pending[0]
                    continue
                del self.pending[:size]
                self.frames.append({
                    "host_monotonic_ns": time_ns,
                    "session": frame[5], "seq": int.from_bytes(frame[6:10], "little"),
                    "mcu_us": int.from_bytes(frame[10:14], "little"),
                    "size": size, "kind": chr(frame[3]),
                    "payload_hex": frame[14:-2].hex(),
                })
                continue
            if self.pending[0] == ord("!"):
                eol = self.pending.find(b"\n")
                sof = self.pending.find(b"\xb5\x62")
                if sof >= 0 and (eol < 0 or sof < eol):
                    self.discarded += sof
                    del self.pending[:sof]
                    continue
                if eol < 0:
                    if len(self.pending) > 512:
                        self.discarded += 1
                        del self.pending[0]
                        continue
                    break
                raw = bytes(self.pending[:eol]).decode("ascii", errors="replace")
                del self.pending[:eol + 1]
                self.events.append({"host_monotonic_ns": time_ns, **_event_fields(raw)})
                continue
            self.discarded += 1
            del self.pending[0]
