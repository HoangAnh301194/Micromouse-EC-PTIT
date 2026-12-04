"""Versioned ARC binary trace framing and loss-aware CSV export.

Transport validation and capture completeness are independent. A complete
transfer may contain intentionally truncated pre/post-trigger windows.
"""
from __future__ import annotations
import csv
import json
import struct
from pathlib import Path
from classic_spp_rate_protocol import crc16

MAGIC = b"\xb5\xa7"
HEADER = struct.Struct("<2sBBHII")
FAST = struct.Struct("<IiihhhhHHhhBBH")
EXTRA = struct.Struct("<HHHHhhhhhhhhHHHH")
FAST_KEYS = ("timestamp_us","enc_l","enc_r","yaw_cd","gz_d10","w_ref_d10","w_cmd_d10",
             "l0","r0","pwm_l","pwm_r","phase","flags","arc_id")
EXTRA_KEYS = ("l45","r45","l90","r90","sp_l","sp_r","ref_l","ref_r","fwd_d10","out_d10",
              "lat_d10","steer_d10","ir_scan","imu_seq","valid","reserved")
assert FAST.size == EXTRA.size == 32

class ArcFramer:
    """Yield ordered text/binary/error items; supports arbitrary UART fragmentation."""
    def __init__(self, max_pending=8192):
        self.pending = bytearray()
        self.max_pending = max_pending
        self.discarded = 0
        self.resync = False

    def feed(self, data):
        self.pending.extend(data)
        out = []
        while self.pending:
            magic = self.pending.find(MAGIC)
            eol = self.pending.find(b"\n")
            if self.resync:
                # Recovery must not permanently hide later ASCII status after
                # a damaged final frame. Only accept clean printable lines.
                if eol >= 0 and (magic < 0 or eol < magic):
                    raw=bytes(self.pending[:eol]).rstrip(b"\r")
                    del self.pending[:eol+1]
                    if raw and all(32<=b<127 for b in raw):
                        self.resync=False
                        out.append(("line",raw.decode("ascii").strip()))
                    continue
                if magic < 0:
                    if len(self.pending)>self.max_pending:
                        self.pending.clear()
                    break
                del self.pending[:magic]
                self.resync = False
                continue
            if eol >= 0 and (magic < 0 or eol < magic):
                line = bytes(self.pending[:eol]).rstrip(b"\r").decode("utf-8","replace").strip()
                del self.pending[:eol+1]
                if line:
                    out.append(("line",line))
                continue
            if magic > 0:
                del self.pending[:magic]
                self.discarded += 1
                out.append(("error","ARC/text boundary lost"))
                continue
            if magic == 0:
                if len(self.pending) < HEADER.size:
                    break
                _, version, kind, size, run, seq = HEADER.unpack_from(self.pending)
                if version != 1 or kind not in (1,2,3,4,5) or size > 80:
                    del self.pending[0]
                    self.resync = True
                    self.discarded += 1
                    out.append(("error","ARC header invalid"))
                    continue
                total = HEADER.size + size + 2
                if len(self.pending) < total:
                    break
                frame = bytes(self.pending[:total])
                if crc16(frame[:-2]) != int.from_bytes(frame[-2:],"little"):
                    del self.pending[0]
                    self.resync = True
                    self.discarded += 1
                    out.append(("error","ARC CRC16 invalid"))
                    continue
                del self.pending[:total]
                out.append(("frame",(kind,run,seq,frame[HEADER.size:-2])))
                continue
            if len(self.pending) > self.max_pending:
                self.pending.clear()
                self.discarded += 1
                out.append(("error","SPP receive buffer overflow"))
            break
        return out

class ArcCollector:
    """Only return a successful bundle after all declared records arrive in order."""
    def __init__(self):
        self.bundle = None
        self.seq = 0

    def error(self, reason):
        if self.bundle is not None:
            self.bundle["errors"].append(reason)

    def feed(self, frame):
        kind,run,seq,data = frame
        if kind == 1:
            if len(data)!=18 or seq!=0:
                self.error("invalid BEGIN")
                return None
            windows, debug, transition, dropped, merged, replaced = struct.unpack("<HHHIII",data)
            if windows>10 or debug>200 or transition>1000:
                self.error("BEGIN count overflow")
                return None
            self.bundle = dict(run=run, expected_windows=windows, expected_debug=debug,
                               expected_transition=transition, dropped=dropped, merged=merged,
                               replaced=replaced, windows={}, transition=[], debug=[], errors=[])
            self.seq=1
            return None
        b=self.bundle
        if b is None:
            return None
        if run!=b["run"]:
            self.error("run ID mismatch")
            return None
        if seq!=self.seq:
            self.error(f"sequence expected {self.seq}, got {seq}")
        self.seq=seq+1
        try:
            if kind==2:
                slot,count,pre,reason,fault,active=struct.unpack("<BHHHBB",data)
                if slot>=10 or slot in b["windows"] or not 0<pre<=50 or not pre<=count<=pre+50 or fault not in (0,1) or active not in (0,1) or bool(fault)!=(slot>=8):
                    raise ValueError("invalid window metadata")
                b["windows"][slot]=dict(count=count,pre_count=pre,reason_mask=reason,fault=fault,active=active,received=0)
            elif kind==3:
                if len(data)!=35:
                    raise ValueError("invalid transition length")
                slot,index=struct.unpack_from("<BH",data)
                w=b["windows"].get(slot)
                if w is None or index!=w["received"] or index>=w["count"] or len(b["transition"])>=1000:
                    raise ValueError("transition index mismatch")
                row=dict(window=slot,index=index,trigger_index=w["pre_count"]-1,reason_mask=w["reason_mask"],fault=w["fault"])
                row.update(zip(FAST_KEYS,FAST.unpack_from(data,3)))
                b["transition"].append(row)
                w["received"]+=1
            elif kind==4:
                if len(data)!=66:
                    raise ValueError("invalid debug length")
                index=struct.unpack_from("<H",data)[0]
                if index!=len(b["debug"]) or index>=200:
                    raise ValueError("debug index mismatch")
                row=dict(index=index)
                row.update(zip(FAST_KEYS,FAST.unpack_from(data,2)))
                row.update(zip(EXTRA_KEYS,EXTRA.unpack_from(data,34)))
                b["debug"].append(row)
            elif kind==5:
                end_seq=struct.unpack("<I",data)[0]
                if end_seq!=seq:
                    self.error("END sequence mismatch")
                if len(b["windows"])!=b["expected_windows"] or len(b["debug"])!=b["expected_debug"] or len(b["transition"])!=b["expected_transition"]:
                    self.error("declared count mismatch")
                if any(w["received"]!=w["count"] for w in b["windows"].values()):
                    self.error("window sample count mismatch")
                b["transfer_ok"]=not b["errors"]
                b["capture_complete"]=all(w["pre_count"]==50 and w["count"]==100 and not w["active"] for w in b["windows"].values())
                self.bundle=None
                return b
        except (ValueError,struct.error) as exc:
            self.error(str(exc))
        return None

def write_bundle(base, bundle):
    """Write validated samples atomically per file; reject incomplete transport."""
    if not bundle.get("transfer_ok"):
        raise ValueError("unverified ARC transfer")
    base=Path(base)
    base.parent.mkdir(parents=True,exist_ok=True)
    paths=[]
    for suffix,keys,rows in (
        (".arc_transition.csv",("window","index","trigger_index","reason_mask","fault")+FAST_KEYS,bundle["transition"]),
        (".arc_debug.csv",("index",)+FAST_KEYS+EXTRA_KEYS,bundle["debug"]),
    ):
        path=base.with_suffix(suffix)
        tmp=path.with_suffix(path.suffix+".tmp")
        with tmp.open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)
        tmp.replace(path)
        paths.append(path)
    meta={k:v for k,v in bundle.items() if k not in ("transition","debug")}
    path=base.with_suffix(".arc_transfer.json")
    tmp=path.with_suffix(path.suffix+".tmp")
    tmp.write_text(json.dumps(meta,indent=2),encoding="utf-8")
    tmp.replace(path)
    paths.append(path)
    return paths
