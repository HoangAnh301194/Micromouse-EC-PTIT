"""Maze SPP regression: configuration/map decoding and isolated CSV+event session."""
from pathlib import Path
import math
import random
import sys
import tempfile
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from classic_spp_protocol import (
    WALL_E, WALL_N, WALL_S, WALL_W, MazeState, MazeWriteSession,
    apply_wall_edits_to_grid, build_mzp1_bytes, check_ascii_maze_reachable, compute_map1_crc,
    decode_map_restore, decode_wall_edits, encode_map_restore, encode_wall_edits,
    export_ascii_maze, parse_ascii_maze, wall_edits_from_walls,
)
from spp_dual_log import DGC_KEYS, MAZE_KEYS, DualSessionLog, classify_spp_line, sensor_test_csv

def main():
    m = MazeState()
    cfg = "MAZE,VALUES,size=5,gx1=4,gy1=4,gx2=4,gy2=4,end_mode=0,exp_pps=5000,fast_pps=7000,busy=0"
    assert m.apply(cfg) and m.config["exp_pps"] == 5000
    assert m.apply(cfg.replace("end_mode=0", "end_mode=2")) and m.config["end_mode"] == 2
    assert "ignored" in m.apply(cfg.replace("end_mode=0", "end_mode=3"))
    assert m.apply(cfg) and m.config["end_mode"] == 0
    assert m.n == 16
    rows = m._boundary(5)
    raw = b"MAP1"+bytes((5,5,0,0))+bytes(v for row in rows for v in row)
    crc = zlib.crc32(raw)&0xFFFFFFFF
    m.apply(f"MAPCFG,w=5,h=5,fmt=1,len={len(raw)},crc={crc:08X},src=CONFIG")
    for y,row in enumerate(rows):
        m.apply(f"MAPROW,y={y},hex="+''.join(f"{v:X}" for v in row))
    assert "MAP PASS" in m.apply(f"MAPEND,crc={crc:08X},rows=5")
    assert m.n == 5 and m.goal_rect == (4,4,4,4)
    m.apply("CELL:0,0,C,0")
    assert (0,0) in m.visited
    assert m.apply("MAZE,POSE,x=4,y=4,dir=3") and (m.x,m.y,m.direction)==(4,4,3)
    assert "ignored" in m.apply(cfg.replace("exp_pps=5000","exp_pps=9999"))
    data = dict.fromkeys(MAZE_KEYS, 0)
    data.update(ms=50, mode=2, st=3, sp_l=4900, sp_r=5000, target=2410, l45=321, r45=987)
    line = "MAZE_CSV,"+",".join(f"{k}={data[k]}" for k in MAZE_KEYS)
    assert classify_spp_line(line)=="data"
    assert classify_spp_line("MAZE,RESULT,reason=DONE")=="status"
    assert sensor_test_csv(line) == ("MAZE", MAZE_KEYS, tuple(str(data[k]) for k in MAZE_KEYS))
    assert MAZE_KEYS[-2:] == ("l45", "r45")
    legacy_line = line.rsplit(",l45=", 1)[0]
    assert sensor_test_csv(legacy_line)[2][-2:] == ("", "")
    assert sensor_test_csv(legacy_line + ",l45=321") is None
    assert sensor_test_csv(legacy_line + ",r45=987") is None
    assert sensor_test_csv(line.replace("l45=321", "l45=4096")) is None
    assert sensor_test_csv(line.replace("r45=987", "r45=-1")) is None
    assert sensor_test_csv(line.replace("l45=321", "l45=bad")) is None
    assert sensor_test_csv(line.replace("l45=321", "l45=0").replace("r45=987", "r45=4095")) is not None
    assert sensor_test_csv(line+",ms=60") is None
    assert sensor_test_csv(line.replace("mode=2","mode=7")) is None
    arc_line = line.replace("mode=2","mode=3").replace("st=3","st=13")
    assert sensor_test_csv(arc_line)[0]=="MAZE"
    assert sensor_test_csv(arc_line.replace("st=13","st=14"))[0]=="MAZE"
    assert sensor_test_csv(arc_line.replace("st=13","st=15"))[0]=="MAZE"
    with tempfile.TemporaryDirectory() as temp:
        log = DualSessionLog(temp)
        log.open_session("COM9")
        assert log.write(line) is None
        log.write("MAZE,START,mode=2,size=5,speed_pps=5000")
        p=log.write(line)
        assert p is not None and p.parent.name=="maze_runs"
        assert log.write(legacy_line) == p
        log.write("CELL:0,0,C,0")
        log.write("MAZE,LC,step=0,edge=3,side=1,cell=0,dx100=100,cum100=100")
        log.write("MAZE,RESULT,reason=DONE,locked=1")
        assert log.write(line) is None
        rows = [row.split(",") for row in p.read_text().splitlines()]
        assert len(rows) == 3 and all(len(row) == len(MAZE_KEYS) for row in rows)
        assert rows[0] == list(MAZE_KEYS)
        assert rows[1][-2:] == ["321", "987"]
        assert rows[2][-2:] == ["", ""]
        events=p.with_suffix(".events.txt").read_text()
        assert "MAZE,START" in events and "CELL:" in events and "edge=3" in events and "reason=DONE" in events
        log.close()
    dgc = dict.fromkeys(DGC_KEYS, 100)
    dgc.update(ms=40, offset_mm=-5, dir=1, repeat=1, s100=120, scan=2)
    frame = "DGC_CSV," + ",".join(f"{k}={dgc[k]}" for k in DGC_KEYS)
    assert classify_spp_line(frame) == "data"
    assert sensor_test_csv(frame) == ("DGC", DGC_KEYS, tuple(str(dgc[k]) for k in DGC_KEYS))
    assert sensor_test_csv(frame.replace("offset_mm=-5","offset_mm=-3")) is None
    assert sensor_test_csv(frame.replace("L45=100","L45=4096")) is None
    assert sensor_test_csv(frame.replace("dir=1","dir=2")) is None
    assert sensor_test_csv(frame + ",ms=40") is None
    with tempfile.TemporaryDirectory() as temp:
        log = DualSessionLog(temp)
        log.open_session("COM9")
        assert log.write(frame) is None
        log.write("DGC,START,offset_mm=-5,dir=1,repeat=1,target_mm=764")
        p=log.write(frame)
        assert p is not None and p.parent.name=="offset_-5_mm" and p.parent.parent.name=="reverse"
        assert log.write(frame.replace("repeat=1","repeat=2")) is None
        log.write("DGC,PROGRESS,s100=120")
        log.write("DGC,END,reason=DONE,samples=1,drops=0,max_gap100=120")
        assert log.write(frame) is None
        assert p.read_text().splitlines()==[",".join(DGC_KEYS),",".join(str(dgc[k]) for k in DGC_KEYS)]
        assert "reason=DONE" in p.with_suffix(".events.txt").read_text()
        log.close()
    print("PASS Maze and diagonal calibration SPP CSV validation, labels, lifecycle and event sidecar")

    # ASCII map export/import round-trip, manual edits, and error handling
    ascii_text = export_ascii_maze(m, draft={(0, 0, 1): True, (1, 1, 0): True})
    parsed = parse_ascii_maze(ascii_text)
    assert parsed["n"] == 5 and parsed["goal_rect"] == (4, 4, 4, 4) and parsed["end_mode"] == 0
    assert (parsed["walls"][0][0] & 2) and (parsed["walls"][0][1] & 8)
    assert (parsed["walls"][1][1] & 1) and (parsed["walls"][2][1] & 4)
    edits = wall_edits_from_walls(parsed["n"], parsed["walls"])
    assert len(edits) == 2 * 5 * 4
    frame_w = encode_wall_edits(parsed["n"], crc, edits)
    assert frame_w.startswith(b"w") and frame_w.endswith(b";")

    # Parse without header, inferring size=4 and goal_rect from 'G' cells, with trimmed trailing spaces
    no_header = "\n".join(
        line.rstrip()
        for line in [
            "+---+---+---+---+",
            "|               |",
            "+   +---+   +   +",
            "|   | G   G |   |",
            "+   +   +   +   +",
            "|   | G   G     |",
            "+   +---+   +   +",
            "| S |           |",
            "+---+---+---+---+",
        ]
    )
    p4 = parse_ascii_maze(no_header)
    assert p4["n"] == 4 and p4["goal_rect"] == (1, 1, 2, 2)
    assert (p4["walls"][0][0] & 2) and not (p4["walls"][0][0] & 1)
    assert (p4["walls"][1][1] & 4) and not (p4["walls"][1][1] & 2)

    for bad in ("+---+\n|   |\n+---+", "# size=6\n" + no_header, no_header.replace("---", "===", 1)):
        try:
            parse_ascii_maze(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Expected ValueError for invalid ASCII maze: {bad!r}")

    # UTF-8 BOM + CRLF support
    bom_crlf = "\ufeff" + ascii_text.replace("\n", "\r\n")
    p_bom = parse_ascii_maze(bom_crlf)
    assert p_bom["n"] == 5 and p_bom["walls"] == parsed["walls"] and p_bom["reachable"]

    # Randomized round-trip and ternary encode/decode for ALL sizes 2..16
    rng = random.Random(20261209)
    for n in range(2, 17):
        walls = MazeState._boundary(n)
        for y in range(n):
            for x in range(n):
                if y < n - 1 and rng.random() < 0.45:
                    walls[y][x] |= WALL_N
                    walls[y + 1][x] |= WALL_S
                if x < n - 1 and rng.random() < 0.45:
                    walls[y][x] |= WALL_E
                    walls[y][x + 1] |= WALL_W
        gx1 = rng.randrange(n)
        gy1 = rng.randrange(n)
        gx2 = rng.randrange(gx1, n)
        gy2 = rng.randrange(gy1, n)
        if gx2 == 0 and gy2 == 0:
            gx2 = 1
        end_mode = rng.choice((0, 1, 2))
        st = MazeState(n=n, walls=walls, goal_rect=(gx1, gy1, gx2, gy2))
        st.source = "MAZE"
        st.map_crc = compute_map1_crc(n, walls)
        st.config = {
            "size": n, "gx1": gx1, "gy1": gy1, "gx2": gx2, "gy2": gy2,
            "end_mode": end_mode, "exp_pps": 5000, "fast_pps": 7000,
            "known_cells": n * n, "solved": 1, "flash": 1, "busy": 0,
        }
        st.visited = {(0, 0), (gx1, gy1)}
        txt = export_ascii_maze(st)
        rt = parse_ascii_maze(txt)
        assert rt["n"] == n and rt["walls"] == walls
        assert rt["goal_rect"] == (gx1, gy1, gx2, gy2) and rt["end_mode"] == end_mode
        assert "complete=1" in txt

        # Frame encode -> decode exact check
        edits = wall_edits_from_walls(n, walls)
        raw_frame = encode_wall_edits(n, st.map_crc, edits)
        expected_len = 22 + math.ceil(2 * n * (n - 1) / 3)
        assert len(raw_frame) == expected_len, (n, len(raw_frame), expected_len)
        dec_crc, dec_edits = decode_wall_edits(n, raw_frame)
        assert dec_crc == st.map_crc and dec_edits == edits

        # Sparse edit decode check + corrupted frame CRC rejection
        sparse = {(0, 0, 0): True}
        if n >= 3:
            sparse[(n - 2, n - 1, 1)] = False
        raw_sparse = encode_wall_edits(n, 12345678, sparse)
        s_crc, s_edits = decode_wall_edits(n, raw_sparse)
        assert s_crc == 12345678 and s_edits == sparse
        tampered = bytearray(raw_sparse)
        tampered[12] = ord("#") if tampered[12] != ord("#") else ord("0")
        try:
            decode_wall_edits(n, bytes(tampered))
        except ValueError:
            pass
        else:
            raise AssertionError("Tampered frame CRC must fail")

    # TASK 04 validation edge cases: missing perimeter, end_mode=99, stray cell chars, S!=0,0, non-rect G, goal=(0,0), unreachable, header/grid mismatch
    bad_cases = [
        no_header.replace("+---+---+---+---+", "+   +---+---+---+", 1),  # missing North wall
        no_header[:-17] + "+   +---+---+---+",  # missing South wall
        no_header.replace("|               |", "                |", 1),  # missing West wall
        no_header.replace("|               |", "|                ", 1),  # missing East wall
        "# end_mode=99\n" + no_header,
        no_header.replace("| S |", "| ? |", 1),
        no_header.replace("|   | G   G |   |", "| S | G   G |   |", 1),  # S outside (0,0)
        no_header.replace("|   | G   G |   |", "| G | G   G |   |", 1),  # G cells non-rectangular (1,1..2,2 + 0,2)
        "# goal=0,0,0,0\n" + no_header,
        no_header.replace("G", " ").replace("| S |", "| G |", 1),  # G only at (0,0)
    ]
    for bad in bad_cases:
        try:
            parse_ascii_maze(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Expected ValueError for validation case:\n{bad}")

    # Goal mismatch warning + unreachable BFS warning
    mismatch = "# goal=3,3,3,3\n" + no_header
    pm = parse_ascii_maze(mismatch)
    assert pm["goal_rect"] == (3, 3, 3, 3) and any("khác các ô 'G'" in w for w in pm["warnings"])

    blocked_00 = (
        "# size=4 goal=2,2,3,3 end_mode=1\n"
        "+---+---+---+---+\n"
        "|       | G   G |\n"
        "+   +   +   +   +\n"
        "|       | G   G |\n"
        "+---+---+---+---+\n"
        "| S |           |\n"
        "+   +   +   +   +\n"
        "|   |           |\n"
        "+---+---+---+---+\n"
    )
    # Fix missing inner North wall on (0,0) so (0,0) is completely boxed in
    boxed = (
        "# size=4 goal=2,2,3,3 end_mode=1\n"
        "+---+---+---+---+\n"
        "|       | G   G |\n"
        "+   +   +   +   +\n"
        "|       | G   G |\n"
        "+   +   +   +   +\n"
        "|               |\n"
        "+---+   +   +   +\n"
        "| S |           |\n"
        "+---+---+---+---+\n"
    )
    pb = parse_ascii_maze(boxed)
    assert pb["reachable"] is False and not check_ascii_maze_reachable(4, pb["walls"], pb["goal_rect"])
    assert any("Không tìm thấy đường đi" in w for w in pb["warnings"])

    # TASK 01 export warnings for partial (known_cells < N*N) and unsynced maps
    partial = MazeState(n=6)
    partial.source = "MAZE"
    partial.map_crc = compute_map1_crc(6, partial.walls)
    partial.config = {
        "size": 6, "gx1": 2, "gy1": 2, "gx2": 3, "gy2": 3, "end_mode": 1,
        "exp_pps": 5000, "fast_pps": 7000, "known_cells": 12, "solved": 0, "flash": 1, "busy": 0,
    }
    exp_partial = export_ascii_maze(partial)
    assert "complete=0" in exp_partial and "WARNING=MAP1_OMITS_UNKNOWN" in exp_partial
    pp = parse_ascii_maze(exp_partial)
    assert any("MAP1 không lưu trạng thái" in w for w in pp["warnings"])

    unsynced = MazeState(n=4)
    assert "synced=0" in export_ascii_maze(unsynced) and "WARNING=UNSYNCED_MAP" in export_ascii_maze(unsynced)

    # Helper to emit mock STM32 MAPCFG/MAPROW/MAPEND + MAZE,VALUES into (maze, session)
    def feed_mock_line(mz: MazeState, sess: MazeWriteSession, text_line: str):
        ch = mz.apply(text_line)
        return sess.on_line(text_line, mz, ch)

    def emit_map_stream(mz: MazeState, sess: MazeWriteSession, walls: list[list[int]], src: str = "MAZE",
                        goal=(2, 2, 3, 3), end_mode=1, known_cells=None, flash=1, corrupt_crc=False):
        n = len(walls)
        if known_cells is None:
            known_cells = n * n
        val_line = (
            f"MAZE,VALUES,size={n},gx1={goal[0]},gy1={goal[1]},gx2={goal[2]},gy2={goal[3]},"
            f"end_mode={end_mode},exp_pps=5000,fast_pps=7000,known_cells={known_cells},solved=1,flash={flash},busy=0"
        )
        res_list = [feed_mock_line(mz, sess, val_line)]
        crc_val = compute_map1_crc(n, walls)
        if corrupt_crc:
            crc_val ^= 0x1
        res_list.append(feed_mock_line(mz, sess, f"MAPCFG,w={n},h={n},fmt=1,len={8 + n*n},crc={crc_val:08X},src={src}"))
        for y in range(n):
            hx = "".join(f"{walls[y][x] & 15:X}" for x in range(n))
            res_list.append(feed_mock_line(mz, sess, f"MAPROW,y={y},hex={hx}"))
        res_list.append(feed_mock_line(mz, sess, f"MAPEND,crc={crc_val:08X},rows={n}"))
        return [r for r in res_list if r is not None]

    # Mock SPP Scenario A: Two-step Import (z...; -> w...;) with Goal & EndMode change + Read-back Verify
    mz = MazeState(n=4)
    sess = MazeWriteSession()
    emit_map_stream(mz, sess, MazeState._boundary(4), src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=0)
    target_walls = p4["walls"]
    kind, cmd1 = sess.begin_import(mz, 4, target_walls, (2, 2, 3, 3), 0, 5000, 7000, mark_all_known=True)
    assert kind == "CFG" and cmd1.startswith(b"z") and cmd1.endswith(b";")
    assert sess.blocks_start()[0] is True
    assert feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0") is None
    cfg_res = emit_map_stream(mz, sess, MazeState._boundary(4), src="CONFIG", goal=(2, 2, 3, 3), end_mode=0, known_cells=0)
    assert len(cfg_res) == 1 and cfg_res[0]["event"] == "SEND_EDIT"
    _, dec_edit = decode_wall_edits(4, cfg_res[0]["send_frame"])
    assert dec_edit == wall_edits_from_walls(4, target_walls)
    assert sess.state == "WAIT_EDIT_ACK" and sess.blocks_start()[0] is True

    assert feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0") is None
    ack_res = feed_mock_line(mz, sess, "MAZE,EDIT,status=OK")
    assert ack_res["event"] == "ACK" and sess.state == "WAIT_READBACK"
    assert sess.blocks_start()[0] is True  # Start MUST stay blocked until read-back verified!
    rb_res = emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(2, 2, 3, 3), end_mode=0, known_cells=16)
    assert len(rb_res) == 1 and rb_res[0]["event"] == "VERIFIED"
    assert sess.state == "IDLE" and not sess.blocks_start()[0]

    # Mock SPP Scenario B: Post-write read-back mismatch (CRC/wall mismatch & known_cells mismatch)
    wrong_walls = apply_wall_edits_to_grid(4, target_walls, {(0, 0, 0): not bool(target_walls[0][0] & 1)})
    kind2, _ = sess.begin_import(mz, 4, target_walls, (2, 2, 3, 3), 0, 5000, 7000)
    assert kind2 == "EDIT"
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    feed_mock_line(mz, sess, "MAZE,EDIT,status=OK")
    bad_rb = emit_map_stream(mz, sess, wrong_walls, src="MAZE", goal=(2, 2, 3, 3), end_mode=0, known_cells=12)
    assert len(bad_rb) == 1 and bad_rb[0]["event"] == "FAILED"
    assert "CRC=" in bad_rb[0]["message"] and "known_cells=12 != 16" in bad_rb[0]["message"]
    assert sess.verify_failed is True and sess.blocks_start()[0] is True
    sess.clear_failure()

    # Mock SPP Scenario C: Non-atomic failure (z...; OK, then w...; NACK FLASH_SAVE)
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(2, 2, 3, 3), end_mode=0, known_cells=16)
    kind3, _ = sess.begin_import(mz, 4, target_walls, (1, 1, 2, 2), 1, 5000, 7000)
    assert kind3 == "CFG"
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    cfg_res3 = emit_map_stream(mz, sess, target_walls, src="CONFIG", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    assert cfg_res3[0]["event"] == "SEND_EDIT"
    fail_w = feed_mock_line(mz, sess, "MAZE,EDIT,status=FAIL,reason=FLASH_SAVE")
    assert fail_w["event"] == "FAILED" and "bước 1" in fail_w["message"] and sess.blocks_start()[0] is True
    sess.clear_failure()

    # Mock SPP Scenario D: STALE_MAP NACK, Timeout in WAIT_READBACK, and Disconnect in WAIT_EDIT_ACK
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    sess.begin_edit_only(mz, {(0, 0, 1): False})
    stale = feed_mock_line(mz, sess, "MAZE,EDIT,status=FAIL,reason=STALE_MAP")
    assert stale["event"] == "FAILED" and stale["query_map"] is True and mz.map_crc is None
    sess.clear_failure()

    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    sess.begin_edit_only(mz, {(0, 0, 1): False})
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    feed_mock_line(mz, sess, "MAZE,EDIT,status=OK")
    to_res = sess.on_timeout(mz)
    assert to_res["event"] == "FAILED" and to_res["query_map"] is True and sess.blocks_start()[0] is True
    sess.clear_failure()

    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    sess.begin_edit_only(mz, {(0, 0, 1): False})
    disc_res = sess.on_disconnect(mz)
    assert disc_res is not None and disc_res["event"] == "FAILED" and mz.map_crc is None and sess.blocks_start()[0] is True

    # Mock SPP Scenario E: Config Flash failure aborts before sending walls
    sess.clear_failure()
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    k4, _ = sess.begin_import(mz, 4, target_walls, (2, 2, 3, 3), 2, 5000, 7000)
    assert k4 == "CFG"
    cfg_fail = feed_mock_line(mz, sess, "MAZE,FLASH,status=FAIL,code=2")
    assert cfg_fail["event"] == "FAILED" and sess.state == "IDLE" and sess.blocks_start()[0] is True

    # V3 Scenario F: cfg_already_flashed set immediately on MAZE,FLASH=OK in WAIT_CFG_ACK
    sess.clear_failure()
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    k5, _ = sess.begin_import(mz, 4, target_walls, (2, 2, 3, 3), 2, 5000, 7000)
    assert k5 == "CFG"
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    assert sess.cfg_already_flashed is True
    cfg_to = sess.on_timeout(mz)
    assert cfg_to["event"] == "FAILED" and "bước 1" in cfg_to["message"]

    # V3 Scenario G: Strict read-back rejects missing MAZE,VALUES, flash=0, and stale MAPK
    sess.clear_failure()
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    sess.begin_edit_only(mz, {(0, 0, 1): True})
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    feed_mock_line(mz, sess, "MAZE,EDIT,status=OK")
    # Missing MAZE,VALUES before MAP PASS -> MUST fail strict read-back
    crc_w = compute_map1_crc(4, apply_wall_edits_to_grid(4, target_walls, {(0, 0, 1): True}))
    w_new = apply_wall_edits_to_grid(4, target_walls, {(0, 0, 1): True})
    feed_mock_line(mz, sess, f"MAPCFG,w=4,h=4,fmt=1,len=24,crc={crc_w:08X},src=MAZE")
    for y in range(4):
        feed_mock_line(mz, sess, f"MAPROW,y={y},hex=" + "".join(f"{w_new[y][x] & 15:X}" for x in range(4)))
    no_val = feed_mock_line(mz, sess, f"MAPEND,crc={crc_w:08X},rows=4")
    assert no_val["event"] == "FAILED" and "thiếu gói MAZE,VALUES" in no_val["message"]

    # flash=0 rejected immediately in WAIT_READBACK
    sess.clear_failure()
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    sess.begin_edit_only(mz, {(0, 0, 1): True})
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    feed_mock_line(mz, sess, "MAZE,EDIT,status=OK")
    f0 = feed_mock_line(mz, sess, "MAZE,VALUES,size=4,gx1=1,gy1=1,gx2=2,gy2=2,end_mode=1,exp_pps=5000,fast_pps=7000,known_cells=16,solved=1,flash=0,busy=0")
    assert f0["event"] == "FAILED" and "flash=0" in f0["message"]

    # V3 Scenario H: ASCII V3 (??? / ?) randomized walls+known round-trip (2..16) + Atomic Restore (x...; + MAPK)
    def emit_mapk_stream(mz_obj: MazeState, sess_obj: MazeWriteSession, walls_g, known_g,
                         goal=(2, 2, 3, 3), end_mode=1, solved=1, runs=2, src="RESTORE", corrupt_crc=False):
        n_g = len(walls_g)
        kc = sum(1 for yy in range(n_g) for xx in range(n_g) if (known_g[yy][xx] & 15) == 15)
        res = emit_map_stream(mz_obj, sess_obj, walls_g, src=src, goal=goal, end_mode=end_mode, known_cells=kc, flash=1)
        mzp = build_mzp1_bytes(n_g, *goal, end_mode, walls_g, known_g, solved=solved, explore_runs=runs)
        mcrc = zlib.crc32(mzp) & 0xFFFFFFFF
        if corrupt_crc:
            mcrc ^= 0x55
        m1crc = compute_map1_crc(n_g, walls_g)
        r = feed_mock_line(
            mz_obj, sess_obj,
            f"MAPKCFG,w={n_g},fmt=2,gx1={goal[0]},gy1={goal[1]},gx2={goal[2]},gy2={goal[3]},"
            f"end_mode={end_mode},solved={solved},runs={runs},len={len(mzp)},crc={mcrc:08X},map1={m1crc:08X},src={src}",
        )
        if r:
            res.append(r)
        for yy in range(n_g):
            r = feed_mock_line(mz_obj, sess_obj, f"MAPKROW,y={yy},hex=" + "".join(f"{known_g[yy][xx] & 15:X}" for xx in range(n_g)))
            if r:
                res.append(r)
        r = feed_mock_line(mz_obj, sess_obj, f"MAPKEND,crc={mcrc:08X},rows={n_g}")
        if r:
            res.append(r)
        return res

    rng3 = random.Random(20261210)
    for n3 in range(2, 17):
        w3 = MazeState._boundary(n3)
        k3 = MazeState._boundary(n3)
        for yy in range(n3):
            for xx in range(n3):
                if yy < n3 - 1:
                    rv = rng3.random()
                    if rv < 0.35:
                        w3[yy][xx] |= WALL_N; w3[yy + 1][xx] |= WALL_S
                        k3[yy][xx] |= WALL_N; k3[yy + 1][xx] |= WALL_S
                    elif rv < 0.70:
                        k3[yy][xx] |= WALL_N; k3[yy + 1][xx] |= WALL_S
                if xx < n3 - 1:
                    rv = rng3.random()
                    if rv < 0.35:
                        w3[yy][xx] |= WALL_E; w3[yy][xx + 1] |= WALL_W
                        k3[yy][xx] |= WALL_E; k3[yy][xx + 1] |= WALL_W
                    elif rv < 0.70:
                        k3[yy][xx] |= WALL_E; k3[yy][xx + 1] |= WALL_W
        st3 = MazeState(n=n3, walls=w3, known=k3, known_complete=True, goal_rect=MazeState._center_goal(n3))
        st3.source = "RESTORE"
        st3.map_crc = compute_map1_crc(n3, w3)
        st3.config = {
            "size": n3, "gx1": st3.goal_rect[0], "gy1": st3.goal_rect[1],
            "gx2": st3.goal_rect[2], "gy2": st3.goal_rect[3], "end_mode": 1,
            "exp_pps": 5000, "fast_pps": 7000,
            "known_cells": sum(1 for yy in range(n3) for xx in range(n3) if k3[yy][xx] == 15),
            "solved": 0, "flash": 1, "busy": 0,
        }
        v3_txt = export_ascii_maze(st3)
        p3 = parse_ascii_maze(v3_txt)
        assert p3["n"] == n3 and p3["walls"] == w3 and p3["known"] == k3

    # Atomic Restore end-to-end mock SPP (preserving unknown edges!)
    w_part = MazeState._boundary(4)
    k_part = MazeState._boundary(4)
    w_part[0][0] |= WALL_E; w_part[0][1] |= WALL_W
    k_part[0][0] |= WALL_E | WALL_N; k_part[0][1] |= WALL_W; k_part[1][0] |= WALL_S
    sess.clear_failure()
    emit_map_stream(mz, sess, target_walls, src="MAZE", goal=(1, 1, 2, 2), end_mode=1, known_cells=16)
    x_frame = sess.begin_restore(mz, 4, w_part, k_part, (2, 2, 3, 3), 2)
    assert x_frame.startswith(b"x") and x_frame.endswith(b";")
    dec_x = decode_map_restore(x_frame)
    assert dec_x["walls"] == w_part and dec_x["known"] == k_part and dec_x["goal_rect"] == (2, 2, 3, 3)
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    ack_x = feed_mock_line(mz, sess, "MAZE,RESTORE,status=OK")
    assert ack_x["event"] == "ACK" and sess.state == "WAIT_READBACK"
    rb_x = emit_mapk_stream(mz, sess, w_part, k_part, goal=(2, 2, 3, 3), end_mode=2, solved=0, src="RESTORE")
    assert len(rb_x) == 1 and rb_x[0]["event"] == "VERIFIED"
    assert mz.known == k_part and mz.known_complete is True and sess.state == "IDLE"

    # Corrupted MAPK CRC must fail verification and block Start!
    sess.clear_failure()
    sess.begin_restore(mz, 4, w_part, k_part, (2, 2, 3, 3), 2)
    feed_mock_line(mz, sess, "MAZE,FLASH,status=OK,code=0")
    feed_mock_line(mz, sess, "MAZE,RESTORE,status=OK")
    bad_mk = emit_mapk_stream(mz, sess, w_part, k_part, goal=(2, 2, 3, 3), end_mode=2, solved=0, src="RESTORE", corrupt_crc=True)
    assert len(bad_mk) == 1 and bad_mk[0]["event"] == "FAILED" and sess.blocks_start()[0] is True

    # Global Dashboard Guard verification (TASK 02: send_menu, quick_select_mode, send_test_control, SPPReader.tx_guard, Reset Display)
    import classic_spp_dashboard as dash_mod

    class _Var:
        def __init__(self, val):
            self.v = val
        def get(self):
            return self.v
        def set(self, val):
            self.v = val

    sent_cmds = []
    reader = dash_mod.SPPReader(None)
    reader.thread = type("Alive", (), {"is_alive": lambda self: True})()
    reader._enqueue = lambda cmd: (sent_cmds.append(cmd), True)[1]

    fake_app = type("FakeApp", (), {})()
    fake_app.reader = reader
    fake_app.menu_ready = True
    fake_app.maze_running = False
    fake_app.maze_armed = 0
    fake_app.wall_save_timer = None
    fake_app.maze_write = MazeWriteSession()
    fake_app.maze = MazeState(n=4)
    fake_app.maze.map_crc = compute_map1_crc(4, fake_app.maze.walls)
    fake_app.wall_base_crc = fake_app.maze.map_crc
    fake_app.wall_draft = {(0, 0, 0): True}
    fake_app.maze_note = _Var("")
    fake_app.wall_note = _Var("")
    fake_app.status = _Var("")
    fake_app.map_status = _Var("")
    fake_app.maze_recheck = _Var(False)
    fake_app.active_test_name = "Double Wall Forward"
    fake_app._maze_write_busy = lambda: dash_mod.Dashboard._maze_write_busy(fake_app)
    fake_app._maze_wall_save_ready = lambda: dash_mod.Dashboard._maze_wall_save_ready(fake_app)
    fake_app._reader_tx_blocked = lambda cmd: dash_mod.Dashboard._reader_tx_blocked(fake_app, cmd)
    reader.tx_guard = fake_app._reader_tx_blocked

    assert not fake_app._maze_wall_save_ready()
    fake_app.maze_armed = 2
    assert fake_app._maze_wall_save_ready()

    fake_app.wall_draft = {}
    fake_app.maze_write.state = "WAIT_READBACK"
    assert not fake_app._maze_wall_save_ready()
    dash_mod.Dashboard._maze_start(fake_app)
    assert "WAIT_READBACK" in fake_app.maze_note.get()
    dash_mod.Dashboard._maze_select(fake_app, "RUN_SLOW")
    assert "Đang ghi hoặc xác minh Flash" in fake_app.maze_note.get()
    assert dash_mod.Dashboard.send_menu(fake_app, b"G") is False
    assert dash_mod.Dashboard.send_menu(fake_app, b"N") is False
    assert reader.send_menu(b"G") is False
    dash_mod.Dashboard.quick_select_mode(fake_app, "RUN_SLOW")
    assert "không thể chuyển mode" in fake_app.status.get()
    dash_mod.Dashboard.send_test_control(fake_app, b"G")
    assert "chỉ cho phép Stop (P)" in fake_app.status.get()
    # Emergency Stop b"P" MUST always pass!
    assert reader.send_menu(b"P") is True and sent_cmds[-1] == b"P"
    assert dash_mod.Dashboard.send_menu(fake_app, b"P") is True and sent_cmds[-1] == b"P"

    # Reset display MUST NOT clear verify_failed!
    fake_app.maze_write.state = "IDLE"
    fake_app.maze_write.verify_failed = True
    fake_app.maze_write.last_error = "CRC mismatch"
    dash_mod.Dashboard.reset_map(fake_app)
    assert fake_app.maze_write.verify_failed is True and fake_app.maze_write.blocks_start()[0] is True
    assert reader.send_menu(b"G") is False

    print("PASS ASCII V3 export/import/restore (2..16), strict read-back, global SPP guards, and mock fault injection")

if __name__ == "__main__":
    main()
