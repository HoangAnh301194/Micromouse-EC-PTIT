"""Native C regression: Python MZP1 <-> C Maze_DeserializePersist/SerializePersist + Flash power-loss recovery."""
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from classic_spp_protocol import (
    WALL_E, WALL_N, WALL_S, WALL_W, MazeState, build_mzp1_bytes, decode_map_restore, encode_map_restore
)

C_HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "maze_core.h"
#include "flash_record_format.h"
#include "flash_storage.h"

#define SLOT_BYTES FLASH_RECORD_SLOT_BYTES
#define COMMIT_OFF (SLOT_BYTES - 4U)
#define HEADER_BYTES 20U

static uint8_t flash_sim[8][SLOT_BYTES];

static void flash_sim_init(void) {
    memset(flash_sim, 0xFF, sizeof(flash_sim));
}

static void flash_sim_write(uint32_t slot, uint32_t seq, const uint8_t *payload, uint16_t len, int write_commit) {
    uint8_t *base = flash_sim[slot];
    Flash_RecordHeader_t h;
    h.magic = FLASH_REC_MAGIC;
    h.version_type = (FLASH_REC_VERSION << 16U) | 1U;
    h.sequence = seq;
    h.length = len;
    h.crc = Flash_RecordCrc32(&h, payload);
    memcpy(base, &h, sizeof(h));
    memcpy(base + HEADER_BYTES, payload, len);
    if (write_commit) {
        uint32_t commit = FLASH_REC_COMMIT;
        memcpy(base + COMMIT_OFF, &commit, 4U);
    }
}

static int flash_sim_find_latest(uint8_t *out, uint16_t cap, uint16_t *out_len) {
    int best = -1;
    uint32_t best_seq = 0U;
    for (int i = 1; i < 8; i++) {
        const uint8_t *base = flash_sim[i];
        Flash_RecordHeader_t h;
        uint32_t commit = 0U;
        memcpy(&h, base, sizeof(h));
        memcpy(&commit, base + COMMIT_OFF, 4U);
        if (commit != FLASH_REC_COMMIT) continue;
        if (h.magic != FLASH_REC_MAGIC || (h.version_type >> 16U) != FLASH_REC_VERSION) continue;
        if ((h.version_type & 0xFFFFU) != 1U || h.sequence == 0U || h.length == 0U || h.length > FLASH_RECORD_PAYLOAD_MAX) continue;
        if (h.crc != Flash_RecordCrc32(&h, base + HEADER_BYTES)) continue;
        if (best < 0 || (int32_t)(h.sequence - best_seq) > 0) {
            best = i;
            best_seq = h.sequence;
        }
    }
    if (best < 0) return 0;
    const Flash_RecordHeader_t *bh = (const Flash_RecordHeader_t *)flash_sim[best];
    if (bh->length > cap) return 0;
    memcpy(out, flash_sim[best] + HEADER_BYTES, bh->length);
    *out_len = bh->length;
    return 1;
}

static void parse_hex(const char *hex, uint8_t *out, size_t len) {
    for (size_t i = 0; i < len; i++) {
        unsigned v = 0;
        assert(sscanf(hex + 2 * i, "%2x", &v) == 1);
        out[i] = (uint8_t)v;
    }
}

int main(int argc, char **argv) {
    assert(argc == 2);
    FILE *f = fopen(argv[1], "r");
    assert(f != NULL);

    char line[2048];
    int count = 0;
    while (fgets(line, sizeof(line), f)) {
        size_t slen = strlen(line);
        while (slen && (line[slen - 1] == '\n' || line[slen - 1] == '\r')) line[--slen] = 0;
        if (!slen) continue;
        size_t raw_len = slen / 2U;
        assert(raw_len <= MAZE_PERSIST_MAX);
        uint8_t raw[MAZE_PERSIST_MAX], out[MAZE_PERSIST_MAX];
        parse_hex(line, raw, raw_len);

        MazeGrid g;
        assert(Maze_DeserializePersist(&g, raw, raw_len) == 1U);
        /* Recompute solved_flag just like apply_map_restore() in src/maze_run.c */
        g.solved_flag = 0U;
        (void)Maze_IsOptimalConverged(&g);
        size_t out_len = Maze_SerializePersist(&g, out, sizeof(out));
        assert(out_len == raw_len);
        /* Everything except solved_flag (byte 11) must match input byte-for-byte */
        assert(memcmp(raw, out, 11U) == 0);
        assert(memcmp(raw + 12U, out + 12U, raw_len - 12U) == 0);

        /* Verify negative invariants rejected by Maze_DeserializePersist */
        uint8_t bad[MAZE_PERSIST_MAX];
        memcpy(bad, raw, raw_len);
        bad[16] |= 1U;
        bad[16 + (size_t)g.size * g.size] &= (uint8_t)~1U; /* wall=1, known=0 */
        assert(Maze_DeserializePersist(&g, bad, raw_len) == 0U);

        memcpy(bad, raw, raw_len);
        bad[16 + (size_t)g.size * g.size] &= (uint8_t)~4U; /* missing South outer known */
        assert(Maze_DeserializePersist(&g, bad, raw_len) == 0U);
        count++;
    }
    fclose(f);
    assert(count == 15);

    /* Power-loss Flash slot recovery simulation */
    flash_sim_init();
    uint8_t mapA[MAZE_PERSIST_MAX], mapB[MAZE_PERSIST_MAX], mapC[MAZE_PERSIST_MAX], loaded[MAZE_PERSIST_MAX];
    MazeGrid ga, gb, gc;
    assert(Maze_Init(&ga, 4, 2, 2, 3, 3, 1));
    assert(Maze_SetEdge(&ga, 0, 0, 1, 1));
    size_t la = Maze_SerializePersist(&ga, mapA, sizeof(mapA));

    assert(Maze_Init(&gb, 6, 2, 2, 3, 3, 0));
    size_t lb = Maze_SerializePersist(&gb, mapB, sizeof(mapB));

    assert(Maze_Init(&gc, 5, 4, 4, 4, 4, 2));
    size_t lc = Maze_SerializePersist(&gc, mapC, sizeof(mapC));

    uint16_t l_out = 0;
    flash_sim_write(1, 1, mapA, (uint16_t)la, 1);
    assert(flash_sim_find_latest(loaded, sizeof(loaded), &l_out) == 1);
    assert(l_out == la && memcmp(loaded, mapA, la) == 0);

    /* Simulate power-loss mid-write on Slot 2 (no REC_COMMIT): must fall back to mapA */
    flash_sim_write(2, 2, mapB, (uint16_t)lb, 0);
    assert(flash_sim_find_latest(loaded, sizeof(loaded), &l_out) == 1);
    assert(l_out == la && memcmp(loaded, mapA, la) == 0);

    /* Simulate bit-flip corruption in Slot 3 even with REC_COMMIT: must fall back to mapA */
    flash_sim_write(3, 3, mapB, (uint16_t)lb, 1);
    flash_sim[3][HEADER_BYTES + 5] ^= 0xFFU;
    assert(flash_sim_find_latest(loaded, sizeof(loaded), &l_out) == 1);
    assert(l_out == la && memcmp(loaded, mapA, la) == 0);

    /* Commit valid mapC on Slot 4: must recover mapC */
    flash_sim_write(4, 4, mapC, (uint16_t)lc, 1);
    assert(flash_sim_find_latest(loaded, sizeof(loaded), &l_out) == 1);
    assert(l_out == lc && memcmp(loaded, mapC, lc) == 0);

    printf("PASS native C MZP1 round-trip (2..16), invariants, solved_flag recompute, and Flash power-loss recovery\n");
    return 0;
}
"""


def main():
    rng = random.Random(20261210)
    hex_lines = []
    for n in range(2, 17):
        walls = MazeState._boundary(n)
        known = MazeState._boundary(n)
        for y in range(n):
            for x in range(n):
                if y < n - 1:
                    r = rng.random()
                    if r < 0.35:
                        walls[y][x] |= WALL_N
                        walls[y + 1][x] |= WALL_S
                        known[y][x] |= WALL_N
                        known[y + 1][x] |= WALL_S
                    elif r < 0.70:
                        known[y][x] |= WALL_N
                        known[y + 1][x] |= WALL_S
                if x < n - 1:
                    r = rng.random()
                    if r < 0.35:
                        walls[y][x] |= WALL_E
                        walls[y][x + 1] |= WALL_W
                        known[y][x] |= WALL_E
                        known[y][x + 1] |= WALL_W
                    elif r < 0.70:
                        known[y][x] |= WALL_E
                        known[y][x + 1] |= WALL_W
        gx1 = rng.randrange(n)
        gy1 = rng.randrange(n)
        gx2 = rng.randrange(gx1, n)
        gy2 = rng.randrange(gy1, n)
        if gx2 == 0 and gy2 == 0:
            gx2 = 1
        em = rng.choice((0, 1, 2))
        mzp = build_mzp1_bytes(n, gx1, gy1, gx2, gy2, em, walls, known, solved=1, explore_runs=7)
        frame = encode_map_restore(mzp)
        dec = decode_map_restore(frame)
        assert dec["n"] == n and dec["walls"] == walls and dec["known"] == known
        hex_lines.append(mzp.hex())

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        vec = td / "vectors.txt"
        c_src = td / "test_restore.c"
        exe = td / ("test_restore.exe" if os.name == "nt" else "test_restore")
        vec.write_text("\n".join(hex_lines) + "\n", encoding="utf-8")
        c_src.write_text(C_HARNESS, encoding="utf-8")
        subprocess.run([
            os.environ.get("CC", "gcc"), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{ROOT / 'include'}",
            str(c_src), str(ROOT / "src" / "maze_core.c"), str(ROOT / "src" / "flash_record_format.c"),
            "-lm", "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe), str(vec)], check=True)


if __name__ == "__main__":
    main()
