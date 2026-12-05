#ifndef ARC_DIAG_WIRE_H
#define ARC_DIAG_WIRE_H
#include "arc_diag_trace.h"

/* Version 1, little-endian, CRC16-CCITT-FALSE over header and payload.
 * B5 A7 | version | kind | payload_len:u16 | run:u32 | seq:u32 | payload | CRC:u16.
 * Each packet is atomic in the SPP TX queue. No dynamic memory. */
#define AD_WIRE_MAX 96U
enum { AD_WIRE_BEGIN=1, AD_WIRE_WINDOW=2, AD_WIRE_SAMPLE=3, AD_WIRE_DEBUG=4, AD_WIRE_END=5 };
typedef struct {
    uint32_t run, seq;
    uint16_t index;
    uint8_t stage, slot;
} AD_Export;
void AD_ExportStart(AD_Export *e,uint32_t run);
/* Generate the next frame without advancing e. Return 0 when done.
 * Commit by copying *next into *e ONLY after the entire frame was enqueued. */
uint16_t AD_ExportFrame(const AD_Trace *t,const AD_Export *e,AD_Export *next,uint8_t out[AD_WIRE_MAX]);
uint16_t AD_Crc16(const uint8_t *data,uint16_t n);
#endif
