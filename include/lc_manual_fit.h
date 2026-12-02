#ifndef LC_MANUAL_FIT_H
#define LC_MANUAL_FIT_H
#include "longitudinal_cal_core.h"
#define LC_MANUAL_BINS 91U /* 0..180 mm, 2 mm spacing */
#define LC_MANUAL_REPEATS 3U
enum { LC_MANUAL_POST, LC_MANUAL_LOST, LC_MANUAL_ENTER, LC_MANUAL_CASES };
typedef struct {
    uint16_t adc[LC_MANUAL_CASES][LC_MANUAL_REPEATS][2][LC_MANUAL_BINS];
    uint8_t count[LC_MANUAL_CASES];
} LC_ManualData;
/* All nine traces must have correct labels and complete spatial coverage.
 * Returns a candidate only when both sides have separable classes and
 * reproducible edge positions. No writes on failure. */
uint8_t LC_ManualFit(const LC_ManualData *data, LC_Config *out);
#endif
