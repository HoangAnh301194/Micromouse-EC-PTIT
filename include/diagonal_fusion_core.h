#ifndef DIAGONAL_FUSION_CORE_H
#define DIAGONAL_FUSION_CORE_H
#include <stdint.h>
#define DIAG_PERIOD_MM 254.558441227f
#define DIAG_PHASES 128
#define DIAG_HYPOTHESES 64
#define DIAG_HISTORY 48
typedef struct {
    uint16_t median[5][DIAG_PHASES][4];
    uint16_t spread[5][DIAG_PHASES][4];
} DiagLut;
extern const DiagLut DiagLut_Fomex;
typedef struct {
    float phase_mm, ir_mm, estimate_mm, variance_mm2, gain;
    float phase_margin, offset_margin, residual, age_mm;
    uint8_t phase_ready, ir_valid, initialized;
} DiagFusionOutput;
typedef struct {
    float history[DIAG_HISTORY][DIAG_HYPOTHESES];
    float total[DIAG_HYPOTHESES], distances[DIAG_HISTORY];
    float s0, last_s, last_yaw, last_update_s;
    float motion_total;
    /* Cooperative measurement job. Work() performs one bounded slice. */
    float job_s, job_motion, job_y[4];
    float job_med[5][4], job_spread[5][4], job_cost[41], job_residual[41];
    float job_phase, job_margin;
    uint8_t job_stage, job_i, job_ready;
    uint8_t head, count, started;
    DiagFusionOutput out;
} DiagFusion;
void DiagFusion_Reset(DiagFusion *s,float initial_mm);
void DiagFusion_Predict(DiagFusion *s,float distance_mm,float yaw_error_deg,float dt_s);
uint8_t DiagFusion_Begin(DiagFusion *s,float distance_mm,const uint16_t adc[4]);
uint8_t DiagFusion_Work(DiagFusion *s,const DiagLut *lut);
/* Synchronous convenience wrapper for host replay, not motion foreground. */
void DiagFusion_Measure(DiagFusion *s,const DiagLut *lut,float distance_mm,const uint16_t adc[4]);
#endif
