#ifndef DIAGONAL_BENCH_H
#define DIAGONAL_BENCH_H
#include <stdint.h>
/* Experimental Fomex thresholds. Side onset uses centered LUT envelope
 * max(median+2*spread) rounded up: L45 737, R45 619. Front threshold is
 * provisional, NOT a distance calibration. Yaw positive = turn left. */
#define DB_FRONT_L_ON 150U
#define DB_FRONT_R_ON 150U
#define DB_SIDE_L_ON 740U
#define DB_SIDE_R_ON 620U
#define DB_POST_L_ON 350U
#define DB_POST_R_ON 450U
#define DB_POST_L_OFF 150U
#define DB_POST_R_OFF 180U
#define DB_MAX_PPS 4000U
typedef struct {
    uint8_t active[4],on_count[4],off_count[4];
    uint8_t post_active[2],post_high[2],post_low[2];
    uint16_t peak[2];
    float first_low_s[2],post_start[2],post_peak_s[2];
    float bias,front_bias,side_bias;
    uint32_t scan;
} DB_State;
typedef struct {
    uint8_t event_mask,front_mask,side_mask;
    uint16_t peak[2];
    float edge_s[2],peak_s[2],width[2];
    float bias,front_bias,side_bias;
} DB_Output;
void DB_Reset(DB_State *s);
/* ADC: L90,R90,L45,R45,L0,R0. Fresh scan advances hysteresis only once.
 * remaining/yaw safety and the motor controller remain caller-owned. */
DB_Output DB_Step(DB_State *s,unsigned method,uint32_t scan,const uint16_t adc[6],
                  float distance,float remaining,float yaw_error);
#endif
