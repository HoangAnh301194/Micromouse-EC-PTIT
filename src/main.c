/* Central entrypoint only. Real application loops and diagnostic modes
 * reside in their own source files. Keep every exclusive main isolated. */
#if defined(MAZE_SENSOR_CAPTURE_MODE)
int MazeSensorCapture_Main(void);
int main(void) { return MazeSensorCapture_Main(); }
#elif defined(IR_BURST_DIAG)
int IR_BurstDiag_Main(void);
int main(void) { return IR_BurstDiag_Main(); }
#elif defined(WALL_PID_TEST_MODE)
#include "wall_pid_test.h"
int main(void) { return WallPidTest_Main(); }
#elif defined(OLED_MPU_DIAG)
int OLED_MPU_DiagMain(void);
int main(void) { return OLED_MPU_DiagMain(); }
#elif defined(IR_OLED_TEST)
int IR_OLED_TestMain(void);
int main(void) { return IR_OLED_TestMain(); }
#elif defined(IR_FILTER_DIAG)
int IR_FilterDiag_Main(void);
int main(void) { return IR_FilterDiag_Main(); }
#elif defined(CLASSIC_SPP_RATE_DIAG)
int ClassicSppRateDiag_Main(void);
int main(void) { return ClassicSppRateDiag_Main(); }
#elif defined(FLASH_MAP_DIAG)
#include "flash_map_diag.h"
int main(void) { return FlashMapDiag_Main(); }
#else
int Main_Runtime(void);
#if defined(DIAG_FUSION_SHADOW) || defined(DIAG_BENCH_METHOD) || defined(DIAG_TEST_RECOVERY)
#include "stm32f4xx.h"
#if !defined(__ARM_FP) || !(__ARM_FP & 4)
#error "Diagonal experiment requires Cortex-M4F single precision hardware FP"
#endif
/* CMSIS SystemInit normally enables CP10/11. Explicitly ensure access
 * before application code, including any floating-point ISR, can run.
 * Preserve the reset/default automatic FP context management. */
int main(void) {
    SCB->CPACR |= (15UL << 20);
    __DSB();
    __ISB();
    FPU->FPCCR |= FPU_FPCCR_ASPEN_Msk | FPU_FPCCR_LSPEN_Msk;
    __DSB();
    __ISB();
    return Main_Runtime();
}
#else
int main(void) { return Main_Runtime(); }
#endif
#endif
