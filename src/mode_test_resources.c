#include "mode_test_resources.h"

uint8_t ModeTest_OneBoxArmed(const ModeMenu *menu)
{
    return (menu != 0 &&
            ((menu->page == MODE_MENU_PAGE_FORWARD &&
            (menu->active_encoder_option == MODE_MENU_ENCODER_1BOX || menu->active_encoder_option == MODE_MENU_ENCODER_HEADING)) ||
            (menu->page==MODE_MENU_PAGE_MULTI && (menu->active_encoder_option==MODE_MENU_ENCODER_MULTI || menu->active_encoder_option==MODE_MENU_ENCODER_MULTI_ONLY)))) ? 1U : 0U;
}

uint8_t ModeTest_Resources(const ModeMenu *menu)
{
    if (!menu) return 0U;
    /* All calibration options are motor-locked, including manual sweeps. */
    if (menu->page == MODE_MENU_PAGE_CAL) {
        switch(menu->active_encoder_option){
        case MENU_CAL_IR: case MENU_CAL_DW: case MENU_CAL_FA:return TEST_RES_IR;
        case MENU_CAL_MPU:return TEST_RES_MPU;
        case MENU_CAL_FRONT_DISTANCE:return TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR;
        case MENU_CAL_POST:case MENU_CAL_LOST:case MENU_CAL_ENTER:
        case MENU_CAL_DIAG_F_M10: case MENU_CAL_DIAG_F_M5: case MENU_CAL_DIAG_F_0: case MENU_CAL_DIAG_F_P5: case MENU_CAL_DIAG_F_P10:
        case MENU_CAL_DIAG_R_M10: case MENU_CAL_DIAG_R_M5: case MENU_CAL_DIAG_R_0: case MENU_CAL_DIAG_R_P5: case MENU_CAL_DIAG_R_P10:
            return TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER;
        default:return 0U;
        }
    }
    if (menu->page==MODE_MENU_PAGE_MAIN &&
        (menu->selected>=1U && menu->selected<=4U) &&
        menu->focus==menu->selected)
        return TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR;
    if (menu->page==MODE_MENU_PAGE_IR) return menu->active_test==MODE_MENU_TEST_IR?TEST_RES_IR:0U;
    if (menu->page==MODE_MENU_PAGE_DW) {
        if(menu->active_encoder_option==0U)return TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR;
    }
    if (menu->page==MODE_MENU_PAGE_FA) {
        if(menu->active_encoder_option==MODE_MENU_FA_CAL_RUN ||
           menu->active_encoder_option==MODE_MENU_FA_SAVED)
            return TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR;
    }
    if (menu->page == MODE_MENU_PAGE_TURN &&
        menu->active_encoder_option < MODE_MENU_TURN_BACK)
        return TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
    if (menu->page == MODE_MENU_PAGE_TEST) {
        switch (menu->active_test) {
        case MODE_MENU_TEST_IR:  return TEST_RES_IR;
        case MODE_MENU_TEST_MPU: return TEST_RES_MPU;
        case MODE_MENU_TEST_ALL:
            return TEST_RES_IR | TEST_RES_MPU |
                   TEST_RES_ENCODER | TEST_RES_MOTOR;
        default: return 0U;
        }
    }
    if (menu->page == MODE_MENU_PAGE_MPU) {
        if (ModeMenu_PivotTarget(menu)) return TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
        if (menu->active_encoder_option==MODE_MENU_MPU_HOLD)
            return TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR;
        if (menu->active_encoder_option==MODE_MENU_MPU_PID) return 0U;
        if (menu->active_test == MODE_MENU_TEST_MPU) return TEST_RES_MPU;
    }
    if (ModeTest_OneBoxArmed(menu))
        return TEST_RES_ENCODER|TEST_RES_MOTOR|((menu->active_encoder_option==MODE_MENU_ENCODER_HEADING || menu->active_encoder_option==MODE_MENU_ENCODER_MULTI)?TEST_RES_MPU:0U);
    if (menu->page == MODE_MENU_PAGE_ENCODER) {
        if (menu->active_encoder_option == MODE_MENU_ENCODER_LOG_RECEIVE)
            return TEST_RES_ENCODER;

    }
    return 0U;
}
