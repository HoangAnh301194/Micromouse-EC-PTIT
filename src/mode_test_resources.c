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
    /* Mode 1 is a stationary, two-condition IR calibration. It owns only
     * the IR acquisition path; MPU, encoder and motor remain inactive. */
    if (menu->page == MODE_MENU_PAGE_MAIN && menu->selected == 0U && menu->focus == 0U)
        return TEST_RES_IR;
    if (menu->page==MODE_MENU_PAGE_MAIN && menu->selected==1U && menu->focus==menu->selected)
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
    if (menu->page == MODE_MENU_PAGE_TURN) {
        if (menu->active_encoder_option == MODE_MENU_TURN_DIAG)
            return TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
        if (menu->active_encoder_option < MODE_MENU_TURN_BACK)
            return TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
    }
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
