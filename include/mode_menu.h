#ifndef MODE_MENU_H
#define MODE_MENU_H

#include <stdint.h>

/* Pure PA0 menu state machine: no motor, IR, Flash, or Bluetooth side effects.
 * The seven indices and labels match the old main-branch OLED menu. */
#define MODE_MENU_ITEM_COUNT 7U
#define MODE_MENU_LONG_PRESS_MS 400U
#define MODE_MENU_DEBOUNCE_MS 30U
#define MODE_MENU_NO_SELECTION 0xFFU
#define MODE_MENU_TEST_COUNT 6U
#define MODE_MENU_TEST_IR 0U
#define MODE_MENU_TEST_ENCODER 1U
#define MODE_MENU_TEST_MPU 2U
#define MODE_MENU_TEST_ALL 3U
#define MODE_MENU_TEST_TURN 4U
#define MODE_MENU_TEST_BACK 5U
#define MODE_MENU_PAGE_MAIN 0U
#define MODE_MENU_PAGE_TEST 1U
#define MODE_MENU_PAGE_ENCODER 2U
#define MODE_MENU_PAGE_MPU 3U
#define MODE_MENU_PAGE_FORWARD 4U
#define MODE_MENU_PAGE_IR 5U
#define MODE_MENU_PAGE_DW 6U
#define MODE_MENU_PAGE_MULTI 7U
#define MODE_MENU_PAGE_FA 8U
#define MODE_MENU_PAGE_TURN 9U
#define MODE_MENU_PAGE_CAL 10U
enum { MENU_CAL_IR, MENU_CAL_MPU, MENU_CAL_DW, MENU_CAL_FA, MENU_CAL_POST,
       MENU_CAL_LOST, MENU_CAL_ENTER, MENU_CAL_SAVE_LC, MENU_CAL_STATUS,
       MENU_CAL_DIAG_F_M10, MENU_CAL_DIAG_F_M5, MENU_CAL_DIAG_F_0, MENU_CAL_DIAG_F_P5, MENU_CAL_DIAG_F_P10,
       MENU_CAL_DIAG_R_M10, MENU_CAL_DIAG_R_M5, MENU_CAL_DIAG_R_0, MENU_CAL_DIAG_R_P5, MENU_CAL_DIAG_R_P10,
       MENU_CAL_FRONT_DISTANCE, MENU_CAL_BACK, MENU_CAL_COUNT };
const char *ModeMenu_CalName(uint8_t option);
#define MODE_MENU_ENCODER_MULTI_ONLY 10U
#define MODE_MENU_DW_CAL 0U
#define MODE_MENU_DW_FORWARD 1U
#define MODE_MENU_DW_BACK 2U
#define MODE_MENU_FA_CAL_RUN 0U
#define MODE_MENU_FA_SAVED 1U
#define MODE_MENU_FA_BACK 2U
#define MODE_MENU_TURN_COUNT 10U
#define MODE_MENU_TURN_DIAG 8U
#define MODE_MENU_TURN_BACK 9U
const char *ModeMenu_IRName(uint8_t page,uint8_t option);
const char *ModeMenu_TurnName(uint8_t option);
#define MODE_MENU_MPU_COUNT 8U
#define MODE_MENU_MPU_HOLD 6U
#define MODE_MENU_MPU_PID 5U
#define MODE_MENU_MPU_BACK 7U
/* Encoder submenu: PID configuration is motor-locked. */
#define MODE_MENU_ENCODER_COUNT 9U
#define MODE_MENU_ENCODER_LOG_RECEIVE 0U
#define MODE_MENU_ENCODER_1BOX 1U
#define MODE_MENU_ENCODER_MULTI 2U
#define MODE_MENU_ENCODER_PID 7U
#define MODE_MENU_ENCODER_HEADING 8U
#define MODE_MENU_ENCODER_BACK 8U

typedef enum {
    MODE_MENU_EVENT_NONE = 0,
    MODE_MENU_EVENT_FOCUS = 1,
    MODE_MENU_EVENT_SELECT = 2,
    MODE_MENU_EVENT_TEST_ENTER = 3,
    MODE_MENU_EVENT_TEST_FOCUS = 4,
    MODE_MENU_EVENT_TEST_SELECT = 5,
    MODE_MENU_EVENT_TEST_EXIT = 6,
    MODE_MENU_EVENT_ENCODER_ENTER = 7,
    MODE_MENU_EVENT_ENCODER_FOCUS = 8,
    MODE_MENU_EVENT_ENCODER_SELECT = 9,
    MODE_MENU_EVENT_ENCODER_EXIT = 10,
    MODE_MENU_EVENT_MPU_ENTER, MODE_MENU_EVENT_MPU_FOCUS,
    MODE_MENU_EVENT_MPU_SELECT, MODE_MENU_EVENT_MPU_EXIT, MODE_MENU_EVENT_IR_CHANGE,
    MODE_MENU_EVENT_TURN_CHANGE, MODE_MENU_EVENT_CAL_CHANGE, MODE_MENU_EVENT_CAL_START
} ModeMenuEvent;

typedef struct {
    uint8_t focus;
    uint8_t selected;
    uint8_t page;
    uint8_t test_focus;
    uint8_t active_test;
    uint8_t encoder_focus;
    uint8_t active_encoder_option;
    uint8_t stream_running; /* test-only telemetry, never motor motion */
    uint8_t raw_pressed;
    uint8_t stable_pressed;
    uint8_t armed;
    uint8_t long_sent;
    uint32_t raw_changed_ms;
    uint32_t pressed_at_ms;
} ModeMenu;

void ModeMenu_Init(ModeMenu *menu, uint8_t button_pressed, uint32_t now_ms);
ModeMenuEvent ModeMenu_Poll(ModeMenu *menu, uint8_t button_pressed, uint32_t now_ms);
/* Shared pure menu events: physical KEY and safe one-byte SPP commands. */
ModeMenuEvent ModeMenu_Next(ModeMenu *menu);
ModeMenuEvent ModeMenu_Select(ModeMenu *menu);
/* Return 1 only on a real state change with a selected System Test. */
uint8_t ModeMenu_PauseTest(ModeMenu *menu);
uint8_t ModeMenu_ResumeTest(ModeMenu *menu);
/* Only the selected IR/Encoder/MPU test may accept its reset command. */
uint8_t ModeMenu_CanResetSensor(const ModeMenu *menu, uint8_t test_index);
const char *ModeMenu_TestName(uint8_t index);
const char *ModeMenu_EncoderName(uint8_t index);
const char *ModeMenu_ForwardName(uint8_t index);
const char *ModeMenu_MpuName(uint8_t index);
int16_t ModeMenu_PivotTarget(const ModeMenu *menu);
const char *ModeMenu_Label(uint8_t index);
const char *ModeMenu_Code(uint8_t index);
const char *ModeMenu_Name(uint8_t index);

#endif
