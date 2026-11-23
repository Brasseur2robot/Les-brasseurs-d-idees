#ifndef led_h_
#define led_h_

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define LED_NUMBER          3
#define NUMPIXELS           19

#define LED1_ID             0
#define LED2_ID             1
#define LED3_ID             2

#define ANIM_STATE_OFF      0
#define ANIM_STATE_ON       1
#define ANIM_STATE_BLINK    2
#define ANIM_STATE_BREATH   3

#define ERROR_IO_EXP        1
#define ERROR_SERVO_BOARD   2
#define ERROR_DXL           3
#define ERROR_SD_CARD       4
//#define ERROR_COLOR_SENSOR  4
#define ERROR_IHM           5
#define ERROR_CONTROLLER    6
#define ERROR_SOUND         7
#define ERROR_POSITION_MGR  8
#define ERROR_ACTION_MGR    9
#define ERROR_LIDAR         10
#define ERROR_WIFI          11

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void LedInit();
void LedSetLedPin(int ledId, int ledPin);
void LedSetAnim(int ledId, int animId);
void LedSetBlinkNb(int ledId, int nb);
void LedUpdate(bool timeeasure_b);
void LedSetError(int errorCode, bool set_b);
void LedSetPositionState(int stateCode);
void LedSetActionState(ActionMgrStateEn state_en);

void LedAnimAllOff();

#endif
