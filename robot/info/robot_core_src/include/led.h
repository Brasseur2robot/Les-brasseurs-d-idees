#ifndef led_h_
#define led_h_

#include <FastLED.h>

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define LED_NUMBER          19
#define LED_MAX_BRIGHTNESS  125

#define LED_COLOR         0
#define LED_IO_EXP        1
#define LED_SERVO_BOARD   2
#define LED_DXL           3
#define LED_SD_CARD       4
//#define ERROR_COLOR_SENSOR  4
#define LED_IHM           5
#define LED_CONTROLLER    6
#define LED_SOUND         7
#define LED_POSITION_MGR  8
#define LED_ACTION_MGR    9
#define LED_LIDAR         10
#define LED_WIFI          11
#define LED_ALL           255

typedef enum
{
  LED_ANIM_STATE_OFF = 0u,          /* Led off */
  LED_ANIM_STATE_ON = 1u,           /* Led on */
  LED_ANIM_STATE_BLINK = 2u,        /* Simple blink */
  LED_ANIM_STATE_BLINK_TWICE = 3u,  /* Double blink */
  LED_ANIM_STATE_BREATH = 4u,       /* Breathing animation */
  LED_ANIM_STATE_SHOOT = 5u,        /* Shoot animation */
} LedAnimStateEn;  

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void LedInit();
void LedSetAnim(uint8_t ledId_u8, LedAnimStateEn animState_en);
void LedSetColor(uint8_t ledId_u8, CRGB color);
void LedUpdate(bool timeeasure_b);
void LedSetError(int ledId_u8, bool set_b);
void LedSetPositionState(int stateCode);
void LedSetActionState(ActionMgrStateEn state_en);

void LedSetAllOff();
void LedSetAllOn();
void LedSetColorAll(CRGB color);
void LedSetAnimAll(LedAnimStateEn ledAnimState_en);

#endif
