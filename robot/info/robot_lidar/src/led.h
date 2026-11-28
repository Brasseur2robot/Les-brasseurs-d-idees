#ifndef led_h_
#define led_h_

#include <FastLED.h>

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define LED_WS2812_PIN      0

#define LED_NUMBER          15
#define LED_MAX_BRIGHTNESS  125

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

void LedSetAllOff();
void LedSetAllOn();
void LedSetColorAll(CRGB color);
void LedSetAnimAll(LedAnimStateEn ledAnimState_en);

#endif
