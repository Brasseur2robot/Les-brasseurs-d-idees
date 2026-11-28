/******************************************************************************
  Included Files
******************************************************************************/
#include <Arduino.h>
#include <FastLED.h>
#include "led.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define LED_UPDATE_PERIOD_S   0.01

#define ANIM_BREATH_FRAME     12
#define ANIM_BREATH_FLOOR     10
#define ANIM_BREATH_CEIL      125

#define ANIM_BLINK_TIME_UP    50
#define ANIM_BLINK_TIME_DOWN  150
#define ANIM_BLINK_TIME_TOTAL 2000

/******************************************************************************
  Types declarations
******************************************************************************/

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
CRGB led[LED_NUMBER];
CRGB ledColor_t_g[LED_NUMBER];
uint8_t ledBrightness[LED_NUMBER];
LedAnimStateEn ledAnimState_ten_g[LED_NUMBER];

/******************************************************************************
   Module Global Variables
 ******************************************************************************/

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void LedInit() {
  pinMode(LED_WS2812_PIN, OUTPUT);
  FastLED.addLeds<NEOPIXEL, LED_WS2812_PIN>(led, LED_NUMBER);
  FastLED.setMaxRefreshRate(800);

  /* Set every Led off */
  LedSetAllOff();
  LedSetAllOn();
}

void LedSetAnim(uint8_t ledId_u8, LedAnimStateEn animState_en)
{
  ledAnimState_ten_g[ledId_u8] = animState_en;
}

void LedSetColor(uint8_t ledId_u8, CRGB color)
{
  ledColor_t_g[ledId_u8] = color;
}

void LedUpdate(bool timeMeasure_b) {
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  static uint8_t ledBlinkIdx_tu8[LED_NUMBER];

  /* Manages the update loop every update period */
  if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (LED_UPDATE_PERIOD_S * 1000.0) )
  {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual code */
/* Actual code */
    uint8_t ledId_u8 = 0;
    uint16_t currentBlinkTime = 0;

    for (ledId_u8 = 0; ledId_u8 < LED_NUMBER; ledId_u8++)
    { 
      /* Retrieve color */
      led[ledId_u8] = ledColor_t_g[ledId_u8];

      /* Compute brightness according to animation state */
      switch ( ledAnimState_ten_g[ledId_u8] )
      {
        case LED_ANIM_STATE_OFF:
          ledBrightness[ledId_u8] = 0;
          break;

        case LED_ANIM_STATE_ON:
          ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
          break;

        case LED_ANIM_STATE_BLINK:
          currentBlinkTime =  ledBlinkIdx_tu8[ledId_u8] * (uint16_t)(LED_UPDATE_PERIOD_S * 1000.0);

          if (currentBlinkTime < ANIM_BLINK_TIME_UP)
          {
            ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
          }
          else
          {
            ledBrightness[ledId_u8] = 0;
          }     

          if (currentBlinkTime < ANIM_BLINK_TIME_TOTAL)
            ledBlinkIdx_tu8[ledId_u8]++;
          else
            ledBlinkIdx_tu8[ledId_u8] = 0;
          break;
        
        case LED_ANIM_STATE_BLINK_TWICE:
          currentBlinkTime =  ledBlinkIdx_tu8[ledId_u8] * (uint16_t)(LED_UPDATE_PERIOD_S * 1000.0);

          if (currentBlinkTime < ANIM_BLINK_TIME_UP)
          {
            ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
          }
          else if (currentBlinkTime < (ANIM_BLINK_TIME_UP + ANIM_BLINK_TIME_DOWN) )
          {
            ledBrightness[ledId_u8] = 0;      
          } else if (currentBlinkTime < (ANIM_BLINK_TIME_UP + ANIM_BLINK_TIME_DOWN + ANIM_BLINK_TIME_UP))
          {
            ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
          } else
          {
            ledBrightness[ledId_u8] = 0; 
          }

          if (currentBlinkTime < ANIM_BLINK_TIME_TOTAL)
            ledBlinkIdx_tu8[ledId_u8]++;
          else
            ledBlinkIdx_tu8[ledId_u8] = 0;
          break;

        case LED_ANIM_STATE_BREATH:
          ledBrightness[ledId_u8] = beatsin8(ANIM_BREATH_FRAME, ANIM_BREATH_FLOOR, LED_MAX_BRIGHTNESS);
          break;
                
        case LED_ANIM_STATE_SHOOT:
          currentBlinkTime =  ledBlinkIdx_tu8[ledId_u8] * (uint16_t)(LED_UPDATE_PERIOD_S * 1000.0);

          if (currentBlinkTime < 2 * ANIM_BLINK_TIME_UP)
          {
            led[ledId_u8] = CRGB::Red;
          }
          if (currentBlinkTime < 1000)
            ledBlinkIdx_tu8[ledId_u8]++;
          else
            ledBlinkIdx_tu8[ledId_u8] = 0;
          break;
        
        default:
          break;
      }

      /* Apply brightness*/
      led[ledId_u8].fadeToBlackBy(255 - ledBrightness[ledId_u8]);
    }

    FastLED.show();

    /* Measure execution time if needed */
    if (timeMeasure_b)
    {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Led loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
      Serial.println();
    }
  }
}

void LedSetAllOff()
{
  for (uint8_t ledId_u8 = 0; ledId_u8 < LED_NUMBER; ledId_u8++)
  {
    ledColor_t_g[ledId_u8] = CRGB::Black;
    ledBrightness[ledId_u8] = 0;
    ledAnimState_ten_g[ledId_u8] = LED_ANIM_STATE_OFF;
  }
}

void LedSetAllOn()
{
  for (uint8_t ledId_u8 = 0; ledId_u8 < LED_NUMBER; ledId_u8++)
  {
    ledColor_t_g[ledId_u8] = CRGB::Black;
    ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
    ledAnimState_ten_g[ledId_u8] = LED_ANIM_STATE_ON;
  }
}

void LedSetColorAll(CRGB color)
{
  for (uint8_t ledId_u8 = 0; ledId_u8 < LED_NUMBER; ledId_u8++)
  {
    ledColor_t_g[ledId_u8] = color;
    ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
    ledAnimState_ten_g[ledId_u8] = LED_ANIM_STATE_ON;
  }
}

void LedSetAnimAll(LedAnimStateEn ledAnimState_en)
{
  for (uint8_t ledId_u8 = 0; ledId_u8 < LED_NUMBER; ledId_u8++)
  {
    ledBrightness[ledId_u8] = LED_MAX_BRIGHTNESS;
    ledAnimState_ten_g[ledId_u8] = ledAnimState_en;
  }
}