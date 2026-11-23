/*
    Led 4,5,6,7,11
    5 and 6 are pwm capable

    4 and 11 are used as color indicator
    5 or LED_ID_2 is used as a battery level indicator (ON full Vbatt, BLINK ONCE low, BLINK TWICE critical).
    6 or LED_ID_3 is used as state decriptor of the robot (BREATHING is standby).
    7 or LED_ID_4 is used as an obstacle indicator (ON sensor is initialised, BLINK TWICE emergency stop).

    LedAnimK200 and LedAnimStart are not working with the update function but are blocking. Should be fixed!
*/
/******************************************************************************
  Included Files
******************************************************************************/
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "led.h"
#include "position_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define ANIM_BREATH_FRAME 10   /* in [ms] */
#define ANIM_BREATH_FLOOR 10
#define ANIM_BREATH_CEIL  125
#define ANIM_BREATH_INC   1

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

/******************************************************************************
   Module Global Variables
 ******************************************************************************/
Adafruit_NeoPixel pixels(NUMPIXELS, LED_WS2812_PIN, NEO_GRB + NEO_KHZ800);

int ledState = 0;
int previousTime = 0;

int ledAnimPin[LED_NUMBER] = {0, 1, 2};
int ledAnimInc[LED_NUMBER] = {0, 0, 0};
int ledAnimLum[LED_NUMBER] = {0, 0, 0};
int ledAnimBlinkNb[LED_NUMBER] = {1, 1, 1};
int ledAnimBlinkIdx[LED_NUMBER] = {0, 0, 0};

int ledAnimState[LED_NUMBER] = {0, 0, 0};
long ledAnimPreviousTime[LED_NUMBER] = {0, 0, 0};

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void LedInit()
{
  pinMode(LED_WS2812_PIN, OUTPUT);
  pixels.begin();
  pixels.clear();

  ledState = 0;

  // for(int i=0; i<NUMPIXELS; i++) {
  //   pixels.setPixelColor(i, pixels.Color(0, 150, 0));
  //   pixels.show();
  // }
}

void LedSetLedPin( int ledId, int ledPin)
{
  ledAnimPin[ledId] = ledPin;
}

void LedSetAnim(int ledId, int animId)
{
  ledAnimState[ledId] = animId;
}

void LedSetBlinkNb(int ledId, int nb)
{
  ledAnimBlinkNb[ledId] = nb;
}

void LedUpdate(bool timeMeasure_b)
{
  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  if (timeMeasure_b)
    durationMeasureStart_u32 = micros();

  static int lum = 0;
  static int inc = 1;
  int ledId = 0;
  uint32_t currentTime_u32;

  currentTime_u32 = millis();

  for (ledId = 0; ledId < LED_NUMBER; ledId++)
  {
    switch ( ledAnimState[ledId] )
    {
      case ANIM_STATE_OFF:
        {
          ledAnimLum[ledId] = 0;
          break;
        }

      case ANIM_STATE_ON:
        {
          ledAnimLum[ledId] = 255;
          break;
        }

      case ANIM_STATE_BLINK:
        {
          if ((currentTime_u32 - ledAnimPreviousTime[ledId]) < ANIM_BLINK_TIME_TOTAL )
          {
            if ( ledAnimBlinkIdx[ledId] < ledAnimBlinkNb[ledId] )
            {
              if ( (currentTime_u32 - ledAnimPreviousTime[ledId]) < ( (ledAnimBlinkIdx[ledId] + 1) * ANIM_BLINK_TIME_UP + ledAnimBlinkIdx[ledId] * ANIM_BLINK_TIME_DOWN) )
              {
                // Up blink cycle
                ledAnimLum[ledId] = 255;
              }
              else
              {
                if ( ((currentTime_u32 - ledAnimPreviousTime[ledId]) >= ( (ledAnimBlinkIdx[ledId] + 1) * ANIM_BLINK_TIME_UP + ledAnimBlinkIdx[ledId] * ANIM_BLINK_TIME_DOWN) ) && ((currentTime_u32 - ledAnimPreviousTime[ledId]) < ( (ledAnimBlinkIdx[ledId] + 1) * ANIM_BLINK_TIME_UP + (ledAnimBlinkIdx[ledId] + 1) * ANIM_BLINK_TIME_DOWN) ) )
                {
                  // Down blink cycle
                  ledAnimLum[ledId] = 0;
                }
                else
                {
                  // Next Up
                  ledAnimBlinkIdx[ledId] ++;
                }
              }
            }
            else
            {
              ledAnimLum[ledId] = 0;
            }
          }
          else
          {
            // End of blink cycle
            ledAnimLum[ledId] = 0;
            ledAnimPreviousTime[ledId] = currentTime_u32;
            ledAnimBlinkIdx[ledId] = 0;
          }
          break;
        }

      case ANIM_STATE_BREATH:
        {
          if ((currentTime_u32 - ledAnimPreviousTime[ledId]) > ANIM_BREATH_FRAME)
          {
            ledAnimLum[ledId] += ledAnimInc[ledId];

            if (ledAnimLum[ledId] >= ANIM_BREATH_CEIL)
            {
              ledAnimInc[ledId] = -ANIM_BREATH_INC;
            }
            else
            {
              if (ledAnimLum[ledId] <= ANIM_BREATH_FLOOR)
              {
                ledAnimInc[ledId] = ANIM_BREATH_INC;
              }
            }
            ledAnimPreviousTime[ledId] = currentTime_u32;
          }
          break;
        }
    }
    
    //for(int i=0; i<NUMPIXELS; i++) {
    pixels.setPixelColor(0, pixels.Color(ledAnimLum[LED1_ID], ledAnimLum[LED2_ID], ledAnimLum[LED3_ID]));
    //}
    pixels.show();
  }

  if (timeMeasure_b == true)
  {
    durationMeasure_u32 = micros() - durationMeasureStart_u32;
    Serial.print("Led lasted ");
    Serial.print(durationMeasure_u32);
    Serial.print(" us, ");
  }
}

void LedSetError(int errorCode, bool set_b)
{
  uint32_t color_u32;

  if (set_b == true)
    color_u32 = pixels.Color(0, 150, 0);
  else
    color_u32 = pixels.Color(150, 0, 0);

  switch (errorCode)
  {
    case ERROR_IO_EXP:
      pixels.setPixelColor(ERROR_IO_EXP, color_u32);
      break;

    case ERROR_SERVO_BOARD:
      pixels.setPixelColor(ERROR_SERVO_BOARD, color_u32);
      break;

    case ERROR_IHM:
      pixels.setPixelColor(ERROR_IHM, color_u32);
      break;

    case ERROR_SD_CARD:
      pixels.setPixelColor(ERROR_SD_CARD, color_u32);
      break;
 
    case ERROR_DXL:
      pixels.setPixelColor(ERROR_DXL, color_u32);
      break;

    case ERROR_CONTROLLER:
      pixels.setPixelColor(ERROR_CONTROLLER, color_u32);
      break;

    case ERROR_SOUND:
      pixels.setPixelColor(ERROR_SOUND, color_u32);
      break;
    
    case ERROR_POSITION_MGR:
      pixels.setPixelColor(ERROR_POSITION_MGR, color_u32);
      break;

    case ERROR_ACTION_MGR:
      pixels.setPixelColor(ERROR_ACTION_MGR, color_u32);
      break;

    case ERROR_LIDAR:
      pixels.setPixelColor(ERROR_LIDAR, color_u32);
      break;

    case ERROR_WIFI:
      pixels.setPixelColor(ERROR_WIFI, color_u32);
      break;

    default:
      break;
  }
  pixels.show();
}

void LedSetPositionState(int stateCode)
{
  uint32_t color_u32;

  switch (stateCode)
  {
    case POSITION_STATE_NONE:
      color_u32 = pixels.Color(0, 0, 0);
      break;
    
    case POSITION_STATE_MOVING:
      color_u32 = pixels.Color(150, 80, 0);
      break;
    
    case POSITION_STATE_STOPPED:
      color_u32 = pixels.Color(0, 150, 0);
      break;
    
    case POSITION_STATE_BLOCKED:
      color_u32 = pixels.Color(150, 35, 0);

    case POSITION_STATE_TIMEOUT:
      color_u32 = pixels.Color(138,43,226);

    case POSITION_STATE_EMERGENCY_ACTIVATED:
      color_u32 = pixels.Color(150, 0, 0);
      break;

    default:
      color_u32 = pixels.Color(0, 0, 0);
      break;  
  }

  pixels.setPixelColor(ERROR_POSITION_MGR, color_u32);
  pixels.show();
}

void LedSetActionState(ActionMgrStateEn state_en)
{
  uint32_t color_u32;

  switch (state_en)
  {
    case ACTION_MGR_STATE_NONE:
      color_u32 = pixels.Color(0, 0, 0);
      break;
    
    case ACTION_MGR_STATE_NEXT_STEP:
      color_u32 = pixels.Color(150, 80, 0);
      break;
    
    case ACTION_MGR_STATE_WAITING:
      color_u32 = pixels.Color(150, 80, 0);
      break;
    
    case ACTION_MGR_STATE_SUPP_DELAY:
      color_u32 = pixels.Color(138,43,226);
      break;

    case ACTION_MGR_STATE_DONE:
      color_u32 = pixels.Color(0, 150, 0);
      break;

    default:
      color_u32 = pixels.Color(0, 0, 0);
      break;  
  }

  pixels.setPixelColor(ERROR_ACTION_MGR, color_u32);
  pixels.show();
}

void LedAnimAllOff()
{
  pixels.clear();
  LedSetAnim(LED1_ID, ANIM_STATE_OFF);
  LedSetAnim(LED2_ID, ANIM_STATE_OFF);
  LedSetAnim(LED3_ID, ANIM_STATE_OFF);
}
