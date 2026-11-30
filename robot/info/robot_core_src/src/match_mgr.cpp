/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include <FastLED.h>
#include "config.h"
#include "action_mgr.h"
#include "com_wifi.h"
#include "led.h"
#include "match_mgr.h"
#include "obstacle_sensor.h"
#include "position_mgr.h"
#include "robot_mgr.h"
#include "trajectory_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define MATCH_MGR_DEBUG             false
#define MATCH_MGR_UPDATE_PERIOD_S   0.1   /* Refresh rate of the display 1/0.1 = 10fps */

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
uint32_t matchMgrStartTimeMs_u32_g;
uint32_t matchMgrElapsedTimeMs_u32_g;

MatchMgrStateEn matchMgrState_en_g;
MatchMgrColorEn matchMgrColor_en_g;

uint32_t matchMgrWaitingTimerDuration_u32_g;
uint32_t matchMgrWaitingTimerStartTime_u32_g;
MatchMgrStateEn matchMgrWaitingTimerReturnState_en_g;

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void MatchMgrInit()
{
  matchMgrStartTimeMs_u32_g = 0;
  matchMgrElapsedTimeMs_u32_g = 0;

  matchMgrState_en_g = MATCH_STATE_COLOR_SELECTION;
  matchMgrColor_en_g = MATCH_COLOR_NONE;

  /* Set up the interrupt on the reed switch to start the preparation (falling) and the match (rising) */
  attachInterrupt(digitalPinToInterrupt(SWITCH_REED_START_PIN), MatchMgrSwitchState, CHANGE);
  /* Set up the interrupt on the color switch to change the color */
  //attachInterrupt(digitalPinToInterrupt(SWITCH_COLOR_PIN), MatchMgrChangeColor, FALLING);
}

void MatchMgrUpdate(bool timeMeasure_b)
{
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */
  static uint8_t trajectoryIndex_u8 = 0;

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  /* Manages the update loop every update period */
  if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (MATCH_MGR_UPDATE_PERIOD_S * 1000.0) )
  {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    switch (matchMgrState_en_g)
    {
      case MATCH_STATE_NONE:
        //Serial.println("no match state");
        break;

      case MATCH_STATE_COLOR_SELECTION:
        /* Waiting for color selection */
        matchMgrStartTimeMs_u32_g = millis();
        //        if (MATCH_MGR_DEBUG)
        //          Serial.println("Waiting for color selection");
        break;

      case MATCH_STATE_BORDER_ADJUST:
        matchMgrStartTimeMs_u32_g = millis();
        /* Adjusting to border */
        //        if (MATCH_MGR_DEBUG)
        //          Serial.println("Border calibration");
        break;

      case MATCH_STATE_READY:
        /* Ready, waiting to start */
        matchMgrStartTimeMs_u32_g = millis();
        //        if (MATCH_MGR_DEBUG)
        //          Serial.println("Ready to start");
        //LedSetAnim(LED3_ID, ANIM_STATE_BREATH);
        break;

      case MATCH_STATE_ON_WAITING:
        /* In a wait timer */
        if (MATCH_MGR_DEBUG)
          Serial.println("MatchMgr|Waiting");
        MatchMgrUpdateEndTimer();
        MatchMgrUpdateWaitingTimer();
        break;

      case MATCH_STATE_ON_MOVING:
        /* Moving */
        if (MATCH_MGR_DEBUG)
          Serial.println("MatchMgr|Moving");
        MatchMgrUpdateEndTimer();
        break;

      case MATCH_STATE_END:
        /* End of match */
        if (MATCH_MGR_DEBUG)
          Serial.println("MatchMgr|End");
        PositionMgrSetDistanceControl(false);     /* Sets the robot free of control loop */
        PositionMgrSetOrientationControl(false);
        ActionMgrSetNextAction(ACTION_MGR_ID_SHUTDOWN, WAIT_ACTION_END);
        ObstacleSensorLidarSendMessage(LIDAR_ID_SHUTDOWN);
        break;

      default:
        break;
    }

    /* Measure execution time if needed */
    if (timeMeasure_b)
    {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("MatchMgr loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
    }
  }
}

void MatchMgrSwitchState()
{
  if (digitalRead(SWITCH_REED_START_PIN) == true)
  {
    /* Reed switch is not there */
    /* if preparation is done, this is the signal to start, if not, nothing to do */
    if (matchMgrState_en_g == MATCH_STATE_READY)
    {
      MatchMgrStartMatch();
    }
  }
  else
  {
    /* Reed switch is there */
    /* if color selection is done, launches the preparation, if not not, nothing to do */
    if ((matchMgrColor_en_g != MATCH_COLOR_NONE) && (matchMgrState_en_g == MATCH_STATE_COLOR_SELECTION) )
    {
      /* Set in transport mode */
      //ActionMgrSetNextAction(ACTION_MGR_ID_TRANSPORT, WAIT_ACTION_END);
      matchMgrState_en_g = MATCH_STATE_BORDER_ADJUST;
      
      /* Load corresponding moveOrder */
      if (MatchMgrGetColor() == MATCH_COLOR_BLUE)
      {
        RobotMgrSetMoveOrderArray(calibBlueMoveOrderArray, CALIB_BLUE_MOVE_ORDER_NB);
      }
      else
      {
        RobotMgrSetMoveOrderArray(calibYellowMoveOrderArray, CALIB_YELLOW_MOVE_ORDER_NB);
      }
      
      /* wait a bit */
      MatchMgrSetWaitingTimer(2000);
    }
  }
}

void MatchMgrSetState(MatchMgrStateEn matchMgrState_en)
{
  matchMgrState_en_g = matchMgrState_en;
}

void MatchMgrStartMatch()
{
  /* Log the start time */
  matchMgrStartTimeMs_u32_g = millis();
  RobotMgrStartMatch(matchMgrStartTimeMs_u32_g);
  /* Set the state to moving */
  matchMgrState_en_g = MATCH_STATE_ON_MOVING;
  /* Set the start delay (use for a delayed Pami start) */
  MatchMgrSetWaitingTimer(MATCH_START_DELAY_MS);
  /* Send the start signal to the PAMIs TODO : define at which condition this should happen */
  ComWifiSendStart();

  if (MATCH_MGR_DEBUG)
  {
    Serial.println("MatchMgr|Match started!");
  }
}

double MatchMgrGetElapsedTimeS()
{
  matchMgrElapsedTimeMs_u32_g = millis() - matchMgrStartTimeMs_u32_g;
  return ((double)matchMgrElapsedTimeMs_u32_g / 1000.0);
}

MatchMgrStateEn MatchMgrGetState()
{
  return matchMgrState_en_g;
}

void MatchMgrUpdateEndTimer()
{
  /* Compute elapsed time */
  matchMgrElapsedTimeMs_u32_g = millis() - matchMgrStartTimeMs_u32_g;

  /* Test if it is time to end */
  if (matchMgrElapsedTimeMs_u32_g >= MATCH_DURATION_MS)
  {
    /* Proceed to end */
    matchMgrState_en_g = MATCH_STATE_END;
    /* TODO signal this by leds! */

    if (MATCH_MGR_DEBUG)
    {
      Serial.println("MatchMgr|Match end!");
    }
  }
}

void MatchMgrSetWaitingTimer(uint32_t waitingPeriodMs_u32)
{
  /* Record the state in which we were */
  matchMgrWaitingTimerReturnState_en_g = matchMgrState_en_g;
  /* Set the match manager to on_waiting */
  /* This should be done only if robot is not moving !!! */
  matchMgrState_en_g = MATCH_STATE_ON_WAITING;
  /* Store the wished period of waiting */
  matchMgrWaitingTimerDuration_u32_g = waitingPeriodMs_u32;
  /* store starting period time */
  matchMgrWaitingTimerStartTime_u32_g = millis();

  if (MATCH_MGR_DEBUG)
  {
    Serial.print("Waiting period of : ");
    Serial.print(matchMgrWaitingTimerDuration_u32_g);
    Serial.print(" set. I should return to state : ");
    Serial.print(matchMgrWaitingTimerReturnState_en_g);
    Serial.println();
  }
}

void MatchMgrUpdateWaitingTimer()
{
  uint32_t elapsedWaitingTime_u32;

  elapsedWaitingTime_u32 = millis() - matchMgrWaitingTimerStartTime_u32_g;

  if ( elapsedWaitingTime_u32 >= matchMgrWaitingTimerDuration_u32_g )
  {
    /* Return to the state we were before timer */
    matchMgrState_en_g = matchMgrWaitingTimerReturnState_en_g;

    if (MATCH_MGR_DEBUG)
    {
      Serial.print(elapsedWaitingTime_u32);
      Serial.print("ms elapsed, I finished waiting.");
      Serial.println();
    }
  }
  /* else, still waiting! */
}

void MatchMgrChangeColor(MatchMgrColorEn selectedColor_en)
{
  /* Change color only if match not started */
  if (matchMgrState_en_g == MATCH_STATE_COLOR_SELECTION)
  {
    /* if function is called, change the color to the other one */
    switch(selectedColor_en)
    {
      case MATCH_COLOR_NONE:
        matchMgrColor_en_g = MATCH_COLOR_NONE;
        LedSetColor(LED_COLOR, CRGB::Black);
        if (MATCH_MGR_DEBUG)
        {
          Serial.println("MatchMgr|Should not be possible to change back to none");
        }
        break;
      
      case MATCH_COLOR_BLUE:
        matchMgrColor_en_g = MATCH_COLOR_BLUE;
        LedSetColor(LED_COLOR, CRGB::Blue);
        LedSetColorAll(CRGB::Blue);
        ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
        ComWifiSendColor(MATCH_COLOR_BLUE);
        if (MATCH_MGR_DEBUG)
        {
          Serial.println("MatchMgr|Color blue selected");
        }
        break;

      case MATCH_COLOR_YELLOW:
        matchMgrColor_en_g = MATCH_COLOR_YELLOW;
        LedSetColor(LED_COLOR, CRGB::Yellow);
        LedSetColorAll(CRGB::Yellow);
        ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
        ComWifiSendColor(MATCH_COLOR_YELLOW);
        if (MATCH_MGR_DEBUG)
        {
          Serial.println("MatchMgr|Color yellow selected");
        }
        break;
      
      default:
        break;
    }
  }
}

MatchMgrColorEn MatchMgrGetColor()
{
  return matchMgrColor_en_g;
}
