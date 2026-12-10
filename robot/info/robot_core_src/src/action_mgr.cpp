/* Obstacle sensor lasts  at most 1000us
 Has a default address of 0x29
*/

/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "action_mgr.h"
#include "actuator_dxl.h"
#include "color_sensor.h"
#include "eeprom.h"
#include "led.h"
#include "position_mgr.h"
#include "servo_board.h"
#include "sound.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define ACTION_MGR_DEBUG            true
#define ACTION_MGR_UPDATE_PERIOD    0.01

#define SENSOR_COLOR_ID             1
#define COLOR_VALUE                 5000.0

/******************************************************************************
  Types declarations
******************************************************************************/
typedef struct ActionProgramStruct {
  ActionMgrIdEn actionId_en;          /* Id of the action to do */
  bool waitTofinish_b;                /* false to not wait, true to wait for the move to finish before doing the next */
} actionProgram_t;

/* Catalog of the actions */
typedef struct ActionCatalogStruct {
  ActionMgrIdEn actionId_en;          /* Id of the action */
  actionStep_t * actionStep_pst;      /* Pointer to the action definition */
  uint8_t nbSteps;                    /* The number of steps */
} actionCatalog_t;

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
/* Action program from json, test filler for now */
static actionProgram_t actionProgramTest_st = {
  ACTION_MGR_ID_READY, WAIT_ACTION_END
};

#define ACTION_MGR_READY_NBSTEPS  3
static actionStep_t actionStepReady_st[ACTION_MGR_READY_NBSTEPS] = {
  /* Get every actuator in ready state */
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_STOPPED, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL, ACTUATOR_DXL_BARREL_ID, ACTUATOR_DXL_BARREL_START, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, NODELAY, WAIT_ACTION_END},
};

#define ACTION_MGR_GRAB_BOXES_NBSTEPS  2
static actionStep_t actionStepGrabBoxes_st[ACTION_MGR_GRAB_BOXES_NBSTEPS] = {
  /* Approach, wait 1s to simulate other actuator acting */
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u,  50.0, VITESSE_PROXI, ACCELERATION_PROXI, 1000, WAIT_ACTION_END},
  /* Go back*/
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u, -70.0, VITESSE_PROXI, ACCELERATION_PROXI, NODELAY, WAIT_ACTION_END},
};

#define ACTION_MGR_RELEASE_BOXES_NBSTEPS  2
static actionStep_t actionStepReleaseBoxes_st[ACTION_MGR_RELEASE_BOXES_NBSTEPS] = {
  /* Approach, wait 1s to simulate other actuator acting */
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u,  50.0, VITESSE_PROXI, ACCELERATION_PROXI, 1000, WAIT_ACTION_END},
  /* Go back*/
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u, -70.0, VITESSE_PROXI, ACCELERATION_PROXI, NODELAY, WAIT_ACTION_END},
};

#define ACTION_MGR_HOLY_GRAIL_NBSTEPS  2
static actionStep_t actionStepHolyGrail_st[ACTION_MGR_HOLY_GRAIL_NBSTEPS] = {
  /* Approach, wait 1s to simulate other actuator acting */
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u, -50.0, VITESSE_PROXI, ACCELERATION_PROXI, 1000, WAIT_ACTION_END},
  /* Go back*/
  {ACTION_ACTUATOR_TYPE_MOTOR, 1u,  70.0, VITESSE_PROXI, ACCELERATION_PROXI, NODELAY, WAIT_ACTION_END},
};

#define ACTION_MGR_SHOOT_YELLOW_NBSTEPS  8
static actionStep_t actionStepShootYellow_st[ACTION_MGR_SHOOT_YELLOW_NBSTEPS] = {
  /* Spin the wheels, wait 10s (TODO : revolve dxl during that time), stop the wheels */
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_SPINNING, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_SPINNING, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY, WAIT_ACTION_END},
  {ACTION_LED_ANIM, LED_ALL, LED_ANIM_STATE_SHOOT, NO_SPEED, NO_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL, ACTUATOR_DXL_BARREL_ID, ACTUATOR_DXL_BARREL_SPEED_WHEEL, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, 10000, WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL, ACTUATOR_DXL_BARREL_ID, 0.0, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, NODELAY, WAIT_ACTION_END},
  {ACTION_LED_ANIM, LED_ALL, LED_ANIM_STATE_ON, NO_SPEED, NO_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_STOPPED, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY, WAIT_ACTION_END},
};

#define ACTION_MGR_SHOOT_BLUE_NBSTEPS  8
static actionStep_t actionStepShootBlue_st[ACTION_MGR_SHOOT_BLUE_NBSTEPS] = {
  /* Spin the wheels, wait 10s (TODO : revolve dxl during that time), stop the wheels */
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_SPINNING, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_SPINNING, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY, WAIT_ACTION_END},
  {ACTION_LED_ANIM, LED_ALL, LED_ANIM_STATE_SHOOT, NO_SPEED, NO_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL, ACTUATOR_DXL_BARREL_ID, ACTUATOR_DXL_BARREL_SPEED_WHEEL, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, 10000, WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL, ACTUATOR_DXL_BARREL_ID, 0.0, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, NODELAY, WAIT_ACTION_END},
  {ACTION_LED_ANIM, LED_ALL, LED_ANIM_STATE_ON, NO_SPEED, NO_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_STOPPED, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY, WAIT_ACTION_END},
};



#define ACTION_MGR_SHUTDOWN_NBSTEPS  4
static actionStep_t actionStepShutdown_st[ACTION_MGR_SHUTDOWN_NBSTEPS] = {
  /* Wheels out */
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, NODELAY, NO_WAIT_ACTION_END},
  {ACTION_ACTUATOR_TYPE_SERVO, SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, NODELAY, NO_WAIT_ACTION_END},
  /* TODO shut off dxl */
  {ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL, ACTUATOR_DXL_BARREL_ID, 0.0, ACTUATOR_DXL_BARREL_SPEED, ACTUATOR_DXL_BARREL_ACCEL, NODELAY, WAIT_ACTION_END},
  {ACTION_LED_ANIM, LED_ALL, LED_ANIM_STATE_OFF, NO_SPEED, NO_ACCEL, NODELAY, NO_WAIT_ACTION_END},
  /* TODO dynamixel out */
};

static actionCatalog_t actionMgrCatalog_st[8] = {
  {ACTION_MGR_ID_NONE, NULL},
  {ACTION_MGR_ID_READY, &actionStepReady_st[0], ACTION_MGR_READY_NBSTEPS},
  {ACTION_MGR_ID_GRAB_BOXES, &actionStepGrabBoxes_st[0], ACTION_MGR_GRAB_BOXES_NBSTEPS},
  {ACTION_MGR_ID_RELEASE_BOXES, &actionStepReleaseBoxes_st[0], ACTION_MGR_RELEASE_BOXES_NBSTEPS},
  {ACTION_MGR_ID_HOLY_GRAIL, &actionStepHolyGrail_st[0], ACTION_MGR_HOLY_GRAIL_NBSTEPS},
  {ACTION_MGR_ID_SHOOT_YELLOW, &actionStepShootYellow_st[0], ACTION_MGR_SHOOT_YELLOW_NBSTEPS},
  {ACTION_MGR_ID_SHOOT_BLUE, &actionStepShootBlue_st[0], ACTION_MGR_SHOOT_BLUE_NBSTEPS},
  {ACTION_MGR_ID_SHUTDOWN, &actionStepShutdown_st[0], ACTION_MGR_SHUTDOWN_NBSTEPS},
};

/******************************************************************************
   Module Global Variables
 ******************************************************************************/
ActionMgrStateEn actionMgrState_en_g;
uint8_t actionMgrCurrentActionId_u8_g;
uint8_t actionMgrCurrentStep_u8_g;
uint8_t actionMgrNbStep_u8_g;
bool actionMgrCurrentActionIsWait_b_g;

uint32_t actionMgrCurrentActionStartTime_u32;
bool actionMgrDbgFlag;

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
/**
   @brief     This function inits the action mgr module.

   @param     none

   @result    none

*/
void ActionMgrInit()
{
  /* Init the action mgr */
  actionMgrState_en_g = ACTION_MGR_STATE_NONE;
  actionMgrCurrentActionId_u8_g = 0;
  actionMgrCurrentStep_u8_g = 0;
  actionMgrNbStep_u8_g = 0;
  actionMgrCurrentActionIsWait_b_g = false;
  actionMgrDbgFlag = false;
  ServoBoardInit();
  ActuatorDxlInit();

  /* Read specific parameters into the action catalog */
  ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 0, EepromGetDouble("actShootYllwBt"));
  ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 1, EepromGetDouble("actShootYllwTp"));
  ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 0, EepromGetDouble("actShootBlueBt"));
  ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 1, EepromGetDouble("actShootBlueTp"));

  Serial.print("ActionMgr|Parameters, Yellow Bottom : ");
  Serial.print(ActionMgrGetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 0));
  Serial.print(", Yellow Top : ");
  Serial.print(ActionMgrGetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 1));
  Serial.print(", Blue Bottom : ");
  Serial.print(ActionMgrGetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 0));
  Serial.print(", Blue Top : ");
  Serial.println(ActionMgrGetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 1));

  /* Load action READY at startup */
  ActionMgrSetNextAction(ACTION_MGR_ID_READY, true);
}

void ActionMgrUpdate(bool timeMeasure_b)
{
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  /* Manages the update loop every update period */
  if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (ACTION_MGR_UPDATE_PERIOD * 1000.0) )
  {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual Code */
    static actionStep_t * actionStepCurrent_pst;
    static ActuatorTypeEn actuatorTypeCurrent_en;
    static uint8_t actuatorIdCurrent_u8;
    static double actuatorTargetCurrentPos_d;
    static double actuatorTargetCurrentSpeed_d;
    static double actuatorTargetCurrentAcceleration_d;
    static uint32_t actuatorStartDelayMs_u32;
    static uint32_t actuatorSupplDelayMs_u32;
    static bool actuatorWaitTofinishCurrent_b;

    static bool nextStepSet_b = true;

    switch(actionMgrState_en_g)
    {
      case ACTION_MGR_STATE_NONE:
        break;
      
      case ACTION_MGR_STATE_NEXT_STEP:
        /* Currently doing an action */
        nextStepSet_b = true;

        /* While the state stays at NEXT STEP, one should launch the next step (to do quasi simultaneous actions) */
        while ( (actionMgrState_en_g == ACTION_MGR_STATE_NEXT_STEP) && (nextStepSet_b == true) )
        {
          nextStepSet_b = false;

          actionStepCurrent_pst = actionMgrCatalog_st[actionMgrCurrentActionId_u8_g].actionStep_pst;

          /* Retrieves the current action step parameters from the action catalog */
          actuatorTypeCurrent_en = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].actuatorType_en;
          actuatorIdCurrent_u8 = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].id_u8;
          actuatorTargetCurrentPos_d = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].target_d;
          actuatorTargetCurrentSpeed_d = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].speed_d;
          actuatorTargetCurrentAcceleration_d = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].acceleration_d;
          actuatorSupplDelayMs_u32 = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].supplDelayMs_u32;
          actuatorWaitTofinishCurrent_b = actionStepCurrent_pst[actionMgrCurrentStep_u8_g].waitToFinish_b;

          Serial.print("ActionMgr|NextStep - ActuatorType : ");
          Serial.print(actuatorTypeCurrent_en);
          Serial.print(", Id : ");
          Serial.print(actuatorIdCurrent_u8);
          Serial.print(", target : ");
          Serial.print(actuatorTargetCurrentPos_d);
          Serial.print(", speed : ");
          Serial.print(actuatorTargetCurrentSpeed_d);
          Serial.print(", acceleration : ");
          Serial.print(actuatorTargetCurrentAcceleration_d);
          Serial.print(", supp delay : ");
          Serial.print(actuatorSupplDelayMs_u32);
          Serial.print(", wait on finish : ");
          Serial.print(actuatorWaitTofinishCurrent_b);
          Serial.print(", startTime : ");
          Serial.print(currentTime_u32);
          Serial.println();

          /* Launch the action */
          if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_SERVO)
          {
            if (ServoControllerIsFinished(actuatorIdCurrent_u8) == true)
            {
              /* Sets the action in the servo controller */
              if (!ServoControllerSetTarget(actuatorIdCurrent_u8, actuatorTargetCurrentPos_d, actuatorTargetCurrentSpeed_d, actuatorTargetCurrentAcceleration_d, NODELAY))
              {
                Serial.println("ActionMgr|CurrentStep - Target impossible.");
              }
              else
              {
                nextStepSet_b = true;
              }
            }
            else
            {
              nextStepSet_b = false;
            }
          } else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_DYNAMIXEL)
          {
            /* Sets the action in the dxl controller */
            ActuatorDxlSetGoalVelocity(actuatorIdCurrent_u8, actuatorTargetCurrentSpeed_d);
            /* No acceleration control for AX12 */
            if (ActuatorDxlSetGoalPosition(actuatorIdCurrent_u8, actuatorTargetCurrentPos_d) == 0)
            {
              Serial.println("ActionMgr|CurrentStep - Target impossible.");
            }
            else
            {
              nextStepSet_b = true;
            }
          } else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL)
          {
            /* Sets the action in the dxl controller */
            /* What to do with speed ? */
            if (ActuatorDxlSetGoalVelocity(actuatorIdCurrent_u8, actuatorTargetCurrentPos_d) == 0)
            {
              Serial.println("ActionMgr|CurrentStep - Target impossible.");
            }
            else
            {
              nextStepSet_b = true;
            }
          } else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_MOTOR)
          {
            /* Goto either distance or orientation */
            switch (actuatorIdCurrent_u8)
            {
              case 1u:
                PositionMgrGotoDistanceMilliMeter(actuatorTargetCurrentPos_d, true, actuatorTargetCurrentSpeed_d, actuatorTargetCurrentAcceleration_d);
                Serial.print("ActionMgr|CurrentStep - GotoDistance : ");
                Serial.println(actuatorTargetCurrentPos_d);
                nextStepSet_b = true;
                break;
              case 2u:
                PositionMgrGotoOrientationDegree(actuatorTargetCurrentPos_d, actuatorTargetCurrentSpeed_d, actuatorTargetCurrentAcceleration_d);
                Serial.print("ActionMgr|CurrentStep - GotoOrientation : ");
                Serial.println(actuatorTargetCurrentPos_d);
                nextStepSet_b = true;
                break;
              default:
                Serial.println("ActionMgr|CurrentStep - Target impossible.");
                break;
            }
          } else if (actuatorTypeCurrent_en == ACTION_SENSOR_TYPE_COLOR)
          {
            /* Launch a color measure and wait for the result */
            //ColorSensorStartMeasure();
            nextStepSet_b = true;
          } else if (actuatorTypeCurrent_en == ACTION_LED_COLOR)
          {
            /* If the led color is for a specific led or for all leds*/
            /* TODO how to transmit color id here? */
            if (actuatorIdCurrent_u8 != LED_ALL)
              LedSetColor(actuatorIdCurrent_u8, (CRGB)actuatorTargetCurrentPos_d);
            else
              LedSetColorAll((CRGB)actuatorTargetCurrentPos_d);
              
            nextStepSet_b = true;
          }else if (actuatorTypeCurrent_en == ACTION_LED_ANIM)
          {
            /* If the led anim is for a specific led or for all leds*/
            if (actuatorIdCurrent_u8 != LED_ALL)
              LedSetAnim(actuatorIdCurrent_u8, (LedAnimStateEn)actuatorTargetCurrentPos_d);
            else
              LedSetAnimAll((LedAnimStateEn)actuatorTargetCurrentPos_d);
              
            nextStepSet_b = true;
          }

          if (nextStepSet_b == true)
          {
            /* Should we wait for the steps end? */
            if (actuatorWaitTofinishCurrent_b == true)
            {
              /* If the step requires waiting, it should put the state to WAITING */
              actionMgrState_en_g = ACTION_MGR_STATE_WAITING;
              Serial.println("ActionMgr|State waiting.");
            }
            else
            {
              /* the step is finished, should test supp delay */
              actuatorStartDelayMs_u32 = currentTime_u32;
              actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
            }
          }
          else
          {
            Serial.println("ActionMgr|CurrentStep not set. Waiting for previous move to finish.");
          }
        }
        break;
      
      case ACTION_MGR_STATE_WAITING:
        /* Currently waiting for an action to finish */
        /* This should know which step it is waiting for to finish, and which property isFinished to listen to */
        if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_SERVO)
        {
          if ( ServoControllerIsFinished(actuatorIdCurrent_u8) == true)
          {
            /* the step is finished, should test supp delay */
            actuatorStartDelayMs_u32 = currentTime_u32;
            actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
          }
          else
          {
            /* Keeps on waiting */
            //Serial.println("ActionMgr|Waiting");
          }
        } else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_DYNAMIXEL)
        {
          if (ActuatorDxlControllerIsFinished(actuatorIdCurrent_u8) == true)
          {
            /* the step is finished, should test supp delay */
            actuatorStartDelayMs_u32 = currentTime_u32;
            actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
          }
          else
          {
            /* Keeps on waiting */
            //Serial.println("ActionMgr|Waiting on Dxl");
          }
        } else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL)
        {
          /* TODO : No means for now to now if the move is finished because of wheel mode */
          /* So this is dealt as move directly finished and relies on a supplementary delay to specifiy duration of rotation */

          /* the step is finished, should test supp delay */
          actuatorStartDelayMs_u32 = currentTime_u32;
          actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
        }else if (actuatorTypeCurrent_en == ACTION_ACTUATOR_TYPE_MOTOR)
        {
          if ( PositionMgrGetState() == POSITION_STATE_STOPPED)
          {
            /* the step is finished, should test supp delay */
            actuatorStartDelayMs_u32 = currentTime_u32;
            actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
          }
          else
          {
            /* Keeps on waiting */
            //Serial.println("ActionMgr|Waiting on motor");
          }
        }else if (actuatorTypeCurrent_en == ACTION_SENSOR_TYPE_COLOR)
        {
          if ( ColorSensorIsFinished() == true)
          {
            Serial.println("ActionMgr|Color sensor");
            
            /* the step is finished, should test supp delay */
            actuatorStartDelayMs_u32 = currentTime_u32;
            actionMgrState_en_g = ACTION_MGR_STATE_SUPP_DELAY;
          }
          else
          {
            /* Keeps on waiting */
            //Serial.println("ActionMgr|Waiting on color sensor.");
          }
        }
        break;

      case ACTION_MGR_STATE_SUPP_DELAY:
        /* Test if a supplementary delay is needed */
        if ( (currentTime_u32 - actuatorStartDelayMs_u32) < actuatorSupplDelayMs_u32 )
        {
          if (actionMgrDbgFlag == false)
          {
            actionMgrDbgFlag = true;
            /* Waiting for the delay to finish */
            Serial.println("ActionMgr|Waiting supplementary delay.");
          }
        }
        else
        {
          /* the step is finished, should go to next step */
          if ( actionMgrCurrentStep_u8_g < (actionMgrNbStep_u8_g - 1) )
          {
            /* No, increments the step counter and goes to next step */
            actionMgrCurrentStep_u8_g++;
            actionMgrState_en_g = ACTION_MGR_STATE_NEXT_STEP;
            Serial.print("ActionMgr|Finished waiting. Next step : ");
            Serial.print(actionMgrCurrentStep_u8_g);
            Serial.println();
          }
          else
          {
            /* Yes, go to step done */
            actionMgrState_en_g = ACTION_MGR_STATE_DONE;
            Serial.print("ActionMgr|Action done (in ");
            Serial.print(currentTime_u32 - actionMgrCurrentActionStartTime_u32);
            Serial.println(" ms).");
          }
        }
        break;

      case ACTION_MGR_STATE_DONE:
        /* action done, available to do another */
        break;

      default:
        break;
    }
    
    LedSetActionState(actionMgrState_en_g);

    /* Measure execution time if needed */
    if (timeMeasure_b)
    {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("ActionMgr loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
    }
  }
}

bool ActionMgrSetNextAction(uint8_t actionId_u8, bool isWait_b)
{
  bool result_b = false;
  actionMgrDbgFlag = false;

  /* Verify if the action mgr has nothing to do, else do not proceed */
  if ( (actionMgrState_en_g == ACTION_MGR_STATE_NONE) || (actionMgrState_en_g == ACTION_MGR_STATE_DONE) || (actionId_u8 == ACTION_MGR_ID_SHUTDOWN) )
  {
    actionMgrCurrentActionStartTime_u32 = millis();
    /* This loads the new action, by id reference */
    actionMgrState_en_g = ACTION_MGR_STATE_NEXT_STEP;
    actionMgrCurrentActionId_u8_g = actionId_u8;
    actionMgrCurrentStep_u8_g = 0;
    actionMgrNbStep_u8_g = actionMgrCatalog_st[actionMgrCurrentActionId_u8_g].nbSteps;
    actionMgrCurrentActionIsWait_b_g = isWait_b;
    
    result_b = true;

    if (ACTION_MGR_DEBUG)
    {
    Serial.print("ActionMgr|Setup new action, id : ");
    Serial.print(actionMgrCurrentActionId_u8_g);
    Serial.print(", wait : ");
    Serial.print(actionMgrCurrentActionIsWait_b_g);
    Serial.print(", nb of steps : ");
    Serial.print(actionMgrNbStep_u8_g);
    Serial.println();
    }
  }
  else
  {
    result_b = false;
    if (ACTION_MGR_DEBUG)
    {
      Serial.print("ActionMgr|New action not set, state is : ");
      Serial.print(actionMgrState_en_g);
      Serial.println();
    }
  }

  return result_b;
}

void ActionMgrNextStep()
{
  /* This should set the next step of the action */

}

ActionMgrStateEn ActionMgrGetState()
{
  return actionMgrState_en_g;
}

void ActionMgrSetActionStepTarget(ActionMgrIdEn actionId_en, uint8_t actionStepIdx_u8, double target_d)
{
  /* Reach the step in the action catalog */
  actionMgrCatalog_st[actionId_en].actionStep_pst[actionStepIdx_u8].target_d = target_d;
}

double ActionMgrGetActionStepTarget(ActionMgrIdEn actionId_en, uint8_t actionStepIdx_u8)
{
  /* Reach the step in the action catalog */
  return actionMgrCatalog_st[actionId_en].actionStep_pst[actionStepIdx_u8].target_d;
}
