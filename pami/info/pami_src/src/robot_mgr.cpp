/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include <ArduinoJson.h>
#include <SD.h>
#include "config.h"
#include "config_match.h"
#include "action_mgr.h"
#include "com_wifi.h"
#include "event_timer.h"
#include "led.h"
#include "obstacle_sensor.h"
#include "robot_mgr.h"
#include "sdcard.h"
#include "trajectory_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define ROBOT_MGR_DEBUG         false
#define ROBOT_UPDATE_PERIOD_S   0.1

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
RobotMgrStateEn robotMgrState_en_g;
RobotMgrColorEn robotMgrColor_en_g;

moveOrder_t * robotMoveOrderBlueJsonArray_pst_g = NULL; /* Create the pointer to the moveOrder array variable */
moveOrder_t * robotMoveOrderYellowJsonArray_pst_g = NULL; /* Create the pointer to the moveOrder array variable */
uint8_t nbPointBlue_u8_g;
uint8_t nbPointYellow_u8_g;

moveOrder_t * robotMoveOrderArray_pst_g = NULL;           /* Create the pointer to the moveOrder array variable */
uint8_t robotMoveOrderArraySize_u08_g;
uint8_t robotMoveOrderArrayIdx_u08_g;

uint32_t robotMgrStartTimeMs_u32_g;
uint32_t robotMgrElapsedTimeMs_u32_g;

uint32_t robotMgrWaitingTimerDuration_u32_g;
uint32_t robotMgrWaitingTimerStartTime_u32_g;
RobotMgrStateEn robotMgrWaitingTimerReturnState_en_g;

eventTimer_t robotMgrEndEventTimer_st_g;
eventTimer_t robotMgrObstacleEventTimer_st_g;

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
/**
   @brief     This function inits the robot_mgr module.

   @param     none

   @result    none

*/
void RobotMgrInit()
{
  bool result_b;

  robotMgrStartTimeMs_u32_g = 0;
  robotMgrElapsedTimeMs_u32_g = 0;

  robotMgrState_en_g = ROBOT_STATE_NONE;
  robotMgrColor_en_g = ROBOT_COLOR_NONE;

  robotMoveOrderArray_pst_g = NULL;
  robotMoveOrderArraySize_u08_g = 0;
  robotMoveOrderArrayIdx_u08_g = 0;

  /* Set up the interrupt on the reed switch to start the preparation (falling) and the match (rising) */
  attachInterrupt(digitalPinToInterrupt(SWITCH_REED_START_PIN), RobotMgrReedSwitchState, CHANGE);
  /* TEMP Set up the interrupt on the color switch to change the color */
  attachInterrupt(digitalPinToInterrupt(SWITCH_COLOR_PIN), RobotMgrChangeColor, FALLING);

  pinMode(SWITCH_COLOR_PIN, INPUT_PULLUP);
  pinMode(SWITCH_MODE_PIN, INPUT_PULLUP);
  pinMode(SWITCH_REED_START_PIN, INPUT_PULLUP);

  /* Init the end event timer */
  EventTimerInit(&robotMgrEndEventTimer_st_g);
  EventTimerSetTriggerTime(&robotMgrEndEventTimer_st_g, MATCH_GOTO_END_EVENT_MS);
  EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventYellow_tst_g, MOVE_ORDER_END_EVENT_YELLOW_NB);

  // /* Init the fake obstacle event timer */
  // EventTimerInit(&robotMgrObstacleEventTimer_st_g);
  // EventTimerSetTriggerTime(&robotMgrObstacleEventTimer_st_g, 750);

  if (SdCardIsMounted() == true)
  {
    String filename_str = "/test_"; 

    /* Takes the file from the SD file system */
    robotMoveOrderBlueJsonArray_pst_g = RobotMgrLoadConfiguration(filename_str, "blue", &nbPointBlue_u8_g);
    robotMoveOrderYellowJsonArray_pst_g = RobotMgrLoadConfiguration(filename_str, "yellow", &nbPointYellow_u8_g);
  }
  else
  {
    /* Default to the trajectory stored in flash */
    robotMoveOrderBlueJsonArray_pst_g = &matchYellowMoveOrderArray_tst_g[0];
    nbPointBlue_u8_g = TRAJECTORY_BLUE_MOVE_ORDER_NB;
    robotMoveOrderYellowJsonArray_pst_g = &matchYellowMoveOrderArray_tst_g[0];
    nbPointYellow_u8_g = TRAJECTORY_YELLOW_MOVE_ORDER_NB;
  }

  /* Should be a result of last function, not a separate test */
  if ( (robotMoveOrderBlueJsonArray_pst_g == NULL) && (robotMoveOrderYellowJsonArray_pst_g == NULL) )
  {
    result_b = false;
  }
  else
  {
    result_b = true;
  }

  /* is it reeeaaaady to rumble ? */
  Serial.print("RobotMgr|Init : ");
  if (result_b == true)
  {
    Serial.println("OK");
  }
  else
  {
    Serial.println("FAILED");
  }

  LedSetError(LED_COLOR, result_b);
  //ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
  
  RobotMgrSetStateColorSelect();
}

void RobotMgrUpdate(bool timeMeasure_b)
{
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  /* Manages the update loop every update period */
  if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (ROBOT_UPDATE_PERIOD_S * 1000.0) )
  {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual code */
    static uint8_t idx_u8 = 0;

    /* Update timer*/
    EventTimerUpdate(&robotMgrEndEventTimer_st_g, DEBUG_TIME);
    //EventTimerUpdate(&robotMgrObstacleEventTimer_st_g, DEBUG_TIME);

    switch (robotMgrState_en_g)
    {
      case ROBOT_STATE_NONE:
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|no robot state");
        break;

      case ROBOT_STATE_COLOR_SELECTION:
        /* Waiting for color selection */
        robotMgrStartTimeMs_u32_g = millis();
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|Waiting for color selection");
        break;

      case ROBOT_STATE_BORDER_CALIB:
        /* Adjusting to border */
        robotMgrStartTimeMs_u32_g = millis();

        /* If robot is in robot state border adjust (not waiting) and last waypoint was reached */
        if (TrajectoryMgrGetState() == TRAJECTORY_WAYPOINT_GOAL_REACHED)
        {
          if (robotMoveOrderArrayIdx_u08_g < robotMoveOrderArraySize_u08_g)
          {
            Serial.print("RobotMgr|Calib load waypoint : ");
            Serial.print(robotMoveOrderArrayIdx_u08_g+1);
            Serial.print("/");
            Serial.println(robotMoveOrderArraySize_u08_g);

            /* Takes the next step in the json object */
            TrajectoryMgrSetGoal(robotMoveOrderArray_pst_g[robotMoveOrderArrayIdx_u08_g]);
            robotMoveOrderArrayIdx_u08_g++;
          }
          else
          {
            /* The robot is now ready to wait for start signal */
            RobotMgrSetStateReady();
          }
        }
        break;

      case ROBOT_STATE_READY:
        /* Ready, waiting to start */
        robotMgrStartTimeMs_u32_g = millis();
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|Ready to start");
        break;

      case ROBOT_STATE_MATCH_WAIT:
        /* In a wait timer */
        RobotMgrUpdateEndTimer();
        RobotMgrUpdateWaitingTimer();
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|Waiting");
        break;

      case ROBOT_STATE_MATCH_ON:
        /* Moving */
        RobotMgrUpdateEndTimer();

        /* If robot is in robot state moving (not waiting) and last waypoint was reached */
        if (TrajectoryMgrGetState() == TRAJECTORY_WAYPOINT_GOAL_REACHED)
        {
          if (robotMoveOrderArrayIdx_u08_g < robotMoveOrderArraySize_u08_g)
          {
            Serial.print("RobotMgr|Match load waypoint : ");
            Serial.print(robotMoveOrderArrayIdx_u08_g+1);
            Serial.print("/");
            Serial.println(robotMoveOrderArraySize_u08_g);

            /* Takes the next step in the json object */
            TrajectoryMgrSetGoal(robotMoveOrderArray_pst_g[robotMoveOrderArrayIdx_u08_g]);
            robotMoveOrderArrayIdx_u08_g++;
          }
        }
        /* TODO if action, launches the action and looks if it has to wait for the end or not ? */
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|Moving");
        break;

      case ROBOT_STATE_MATCH_END:
        /* End of match */
        if (ROBOT_MGR_DEBUG)
          Serial.println("RobotMgr|End");
        break;

      default:
        break;
    }

    /* Measure execution time if needed */
    if (timeMeasure_b)
    {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Robot loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
      Serial.println();
    }
  }
}

void RobotMgrSetStateColorSelect()
{
  Serial.println("RobotMgr|Color selection");
  robotMgrState_en_g = ROBOT_STATE_COLOR_SELECTION;
}

void RobotMgrSetStateBorderCalib()
{
  Serial.println("RobotMgr|Border calibration");
  
  /* Set in transport mode */
  //ActionMgrSetNextAction(ACTION_MGR_ID_TRANSPORT, WAIT_ACTION_END);
  
  /* Load corresponding moveOrder */
  if (RobotMgrGetColor() == ROBOT_COLOR_BLUE)
  {
    RobotMgrSetMoveOrderArray(calibBlueMoveOrderArray, CALIB_BLUE_MOVE_ORDER_NB);
  }
  else
  {
    RobotMgrSetMoveOrderArray(calibYellowMoveOrderArray, CALIB_YELLOW_MOVE_ORDER_NB);
  }
  
  /* Change the robot state to border calib */
  robotMgrState_en_g = ROBOT_STATE_BORDER_CALIB;

  /* wait a bit before launching calib */
  RobotMgrSetWaitingTimer(2000);
}

void RobotMgrSetStateReady()
{
  /* Load the robot moveOrder and the event moveOrder */
  if (RobotMgrGetColor() == ROBOT_COLOR_BLUE)
  {
    RobotMgrSetMoveOrderArray(robotMoveOrderBlueJsonArray_pst_g, nbPointBlue_u8_g);
    EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventBlue_tst_g, MOVE_ORDER_END_EVENT_BLUE_NB);
  }
  else
  {
    RobotMgrSetMoveOrderArray(robotMoveOrderYellowJsonArray_pst_g, nbPointYellow_u8_g);
    EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventYellow_tst_g, MOVE_ORDER_END_EVENT_YELLOW_NB);
  }

  /* The calib is done, robot is ready */
  robotMgrState_en_g = ROBOT_STATE_READY;
}

void RobotMgrSetStateMatchOn()
{
  Serial.println("RobotMgr|Match started!");

  /* Log the start time */
  robotMgrStartTimeMs_u32_g = millis();

  /* Start the different timers */
  EventTimerStart(&robotMgrEndEventTimer_st_g, robotMgrStartTimeMs_u32_g);
  //EventTimerStart(&robotMgrObstacleEventTimer_st_g, startTime_u32);

  /* Set the start delay (used only for a delayed Pami start) */
  //RobotMgrSetWaitingTimer(MATCH_START_DELAY_MS);

  /* Send the start signal to the PAMIs TODO : define at which condition this should happen */
  // TODO Pami should receive ComWifiSendStart();

  /* Set the state to moving */
  robotMgrState_en_g = ROBOT_STATE_MATCH_ON;
}

void RobotMgrSetStateMatchWait()
{
  Serial.println("RobotMgr|Wait");

  robotMgrState_en_g = ROBOT_STATE_MATCH_WAIT;
}

void RobotMgrSetStateMatchEnd()
{
  Serial.println("RobotMgr|Match end!");

  /* Sets the robot free of control loop */
  PositionMgrSetDistanceControl(false);
  PositionMgrSetOrientationControl(false);
  /* Shutdown actuators */
  ActionMgrSetNextAction(ACTION_MGR_ID_SHUTDOWN, WAIT_ACTION_END);
  /* Stop the lidar */
  //ObstacleSensorLidarSendMessage(LIDAR_ID_SHUTDOWN);

  robotMgrState_en_g = ROBOT_STATE_MATCH_END;
}

void RobotMgrReedSwitchState()
{
  if (digitalRead(SWITCH_REED_START_PIN) == true)
  {
    /* Reed switch is not there */
    /* if preparation is done, this is the signal to start, if not, nothing to do */
    if (robotMgrState_en_g == ROBOT_STATE_READY)
    {
      RobotMgrSetStateMatchOn();
    }
  }
  else
  {
    /* Reed switch is there */
    /* if color selection is done, launches the preparation, if not not, nothing to do */
    if ((robotMgrColor_en_g != ROBOT_COLOR_NONE) && (robotMgrState_en_g == ROBOT_STATE_COLOR_SELECTION) )
    {
      RobotMgrSetStateBorderCalib();
    }
  }
}

void RobotMgrSetState(RobotMgrStateEn robotMgrState_en)
{
  robotMgrState_en_g = robotMgrState_en;
}

RobotMgrStateEn RobotMgrGetState()
{
  return robotMgrState_en_g;
}

void RobotMgrSetColor(RobotMgrColorEn selectedColor_en)
{
  /* Change color only if match not started */
  if (robotMgrState_en_g == ROBOT_STATE_COLOR_SELECTION)
  {
    /* Switch to the color and do the required stuff */
    switch(selectedColor_en)
    {
      case ROBOT_COLOR_NONE:
        robotMgrColor_en_g = ROBOT_COLOR_NONE;
        LedSetColor(LED_COLOR, CRGB::Black);
        if (ROBOT_MGR_DEBUG)
        Serial.println("RobotMgr|Should not be possible to change back to none");
        break;
      
      case ROBOT_COLOR_BLUE:
        robotMgrColor_en_g = ROBOT_COLOR_BLUE;
        LedSetColor(LED_COLOR, CRGB::Blue);
        LedSetColorAll(CRGB::Blue);
        //ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
        //ComWifiSendColor(ROBOT_COLOR_BLUE);
        Serial.println("RobotMgr|Color blue selected");
        break;

      case ROBOT_COLOR_YELLOW:
        robotMgrColor_en_g = ROBOT_COLOR_YELLOW;
        LedSetColor(LED_COLOR, CRGB::Yellow);
        LedSetColorAll(CRGB::Yellow);
        //ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
        //ComWifiSendColor(ROBOT_COLOR_YELLOW);
        Serial.println("RobotMgr|Color yellow selected");
        break;
      
      default:
        break;
    }
  }
}

void RobotMgrChangeColor()
{
  /* Change color only if match not started */
  if (robotMgrState_en_g == ROBOT_STATE_COLOR_SELECTION)
  {
    /* if function is called, change the color to the other one */
    if (robotMgrColor_en_g == ROBOT_COLOR_BLUE)
    {
      RobotMgrSetColor(ROBOT_COLOR_YELLOW);
    }
    else
    {
      RobotMgrSetColor(ROBOT_COLOR_BLUE);
    }
  }
}

RobotMgrColorEn RobotMgrGetColor()
{
  return robotMgrColor_en_g;
}

moveOrder_t * RobotMgrLoadConfiguration(String name_str, String color_str, uint8_t * nbPoint_pu8)
{
  bool result_b = false;
  String temp;

  /* Created a string for the filename */
  temp = name_str;
  temp.concat(color_str);
  temp.concat(".json");
  /* Converts it to char array */
  char filename[temp.length()+1];
  temp.toCharArray(filename, sizeof(filename));

  /* Open file for reading */
  File file = SdcardReadFile(SD, filename);
  if (!file) {
    Serial.println("RobotMgr|Failed to open config file for reading");
  }

  /* Allocate a temporary JsonDocument */
  JsonDocument doc;

  /* Deserialize the JSON document */
  DeserializationError error = deserializeJson(doc, file);
  if (error)
  {
    Serial.println("RobotMgr|Failed to read file");
    /* TODO Here should switch on a default trajectory */
  }

  JsonArray array = doc.as<JsonArray>();

  /* Dynamically allocate the size */
  moveOrder_t * robotMoveOrderJsonArray_pst = (moveOrder_t*)malloc( array.size() * sizeof( moveOrder_t) );
  if (robotMoveOrderJsonArray_pst == NULL)
  {
    Serial.println("RobotMgr|Error trying to allocate memory space for the traj data.");
  }
  else
  {
    /* everything happened, should be ok */
    result_b = true;
  }

  uint8_t idx = 0;
  for(JsonVariant v : array) {
    /* Each line of the array is made of 7 objects */
    JsonObject object = v.as<JsonObject>();
    robotMoveOrderJsonArray_pst[idx].moveId_en = object["moveId"];
    robotMoveOrderJsonArray_pst[idx].coordXMm_d = object["x"];
    robotMoveOrderJsonArray_pst[idx].coordYMm_d = object["y"];
    robotMoveOrderJsonArray_pst[idx].coordThetaDeg_d = object["angle"];
    robotMoveOrderJsonArray_pst[idx].direction_b = object["direction"];
    robotMoveOrderJsonArray_pst[idx].speed_d = object["vitesse"];
    robotMoveOrderJsonArray_pst[idx].accel_d = object["acceleration"];
    robotMoveOrderJsonArray_pst[idx].endState_en = object["fin"];
    robotMoveOrderJsonArray_pst[idx].waitingTimeMs_u32 = object["tempsPause"];
    robotMoveOrderJsonArray_pst[idx].obstacleSensorEnable_b = object["obstacle"];
    robotMoveOrderJsonArray_pst[idx].actionId_en = object["action"];
    robotMoveOrderJsonArray_pst[idx].actionIsWait_b = object["attenteFin"];
    idx++;
  }

  *nbPoint_pu8 = (uint8_t)array.size();

  /* Close the file */
  SdCardCloseFile(SD, file);

  if(ROBOT_MGR_DEBUG)
  {
    Serial.print("RobotMgr|The number of move orders is : ");
    Serial.print(array.size());
    Serial.println();

    for (uint8_t idx; idx < array.size(); idx++)
    {
      Serial.print("RobotMgr|");
      TrajectoryMgrWaypointPrint(robotMoveOrderJsonArray_pst[idx], idx);
    }
  }
  
  // /* Try pile */
  // WaypointPile_t *wpPile_st = NULL;   /* Impératif de l'initialiser à NULL */
  // /* Load pile */
  // for (uint8_t idx = 0; idx < array.size(); idx++)
  // {
  //   Push(&wpPile_st, trajectoryJsonPoseArray_pst[idx]);
  // }
  // /* Debug print */
  // Serial.print("RobotMgr|Pile Pose nb :");
  // Serial.println(Length(wpPile_st));
  // View(wpPile_st);
  //
  // /* Try File */
  // WaypointPile_t *wpFile_st = NULL;   /* Impératif de l'initialiser à NULL */
  // for (uint8_t idx; idx < array.size(); idx++)
  // {
  //   WaypointFile(&wpFile_st, robotMoveOrderJsonArray_pst[idx]);
  // }
  // /* Debug print */
  // Serial.print("RobotMgr|File move order nb : ");
  // Serial.println(Length(wpFile_st));
  // View(wpFile_st);

  // /* Try File at position */
  // moveOrder_t moveToFile = {MOVEMENT_ID_RELATIVE, 1000.0, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true};
  // WaypointFileAtPosition(&wpFile_st, moveToFile, 6);
  // /* Debug print */
  // Serial.print("RobotMgr|File move order nb : ");
  // Serial.println(Length(wpFile_st));
  // View(wpFile_st);

  return robotMoveOrderJsonArray_pst;
}

void RobotMgrSetMoveOrderArray(moveOrder_t * moveOrder_st, uint8_t moveOrderNb_u8)
{
  /* Properly halt running trajectory, if needed? */
  TrajectoryMgrSetState(TRAJECTORY_WAYPOINT_GOAL_REACHED);

  robotMoveOrderArray_pst_g = moveOrder_st;
  robotMoveOrderArraySize_u08_g = moveOrderNb_u8;
  robotMoveOrderArrayIdx_u08_g = 0;

  Serial.print("RobotMgr|New moveOrder Array set, with ");
  Serial.print(robotMoveOrderArraySize_u08_g);
  Serial.println(" move orders.");
}

double RobotMgrGetElapsedTimeS()
{
  robotMgrElapsedTimeMs_u32_g = millis() - robotMgrStartTimeMs_u32_g;
  return ((double)robotMgrElapsedTimeMs_u32_g / 1000.0);
}

void RobotMgrUpdateEndTimer()
{
  /* Compute elapsed time */
  robotMgrElapsedTimeMs_u32_g = millis() - robotMgrStartTimeMs_u32_g;

  /* Test if it is time to end */
  if (robotMgrElapsedTimeMs_u32_g >= MATCH_DURATION_MS)
  {
    RobotMgrSetStateMatchEnd();
  }
}

void RobotMgrSetWaitingTimer(uint32_t waitingPeriodMs_u32)
{
  /* Record the state in which we were */
  robotMgrWaitingTimerReturnState_en_g = robotMgrState_en_g;
  /* Set the robot manager to on_waiting */
  /* This should be done only if robot is not moving !!! */
  robotMgrState_en_g = ROBOT_STATE_MATCH_WAIT;
  /* Store the wished period of waiting */
  robotMgrWaitingTimerDuration_u32_g = waitingPeriodMs_u32;
  /* store starting period time */
  robotMgrWaitingTimerStartTime_u32_g = millis();

  if (ROBOT_MGR_DEBUG)
  {
    Serial.print("Waiting period of : ");
    Serial.print(robotMgrWaitingTimerDuration_u32_g);
    Serial.print(" set. I should return to state : ");
    Serial.print(robotMgrWaitingTimerReturnState_en_g);
    Serial.println();
  }
}

void RobotMgrUpdateWaitingTimer()
{
  uint32_t elapsedWaitingTime_u32;

  elapsedWaitingTime_u32 = millis() - robotMgrWaitingTimerStartTime_u32_g;

  if ( elapsedWaitingTime_u32 >= robotMgrWaitingTimerDuration_u32_g )
  {
    /* Return to the state we were before timer */
    robotMgrState_en_g = robotMgrWaitingTimerReturnState_en_g;

    if (ROBOT_MGR_DEBUG)
    {
      Serial.print(elapsedWaitingTime_u32);
      Serial.print("ms elapsed, I finished waiting.");
      Serial.println();
    }
  }
  /* else, still waiting! */
}
