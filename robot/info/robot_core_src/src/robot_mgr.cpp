/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include <ArduinoJson.h>
#include <SD.h>
#include "config.h"
#include "config_match.h"
#include "action_mgr.h"
#include "event_timer.h"
#include "led.h"
#include "match_mgr.h"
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
moveOrder_t * robotMoveOrderBlueJsonArray_pst_g = NULL; /* Create the pointer to the moveOrder array variable */
moveOrder_t * robotMoveOrderYellowJsonArray_pst_g = NULL; /* Create the pointer to the moveOrder array variable */
uint8_t nbPointBlue_u8_g;
uint8_t nbPointYellow_u8_g;

moveOrder_t * robotMoveOrderArray_pst_g = NULL;           /* Create the pointer to the moveOrder array variable */
uint8_t robotMoveOrderArraySize_u08_g;
uint8_t robotMoveOrderArrayIdx_u08_g;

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

  robotMoveOrderArray_pst_g = NULL;
  robotMoveOrderArraySize_u08_g = 0;
  robotMoveOrderArrayIdx_u08_g = 0;

  String filename_str = "/test_"; 

  /* Takes the file from the SD file system */
  robotMoveOrderBlueJsonArray_pst_g = RobotMgrLoadConfiguration(filename_str, "blue", &nbPointBlue_u8_g);
  robotMoveOrderYellowJsonArray_pst_g = RobotMgrLoadConfiguration(filename_str, "yellow", &nbPointYellow_u8_g);

  /* Init the end event timer */
  EventTimerInit(&robotMgrEndEventTimer_st_g);
  EventTimerSetTriggerTime(&robotMgrEndEventTimer_st_g, MATCH_GOTO_END_EVENT_MS);
  EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventYellow_tst_g, MOVE_ORDER_END_EVENT_YELLOW_NB);

  /* Init the fake obstacle event timer */
  EventTimerInit(&robotMgrObstacleEventTimer_st_g);
  EventTimerSetTriggerTime(&robotMgrObstacleEventTimer_st_g, 750.0);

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

  ObstacleSensorLidarSendMessage(LIDAR_ID_COLOR);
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
    EventTimerUpdate(&robotMgrObstacleEventTimer_st_g, DEBUG_TIME);

    switch (MatchMgrGetState())
    {
      case MATCH_STATE_BORDER_ADJUST:
        /* If robot is in match state border adjust (not waiting) and last waypoint was reached */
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
            /* The calib is done, robot is ready */
            MatchMgrSetState(MATCH_STATE_READY);

            /* Load the match moveOrder and the event moveOrder */
            if (MatchMgrGetColor() == MATCH_COLOR_BLUE)
            {
              RobotMgrSetMoveOrderArray(robotMoveOrderBlueJsonArray_pst_g, nbPointBlue_u8_g);
              EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventBlue_tst_g, MOVE_ORDER_END_EVENT_BLUE_NB);
            }
            else
            {
              RobotMgrSetMoveOrderArray(robotMoveOrderYellowJsonArray_pst_g, nbPointYellow_u8_g);
              EventTimerSetMoveOrder(&robotMgrEndEventTimer_st_g, moveOrderEndEventYellow_tst_g, MOVE_ORDER_END_EVENT_YELLOW_NB);
            }
          }
        }
        break;

      case MATCH_STATE_ON_MOVING:
        /* If robot is in match state moving (not waiting) and last waypoint was reached */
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

void RobotMgrStartMatch(uint32_t startTime_u32)
{
  EventTimerStart(&robotMgrEndEventTimer_st_g, startTime_u32);
  EventTimerStart(&robotMgrObstacleEventTimer_st_g, startTime_u32);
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