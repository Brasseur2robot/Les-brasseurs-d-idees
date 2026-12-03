/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "config_match.h"
#include "actuator.h"
#include "action_mgr.h"
#include "obstacle_sensor.h"
#include "match_mgr.h"
#include "odometry.h"
#include "position_mgr.h"
#include "servo_board.h"
#include "trajectory_mgr.h"
#include "trajectory_pythagora.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define TRAJECTORY_DEBUG            true
#define TRAJECTORY_UPDATE_PERIOD_S  0.1

#define TRAJECTORY_EMERGENCY_WAIT_TIME_MS       1000
#define TRAJECTORY_EMERGENCY_1ST_ROTATION_DEG   90.0
#define TRAJECTORY_EMERGENCY_1ST_TRANSLATION_MM 200.0
#define TRAJECTORY_EMERGENCY_2ND_ROTATION_DEG   90.0
#define TRAJECTORY_EMERGENCY_2ND_TRANSLATION_MM 200.0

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
TrajectoryMgrWaypointState trajectoryMgrWaypointState_en_g;
WaypointPile_t *trajectoryWaypointsFile_st_g;

bool trajectoryMgrWaypointReachedDbg_g;

#define WAYPOINT_OBSTACLE_AVOIDANCE_SIZE 4
moveOrder_t trajectoryMgrWaypointObstacleAvoidance_st_g[WAYPOINT_OBSTACLE_AVOIDANCE_SIZE] = {
  {MOVEMENT_ID_RELATIVE,          0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,        200.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,        200.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/******************************************************************************
   Functions Definitions
 ******************************************************************************/

/**
   @brief     This function inits the trajectory manager module.


   @param     none

   @result    none

*/
void TrajectoryMgrInit()
{
  trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_NONE;
  trajectoryWaypointsFile_st_g = NULL;

  trajectoryMgrWaypointReachedDbg_g = false;
}

/**
   @brief     This function updates the trajectory manager module.


   @param     none

   @result    none

*/
void TrajectoryMgrUpdate(bool timeMeasure_b)
{
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  /* Manages the update loop every update period */
  if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (TRAJECTORY_UPDATE_PERIOD_S * 1000.0) )
  {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual code */

    if (MatchMgrGetState() != MATCH_STATE_ON_WAITING)
    {
      /* According to the robot state, wait, go to next position or do evasion */
      switch (PositionMgrGetState())
      {
        case POSITION_STATE_NONE:
          /* No state */
          //Serial.println("No state");
          break;
        case POSITION_STATE_MOVING:
          /* Nothing to do */
          //Serial.println("Moving");
          break;
        case POSITION_STATE_BLOCKED:
          Trajectory();
          break;
        case POSITION_STATE_TIMEOUT:
          Trajectory();
          break;
        case POSITION_STATE_STOPPED:
          /* Next move */
          //Serial.println("Next move");
          /* If there was an emergency stop, and the traj state is not yet Emergency Wait */
          if ((PositionMgrGetEmergencyState() == true) && (trajectoryMgrWaypointState_en_g != TRAJECTORY_EMERGENCY_WAIT) )
          {
            Serial.println("TrajMgr|Emergency stop!");
            ObstacleSensorStop();
            trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_WAIT;
            MatchMgrSetWaitingTimer(1000);
            PositionMgrSetEmergencyState(false);
            ObstacleSensorStart();
          }
          else
          {
            Trajectory();
          }
          break;

        default:
          break;
      }
    }
    /* Measure execution time if needed */
    if (timeMeasure_b)
    {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Trajectory loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
      Serial.println();
    }
  }
}

/**
   @brief     This function sets a new Goal in the trajectory manager module.


   @param     moveOrderSetGoal_st   the Goal to set

   @result    result_b  true if newGoal set, false otherwise

*/
bool TrajectoryMgrSetGoal(moveOrder_t moveOrderSetGoal_st)
{
  bool result_b;
  result_b = false;

  /* Test if it possible to have a new Goal (if the present Goal is reached)*/
  if (trajectoryMgrWaypointState_en_g == TRAJECTORY_WAYPOINT_GOAL_REACHED)
  {    
    WaypointFileClear(&trajectoryWaypointsFile_st_g);
    /* Determine if a straight line is ok or not */
    /* TODO : if not, determine waypoints and add them in a file (fifo) */

    /* Add the goal as the last waypoint */
    WaypointFile(&trajectoryWaypointsFile_st_g, moveOrderSetGoal_st);
    /* Set the state to load next point */
    trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
    
    result_b = true;

    Serial.println("TrajMgr|New Goal set, the waypoint file contains :");
    WaypointFileView(trajectoryWaypointsFile_st_g);
  }
  else
  {
    result_b = false;
    Serial.println("TrajMgr|New Goal could not be set.");
  }

  return result_b;
}

/**
   @brief     This function returns the trajectory manager module's state.


   @param     none

   @result    trajectoryMgrWaypointState_en_g  the state of trajectory_mgr module

*/
TrajectoryMgrWaypointState TrajectoryMgrGetState()
{
  return trajectoryMgrWaypointState_en_g;
}

void TrajectoryMgrSetState(TrajectoryMgrWaypointState trajectoryMgrWaypointState_en)
{
  trajectoryMgrWaypointState_en_g = trajectoryMgrWaypointState_en;
}

/**
   @brief     This function processes a new waypoint in the trajectory manager module.


   @param     moveOrder_st   the moveOrder to process

   @result    processedWaypoint_t

*/
processedWaypoint_t TrajectoryMgrProcessWaypoint(moveOrder_t moveOrder_st)
{
  processedWaypoint_t processedWaypoint_st;

  processedWaypoint_st.orientationToGoDeg_d_g = 0.0;
  processedWaypoint_st.distanceToGoMm_d_g = 0.0;
  processedWaypoint_st.orientationFinalToGoDeg_d_g = 0.0;

  trajectoryMgrWaypointReachedDbg_g = false;

  double xMilliMeterActual = 0.0;
  double yMilliMeterActual = 0.0;
  double thetaDegActual = 0.0;

  double distanceWaypoint = 0.0;
  double orientationWaypoint = 0.0;

  if (TRAJECTORY_DEBUG) {
    Serial.print("TrajMgr|Time : ");
    Serial.print(MatchMgrGetElapsedTimeS());
    Serial.print("s ");
  }

  /* Determine if it is a relative move or a x,y,theta move or a reset move */
  switch (moveOrder_st.moveId_en)
  {
    case MOVEMENT_ID_ABSOLUTE:
      /* Get the actual x y theta */
      xMilliMeterActual = OdometryGetXMilliMeter();
      yMilliMeterActual = OdometryGetYMilliMeter();
      thetaDegActual = OdometryGetThetaRad() * RAD_TO_DEG;

      /* Compute distance and orientation */
      distanceWaypoint = pythagoraCalculation(xMilliMeterActual, yMilliMeterActual, moveOrder_st.coordXMm_d, moveOrder_st.coordYMm_d, true);
      orientationWaypoint = pythagoraCalculation(xMilliMeterActual, yMilliMeterActual, moveOrder_st.coordXMm_d, moveOrder_st.coordYMm_d, false);

      /* Forward move*/
      if (moveOrder_st.direction_b == true)
      {
        processedWaypoint_st.orientationToGoDeg_d_g = orientationWaypoint - thetaDegActual;
        processedWaypoint_st.distanceToGoMm_d_g = distanceWaypoint;
        processedWaypoint_st.orientationFinalToGoDeg_d_g = moveOrder_st.coordThetaDeg_d - orientationWaypoint; // necessary?
      }
      else /* Backward move */
      {
        processedWaypoint_st.orientationToGoDeg_d_g = (orientationWaypoint - thetaDegActual) + 180.0;
        processedWaypoint_st.distanceToGoMm_d_g = -distanceWaypoint;
        processedWaypoint_st.orientationFinalToGoDeg_d_g = (moveOrder_st.coordThetaDeg_d - orientationWaypoint) - 180.0;
      }

      /* If rotation more than 180°, go the other way */
      if (processedWaypoint_st.orientationToGoDeg_d_g > 180.0 )
      {
        processedWaypoint_st.orientationToGoDeg_d_g = processedWaypoint_st.orientationToGoDeg_d_g - 360.0;
      }
      /* If rotation less than -180°, go the other way */
      if (processedWaypoint_st.orientationToGoDeg_d_g < -180.0 )
      {
        processedWaypoint_st.orientationToGoDeg_d_g = processedWaypoint_st.orientationToGoDeg_d_g + 360.0;
      }

      /* If rotation more than 180°, go the other way */
      if (processedWaypoint_st.orientationFinalToGoDeg_d_g > 180.0 )
      {
        processedWaypoint_st.orientationFinalToGoDeg_d_g = processedWaypoint_st.orientationFinalToGoDeg_d_g - 360.0;
      }
      /* If rotation less than -180°, go the other way */
      if (processedWaypoint_st.orientationFinalToGoDeg_d_g < -180.0 )
      {
        processedWaypoint_st.orientationFinalToGoDeg_d_g = processedWaypoint_st.orientationFinalToGoDeg_d_g + 360.0;
      }

      /* Procede to aim */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_AIM;
      
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[New Order] Absolute, I am at point x=");
        Serial.print(xMilliMeterActual);
        Serial.print("mm, y=");
        Serial.print(yMilliMeterActual);
        Serial.print("mm, theta=");
        Serial.print(thetaDegActual);
        Serial.print("° and I want to go to point x=");
        Serial.print(moveOrder_st.coordXMm_d);
        Serial.print("mm, y=");
        Serial.print(moveOrder_st.coordYMm_d);
        Serial.print("mm, theta=");
        Serial.print(moveOrder_st.coordThetaDeg_d);
        Serial.print("°. It is a ");
        if (moveOrder_st.direction_b == true)
          Serial.print("forward move ");
        else
          Serial.print("backward move ");
        Serial.print("at ");
        Serial.print(moveOrder_st.speed_d);
        Serial.print(" m.s, accel ");
        Serial.print(moveOrder_st.accel_d);
        Serial.print("mm.s-2. \nThis means I need to rotate : ");
        Serial.print(processedWaypoint_st.orientationToGoDeg_d_g);
        Serial.print("°, to move : ");
        Serial.print(processedWaypoint_st.distanceToGoMm_d_g);
        Serial.print("mm, ");
        if (moveOrder_st.coordThetaDeg_d == 361.0)
        {
          Serial.print("with no final alignement.");
        } else
        {
          Serial.print("and finally to rotate : ");
          Serial.print(processedWaypoint_st.orientationFinalToGoDeg_d_g);
          Serial.print("°.");
        }
        Serial.print("\n        End move condition of ");
        Serial.print(moveOrder_st.endState_en);
        Serial.print(" and suppl pause of time of ");
        Serial.print(moveOrder_st.waitingTimeMs_u32);
        Serial.println("ms.");
      }
      break;

    case MOVEMENT_ID_RELATIVE:
      /* Get the first coord as the distance to move and the orientation*/
      processedWaypoint_st.orientationToGoDeg_d_g = 0.0;
      processedWaypoint_st.distanceToGoMm_d_g = moveOrder_st.coordXMm_d;
      processedWaypoint_st.orientationFinalToGoDeg_d_g = moveOrder_st.coordThetaDeg_d;

      if (processedWaypoint_st.distanceToGoMm_d_g != 0.0)
      {
        /* Go to distance relative state */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_RELATIVE_DISTANCE;
      }
      else if (processedWaypoint_st.orientationFinalToGoDeg_d_g != 0.0)
      {
        /* Go to orientation relative state */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_RELATIVE_ORIENTATION;
      }
      else
      {
        Serial.println("error relative order");
      }  

      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[New Order] Relative, I need to move ");
        Serial.print(processedWaypoint_st.distanceToGoMm_d_g);
        Serial.print("mm, or to rotate ");
        Serial.print(processedWaypoint_st.orientationFinalToGoDeg_d_g);
        Serial.print("°. End move condition of ");
        Serial.print(moveOrder_st.endState_en);
        Serial.print(" and suppl pause of time of ");
        Serial.print(moveOrder_st.waitingTimeMs_u32);
        Serial.println("ms.");
      }
      break;
    
    case MOVEMENT_ID_RESET_COORD:
      /* If the coord is not NO_RESET, reset corresponding coord to the given value */
      PositionMgrStop();
      if (moveOrder_st.coordXMm_d != NO_RESET)
        OdometrySetXMilliMeter(moveOrder_st.coordXMm_d);
      if (moveOrder_st.coordYMm_d != NO_RESET)
        OdometrySetYMilliMeter(moveOrder_st.coordYMm_d);
      if (moveOrder_st.coordThetaDeg_d != NO_RESET)
        OdometrySetThetaDeg(moveOrder_st.coordThetaDeg_d);
      PositionMgrStart();

      /* moveOrder treated, so state reached */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GOAL_REACHED;
      
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[New Order] Reset, I need to reset");
        if (moveOrder_st.coordXMm_d != NO_RESET)
        {
          Serial.print(" x to ");
          Serial.print(moveOrder_st.coordXMm_d);
        }
        if (moveOrder_st.coordYMm_d != NO_RESET)
        {
          Serial.print(" y to ");
          Serial.print(moveOrder_st.coordYMm_d);
        }
        if (moveOrder_st.coordThetaDeg_d != NO_RESET)
        {
          Serial.print(" theta to ");
          Serial.print(moveOrder_st.coordThetaDeg_d);
        }
        Serial.println(".");
      }
      break;
    
    default:
      break;
  }

  /* Start or stop the obstacle sensor */
  if (moveOrder_st.obstacleSensorEnable_b == true)
  {
    ObstacleSensorStart();
  }
  else
  {
    ObstacleSensorStop();
  }

  /* Return the processed Waypoint */
  return processedWaypoint_st;
}

/**
   @brief     This function applies the trajectory to position mgr


   @param     

   @result    none

*/
void Trajectory()
{
  static moveOrder_t currentWaypoint_st;
  static processedWaypoint_t currentProcessedWaypoint_st;

  if (TRAJECTORY_DEBUG) {
    Serial.print("TrajMgr|Time : ");
    Serial.print(MatchMgrGetElapsedTimeS());
    Serial.print("s ");
  }

  switch (trajectoryMgrWaypointState_en_g)
  {
    case TRAJECTORY_WAYPOINT_NONE:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[No state]");
      }

    case TRAJECTORY_WAYPOINT_LOAD_NEXT:
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Loading next Waypoint] File length is ");
        Serial.print(WaypointFileGetLength(trajectoryWaypointsFile_st_g));
      }
      /* Test if the waypoint file is 0 */
      if (WaypointFileGetLength(trajectoryWaypointsFile_st_g) == 0)
      {
        /* If yes, go to goal reached */
        if (TRAJECTORY_DEBUG)
          Serial.println(" : no new wp");
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GOAL_REACHED;
      }
      else
      {
        /* If no, load the next waypoint with unfile */
        currentWaypoint_st = WaypointUnfile(&trajectoryWaypointsFile_st_g);
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_PROCESS;
        
        if (TRAJECTORY_DEBUG)
        {
          Serial.println(" : processing this moveOrder :");
          Serial.print("TrajMgr|");
          TrajectoryMgrWaypointPrint(currentWaypoint_st, 0);
        }
      }
      break;

    case TRAJECTORY_WAYPOINT_PROCESS:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Process Waypoint]");
      }
      /* Reset the local processed waypoint */
      currentProcessedWaypoint_st.orientationToGoDeg_d_g = 0.0;
      currentProcessedWaypoint_st.distanceToGoMm_d_g = 0.0;
      currentProcessedWaypoint_st.orientationFinalToGoDeg_d_g = 0.0;

      /* Process waypoint */
      currentProcessedWaypoint_st = TrajectoryMgrProcessWaypoint(currentWaypoint_st);
      break;

    case TRAJECTORY_WAYPOINT_AIM:
      /* First align with target */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Aiming] ");
        Serial.println(currentProcessedWaypoint_st.orientationToGoDeg_d_g);
      }

      /* Do the aim */
      PositionMgrGotoOrientationDegree(currentProcessedWaypoint_st.orientationToGoDeg_d_g, currentWaypoint_st.speed_d, currentWaypoint_st.accel_d);
      /* Set the state to Go to */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GO_TO;

      if (DEBUG_SIMULATION)
      {
        OdometrySetThetaDeg((OdometryGetThetaRad() * 180.0 / PI) + currentProcessedWaypoint_st.orientationToGoDeg_d_g);
      }
      break;

    case TRAJECTORY_WAYPOINT_GO_TO:
      /* Then go to waypoint */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Advance] ");
        Serial.println(currentProcessedWaypoint_st.distanceToGoMm_d_g);
      }
      /* Do the Go to */
      PositionMgrGotoDistanceMilliMeter(currentProcessedWaypoint_st.distanceToGoMm_d_g, true, currentWaypoint_st.speed_d, currentWaypoint_st.accel_d);
      
      /* Set the state to Rotation, if alignement is required */
      if (currentWaypoint_st.coordThetaDeg_d != 361.0)
      {
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ROTATION;
      }
      else
      {
        /* Go to end state detection */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;

        if (DEBUG_SIMULATION)
        {
          OdometrySetXMilliMeter(currentWaypoint_st.coordXMm_d);
          OdometrySetYMilliMeter(currentWaypoint_st.coordYMm_d);
        }
      }
      break;

    case TRAJECTORY_WAYPOINT_ROTATION:
      /* Then align with target orientation */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Final rotation] ");
        Serial.println(currentProcessedWaypoint_st.orientationFinalToGoDeg_d_g);
      }
      /* Do the Rotation */
      PositionMgrGotoOrientationDegree(currentProcessedWaypoint_st.orientationFinalToGoDeg_d_g, currentWaypoint_st.speed_d, currentWaypoint_st.accel_d);
      
      /* Go to end state detection */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;

      if (DEBUG_SIMULATION)
      {
        OdometrySetThetaDeg(currentWaypoint_st.coordThetaDeg_d);
      }
      break;
    
    case TRAJECTORY_WAYPOINT_RELATIVE_DISTANCE:
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Relative distance] ");
        Serial.println(currentProcessedWaypoint_st.distanceToGoMm_d_g);
      }

      /* Do the Go to */
      PositionMgrGotoDistanceMilliMeter(currentProcessedWaypoint_st.distanceToGoMm_d_g, true, currentWaypoint_st.speed_d, currentWaypoint_st.accel_d); 

      /* Go to end state detection */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;
      break;

    case TRAJECTORY_WAYPOINT_RELATIVE_ORIENTATION:
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Relative rotation] ");
        Serial.println(currentProcessedWaypoint_st.orientationFinalToGoDeg_d_g);
      }
      
      /* Do the Rotation */
      PositionMgrGotoOrientationDegree(currentProcessedWaypoint_st.orientationFinalToGoDeg_d_g, currentWaypoint_st.speed_d, currentWaypoint_st.accel_d);

      /* Go to end state detection */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;
      break;

    case TRAJECTORY_WAYPOINT_END_STATE:
      /* If the position mgr reached the wanted end state, proceed */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[End state] waiting for state ");
        Serial.print(currentWaypoint_st.endState_en);
      }

      if (DEBUG_SIMULATION)
      {
        /* In simulation, set the state to the expected state */
        PositionMgrSetState(currentWaypoint_st.endState_en);
      }

      if ( (PositionMgrGetState() == currentWaypoint_st.endState_en) || (PositionMgrGetState() == POSITION_STATE_TIMEOUT) )
      {
        if ( (PositionMgrGetState() == POSITION_STATE_BLOCKED) && (MatchMgrGetState() == MATCH_STATE_BORDER_ADJUST) )
        {
          if (TRAJECTORY_DEBUG)
            Serial.println(", ok. unblocked!");
          /* Set state to stopped, this is specific to calibration moves */
          PositionMgrSetState(POSITION_STATE_STOPPED);
          PositionMgrStop();
          PositionMgrStart();
        } else if (PositionMgrGetState() == POSITION_STATE_TIMEOUT)
        {
          if (TRAJECTORY_DEBUG)
            Serial.println(", no but timeout lifted.");
          PositionMgrSetState(POSITION_STATE_STOPPED);
        } else {
          if (TRAJECTORY_DEBUG)
            Serial.println(", reached.");
        }

        /* State end is reached, test if it is needed to wait or go to ... */
        if (currentWaypoint_st.waitingTimeMs_u32 != 0)
        {
          trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_SUPP_DELAY;
        }
        else
        {
          /* If there is no need to wait, is there an action to do */
          if ( currentWaypoint_st.actionId_en != ACTION_MGR_ID_NONE)
          {
            trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ACTION;
          }
          else
          {
            /* If not, set the state to next waypoint */
            trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
          }
        }
      }
      else
      {
        if (TRAJECTORY_DEBUG)
            Serial.println();
      }
      break;
      
    case TRAJECTORY_WAYPOINT_SUPP_DELAY:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Supp Wait]");
      }
      /* We need to wait */
      MatchMgrSetWaitingTimer(currentWaypoint_st.waitingTimeMs_u32);
      
      /* After waiting, is there an action to do */
      if ( currentWaypoint_st.actionId_en != ACTION_MGR_ID_NONE)
      {
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ACTION;
      }
      else
      {
        /* If not, set the state to next waypoint */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
      }
      break;
    
    case TRAJECTORY_WAYPOINT_ACTION:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Action to do?]");
      }
      /* Do the action with wait or not */
      ActionMgrSetNextAction(currentWaypoint_st.actionId_en, currentWaypoint_st.actionIsWait_b);
      
      /* Do we need to wait for the end of the action */
      if (currentWaypoint_st.actionIsWait_b == true)
      {
        /* Set the state to action wait */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ACTION_WAIT;
      }
      else
      {
        /* If not, set the state to next waypoint */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
      }
      break;

    case TRAJECTORY_WAYPOINT_ACTION_WAIT:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Action wait?]");
      }
      /* Wait for the action_mgr to finish */
      if (ActionMgrGetState() == ACTION_MGR_STATE_DONE)
      {
        /* If finished, set the state to next waypoint */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
      }
      break;

    case TRAJECTORY_EMERGENCY_WAIT:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Emergency wait]");
      }
      // /* Should wait a few second, re-test obstacle */
      // if ( ObstacleSensorDetected() == false)
      // {
      //   if (TRAJECTORY_DEBUG)
      //   {
      //     Serial.println("[No more obstacle]");
      //   }
      //   /* No more, re process current waypoint */
      //   trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_PROCESS;
      // }
      // else
      // {
      //   /* Still here, next state of emergency */
      //   //trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_1ST_ROTATION;
      //   /* For now, we will wait only */
      //   trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_WAIT;
      //   /* TODO replace the next four step with a computation of 2 or 3 WP, or first 3 relative moveOrders to insert in the WP file */
      //   /* And go to Waypoint Next */
      // }
      /* TODO compute waypoints according to position on table */
      WaypointFileAtPosition(&trajectoryWaypointsFile_st_g, trajectoryMgrWaypointObstacleAvoidance_st_g[0], 0);
      WaypointFileAtPosition(&trajectoryWaypointsFile_st_g, trajectoryMgrWaypointObstacleAvoidance_st_g[1], 1);
      WaypointFileAtPosition(&trajectoryWaypointsFile_st_g, trajectoryMgrWaypointObstacleAvoidance_st_g[2], 2);
      WaypointFileAtPosition(&trajectoryWaypointsFile_st_g, trajectoryMgrWaypointObstacleAvoidance_st_g[3], 3);
      /* Refile the current Waypoint */
      WaypointFileAtPosition(&trajectoryWaypointsFile_st_g, currentWaypoint_st, 4);
      /* Load next Waypoint */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
      break;

    case TRAJECTORY_WAYPOINT_GOAL_REACHED:
      if (TRAJECTORY_DEBUG)
      {
        if (trajectoryMgrWaypointReachedDbg_g == false)
        {
          Serial.println("[Goal Reached]");
          trajectoryMgrWaypointReachedDbg_g = true;
        }
        else
        {
          Serial.println();
        }
      }
      break;

    default:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println();
      }
      break;
  }

}

/******************************************************************************
   Private functions definitions
 ******************************************************************************/

bool Push(WaypointPile_t **wpPile, moveOrder_t moveOrder_st)
{
  bool result_b = false;

  WaypointPile_t *element = (WaypointPile_t*)malloc(sizeof(WaypointPile_t));
  if(element) 
    result_b = true;     /* Si l'allocation a reussi. */
  element->moveOrder_st = moveOrder_st;
  element->prec = *wpPile;
  *wpPile = element;     /* Le pointeur pointe sur le dernier élément. */

  return result_b;
}

moveOrder_t Pop(WaypointPile_t **wpPile)
{
  moveOrder_t moveOrder_st;
  WaypointPile_t *tmp;
  //if(!*wpPile) 
    //return -1;     /* Retourne -1 si la pile est vide. */
  tmp = (*wpPile)->prec;
  moveOrder_st = (*wpPile)->moveOrder_st;
  free(*wpPile);
  *wpPile = tmp;       /* Le pointeur pointe sur le dernier élément. */
  return moveOrder_st;     /* Retourne la valeur soutirée de la pile. */
}

bool WaypointFile(WaypointPile_t **wpFile, moveOrder_t moveOrder_st)
{
  bool result_b = false;

  WaypointPile_t *element = (WaypointPile_t*)malloc(sizeof(WaypointPile_t));
  if(element) 
    result_b = true;     /* Si l'allocation a reussi. */

  element->moveOrder_st = moveOrder_st;
  element->prec = NULL;

  if(*wpFile != NULL)
  {
    /* Si la file n'est pas vide, on crée une file tmp */
    WaypointPile_t *tmp = *wpFile;

    /* On chercher l'élément au bout */
    while (tmp->prec != NULL)
    {
      tmp = tmp->prec;
    }
    /* On fait pointer cet élément au bout vers le nouvel élement */
    tmp->prec = element;
  }
  else
  {
    /*Si la file est vide */
    *wpFile = element;
  }  
  return result_b;
}

bool WaypointFileAtPosition(WaypointPile_t **wpFile, moveOrder_t moveOrder_st, uint16_t position_u16)
{
  bool result_b = false;

  WaypointPile_t *element = (WaypointPile_t*)malloc(sizeof(WaypointPile_t));
  if(element) 
    result_b = true;     /* Si l'allocation a reussi. */

  /* On stocke le modeOrder ici */
  element->moveOrder_st = moveOrder_st;

  if (position_u16 == 0)
  {
    /* L'élément arrive en zéro comme un push */
    element->prec = *wpFile;
    *wpFile = element;
    result_b = true;
  }
  else
  {
    /* Si la file n'est pas vide */
    if(*wpFile != NULL)
    {
      /* Sinon on crée deux files tmp */
      WaypointPile_t *tmpPrevious = *wpFile;
      WaypointPile_t *tmp = *wpFile;                                           

      uint16_t index_u16 = 0;
      if (WaypointFileGetLength(*wpFile) <= position_u16)
      {
        for (uint16_t index_u16 = 0; index_u16 < position_u16; index_u16++)
        {
          tmpPrevious = tmp;
          tmp = tmp->prec;
          //index_u16++;
        }
        /* On fait pointer cet élément vers le tmp */
        element->prec = tmp;
        /* Et le tmpPrevious vers cet élément */
        tmpPrevious->prec = element;
      }
      else
      {
        /* File pas assez longue, mettre quad même à la fin? */
        Serial.println("File not long enough, impossible.");
        result_b = false;
      }
    }
    else
    {
      /* File vide, mettre au début? */
      Serial.println("File is null, impossible.");
      result_b = false;
    } 
  }
  return result_b;
}

moveOrder_t WaypointUnfile(WaypointPile_t **wpFile)
{
  moveOrder_t moveOrderUnfiled_st;

  /* On vérifie s'il y a quelque chose à défiler */
  if (*wpFile != NULL)
  {
    /* Si la file n'est pas vide, on crée une file tmp */
    WaypointPile_t *tmp = (*wpFile)->prec;
    /* On récupère la donnée */
    moveOrderUnfiled_st = (*wpFile)->moveOrder_st;
    /* On efface l'élément récupéré */
    free(*wpFile);
    *wpFile = NULL;
    /* On fait pointer la file vers le prochain élément */
    *wpFile = tmp;
  }
  return moveOrderUnfiled_st;
}

void WaypointFileClear(WaypointPile_t **wpPile)
{
  WaypointPile_t *tmp;
  while(*wpPile)
  {
    tmp = (*wpPile)->prec;
    free(*wpPile);
    *wpPile = tmp;
  }
}

int WaypointFileGetLength(WaypointPile_t *wpPile)
{
  int n=0;
  while(wpPile)
  {
    n++;
    wpPile = wpPile->prec;
  }
  return n;
}

void WaypointFileView(WaypointPile_t *wpPile)
{
  uint8_t nb_u8 = 0;
  Serial.print("TrajMgr|");
  while(wpPile != NULL)
  {
    TrajectoryMgrWaypointPrint(wpPile->moveOrder_st, nb_u8);
    nb_u8++;
    wpPile = wpPile->prec;
  }
}

void TrajectoryMgrWaypointPrint(moveOrder_t moveOrder_st, uint8_t nb_u8)
{
  Serial.print("Move order nb : ");
  Serial.print(nb_u8);
  Serial.print("|move Id : ");
  Serial.print(moveOrder_st.moveId_en);
  Serial.print(", x : ");
  Serial.print(moveOrder_st.coordXMm_d);
  Serial.print(", y : ");
  Serial.print(moveOrder_st.coordYMm_d);
  Serial.print(", angle : ");
  Serial.print(moveOrder_st.coordThetaDeg_d);
  Serial.print(", direction : ");
  Serial.print(moveOrder_st.direction_b);
  Serial.print(", speed : ");
  Serial.print(moveOrder_st.speed_d);
  Serial.print(", accel : ");
  Serial.print(moveOrder_st.accel_d);
  Serial.print(", endState : ");
  Serial.print(moveOrder_st.endState_en);
  Serial.print(", pause : ");
  Serial.print(moveOrder_st.waitingTimeMs_u32);
  Serial.print(", obstacle : ");
  Serial.print(moveOrder_st.obstacleSensorEnable_b);
  Serial.print(", action : ");
  Serial.print(moveOrder_st.actionId_en);
  Serial.print(", wait end action : ");
  Serial.print(moveOrder_st.actionIsWait_b);
  Serial.println();
}
