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
#define TRAJECTORY_DEBUG            false
#define COLOR_DEBUG                 false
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

moveOrder_t moveOrderGoal_st_g;

double orientationToGoDeg_d_g;
double distanceToGoMm_d_g;
double orientationFinalToGoDeg_d_g;

bool trajectoryMgrWaypointReachedDbg_g;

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
  trajectoryMgrWaypointReachedDbg_g = false;
 
  orientationToGoDeg_d_g = 0.0;
  distanceToGoMm_d_g = 0.0;
  orientationFinalToGoDeg_d_g = 0.0;
}

// void TrajectoryNewTrajectory()
// {
//   trajectoryIndex_u8 = 0;
// }

void TrajectoryNewMoveOrder(moveOrder_t moveOrder_st)
{
  trajectoryMgrWaypointReachedDbg_g = false;

  orientationToGoDeg_d_g = 0.0;
  distanceToGoMm_d_g = 0.0;
  orientationFinalToGoDeg_d_g = 0.0;

  double xMilliMeterActual = 0.0;
  double yMilliMeterActual = 0.0;
  double thetaDegActual = 0.0;

  double distanceWaypoint = 0.0;
  double orientationWaypoint = 0.0;

  if (TRAJECTORY_DEBUG) {
    Serial.print("TrajMgr|Time : ");
    Serial.print(MatchMgrGetElapsedTimeS());
    Serial.print("s");
  }

  /* Get the new move order, only if previous goal achieved, sets the goal */
  moveOrderGoal_st_g = moveOrder_st;

  /* Determine if it is a relative move or a x,y,theta move */
  switch (moveOrderGoal_st_g.moveId_en)
  {
    case MOVEMENT_ID_ABSOLUTE:
      /* Get the actual x y theta */
      xMilliMeterActual = OdometryGetXMilliMeter();
      yMilliMeterActual = OdometryGetYMilliMeter();
      thetaDegActual = OdometryGetThetaRad() * RAD_TO_DEG;

      /* Determine if a straight line is ok or not */
      /* if not, determine waypoints and add them in a file (fifo) */

      /* if yes, compute distance and orientation */
      distanceWaypoint = pythagoraCalculation(xMilliMeterActual, yMilliMeterActual, moveOrderGoal_st_g.coordXMm_d, moveOrderGoal_st_g.coordYMm_d, true);
      orientationWaypoint = pythagoraCalculation(xMilliMeterActual, yMilliMeterActual, moveOrderGoal_st_g.coordXMm_d, moveOrderGoal_st_g.coordYMm_d, false);

      /* Forward move*/
      if (moveOrderGoal_st_g.direction_b == true)
      {
        orientationToGoDeg_d_g = orientationWaypoint - thetaDegActual;
        distanceToGoMm_d_g = distanceWaypoint;
        orientationFinalToGoDeg_d_g = moveOrderGoal_st_g.coordThetaDeg_d - orientationWaypoint; // necessary?
      }
      else /* Backward move */
      {
        orientationToGoDeg_d_g = (orientationWaypoint - thetaDegActual) + 180.0;
        distanceToGoMm_d_g = -distanceWaypoint;
        orientationFinalToGoDeg_d_g = (moveOrderGoal_st_g.coordThetaDeg_d - orientationWaypoint) - 180.0;
      }

      /* If rotation more than 180°, go the other way */
      if (orientationToGoDeg_d_g > 180.0 )
      {
        orientationToGoDeg_d_g = orientationToGoDeg_d_g - 360.0;
      }
      /* If rotation less than -180°, go the other way */
      if (orientationToGoDeg_d_g < -180.0 )
      {
        orientationToGoDeg_d_g = orientationToGoDeg_d_g + 360.0;
      }

      /* If rotation more than 180°, go the other way */
      if (orientationFinalToGoDeg_d_g > 180.0 )
      {
        orientationFinalToGoDeg_d_g = orientationFinalToGoDeg_d_g - 360.0;
      }
      /* If rotation less than -180°, go the other way */
      if (orientationFinalToGoDeg_d_g < -180.0 )
      {
        orientationFinalToGoDeg_d_g = orientationFinalToGoDeg_d_g + 360.0;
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
        Serial.print(moveOrderGoal_st_g.coordXMm_d);
        Serial.print("mm, y=");
        Serial.print(moveOrderGoal_st_g.coordYMm_d);
        Serial.print("mm, theta=");
        Serial.print(moveOrderGoal_st_g.coordThetaDeg_d);
        Serial.print("°. It is a ");
        if (moveOrderGoal_st_g.direction_b == true)
          Serial.print("forward move ");
        else
          Serial.print("backward move ");
        Serial.print("at ");
        Serial.print(moveOrderGoal_st_g.speed_d);
        Serial.print(" m.s, accel ");
        Serial.print(moveOrderGoal_st_g.accel_d);
        Serial.print("mm.s-2. \nThis means I need to rotate : ");
        Serial.print(orientationToGoDeg_d_g);
        Serial.print("°, to move : ");
        Serial.print(distanceToGoMm_d_g);
        Serial.print("mm, ");
        if (moveOrderGoal_st_g.coordThetaDeg_d == 361.0)
        {
          Serial.print("with no final alignement.");
        } else
        {
          Serial.print("and finally to rotate : ");
          Serial.print(orientationFinalToGoDeg_d_g);
          Serial.print("°.");
        }
        Serial.print("\n        End move condition of ");
        Serial.print(moveOrderGoal_st_g.endState_en);
        Serial.print(" and suppl pause of time of ");
        Serial.print(moveOrderGoal_st_g.waitingTimeMs_u32);
        Serial.println("ms.");
      }
      break;

    case MOVEMENT_ID_RELATIVE:
      /* Get the first coord as the distance to move and the orientation*/
      distanceToGoMm_d_g = moveOrderGoal_st_g.coordXMm_d;
      orientationFinalToGoDeg_d_g = moveOrderGoal_st_g.coordThetaDeg_d;

      /* Go to aim state */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GO_TO;

      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[New Order] Relative, I need to move ");
        Serial.print(distanceToGoMm_d_g);
        Serial.print("mm, or to rotate ");
        Serial.print(orientationFinalToGoDeg_d_g);
        Serial.print("°. End move condition of ");
        Serial.print(moveOrderGoal_st_g.endState_en);
        Serial.print(" and suppl pause of time of ");
        Serial.print(moveOrderGoal_st_g.waitingTimeMs_u32);
        Serial.println("ms.");
      }
      break;
    
    case MOVEMENT_ID_RESET_COORD:
      /* If the coord is not NO_RESET, reset corresponding coord to the given value */
      PositionMgrStop();
      if (moveOrderGoal_st_g.coordXMm_d != NO_RESET)
        OdometrySetXMilliMeter(moveOrderGoal_st_g.coordXMm_d);
      if (moveOrderGoal_st_g.coordYMm_d != NO_RESET)
        OdometrySetYMilliMeter(moveOrderGoal_st_g.coordYMm_d);
      if (moveOrderGoal_st_g.coordThetaDeg_d != NO_RESET)
        OdometrySetThetaDeg(moveOrderGoal_st_g.coordThetaDeg_d);
      PositionMgrStart();

      /* moveOrder treated, so state reached */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_REACHED;
      
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[New Order] Reset, I need to reset");
        if (moveOrderGoal_st_g.coordXMm_d != NO_RESET)
        {
          Serial.print(" x to ");
          Serial.print(moveOrderGoal_st_g.coordXMm_d);
        }
        if (moveOrderGoal_st_g.coordYMm_d != NO_RESET)
        {
          Serial.print(" y to ");
          Serial.print(moveOrderGoal_st_g.coordYMm_d);
        }
        if (moveOrderGoal_st_g.coordThetaDeg_d != NO_RESET)
        {
          Serial.print(" theta to ");
          Serial.print(moveOrderGoal_st_g.coordThetaDeg_d);
        }
        Serial.println(".");
      }
      break;
    
    default:
      break;
  }

  /* Start or stop the obstacle sensor */
  if (moveOrderGoal_st_g.obstacleSensorEnable_b == true)
  {
    ObstacleSensorStart();
  }
  else
  {
    ObstacleSensorStop();
  }
}

/**
   @brief     This function define the differents trajectory


   @param     

   @result    none

*/
void Trajectory()
{
  if (TRAJECTORY_DEBUG) {
    Serial.print("TrajMgr|Time : ");
    Serial.print(MatchMgrGetElapsedTimeS());
    Serial.print("s");
    //Serial.print(", Waypoint state : ");

    /*switch (trajectoryMgrWaypointState_en_g)
    {
      case TRAJECTORY_WAYPOINT_NONE:
        Serial.print("None");
        break;
      case TRAJECTORY_WAYPOINT_AIM:
        Serial.print("Aim");
        break;
      case TRAJECTORY_WAYPOINT_GO_TO:
        Serial.print("Advance");
        break;
      case TRAJECTORY_WAYPOINT_ROTATION:
        Serial.print("Fin Rot");
        break;
      case TRAJECTORY_WAYPOINT_SUPP_DELAY:
        Serial.print("Attente finale");
        break;
      case TRAJECTORY_EMERGENCY_WAIT:
        Serial.print("Emergency wait!");
        break;     
      case TRAJECTORY_EMERGENCY_1ST_ROTATION:
        Serial.print("Em 1st rotation");
        break;
      case TRAJECTORY_EMERGENCY_1ST_TRANSLATION:
        Serial.print("Em 1st translation");
        break;
      case TRAJECTORY_EMERGENCY_2ND_ROTATION:
        Serial.print("Em 2nd rotation");
        break;
      case TRAJECTORY_EMERGENCY_2ND_TRANSLATION:
        Serial.print("Em 2nd translation");
        break;
      case TRAJECTORY_WAYPOINT_ACTION:
        Serial.print("Action to do");
        break;
      case TRAJECTORY_WAYPOINT_ACTION_WAIT:
        Serial.print("Action waiting");
        break;
      case TRAJECTORY_WAYPOINT_REACHED:
        Serial.print("Waypoint reached");
        break;
      default:
        Serial.print("default");
        break;
    }*/
    //Serial.println();
  }

  switch (trajectoryMgrWaypointState_en_g)
  {
    case TRAJECTORY_WAYPOINT_NONE:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[No state]");
      }

    case TRAJECTORY_WAYPOINT_AIM:
      /* First align with target */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Aiming] ");
        Serial.println(orientationToGoDeg_d_g);
      }
      /*switch (MatchMgrGetColor())
      {
        case MATCH_COLOR_NONE:
          break;

        case MATCH_COLOR_YELLOW:
          if (MatchMgrGetEventWaitforEndState() == true )
          {
            MatchMgrResetEventWaitforEndState();
            Serial.println("Event Wait for End loaded");
            xMilliMeterWaypoint = WaitingYellowPose_t.x;
            yMilliMeterWaypoint = WaitingYellowPose_t.y;
            thetaDegWaypoint = WaitingYellowPose_t.theta;
            directionWaypoint_b = WaitingYellowPose_t.direction;
            obstacleSensorEnable_b = WaitingYellowPose_t.obstacleSensorEnable;
            waitingTimeMs_u32 = WaitingYellowPose_t.waitingTimeMs_u32;
            actionId_en = WaitingYellowPose_t.actionId_en;
            actionIsWait_b = WaitingYellowPose_t.actionIsWait_b;
              nbMovement = 1;

          }

          if (MatchMgrGetEventEndzoneState() == true )
          {
            MatchMgrResetEventEndzoneState();
            Serial.println("Event Wait for End loaded");
            xMilliMeterWaypoint = EndZoneYellowPose_t.x;
            yMilliMeterWaypoint = EndZoneYellowPose_t.y;
            thetaDegWaypoint = EndZoneYellowPose_t.theta;
            directionWaypoint_b = EndZoneYellowPose_t.direction;
            obstacleSensorEnable_b = EndZoneYellowPose_t.obstacleSensorEnable;
            waitingTimeMs_u32 = EndZoneYellowPose_t.waitingTimeMs_u32;
            actionId_en = EndZoneYellowPose_t.actionId_en;
            actionIsWait_b = EndZoneYellowPose_t.actionIsWait_b;
            nbMovement = 1;
          }
          break;

        case MATCH_COLOR_BLUE:
          if (MatchMgrGetEventWaitforEndState() == true )
          {
            MatchMgrResetEventWaitforEndState();
            Serial.println("Event Wait for End loaded");
            xMilliMeterWaypoint = WaitingBluePose_t.x;
            yMilliMeterWaypoint = WaitingBluePose_t.y;
            thetaDegWaypoint = WaitingBluePose_t.theta;
            directionWaypoint_b = WaitingBluePose_t.direction;
            obstacleSensorEnable_b = WaitingBluePose_t.obstacleSensorEnable;
            waitingTimeMs_u32 = WaitingBluePose_t.waitingTimeMs_u32;
            actionId_en = WaitingBluePose_t.actionId_en;
            actionIsWait_b = WaitingBluePose_t.actionIsWait_b;
            nbMovement = 1;
          }

          if (MatchMgrGetEventEndzoneState() == true )
          {
            MatchMgrResetEventEndzoneState();
            Serial.println("Event Wait for End loaded");
            xMilliMeterWaypoint = EndZoneBluePose_t.x;
            yMilliMeterWaypoint = EndZoneBluePose_t.y;
            thetaDegWaypoint = EndZoneBluePose_t.theta;
            directionWaypoint_b = EndZoneBluePose_t.direction;
            obstacleSensorEnable_b = EndZoneBluePose_t.obstacleSensorEnable;
            waitingTimeMs_u32 = EndZoneBluePose_t.waitingTimeMs_u32;
            actionId_en = EndZoneBluePose_t.actionId_en;
            actionIsWait_b = EndZoneBluePose_t.actionIsWait_b;
            nbMovement = 1;
          }
          break;
      }*/

      /* Do the aim */
      PositionMgrGotoOrientationDegree(orientationToGoDeg_d_g, moveOrderGoal_st_g.speed_d, moveOrderGoal_st_g.accel_d);
      /* Set the state to Go to */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GO_TO;
      break;

    case TRAJECTORY_WAYPOINT_GO_TO:
      /* Then go to waypoint */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Advance] ");
        Serial.println(distanceToGoMm_d_g);
      }
      /* Do the Go to */
      PositionMgrGotoDistanceMilliMeter(distanceToGoMm_d_g, true, moveOrderGoal_st_g.speed_d, moveOrderGoal_st_g.accel_d);
      /* Set the state to Rotation, if alignement is required */
      if (moveOrderGoal_st_g.coordThetaDeg_d != 361.0)
      {
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ROTATION;
      }
      else
      {
        /* Set waiting state */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;

        if (DEBUG_SIMULATION)
        {
          OdometrySetXMilliMeter(moveOrderGoal_st_g.coordXMm_d);
          OdometrySetYMilliMeter(moveOrderGoal_st_g.coordYMm_d);
          OdometrySetThetaDeg((OdometryGetThetaRad() * 180.0 / PI) + orientationToGoDeg_d_g);
        }
      }
      break;

    case TRAJECTORY_WAYPOINT_ROTATION:
      /* Then align with target orientation */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Final rotation] ");
        Serial.println(orientationFinalToGoDeg_d_g);
      }
      /* Do the Rotation */
      PositionMgrGotoOrientationDegree(orientationFinalToGoDeg_d_g, moveOrderGoal_st_g.speed_d, moveOrderGoal_st_g.accel_d);
      /* Set waiting state */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_END_STATE;

      if (DEBUG_SIMULATION)
      {
        OdometrySetXMilliMeter(moveOrderGoal_st_g.coordXMm_d);
        OdometrySetYMilliMeter(moveOrderGoal_st_g.coordYMm_d);
        OdometrySetThetaDeg(moveOrderGoal_st_g.coordThetaDeg_d);
      }
      break;

    case TRAJECTORY_WAYPOINT_END_STATE:
      /* If the position mgr reached the wanted end state, proceed */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[End state] waiting for ");
        Serial.println(moveOrderGoal_st_g.endState_en);
      }
      if (PositionMgrGetState() == moveOrderGoal_st_g.endState_en)
      {
        if ( (PositionMgrGetState() == POSITION_STATE_BLOCKED) && (MatchMgrGetState() == MATCH_STATE_BORDER_ADJUST) )
        {
          /* Set state to stopped, this is specific to calibration moves */
          PositionMgrSetState(POSITION_STATE_STOPPED);
          PositionMgrStop();
          PositionMgrStart();
        }
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_SUPP_DELAY;
      }
      
    case TRAJECTORY_WAYPOINT_SUPP_DELAY:
      /* Test if it needs to wait */
      if (moveOrderGoal_st_g.waitingTimeMs_u32 != 0)
      {
        MatchMgrSetWaitingTimer(moveOrderGoal_st_g.waitingTimeMs_u32);
      }
      if ( moveOrderGoal_st_g.actionId_en != ACTION_MGR_ID_NONE)
      {
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ACTION;
      }
      else
      {
        /* Set the state to next point */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_REACHED;
      }
      break;
    
    case TRAJECTORY_WAYPOINT_ACTION:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Action to do?]");
      }
      /* Do the action with wait or not */
      ActionMgrSetNextAction(moveOrderGoal_st_g.actionId_en, moveOrderGoal_st_g.actionIsWait_b);
      /* Set the state to next point */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_ACTION_WAIT;
      break;

    case TRAJECTORY_WAYPOINT_ACTION_WAIT:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Action wait?]");
      }
      /* Wait for the action_mgr to finish */
      if ( ActionMgrGetState() == ACTION_MGR_STATE_DONE )
      {
        /* Set the state to next point */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_REACHED;
      }
      break;

    case TRAJECTORY_EMERGENCY_WAIT:
      if (TRAJECTORY_DEBUG)
      {
        Serial.println("[Emergency wait]");
      }
      /* Should wait a few second, re-test obstacle */
      if ( ObstacleSensorDetected() == false)
      {
        if (TRAJECTORY_DEBUG)
        {
          Serial.println("[No more obstacle]");
        }
        /* No more, re load waypoint */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_AIM;
      }
      else
      {
        /* Still here, next state of emergency */
        //trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_1ST_ROTATION;
        /* For now, we will wait only */
        trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_WAIT;
      }
      break;

    case TRAJECTORY_EMERGENCY_1ST_ROTATION:
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Emergency move] ");
      }
      /* Get color to determine the emergency rotation sign*/
      double colorSide;
      if (MatchMgrGetColor() == MATCH_COLOR_BLUE)
      {
        colorSide = 1.0;
        if (COLOR_DEBUG) {
          Serial.print("colorSide Blue :");
          Serial.println(colorSide);
        }
      }
      else
      {
        colorSide = -1.0;
        if (COLOR_DEBUG) {
          Serial.print("colorSide Yellow:");
          Serial.println(colorSide);
        }
      }
      /* Do not return in emergency */
      ObstacleSensorStop();
      /* Rotation */
      PositionMgrGotoOrientationDegree(colorSide * TRAJECTORY_EMERGENCY_1ST_ROTATION_DEG, VITESSE_SLOW, ACCELERATION_SLOW);
      /* Next state of emergency */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_1ST_TRANSLATION;
      break;

    case TRAJECTORY_EMERGENCY_1ST_TRANSLATION:
      /* Reenable */
      ObstacleSensorStart();
      /* Translation */
      PositionMgrGotoDistanceMilliMeter(TRAJECTORY_EMERGENCY_1ST_TRANSLATION_MM, true, VITESSE_SLOW, ACCELERATION_SLOW);
      /* Return to load actual point */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_2ND_ROTATION;
      break;

    case TRAJECTORY_EMERGENCY_2ND_ROTATION:
      /* Rotation inverse */
      PositionMgrGotoOrientationDegree(colorSide * (-TRAJECTORY_EMERGENCY_2ND_ROTATION_DEG), VITESSE_SLOW, ACCELERATION_SLOW);
      /* Next state of emergency */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_2ND_TRANSLATION;
      break;

    case TRAJECTORY_EMERGENCY_2ND_TRANSLATION:
      /* Translation */
      PositionMgrGotoDistanceMilliMeter(TRAJECTORY_EMERGENCY_2ND_TRANSLATION_MM, true, VITESSE_SLOW, ACCELERATION_SLOW);
      /* Return to load actual point */
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_AIM;
      break;

    case TRAJECTORY_WAYPOINT_REACHED:
      if (TRAJECTORY_DEBUG)
      {
        if (trajectoryMgrWaypointReachedDbg_g == false)
        {
          Serial.println("[Waypoint Reached]");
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
      case POSITION_STATE_STOPPED:
        /* Next move */
        //Serial.println("Next move");
        if ((PositionMgrGetEmergencyState() == true) && (trajectoryMgrWaypointState_en_g != TRAJECTORY_EMERGENCY_WAIT) )
        {
          Serial.println("Stopped Emergency!");
          ObstacleSensorStop();
          trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_WAIT;
          MatchMgrSetWaitingTimer(1000);
          PositionMgrSetEmergencyState(false);
          ObstacleSensorStart();
        }
        Trajectory();
        break;

      default:
        break;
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

TrajectoryMgrWaypointState TrajectoryMgrGetState()
{
  return trajectoryMgrWaypointState_en_g;
}

// void TrajectoryMgrCalibTrajectory()
// {
//   static uint8_t trajectoryIndex_u8 = 0;

//   switch (PositionMgrGetState())
//   {
//     case POSITION_STATE_NONE:
//       /* No state */
//       //Serial.println("No state");
//       break;

//     case POSITION_STATE_MOVING:
//       /* Nothing to do */
//       //Serial.println("Traj loop : Moving");
//       break;

//     case POSITION_STATE_STOPPED:
//       /* Next move */
//       Serial.print("Traj loop : Next move, index : ");
//       Serial.println(trajectoryIndex_u8);
//       /* Start sequence */
//       TrajectoryCalibrateBorder(trajectoryIndex_u8);
//       /* To calibrate the distance instead */
//       //TrajectoryCalibrateDistance(1000.0);
//       /* To calibrate the rotation instead */
//       //TrajectoryCalibrateRotation(3600.0);
//       /* To calibrate with the square method */
//       //TrajectoryCalibrateSquare(trajectoryIndex_u8, 1000.0);
//       /* Increment the sequence index */
//       if (trajectoryIndex_u8 < 255)
//       {
//         trajectoryIndex_u8++;
//       }
//       else
//       {
//         trajectoryIndex_u8 = 255;
//       }
//       break;

//     case POSITION_STATE_EMERGENCY_ACTIVATED:
//       /* What to do ?*/
//       //Serial.println("Emergency");
//       break;
    
//     case POSITION_STATE_BLOCKED:
//       /* Set state to stopped, this is specific to calibration moves */
//       PositionMgrSetState(POSITION_STATE_STOPPED);
//       PositionMgrStop();
//       PositionMgrStart();
//       break;

//     default:
//       break;
//   }
// }

// void TrajectoryMgrMainTrajectory()
// {
//   static uint8_t trajectoryIndex_u8 = 0;

//   /* According to the robot state, wait, go to next position or do evasion */
//   switch (PositionMgrGetState())
//   {
//     case POSITION_STATE_NONE:
//       /* No state */
//       //Serial.println("No state");
//       break;
//     case POSITION_STATE_MOVING:
//       /* Nothing to do */
//       //Serial.println("Moving");
//       break;
//     case POSITION_STATE_STOPPED:
//       /* Next move */
//       //Serial.println("Next move");
//       if ((PositionMgrGetEmergencyState() == true) && (trajectoryMgrWaypointState_en_g != TRAJECTORY_EMERGENCY_WAIT) )
//       {
//         Serial.println("Stopped Emergency!");
//         ObstacleSensorStop();
//         trajectoryMgrWaypointState_en_g = TRAJECTORY_EMERGENCY_WAIT;
//         MatchMgrSetWaitingTimer(1000);
//         PositionMgrSetEmergencyState(false);
//         ObstacleSensorStart();
//       }
//       Trajectory();
//       break;
//     default:
//       break;
//   }
// }

/**
   @brief     This function makes the robot do a calibration distance.


   @param     distance_d            Distance to go.

   @result    none

*/
void TrajectoryCalibrateDistance(double distance_d)
{
  static bool trajectoryFinished_b = false;

  if (trajectoryFinished_b == false)
  {
    PositionMgrGotoDistanceMilliMeter(distance_d, true, VITESSE_SLOW, ACCELERATION_SLOW);
    trajectoryFinished_b = true;
  }
}

/**
   @brief     This function makes the robot do a calibration rotation.


   @param     angle_d               Angle to go.

   @result    none

*/
void TrajectoryCalibrateRotation(double angle_d)
{
  static bool trajectoryFinished_b = false;
  double angleMult_d = 0;

  if (MatchMgrGetColor() == MATCH_COLOR_BLUE)
  {
    angleMult_d = 1.0;
  }
  else
  {
    angleMult_d = -1.0;
  }

  if (trajectoryFinished_b == false)
  {
    PositionMgrGotoOrientationDegree(angleMult_d * angle_d, VITESSE_SLOW, ACCELERATION_SLOW);
    trajectoryFinished_b = true;
  }
}

/**
   @brief     This function makes the robot do a calibration square.


   @param     trajectoryIndex_u8    Index used by the manager to determine which part of the trajectory it is on.

              squareSizeMm_d        Size in millimeters of the sides of the square.

              direction_b           Direction (true cw, false, ccw).

   @result    none

*/
void TrajectoryCalibrateSquare(uint8_t trajectoryIndex_u8, double squareSizeMm_d)
{
  static int8_t trajectoryIndexLast_i8 = -1;
  static bool trajectoryFinished_b = false;

  double angleDeg_d = 0;

  if (MatchMgrGetColor() == MATCH_COLOR_BLUE)
  {
    angleDeg_d = 90.0;
  }
  else
  {
    angleDeg_d = -90.0;
  }

  if ( (trajectoryIndex_u8 > trajectoryIndexLast_i8) && (trajectoryFinished_b == false) )
  {
    //Serial.print("Index : ");
    //Serial.print(trajectoryIndex_u8);

    switch (trajectoryIndex_u8)
    {
      case 0:
        //Serial.print(", Distance : 1m");
        PositionMgrGotoDistanceMilliMeter(squareSizeMm_d, true, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 1:
        //Serial.print(", Orientation : 90°");
        PositionMgrGotoOrientationDegree(angleDeg_d, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 2:
        //Serial.print(", Distance : 1m");
        PositionMgrGotoDistanceMilliMeter(squareSizeMm_d, true, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 3:
        //Serial.print(", Orientation : 90°");
        PositionMgrGotoOrientationDegree(angleDeg_d, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 4:
        //Serial.print(", Distance : 1m");
        PositionMgrGotoDistanceMilliMeter(squareSizeMm_d, true, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 5:
        //Serial.print(", Orientation : 90°");
        PositionMgrGotoOrientationDegree(angleDeg_d, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 6:
        //Serial.print(", Distance : 1m");
        PositionMgrGotoDistanceMilliMeter(squareSizeMm_d, true, VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 7:
        //Serial.print(", Orientation : 90°");
        PositionMgrGotoOrientationDegree(angleDeg_d,VITESSE_SLOW, ACCELERATION_SLOW);
        break;
      case 8:
        // trajectory over
        //LedAnimAllOff();
        //LedSetAnim(LED3_ID, ANIM_STATE_BREATH);
        trajectoryFinished_b = true;
      default:
        break;
    }
    trajectoryIndexLast_i8 = trajectoryIndex_u8;
  }
}

// /**
//    @brief     This function makes the robot do a calibration on the borders.


//    @param     none

//    @result    none

// */
// void TrajectoryCalibrateBorder(uint8_t trajectoryIndex_u8)
// {
//   static int8_t trajectoryIndexLast_i8 = -1;
//   static bool trajectoryFinished_b = false;


//   if ( (trajectoryIndex_u8 > trajectoryIndexLast_i8) && (trajectoryFinished_b == false) )
//   {
//     if (TRAJECTORY_DEBUG == true)
//     {
//       Serial.print("Before border Calib Index : ");
//       Serial.print(trajectoryIndex_u8);
//       Serial.print(", I am at point x=");
//       Serial.print(OdometryGetXMilliMeter());
//       Serial.print("mm, y=");
//       Serial.print(OdometryGetYMilliMeter());
//       Serial.print("mm, theta=");
//       Serial.print(OdometryGetThetaRad() * RAD_TO_DEG);
//       Serial.println("°");
//     }

//     switch (trajectoryIndex_u8)
//     {
//       case 0:
//         /* Reset the angle according to init pos */
//         PositionMgrStop();
//         if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//         { 
//           OdometrySetThetaDeg(-90.0);
//         }
//         else
//         {
//           OdometrySetThetaDeg(-90.0);
//         }
//         PositionMgrStart();
        
//         /* Move backwards until border, with no pids */
//         PositionMgrSetOrientationControl(true);
//         PositionMgrGotoDistanceMilliMeter(-150.0, true, VITESSE_PROXI, ACCELERATION_PROXI);
//         break;

//       case 1:
//         /* Reset the y coordinate, and the theta orientation */
//         if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//         {
//           PositionMgrStop();
//           OdometrySetYMilliMeter(2000.0 - ROBOT_BACKWIDTH);
//           OdometrySetThetaDeg(-90.0);
//           PositionMgrStart();
//           /* Move forward X cm */
//           PositionMgrSetOrientationControl(true);
//           PositionMgrGotoDistanceMilliMeter(2000.0 - MATCH_START_POSITION_Y - ROBOT_BACKWIDTH, true, VITESSE_PROXI, ACCELERATION_PROXI);
//         }
//         else
//         {
//           PositionMgrStop();
//           OdometrySetYMilliMeter(2000.0 - ROBOT_BACKWIDTH);
//           OdometrySetThetaDeg(-90.0);
//           PositionMgrStart();
//           /* Move forward X cm */
//           PositionMgrSetOrientationControl(true);
//           PositionMgrGotoDistanceMilliMeter(2000.0 - MATCH_START_POSITION_Y - ROBOT_BACKWIDTH, true, VITESSE_PROXI, ACCELERATION_SLOW);
//         }
//         break;

//       case 2:
//         /* Rotate Ccw or Cw ? */
//         if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//         {
//           PositionMgrGotoOrientationDegree(90.0, VITESSE_SLOW, ACCELERATION_SLOW);
//         }
//         else
//         {
//           PositionMgrGotoOrientationDegree(-90.0, VITESSE_SLOW, ACCELERATION_SLOW);
//         }
//         break;

//       case 3:
//         /* Move backwards until border */
//         PositionMgrSetOrientationControl(true);
//         PositionMgrGotoDistanceMilliMeter(-150.0, true, VITESSE_PROXI, ACCELERATION_PROXI);
//         break;

//       case 4:
//         /* Reset the y coordinate */
//         if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//         {
//           PositionMgrStop();
//           OdometrySetXMilliMeter(ROBOT_BACKWIDTH);
//           OdometrySetThetaDeg(0.0);
//           PositionMgrStart();
//           /* Move forward */
//           PositionMgrSetOrientationControl(true);
//           PositionMgrGotoDistanceMilliMeter(MATCH_START_POSITION_X_YELLOW - ROBOT_BACKWIDTH, true, VITESSE_SLOW, ACCELERATION_SLOW);
//         }
//         else
//         {
//           PositionMgrStop();
//           OdometrySetXMilliMeter(3000.0 - ROBOT_BACKWIDTH);
//           OdometrySetThetaDeg(180.0);
//           PositionMgrStart();
//           /* Move forward */
//           PositionMgrSetOrientationControl(true);
//           PositionMgrGotoDistanceMilliMeter(3000.0 - MATCH_START_POSITION_X_BLUE - ROBOT_BACKWIDTH, true, VITESSE_SLOW, ACCELERATION_SLOW);
//         }
//         /* Finished */

//         // /* Great Hack */
//         // if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//         // {
//         //   OdometrySetXMilliMeter(MATCH_START_POSITION_X_YELLOW);
//         // }
//         // else
//         // {
//         //   OdometrySetXMilliMeter(3000.0 - MATCH_START_POSITION_X_BLUE);
//         // }
//         // //OdometrySetYMeter(MATCH_START_POSITION_Y);
//         // OdometrySetThetaDeg(-90.0);

//         trajectoryFinished_b = true;
//         trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_REACHED;
//         MatchMgrSetState(MATCH_STATE_READY);

//         if (DEBUG_SIMULATION)
//         {
//           if ( MatchMgrGetColor() == MATCH_COLOR_YELLOW)
//           {
//             OdometrySetXMilliMeter(MATCH_START_POSITION_X_YELLOW);
//             OdometrySetYMilliMeter(MATCH_START_POSITION_Y);
//           }
//           else
//           {
//             OdometrySetXMilliMeter(3000.0 - MATCH_START_POSITION_X_BLUE);
//             OdometrySetYMilliMeter(MATCH_START_POSITION_Y);
//           }
//           //OdometrySetThetaDeg(MATCH_START_POSITION_THETA);
//         }
//         break;

//       default:
//         break;
//     }
//     if (TRAJECTORY_DEBUG == true)
//     {
//       Serial.print("After border Calib Index : ");
//       Serial.print(trajectoryIndex_u8);
//       Serial.print(", I am at point x=");
//       Serial.print(OdometryGetXMilliMeter());
//       Serial.print("mm, y=");
//       Serial.print(OdometryGetYMilliMeter());
//       Serial.print("mm, theta=");
//       Serial.print(OdometryGetThetaRad() * RAD_TO_DEG);
//       Serial.println("°");
//     }
//   }
// }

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

moveOrder_t WaypointUnFile(WaypointPile_t **wpFile)
{
  moveOrder_t poseUnfiled_st;

  /* On vérifie s'il y a quelque chose à défiler */
  if ((*wpFile)->prec != NULL)
  {
    WaypointPile_t *elementDefile = (*wpFile)->prec;
    poseUnfiled_st = elementDefile->moveOrder_st;
    (*wpFile)->prec = elementDefile->prec;
    free(elementDefile);
  }
  return poseUnfiled_st;
}

void Clear(WaypointPile_t **wpPile)
{
  WaypointPile_t *tmp;
  while(*wpPile)
  {
    tmp = (*wpPile)->prec;
    free(*wpPile);
    *wpPile = tmp;
  }
}

int Length(WaypointPile_t *wpPile)
{
  int n=0;
  while(wpPile)
  {
    n++;
    wpPile = wpPile->prec;
  }
  return n;
}

void View(WaypointPile_t *wpPile)
{
  uint8_t nb_u8 = 0;
  while(wpPile != NULL)
  {
    Serial.print("RobotMgr|Pile Move Order nb :");
    Serial.print(nb_u8);
    Serial.print(", move Id :");
    Serial.print(wpPile->moveOrder_st.moveId_en);
    Serial.print(", x : ");
    Serial.print(wpPile->moveOrder_st.coordXMm_d);
    Serial.print(", y : ");
    Serial.print(wpPile->moveOrder_st.coordYMm_d);
    Serial.print(", angle : ");
    Serial.print(wpPile->moveOrder_st.coordThetaDeg_d);
    Serial.print(", direction : ");
    Serial.print(wpPile->moveOrder_st.direction_b);
    Serial.print(", speed : ");
    Serial.print(wpPile->moveOrder_st.speed_d);
    Serial.print(", accel : ");
    Serial.print(wpPile->moveOrder_st.accel_d);
    Serial.print(", endState : ");
    Serial.print(wpPile->moveOrder_st.endState_en);
    Serial.print(", pause : ");
    Serial.print(wpPile->moveOrder_st.waitingTimeMs_u32);
    Serial.print(", obstacle : ");
    Serial.print(wpPile->moveOrder_st.obstacleSensorEnable_b);
    Serial.print(", action : ");
    Serial.print(wpPile->moveOrder_st.actionId_en);
    Serial.print(", wait end action : ");
    Serial.print(wpPile->moveOrder_st.actionIsWait_b);
    Serial.println();
    nb_u8++;
    wpPile = wpPile->prec;
  }
}