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
WaypointPile_t *trajectoryWaypointsFile_st_g;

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
  trajectoryWaypointsFile_st_g = NULL;

  orientationToGoDeg_d_g = 0.0;
  distanceToGoMm_d_g = 0.0;
  orientationFinalToGoDeg_d_g = 0.0;

  trajectoryMgrWaypointReachedDbg_g = false;
}

bool TrajectoryMgrSetGoal(moveOrder_t moveOrderSetGoal_st)
{
  bool result_b;
  result_b = false;

  /* Test if it possible to have a new Goal (if the present Goal is reached)*/
  if (trajectoryMgrWaypointState_en_g == TRAJECTORY_WAYPOINT_GOAL_REACHED)
  {    
    WaypointClear(&trajectoryWaypointsFile_st_g);
    /* Determine if a straight line is ok or not */
    /* TODO : if not, determine waypoints and add them in a file (fifo) */

    /* Add the goal as the last waypoint */
    WaypointFile(&trajectoryWaypointsFile_st_g, moveOrderSetGoal_st);
    /* Set the state to load next point */
    trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_LOAD_NEXT;
    
    result_b = true;

    Serial.println("TrajMgr|New Goal set, the waypoint file contains :");
    View(trajectoryWaypointsFile_st_g);
  }
  else
  {
    Serial.println("TrajMgr|New Goal could not be set.");
  }

  return result_b;
}

void TrajectoryMgrProcessWaypoint(moveOrder_t moveOrder_st)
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

  /* Determine if it is a relative move or a x,y,theta move or a reset move */
  switch (moveOrderGoal_st_g.moveId_en)
  {
    case MOVEMENT_ID_ABSOLUTE:
      /* Get the actual x y theta */
      xMilliMeterActual = OdometryGetXMilliMeter();
      yMilliMeterActual = OdometryGetYMilliMeter();
      thetaDegActual = OdometryGetThetaRad() * RAD_TO_DEG;

      /* Compute distance and orientation */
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
      trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GOAL_REACHED;
      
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
        Serial.print(Length(trajectoryWaypointsFile_st_g));
      }
      /* Test if the waypoint file is 0 */
      if (Length(trajectoryWaypointsFile_st_g) == 0)
      {
        /* If yes, go to goal reached */
        if (TRAJECTORY_DEBUG)
          Serial.println(" : no new wp");
        trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_GOAL_REACHED;
      }
      else
      {
        /* If no, load the next waypoint with unfile and treat it with processWaypoint, which takes care of the traj state also */
        moveOrder_t nextWaypoint_st = WaypointUnfile(&trajectoryWaypointsFile_st_g);
        TrajectoryMgrProcessWaypoint(nextWaypoint_st);
        
        if (TRAJECTORY_DEBUG)
        {
          Serial.println(" : processing this moveOrder :");
          Serial.print("TrajMgr|");
          TrajectoryMgrWaypointPrint(nextWaypoint_st, 0);
        }
      }
      break;

    case TRAJECTORY_WAYPOINT_AIM:
      /* First align with target */
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Aiming] ");
        Serial.println(orientationToGoDeg_d_g);
      }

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
        /* Go to end state detection */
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
      
      /* Go to end state detection */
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
        Serial.print("[End state] waiting for state ");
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
        /* State end is reached, test if it is needed to wait or go to ... */
        if (moveOrderGoal_st_g.waitingTimeMs_u32 != 0)
        {
          trajectoryMgrWaypointState_en_g = TRAJECTORY_WAYPOINT_SUPP_DELAY;
        }
        else
        {
          /* If there is no need to wait, is there an action to do */
          if ( moveOrderGoal_st_g.actionId_en != ACTION_MGR_ID_NONE)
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
      
    case TRAJECTORY_WAYPOINT_SUPP_DELAY:
      if (TRAJECTORY_DEBUG)
      {
        Serial.print("[Supp Wait]");
      }
      /* We need to wait */
      MatchMgrSetWaitingTimer(moveOrderGoal_st_g.waitingTimeMs_u32);
      
      /* After waiting, is there an action to do */
      if ( moveOrderGoal_st_g.actionId_en != ACTION_MGR_ID_NONE)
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
      ActionMgrSetNextAction(moveOrderGoal_st_g.actionId_en, moveOrderGoal_st_g.actionIsWait_b);
      
      /* Do we need to wait for the end of the action */
      if (moveOrderGoal_st_g.actionIsWait_b == true)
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
        /* TODO replace the next four step with a computation of 2 or 3 WP, or first 3 relative moveOrders to insert in the WP file */
        /* And go to Waypoint Next */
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
      if (Length(*wpFile) <= position_u16)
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

void WaypointClear(WaypointPile_t **wpPile)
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
