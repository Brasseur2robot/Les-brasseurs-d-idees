#ifndef config_match_h_
#define config_match_h_

#include "action_mgr.h"
#include "position_mgr.h"
#include "trajectory_mgr.h"

/******************************************************************************
   This is the match configuration of the main Robot
 ******************************************************************************/
#ifdef ROBOT_CORE

#define MATCH_START_DELAY_S         0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS        MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S            99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS           MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S      80.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS     MATCH_GOTO_END_EVENT_S * 1000.0

#define ROBOT_WIDTH                 310.0                     /* From left encoder to right encoder [mm] */
#define ROBOT_BACKWIDTH             125.0                     /* From encoder contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (350.0)    // + (ROBOT_WIDTH / 2.0)  /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (2650.0)   // + (ROBOT_WIDTH / 2.0)  /* [mm] */
#define MATCH_START_POSITION_Y              (1000.0) // + (ROBOT_BACKWIDTH)      /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0                               /* [°] */

#define MOVE_FORWARD                true
#define MOVE_BACKWARD               false
#define NO_THETA_ALIGN              361.0
#define RESET_THETA                 true
#define NO_RESET_THETA              false
#define OBSTACLE_SENSOR             true
#define NO_OBSTACLE_SENSOR          false
#define NOPAUSE                     0
#define NO_RESET                    -1.0

/* calibration distance */
#define CALIB_DISTANCE_MOVE_ORDER_NB 1
static moveOrder_t calibDistanceMoveOrderArray[CALIB_DISTANCE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* calibration rotation */
#define CALIB_ROTATION_MOVE_ORDER_NB 1
static moveOrder_t calibRotationCCWMoveOrderArray[CALIB_ROTATION_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  3600.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};
static moveOrder_t calibRotationCWMoveOrderArray[CALIB_ROTATION_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -3600.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* calibration carré */
#define CALIB_SQUARE_MOVE_ORDER_NB 8
static moveOrder_t calibSquareCCWMoveOrderArray[CALIB_SQUARE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};
static moveOrder_t calibSquareCWMoveOrderArray[CALIB_SQUARE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,              2000.0 - ROBOT_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE, 2000.0 - MATCH_START_POSITION_Y - ROBOT_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       ROBOT_BACKWIDTH,                     NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - ROBOT_BACKWIDTH,   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_POSE_NB 6
static pose_t trajectoryYellowPoseArray[TRAJECTORY_YELLOW_POSE_NB] = {
  /* Position de départ */
  //{MATCH_START_POSITION_X_YELLOW,  MATCH_START_POSITION_Y,  MATCH_START_POSITION_THETA_YELLOW,  MOVE_FORWARD,   NO_RESET_THETA,  OBSTACLE_SENSOR, 0, ACTION_MGR_ID_NONE},
  /* Avance jusqu'à presque le centre de la table */
  {1250.0, 1000.0, NO_THETA_ALIGN,  MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true},
  /* Avance jusqu'à la première carrière (coté droite) */
  {1250.0,  300.0, -90.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_ASSEMBLE_BOXES, true},
  /* Avance jusqu'à la zone de mur de droite */
  { 350.0,  700.0, -90.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_ASSEMBLE_BOXES, true},
  /* Avance devant le Graal */
  { 350.0, 1250.0,   0.0,           MOVE_BACKWARD, NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true},
  /* Recule pour prendre le Graal */
  { 175.0, 1250.0, NO_THETA_ALIGN,  MOVE_BACKWARD, NO_RESET_THETA, NO_OBSTACLE_SENSOR, 1000,    ACTION_MGR_ID_NONE, true},
  /* Avance au centre de la zone de fin */
  { 250.0, 1000.0,   0.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true}
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 3
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* Avance devant le Graal */
  {MOVEMENT_ID_ABSOLUTE,           350.0,                                1250.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Recule pour prendre le Graal */
  {MOVEMENT_ID_ABSOLUTE,           175.0,                       1250.0, NO_THETA_ALIGN, MOVE_BACKWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Avance au centre de la zone de fin */
  {MOVEMENT_ID_ABSOLUTE,           250.0,                                1000.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,              2000.0 - ROBOT_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE, 2000.0 - MATCH_START_POSITION_Y - ROBOT_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - ROBOT_BACKWIDTH,                  NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_BLOCKED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - ROBOT_BACKWIDTH,   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_POSE_NB 6
static pose_t trajectoryBluePoseArray[TRAJECTORY_BLUE_POSE_NB] = {
  /* Position de départ */
  //{MATCH_START_POSITION_X_YELLOW,  MATCH_START_POSITION_Y,  MATCH_START_POSITION_THETA_BLUE,  MOVE_FORWARD,   NO_RESET_THETA,  OBSTACLE_SENSOR, 0, ACTION_MGR_ID_NONE},
  /* Avance jusqu'à presque le centre de la table */
  {1750.0, 1000.0, NO_THETA_ALIGN,  MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true},
  /* Avance jusqu'à la première carrière (coté droite) */
  {1750.0,  300.0, -90.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_ASSEMBLE_BOXES, true},
  /* Avance jusqu'à la zone de mur de droite */
  {2650.0,  700.0, -90.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_ASSEMBLE_BOXES, true},
  /* Avance devant le Graal */
  {2650.0, 1250.0, 180.0,           MOVE_BACKWARD, NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true},
  /* Recule pour prendre le Graal */
  {2825.0, 1250.0, NO_THETA_ALIGN,  MOVE_BACKWARD, NO_RESET_THETA, NO_OBSTACLE_SENSOR, 1000,    ACTION_MGR_ID_NONE, true},
  /* Avance au centre de la zone de fin */
  {2750.0, 1000.0,   0.0,           MOVE_FORWARD,  NO_RESET_THETA, NO_OBSTACLE_SENSOR, NOPAUSE, ACTION_MGR_ID_NONE, true}
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 3
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* Avance devant le Graal */
  {MOVEMENT_ID_ABSOLUTE,          2650.0,                                1250.0, 180.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Recule pour prendre le Graal */
  {MOVEMENT_ID_ABSOLUTE,          2825.0,                       1250.0, NO_THETA_ALIGN, MOVE_BACKWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Avance au centre de la zone de fin */
  {MOVEMENT_ID_ABSOLUTE,          2750.0,                                1000.0, 180.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#endif

#endif
