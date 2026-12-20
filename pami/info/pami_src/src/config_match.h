#ifndef config_match_h_
#define config_match_h_

#include "action_mgr.h"
#include "position_mgr.h"
#include "trajectory_mgr.h"

/******************************************************************************
   Generic definitions
 ******************************************************************************/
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
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* calibration rotation */
#define CALIB_ROTATION_MOVE_ORDER_NB 1
static moveOrder_t calibRotationCCWMoveOrderArray[CALIB_ROTATION_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  3600.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};
static moveOrder_t calibRotationCWMoveOrderArray[CALIB_ROTATION_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -3600.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* calibration carré */
#define CALIB_SQUARE_MOVE_ORDER_NB 8
static moveOrder_t calibSquareCCWMoveOrderArray[CALIB_SQUARE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};
static moveOrder_t calibSquareCWMoveOrderArray[CALIB_SQUARE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,          1000.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RELATIVE,             0.0,                                   0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/******************************************************************************
   This is the match configuration of the PAMI 1
 ******************************************************************************/
#ifdef PAMI_1

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (150.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (2850.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (1900.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 3
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           800.0,                                1650.0,    NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1250.0,                                1100.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1920.0,                                1100.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, 3000-MATCH_START_POSITION_X_BLUE - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 3
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           2200.0,                                1650.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1650.0,                                1100.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1080.0,                                1100.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

#endif

/******************************************************************************
   This is the match configuration of the PAMI 2
 ******************************************************************************/
#ifdef PAMI_2

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (15.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (2985.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (1760.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 2
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           2100.0,                                1760.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           2200.0,                                1600.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE,3000- MATCH_START_POSITION_X_BLUE - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 2
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           900.0,                                1760.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           800.0,                                1600.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

#endif

/******************************************************************************
   This is the match configuration of the PAMI 3
 ******************************************************************************/
#ifdef PAMI_3

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (15.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (1985.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (240.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               PAMI_BACKWIDTH, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 2
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           2100.0,                                240.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           2200.0,                                400.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               PAMI_BACKWIDTH, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE,3000- MATCH_START_POSITION_X_BLUE - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 2
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           900.0,                                240.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           800.0,                                400.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

#endif

/******************************************************************************
   This is the match configuration of the PAMI 4
 ******************************************************************************/
#ifdef PAMI_4

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (150.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (1850.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (100.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               PAMI_BACKWIDTH, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 3
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           800.0,                      350.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1250.0,                     900.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1920.0,                     900.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               PAMI_BACKWIDTH, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, 90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE,3000- MATCH_START_POSITION_X_BLUE - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 3
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           2200.0,                      350.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1750.0,                     900.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1080.0,                     900.0,   NO_THETA_ALIGN,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

#endif

/******************************************************************************
   This is the match configuration of the PAMI 5
 ******************************************************************************/
#ifdef PAMI_5

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (350.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (2650.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (1000.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 1
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           250.0,                                1000.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 3
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           2200.0,                                350.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1650.0,                                850.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_ABSOLUTE,           1080.0,                                850.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};
#endif

/******************************************************************************
   This is the match configuration of the PAMI 6
 ******************************************************************************/
#ifdef PAMI_6

/* Match Parameters */
#define MATCH_START_DELAY_S           0.0                       /* if delayed start time [s], should be 0 seconds */
#define MATCH_START_DELAY_MS          MATCH_START_DELAY_S * 1000.0 /* same in [ms] */

#define MATCH_DURATION_S              99.5                      /* Match duration [s] */
#define MATCH_DURATION_MS             MATCH_DURATION_S * 1000.0 /* Match duration [ms] */

#define MATCH_GOTO_END_EVENT_S        85.0                      /* Match time to go to end event */
#define MATCH_GOTO_END_EVENT_MS       MATCH_GOTO_END_EVENT_S * 1000.0

#define PAMI_WIDTH                    82.0                      /* From left wheel to right wheel [mm] */
#define PAMI_BACKWIDTH                41.0                      /* From wheel contact point to back [mm] */

#define MATCH_START_POSITION_X_YELLOW       (350.0)             /* [mm] */
#define MATCH_START_POSITION_X_BLUE         (2650.0)            /* [mm] */
#define MATCH_START_POSITION_Y              (1000.0)            /* [mm] */
#define MATCH_START_POSITION_THETA_YELLOW   0.0                 /* [°] */
#define MATCH_START_POSITION_THETA_BLUE     180.0               /* [°] */

/* côté jaune */
#define CALIB_YELLOW_MOVE_ORDER_NB 8
static moveOrder_t calibYellowMoveOrderArray[CALIB_YELLOW_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0,  90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,       PAMI_BACKWIDTH,                      NO_RESET,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_YELLOW_MOVE_ORDER_NB 0
static moveOrder_t matchYellowMoveOrderArray_tst_g[TRAJECTORY_YELLOW_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_YELLOW_NB 1
static moveOrder_t moveOrderEndEventYellow_tst_g[MOVE_ORDER_END_EVENT_YELLOW_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,           250.0,                                1000.0,   0.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

/* côté bleu */
#define CALIB_BLUE_MOVE_ORDER_NB 8
static moveOrder_t calibBlueMoveOrderArray[CALIB_BLUE_MOVE_ORDER_NB] = {
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,                              NO_RESET, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD,     NO_RESET,               2000.0 - PAMI_BACKWIDTH, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to Y start position */
  {MOVEMENT_ID_RELATIVE,  2000.0 - MATCH_START_POSITION_Y - PAMI_BACKWIDTH, 0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Rotate towards center */
  {MOVEMENT_ID_RELATIVE,          0.0,                                      0.0, -90.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Backwards to border, reset Y and Theta*/
  {MOVEMENT_ID_RELATIVE,          -150.0,                                   0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  {MOVEMENT_ID_RESET_COORD, 3000.0 - PAMI_BACKWIDTH,                   NO_RESET, 180.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
  /* Go forward to X start position */
  {MOVEMENT_ID_RELATIVE, MATCH_START_POSITION_X_YELLOW - PAMI_BACKWIDTH,    0.0,   0.0, MOVE_FORWARD, VITESSE_PROXI, ACCELERATION_PROXI, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true}
};

#define TRAJECTORY_BLUE_MOVE_ORDER_NB 0
static moveOrder_t trajectoryBlueMoveOrderArray_tst_g[TRAJECTORY_BLUE_MOVE_ORDER_NB] = {
  /* Il n'y à rien à faire pour le pami dans le match */
};

#define MOVE_ORDER_END_EVENT_BLUE_NB 1
static moveOrder_t moveOrderEndEventBlue_tst_g[MOVE_ORDER_END_EVENT_BLUE_NB] = {
  /* A l'assaut! */
  {MOVEMENT_ID_ABSOLUTE,          2750.0,                                1000.0, 180.0,  MOVE_FORWARD,   VITESSE_MAX,   ACCELERATION_MAX, POSITION_STATE_STOPPED, NOPAUSE, NO_OBSTACLE_SENSOR, ACTION_MGR_ID_NONE, true},
};

#endif

#endif
