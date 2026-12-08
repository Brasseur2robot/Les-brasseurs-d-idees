#ifndef robot_mgr_h_
#define robot_mgr_h_

#include "trajectory_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

/******************************************************************************
   Types declarations
 ******************************************************************************/
typedef enum
{
  ROBOT_STATE_NONE = 0u,            /* No state selected */
  ROBOT_STATE_COLOR_SELECTION = 1u, /* Waiting for color selection */
  ROBOT_STATE_BORDER_CALIB = 2u,    /* Calibrating position to border and go to starting pose */
  ROBOT_STATE_READY = 3u,           /* Ready, waiting for the start signal */
  ROBOT_STATE_MATCH_WAIT = 4u,      /* In match, waiting period */
  ROBOT_STATE_MATCH_ON = 5u,        /* In match, doing moves */
  ROBOT_STATE_MATCH_END = 6u,       /* End of match */
} RobotMgrStateEn; /* Enumeration used to store the robot_mgr state */

typedef enum
{
  ROBOT_COLOR_NONE = 0u,    /* No color selected */
  ROBOT_COLOR_BLUE = 1u,    /* Color blue */
  ROBOT_COLOR_YELLOW = 2u,  /* Color yellow */
} RobotMgrColorEn; /* Enumeration used to select the robot's color */

/******************************************************************************
   Function Declarations
 ******************************************************************************/
void RobotMgrInit();
void RobotMgrUpdate(bool timeMeasure_b);

void RobotMgrSetStateColorSelect();
void RobotMgrSetStateBorderCalib();
void RobotMgrSetStateReady();
void RobotMgrSetStateMatchOn();
void RobotMgrSetStateMatchWait();
void RobotMgrSetStateMatchEnd();
void RobotMgrReedSwitchState();
void RobotMgrSetState(RobotMgrStateEn robotMgrState_en);
RobotMgrStateEn RobotMgrGetState();

void RobotMgrSetColor(RobotMgrColorEn selectedColor_en);
RobotMgrColorEn RobotMgrGetColor();
void RobotMgrChangeColor();

moveOrder_t * RobotMgrLoadConfiguration(String filename_str, String color_str, uint8_t * nbPoint_pu8);
void RobotMgrSetMoveOrderArray(moveOrder_t * moveOrder_st, uint8_t moveOrderNb_u8);

double RobotMgrGetElapsedTimeS();
void RobotMgrUpdateEndTimer();
void RobotMgrSetWaitingTimer(uint32_t waitingPeriodMs_u32);
void RobotMgrUpdateWaitingTimer();

#endif
