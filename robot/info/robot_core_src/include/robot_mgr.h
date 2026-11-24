#ifndef robot_mgr_h_
#define robot_mgr_h_

#include "trajectory_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

/******************************************************************************
   Types declarations
 ******************************************************************************/

/******************************************************************************
   Function Declarations
 ******************************************************************************/
void RobotMgrInit();
void RobotMgrUpdate(bool timeMeasure_b);
moveOrder_t * RobotMgrLoadConfiguration(String filename_str, String color_str, uint8_t * nbPoint_pu8);
void RobotMgrStartMatch(uint32_t startTime_u32);
void RobotMgrSetMoveOrderArray(moveOrder_t * moveOrder_st, uint8_t moveOrderNb_u8);

#endif
