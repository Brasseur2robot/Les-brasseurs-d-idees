#ifndef lidar_h_
#define lidar_h_

#include <FastLED.h>
#include "ld06.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void LidarInit();
void LidarUpdate();
uint16_t LidarGetNbPoints();
DataPoint * LidarGetPoint(uint16_t i);
void toggleBuiltinLed();
void lidarSetRobotColor(CRGB color);
void lidarSetLedControl(bool state_b);

#endif
