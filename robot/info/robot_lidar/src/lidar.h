#ifndef lidar_h_
#define lidar_h_

#include <FastLED.h>
#include "ld06.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

 typedef struct LidatClusterStruct {
    uint16_t start_u16;
    uint16_t end_u16;
    uint16_t distance_u16;
    uint16_t width_u16;
    float angle_f;
    int16_t x_i16;
    int16_t y_i16;
    bool isDetected;
} lidarCluster_t;

 typedef struct EstimatorStruct {
   bool enable_b;
   uint16_t distance_u16;
   uint16_t width_u16;
   float angle_f;
   int16_t x_i16;
   int16_t y_i16;
   int16_t xPrev_i16;
   int16_t yPrev_i16;
   float orientation_f;
   int16_t speedX_i16;
   int16_t speedY_i16;
   bool isDetected;
} estimator_t;

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void LidarInit();
void LidarUpdate();
uint16_t LidarGetNbPoints();
DataPoint * LidarGetPoint(uint16_t i);
void LidarSetPosition(int16_t x, int16_t y, float theta);
void toggleBuiltinLed();
void lidarSetRobotColor(CRGB color);
void lidarSetLedControl(bool state_b);
void LidarStartTracking(int16_t x_i16, int16_t y_i16, int16_t orientation_i16);
bool LidarDetectClusters();
void LidarAnalyzeClusters();
void lidarSetLedColorAtAngle(int16_t angle_i16, CRGB color);
int16_t LidarGetOpponentX();
int16_t LidarGetOpponentY();
int16_t LidarGetOpponentOrientation();

void RobotPredictorInit(estimator_t * estimator_st);
void RobotPredictorStart(estimator_t * estimator_st, int16_t x_i16, int16_t y_i16, int16_t orientation_i16);
void RobotPredictorStop(estimator_t * estimator_st);
int16_t RobotPredictorGetX(estimator_t * estimator_st);
int16_t RobotPredictorGetY(estimator_t * estimator_st);
int16_t RobotPredictorGetOrientation(estimator_t * estimator_st);
bool RobotPredictorUpdate(estimator_t * estimator_st, int16_t x_i16, int16_t y_i16, uint16_t width_u16, int16_t angle_f);

#endif
