/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "blocked_detector.h" 
#include "com_wifi.h"
#include "eeprom.h"
#include "led.h"
#include "motor.h"
#include "obstacle_sensor.h"
#include "odometry.h"
#include "pid.h"
#include "position_mgr.h"
#include "ramp.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define PID_DISTANCE_DEBUG false
#define PID_DISTANCE_CURVE_DEBUG false
#define PID_ORIENTATION_DEBUG false
#define PID_ORIENTATION_CURVE_DEBUG false
#define POSITION_MGR_DEBUG false

#define POSITION_MGR_DISTANCE_MAX_ERROR_TOP       500
#define POSITION_MGR_ORIENTATION_MAX_ERROR_TOP    2500

/******************************************************************************
   Types declarations
 ******************************************************************************/
typedef enum {
  MVT_TYPE_NONE = 0u,        /* No profile selected */
  MVT_TYPE_DISTANCE = 1u,    /* Ramp of triangular profil */
  MVT_TYPE_ORIENTATION = 2u, /* Ramp of trapezoïdal profil */
} PositionManagerMvtTypeEn;  /* Enumeration used to select the mvt type */

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
int32_t startDistance_i32_g;
int32_t startOrientation_i32_g;
double consigneDistance_d;
double consigneOrientation_d;

PositionManagerMvtTypeEn positionMgrMvtType_en_g;
PositionManagerStateEn positionMgrState_en_g;
bool emergencyActivated_b_g;

PidControllerSt pidDistance_st_g;
PidControllerSt pidOrientation_st_g;

RampParametersSt rampDistance_st_g;
RampParametersSt rampOrientation_st_g;

BlockedDetectorSt blockDetectorDistance_st_g;
BlockedDetectorSt blockDetectorOrientation_st_g;

/******************************************************************************
   Module Global Variables
 ******************************************************************************/
bool positionMgrEnable_b;
bool positionTimeoutEnable_b;
uint8_t positionTimeOutCount_u8 = 0;
bool positionMgrTuneDeadzone_b;

/******************************************************************************
   Functions Definitions
 ******************************************************************************/

/**
   @brief     This function inits the position manager module.


   @param     none

   @result    none

*/
void PositionMgrInit() {
  positionMgrMvtType_en_g = MVT_TYPE_NONE;
  positionMgrState_en_g = POSITION_STATE_NONE;
  positionMgrEnable_b = false;
  positionTimeoutEnable_b = false;
  positionMgrTuneDeadzone_b = false;

  startDistance_i32_g = 0;
  startOrientation_i32_g = 0;
  consigneDistance_d = 0.0;
  consigneOrientation_d = 0.0;
  emergencyActivated_b_g = false;

  /* init pid submodule */
  PidInit(&pidDistance_st_g);
  PidInit(&pidOrientation_st_g);

  PidSetDeltaTime(&pidDistance_st_g, DELTA_TIME_S);
  PidSetDeltaTime(&pidOrientation_st_g, DELTA_TIME_S);

  if (EepromGetEnable() == true) {
    /* Get coeff from eeprom if enabled */
    PidSetCoefficients(&pidDistance_st_g, EepromGetDouble("pidDistKP"), EepromGetDouble("pidDistKI"), EepromGetDouble("pidDistKD"));
    PidSetCoefficients(&pidOrientation_st_g, EepromGetDouble("pidOrieKP"), EepromGetDouble("pidOrieKI"), EepromGetDouble("pidOrieKD"));
  } else {
    /* else get the standard coefficients */
    PidSetCoefficients(&pidDistance_st_g, KP_DISTANCE, KI_DISTANCE, KD_DISTANCE);
    PidSetCoefficients(&pidOrientation_st_g, KP_ORIENTATION, KI_ORIENTATION, KD_ORIENTATION);
  }

  Serial.print("Distance : Kp ");
  Serial.print(PidGetCoefficientKp(&pidDistance_st_g), 4);
  Serial.print(", Ki ");
  Serial.print(PidGetCoefficientKi(&pidDistance_st_g), 4);
  Serial.print(", Kd ");
  Serial.print(PidGetCoefficientKd(&pidDistance_st_g), 4);
  Serial.print(", Orientation : Kp ");
  Serial.print(PidGetCoefficientKp(&pidOrientation_st_g), 4);
  Serial.print(", Ki ");
  Serial.print(PidGetCoefficientKi(&pidOrientation_st_g), 4);
  Serial.print(", Kd ");
  Serial.print(PidGetCoefficientKd(&pidOrientation_st_g), 4);
  Serial.println();

  PidStart(&pidDistance_st_g);
  PidStart(&pidOrientation_st_g);

  /* init ramp submodule */
  RampInit(&rampDistance_st_g);
  RampInit(&rampOrientation_st_g);

  /* Init block detector */
  BlockDetectorInit(&blockDetectorDistance_st_g, POSITION_BLOCKING_THRESHOLD_DISTANCE);
  BlockDetectorInit(&blockDetectorOrientation_st_g, POSITION_BLOCKING_THRESHOLD_ORIENTATION);

  /* Start module */
  PositionMgrStart();
}

void PositionMgrStart() {
  positionMgrEnable_b = true;
  positionTimeoutEnable_b = true;
  
  positionMgrMvtType_en_g = MVT_TYPE_DISTANCE;

  /* Start control at current position */
  startDistance_i32_g = OdometryGetDistanceTop();
  startOrientation_i32_g = OdometryGetOrientationTop();
  consigneDistance_d = startDistance_i32_g;
  consigneOrientation_d = startOrientation_i32_g;

  PidStart(&pidDistance_st_g);
  PidStart(&pidOrientation_st_g);

  BlockDetectorStart(&blockDetectorDistance_st_g);
  BlockDetectorStart(&blockDetectorOrientation_st_g);
}

void PositionMgrStop() {
  positionMgrEnable_b = false;

  positionTimeoutEnable_b = false;
  positionTimeOutCount_u8 = 0;

  /* Some sort of Goto/Stay at actual position */
  positionMgrMvtType_en_g = MVT_TYPE_NONE;

  startDistance_i32_g = OdometryGetDistanceTop();
  startOrientation_i32_g = OdometryGetOrientationTop();
  consigneDistance_d = startDistance_i32_g;
  consigneOrientation_d = startOrientation_i32_g;

  PidStop(&pidDistance_st_g);
  PidStop(&pidOrientation_st_g);

  RampInit(&rampDistance_st_g);
  RampInit(&rampOrientation_st_g);

  BlockDetectorStop(&blockDetectorDistance_st_g);
  BlockDetectorStop(&blockDetectorOrientation_st_g);
}

/* In order to properly stop the robot */
void PositionMgrFullStop() {
  Serial.println("PosMgr|Full stop");
  RampEmergencyStop(&rampDistance_st_g);
  RampEmergencyStop(&rampOrientation_st_g);
}

/**
   @brief     This function updates the position manager module, each delta time
                  odometry
                  ramps
                  pids


   @param     none

   @result    none

*/
void PositionMgrUpdate(bool timeMeasure_b) {
  uint32_t currentTime_u32 = 0;

  currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32; /* Quick fix to not have a big time calculated at first execution */

  /* Manages the update loop every pidGetDeltaTime() */
  if ((currentTime_u32 - lastExecutionTime_u32) >= (DELTA_TIME_S * 1000.0)) {
    //    /* issue a warning if more than a 50% increase in loop time */
    //    if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (PidGetDeltaTime(&pidDistance_st_g) * 1000.0 * 1.2) )
    //    {
    //      Serial.print("Position Manager Overtime");
    //      Serial.println(currentTime_u32 - lastExecutionTime_u32);
    //    }

    uint32_t durationMeasureStart_u32 = 0;
    uint32_t durationMeasure_u32 = 0;

    double mesureDistance_d;
    double mesureOrientation_d;
    static double commandeDistance_d;
    static double commandeOrientation_d;

    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    ObstacleSensorUpdate(DEBUG_TIME);

    /* Looks for obstacle detection, only if currently moving */
    if (positionMgrState_en_g == POSITION_STATE_MOVING) {
      if ((ObstacleSensorDetected() == true) && (emergencyActivated_b_g == false)) {
        emergencyActivated_b_g = true;
        PositionMgrFullStop();
        LedSetAnim(LED_COLOR, LED_ANIM_STATE_BLINK_TWICE);
        Serial.println("Emergency!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
      }
    }

    OdometryUpdate(DEBUG_TIME);

    /* Depending on the mouvement type, computes the correct reference signals */
    switch (positionMgrMvtType_en_g) {
      case MVT_TYPE_DISTANCE:
        /* Should keep the orientation, and ramps in distance */
        RampUpdate(&rampDistance_st_g, currentTime_u32 - lastExecutionTime_u32, DEBUG_TIME);
        consigneDistance_d = startDistance_i32_g + RampGetDistance(&rampDistance_st_g);
        consigneOrientation_d = startOrientation_i32_g;
        break;

      case MVT_TYPE_ORIENTATION:
        /* Should keep the distance and ramps in orientation */
        RampUpdate(&rampOrientation_st_g, currentTime_u32 - lastExecutionTime_u32, DEBUG_TIME);
        consigneDistance_d = startDistance_i32_g;
        consigneOrientation_d = startOrientation_i32_g + RampGetDistance(&rampOrientation_st_g);
        break;

      default:
        consigneDistance_d = startDistance_i32_g;
        consigneOrientation_d = startOrientation_i32_g;
        break;
    }

    /* With the new braking distance, set the detection threshold */
    ObstacleSensorSetThreshold( (uint16_t)( 2.0 * TopToMilliMeter(RampGetDistanceBrake(&rampDistance_st_g)) ) );

    if ( (positionMgrState_en_g != POSITION_STATE_BLOCKED) && (positionMgrState_en_g != POSITION_STATE_TIMEOUT) )
    {
      /* According to ramp state, estimate if move is finished or not */
      if ((RampGetState(&rampDistance_st_g) == RAMP_STATE_INIT) && (RampGetState(&rampOrientation_st_g) == RAMP_STATE_INIT)) {
        /* if Ramp init, then stopped */
        positionMgrState_en_g = POSITION_STATE_STOPPED;
        if (POSITION_MGR_DEBUG)
          Serial.print("Ramp init, state stopped, ");
      } else {
        /* if one of both ramp finished */
        if (((positionMgrMvtType_en_g == MVT_TYPE_DISTANCE) && (RampGetState(&rampDistance_st_g) == RAMP_STATE_FINISHED))
            || ((positionMgrMvtType_en_g == MVT_TYPE_ORIENTATION) && (RampGetState(&rampOrientation_st_g) == RAMP_STATE_FINISHED))) {

          if (POSITION_MGR_DEBUG)  
            Serial.print("Ramp finished, ");

          /* if both pid error < acceptable range -> stopped */
          if ( (abs(pidDistance_st_g.error_d) < POSITION_MGR_DISTANCE_MAX_ERROR_TOP) && (abs(pidOrientation_st_g.error_d) < POSITION_MGR_ORIENTATION_MAX_ERROR_TOP) ) {
            positionMgrState_en_g = POSITION_STATE_STOPPED;
            if (POSITION_MGR_DEBUG)
              Serial.print("Position reached, ");

          } else {
            /* Timeout detection */
            if (positionTimeoutEnable_b == true) {
              if (positionTimeOutCount_u8 < 200) {
                positionTimeOutCount_u8 += 1;
                positionMgrState_en_g = POSITION_STATE_MOVING;
                //Serial.print("Incrementing timeout, ");
                //Serial.print(positionTimeOutCount_u8);
                //Serial.print(", ");
              } else {
                positionMgrState_en_g = POSITION_STATE_TIMEOUT;
                positionTimeOutCount_u8 = 0;
                Serial.println("PosMgr|Timeout reached");
                LedSetPositionState(positionMgrState_en_g);
                
                /* Both ramp should finish, robot should stay controlled at current pos */
                PositionMgrStop();
                PositionMgrStart();
              }
            } else {
              positionMgrState_en_g = POSITION_STATE_MOVING;
              if (POSITION_MGR_DEBUG)
                Serial.print("Position not reached, ");
            }
          }
        } else {
          /* else still moving */
          positionMgrState_en_g = POSITION_STATE_MOVING;
          if (POSITION_MGR_DEBUG)
            Serial.print("Ramp not finished, state Moving");
        }
      }
    }

    /* Sets the new reference on the pids */
    PidSetReference(&pidDistance_st_g, consigneDistance_d);
    PidSetReference(&pidOrientation_st_g, consigneOrientation_d);

    /* Gets the current distance and orientation of the robot */
    mesureDistance_d = OdometryGetDistanceTop();
    mesureOrientation_d = OdometryGetOrientationTop();

    /* Sets the current distance and orientation in the pids, they compute the outputs for the motors */
    commandeDistance_d = PidUpdate(&pidDistance_st_g, mesureDistance_d, DEBUG_TIME);
    commandeOrientation_d = PidUpdate(&pidOrientation_st_g, mesureOrientation_d, DEBUG_TIME);

    /* Sends the pids outputs to the motors, only if the module is started */
    if (positionMgrEnable_b == true) {
      MotorLeftSetSpeed(commandeDistance_d - commandeOrientation_d);
      MotorRightSetSpeed(commandeDistance_d + commandeOrientation_d);
    }
    else
    {
      if (positionMgrTuneDeadzone_b == true)
      {
        static uint8_t tc_u8 = 0;
        static int8_t dir_i8 = 1;

        if (tc_u8 >= 200u)
        {
          tc_u8 = 0;
          dir_i8 = -dir_i8;
        }
        MotorLeftSetSpeed(dir_i8 * MotorGetDeadzone());
        MotorRightSetSpeed(dir_i8 * MotorGetDeadzone());
        tc_u8++;
      }
      else
      {
        MotorLeftSetSpeed(0.0);
        MotorRightSetSpeed(0.0);
      }
    }

    switch (positionMgrMvtType_en_g) {
      case MVT_TYPE_DISTANCE:
        BlockDetectorUpdate(&blockDetectorDistance_st_g, mesureDistance_d, commandeDistance_d);
        break;

      case MVT_TYPE_ORIENTATION:
        BlockDetectorUpdate(&blockDetectorOrientation_st_g, mesureOrientation_d, commandeOrientation_d);
        break;

      default:
        break;
    }

    if ( ((positionMgrMvtType_en_g == MVT_TYPE_DISTANCE) && (BlockDetectorGetState(&blockDetectorDistance_st_g) == true)) || ((positionMgrMvtType_en_g == MVT_TYPE_ORIENTATION) && (BlockDetectorGetState(&blockDetectorOrientation_st_g) == true)) )
    {
      positionMgrState_en_g = POSITION_STATE_BLOCKED;
      
      /* Both ramp should finish, robot should stay controlled at current pos */
      PositionMgrStop();
      PositionMgrStart();

      /* TODO make the posMgr stay at blocked state until unblocked from trajectory */
      Serial.println("PosMgr|Blocked!");
    }

    /* Update Led */
    LedSetPositionState(positionMgrState_en_g);
    if (DEBUG_TELEPLOT) {
      SendPacketPid(currentTime_u32, pidDistance_st_g.reference_d, mesureDistance_d, pidOrientation_st_g.reference_d, mesureOrientation_d, positionMgrState_en_g, commandeDistance_d - commandeOrientation_d, commandeDistance_d + commandeOrientation_d);
      SendPacketSpeed(currentTime_u32, TopToMilliMeter(RampGetSpeed(&rampDistance_st_g)), TopToMilliMeter(OdometryGetSpeedDistanceTop()*100.0), TopToMilliMeter(RampGetSpeed(&rampOrientation_st_g)), TopToMilliMeter(OdometryGetSpeedOrientationTop()*100.0) );
    }

    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    if (PID_DISTANCE_DEBUG) {
      Serial.print("PidDistance : ");
      Serial.print(pidDistance_st_g.reference_d);
      Serial.print(", Mesure : ");
      Serial.print(mesureDistance_d);
      Serial.print(", Erreur : ");
      Serial.print(pidDistance_st_g.error_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.previousError_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.kp_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.ki_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.kd_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.integral_d);
      //    Serial.print(", ");
      //    Serial.print(pidDistance_st_g.derivative_d);
      Serial.print(", Commande : ");
      Serial.print(pidDistance_st_g.output_d);
      Serial.println();
    }

    if (PID_DISTANCE_CURVE_DEBUG) {
      Serial.print(pidDistance_st_g.reference_d);
      Serial.print("\t");
      Serial.print(mesureDistance_d);  // Mesure
      Serial.print("\t");
      Serial.print(pidDistance_st_g.error_d);
      Serial.print("\t");
      Serial.print(pidDistance_st_g.kp_d * pidDistance_st_g.error_d);
      Serial.print("\t");
      Serial.print(pidDistance_st_g.ki_d * pidDistance_st_g.integral_d);
      Serial.print("\t");
      Serial.print(pidDistance_st_g.kd_d * pidDistance_st_g.derivative_d);
      Serial.print("\t");
      Serial.print(pidDistance_st_g.output_d);
      Serial.println();
    }

    if (PID_ORIENTATION_DEBUG) {
      //Serial.print("PidOrientation : ");
      Serial.print(pidOrientation_st_g.reference_d);
      Serial.print(", ");
      Serial.print(mesureOrientation_d);
      Serial.print(", ");
      Serial.print(pidOrientation_st_g.error_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.previousError_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.kp_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.ki_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.kd_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.integral_d);
      //    Serial.print(", ");
      //    Serial.print(pidOrientation_st_g.derivative_d);
      Serial.print(", ");
      Serial.print(pidOrientation_st_g.output_d);
      Serial.println();
    }

    if (PID_ORIENTATION_CURVE_DEBUG) {
      Serial.print(pidOrientation_st_g.reference_d);
      Serial.print("\t");
      Serial.print(mesureOrientation_d);  // Mesure
      Serial.print("\t");
      Serial.print(pidOrientation_st_g.error_d);
      Serial.print("\t");
      Serial.print(pidOrientation_st_g.kp_d * pidOrientation_st_g.error_d);
      Serial.print("\t");
      Serial.print(pidOrientation_st_g.ki_d * pidOrientation_st_g.integral_d);
      Serial.print("\t");
      Serial.print(pidOrientation_st_g.kd_d * pidOrientation_st_g.derivative_d);
      Serial.print("\t");
      Serial.print(pidOrientation_st_g.output_d);
      Serial.println();
    }

    if (POSITION_MGR_DEBUG) {
      //Serial.print("Time [ms] : ");
      //Serial.print(currentTime_u32);
      //Serial.print(", X [mm] : ");
      //Serial.print(OdometryGetXMilliMeter());
      //Serial.print(", Y [mm] : ");
      //Serial.print(OdometryGetYMilliMeter());
      //Serial.print(", theta [rad] : ");
      //Serial.print(OdometryGetThetaRad());
      Serial.print("PosMgr| State : ");
      Serial.print(PositionMgrGetState());
      Serial.print(", ConsDist [top] : ");
      Serial.print(consigneDistance_d);
      Serial.print(", MesDist [top] : ");
      Serial.print(mesureDistance_d);
      Serial.print(", ComDis : ");
      Serial.print(commandeDistance_d);
      Serial.print(", ConsOrient [top] : ");
      Serial.print(consigneOrientation_d);
      Serial.print(", MesOrient [top] : ");
      Serial.print(mesureOrientation_d);
      Serial.print(", ComOrient : ");
      Serial.print(commandeOrientation_d);
      Serial.print(", ComGauche : ");
      Serial.print(commandeDistance_d - commandeOrientation_d);
      Serial.print(", ComDroite : ");
      Serial.print(commandeDistance_d + commandeOrientation_d);
      Serial.println();
    }

    if (timeMeasure_b) {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Position loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
    }
  }
}

/**
   @brief     This function computes a distance and an orientation to reach the specified target


   @param     x_m         : target x coordinate in meter
              y_m         : target y coordinate in meter
              theta_deg   : target theta corrdinate in degrees

*/
void PositionMgrGotoXYTheta(double x_m, double y_m, double theta_deg) {
  //IhmStop();
  positionMgrState_en_g = POSITION_STATE_MOVING;
}

/**
   @brief     This function computes the mouvement to reach a distance


   @param     distance_m  : distance to go to

   @result    none

*/
void PositionMgrGotoDistanceMilliMeter(double distanceMm_d, bool braking_b, double speed_d, double accel_d) {
  //IhmStop();
  PositionMgrStop();
  PositionMgrStart();
  positionMgrState_en_g = POSITION_STATE_MOVING;
  positionMgrMvtType_en_g = MVT_TYPE_DISTANCE;

  startDistance_i32_g = OdometryGetDistanceTop();
  startOrientation_i32_g = OdometryGetOrientationTop();

  /* Test if braking at the end of the ramp is required */
  if (braking_b == true)
    RampNew(&rampDistance_st_g, (int32_t)round(MilliMeterToTop(distanceMm_d)), 0, (int32_t)round(MilliMeterToTop(speed_d)), (int32_t)round(MilliMeterToTop(accel_d)));
  else
    RampNew(&rampDistance_st_g, (int32_t)round(MilliMeterToTop(distanceMm_d)), (int32_t)round(MilliMeterToTop(speed_d)), (int32_t)round(MilliMeterToTop(speed_d)), (int32_t)round(MilliMeterToTop(accel_d)));

  BlockDetectorStop(&blockDetectorOrientation_st_g);
}

/**
   @brief     This function computes the mouvement to reach an orientation


   @param     theta_deg  : orientation to go to

   @result    none

*/
void PositionMgrGotoOrientationDegree(double theta_deg, double speed_d, double accel_d) {
  //IhmStop();
  //Serial.println(theta_deg);
  PositionMgrStop();
  PositionMgrStart();
  positionMgrState_en_g = POSITION_STATE_MOVING;
  positionMgrMvtType_en_g = MVT_TYPE_ORIENTATION;

  startDistance_i32_g = OdometryGetDistanceTop();
  startOrientation_i32_g = OdometryGetOrientationTop();

  // TODO fix the double accel on rotation
  RampNew(&rampOrientation_st_g, (int32_t)round(RadToTop(theta_deg * PI / 180.0)), 0, (int32_t)round(MilliMeterToTop(speed_d)), (int32_t)round(MilliMeterToTop(2.0 * accel_d)));
  
  BlockDetectorStop(&blockDetectorOrientation_st_g);
}

/**
   @brief     This function returns the status of the position manager


   @param

   @result    positionMgrState_en_g

*/
PositionManagerStateEn PositionMgrGetState() {
  return positionMgrState_en_g;
}

void PositionMgrSetState(PositionManagerStateEn positionMgrState_en)
{
  positionMgrState_en_g = positionMgrState_en;
}

bool PositionMgrGetEmergencyState() {
  return emergencyActivated_b_g;
}

void PositionMgrSetEmergencyState(bool state) {
  if (state == false)
  {
    LedSetAnim(LED_COLOR, LED_ANIM_STATE_BLINK);
  }
  else
  {
    LedSetAnim(LED_COLOR, LED_ANIM_STATE_BLINK_TWICE);
  }
  emergencyActivated_b_g = state;
}

/**
   @brief     This function returns the position of the robot


   @param

   @result    TODO position?

*/
void PositionMgrGetPosition() {
}

void PositionMgrSetDistanceControl(bool state_b) {
  if (state_b == true) {
    PidStart(&pidDistance_st_g);
  } else {
    PidStop(&pidDistance_st_g);
  }
}

void PositionMgrSetDistanceCoefficientKp(double kp_d) {
  PidSetCoefficientKp(&pidDistance_st_g, kp_d);
}

void PositionMgrSetDistanceCoefficientKi(double ki_d) {
  PidSetCoefficientKi(&pidDistance_st_g, ki_d);
}

void PositionMgrSetDistanceCoefficientKd(double kd_d) {
  PidSetCoefficientKd(&pidDistance_st_g, kd_d);
}

void PositionMgrSetOrientationControl(bool state_b) {
  if (state_b == true) {
    PidStart(&pidOrientation_st_g);
  } else {
    PidStop(&pidOrientation_st_g);
  }
}

void PositionMgrSetOrientationCoefficientKp(double kp_d) {
  PidSetCoefficientKp(&pidOrientation_st_g, kp_d);
}

void PositionMgrSetOrientationCoefficientKi(double ki_d) {
  PidSetCoefficientKi(&pidOrientation_st_g, ki_d);
}

void PositionMgrSetOrientationCoefficientKd(double kd_d) {
  PidSetCoefficientKd(&pidOrientation_st_g, kd_d);
}

bool PositionMgrGetDistanceControl() {
  return PidGetEnable(&pidDistance_st_g);
}

double PositionMgrGetDistanceCoefficientKp() {
  return PidGetCoefficientKp(&pidDistance_st_g);
}

double PositionMgrGetDistanceCoefficientKi() {
  return PidGetCoefficientKi(&pidDistance_st_g);
}

double PositionMgrGetDistanceCoefficientKd() {
  return PidGetCoefficientKd(&pidDistance_st_g);
}

bool PositionMgrGetOrientationControl() {
  return PidGetEnable(&pidOrientation_st_g);
}

double PositionMgrGetOrientationCoefficientKp() {
  return PidGetCoefficientKp(&pidOrientation_st_g);
}

double PositionMgrGetOrientationCoefficientKi() {
  return PidGetCoefficientKi(&pidOrientation_st_g);
}

double PositionMgrGetOrientationCoefficientKd() {
  return PidGetCoefficientKd(&pidOrientation_st_g);
}

void PositionMgrTuneDistance(bool state_b)
{
  if (state_b == true)
  {
    positionTimeoutEnable_b = false;

    PositionMgrSetDistanceControl(true);
    PositionMgrSetOrientationControl(false);

    RampInit(&rampDistance_st_g);
    RampInit(&rampOrientation_st_g);

    BlockDetectorStop(&blockDetectorDistance_st_g);
    BlockDetectorStop(&blockDetectorOrientation_st_g);
  } else {
    PositionMgrStop();
    PositionMgrStart();
  }
}

void PositionMgrTuneOrientation(bool state_b)
{
  if (state_b == true)
  {
    positionTimeoutEnable_b = false;

    PositionMgrSetDistanceControl(false);
    PositionMgrSetOrientationControl(true);

    RampInit(&rampDistance_st_g);
    RampInit(&rampOrientation_st_g);

    BlockDetectorStop(&blockDetectorDistance_st_g);
    BlockDetectorStop(&blockDetectorOrientation_st_g);
  } else {
    PositionMgrStop();
    PositionMgrStart();
  }
}

void PositionMgrTuneDeadzone(bool state_b)
{
  if (state_b == true)
  {
    PositionMgrStop();
    positionMgrTuneDeadzone_b = true;
  } else {
    PositionMgrStart();
    positionMgrTuneDeadzone_b = false;
  }
}

/******************************************************************************
   Private functions definitions
 ******************************************************************************/
