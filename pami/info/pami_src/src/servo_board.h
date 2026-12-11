#ifndef servoboard_h_
#define servoboard_h_

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define SERVOMIN                  500 // 500us on 20ms
#define SERVOMAX                  2500 // 2500us on 20ms

#define SERVO_BOARD_NB_SERVO_CONTROLLER         2

#define SERVO_UNIT_DEG                          true
#define SERVO_UNIT_US                           false

#define SERVO_BOARD_ARM_LEFT_ID                 0
#define SERVO_BOARD_ARM_LEFT_SPEED              600.0
#define SERVO_BOARD_ARM_LEFT_SPEED_MAX          600.0 /* 600 [°/s] rounded from datasheet giving 0.1 [s/60°] */
#define SERVO_BOARD_ARM_LEFT_ACCEL              1200.0
#define SERVO_BOARD_ARM_LEFT_ACCEL_MAX          1200.0 /* No idea of the official spec */
#define SERVO_BOARD_ARM_LEFT_MIN                0.0
#define SERVO_BOARD_ARM_LEFT_MAX                180.0
#define SERVO_BOARD_ARM_LEFT_RETRACTED          75.0
#define SERVO_BOARD_ARM_LEFT_EXTENDED           125.0

#define SERVO_BOARD_ARM_RIGHT_ID                 1
#define SERVO_BOARD_ARM_RIGHT_SPEED              600.0 
#define SERVO_BOARD_ARM_RIGHT_SPEED_MAX          600.0 /* 600 [°/s] rounded from datasheet giving 0.1 [s/60°] */
#define SERVO_BOARD_ARM_RIGHT_ACCEL              1200.0
#define SERVO_BOARD_ARM_RIGHT_ACCEL_MAX          1200.0 /* No idea of the official spec */
#define SERVO_BOARD_ARM_RIGHT_MIN                0.0
#define SERVO_BOARD_ARM_RIGHT_MAX                180.0
#define SERVO_BOARD_ARM_RIGHT_RETRACTED          75.0
#define SERVO_BOARD_ARM_RIGHT_EXTENDED           125.0

/******************************************************************************
   Types declarations
 ******************************************************************************/
typedef struct
{
  bool enable_b;
  uint8_t id_u8;
  bool isFinished_b;
  float speed_f;
  float speedMax_f;
  float accel_f;
  float accelMax_f;
  uint32_t startTime_u32;
  uint32_t duration_u32;
  bool angleUnitDeg_b;       /* true for degrees, false for us */
  float angleMin_f;
  float angleMax_f;
  float angleCurrent_f;
  float angleTarget_f;
} ServoControllerSt; /* typedef for servo controller parameters */

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void ServoBoardInit();
void ServoBoardUpdate(bool timeeasure_b);
void ServoBoardSet(uint8_t servoId_u8, bool unitAngleDeg_b, float servoAngle_f);
void ServoBoardTest(uint8_t servoId_u8);

void ServoControllerInit(ServoControllerSt * servoController_st, uint8_t id_u8, bool angleUnitDeg_b, float angleMin_f, float angleMax_f, float angleCurrent_f, float speed_f, float accel_f);
void ServoControllerGotoStart(ServoControllerSt * servoController_st);
void ServoControllerGotoEnd(ServoControllerSt * servoController_st);
bool ServoControllerSetTarget(uint8_t id_u8, float angleTarget_f, float speed_f, float acceleration_f, uint32_t delaySuppMs_u32);
bool ServoControllerSetPosition(uint8_t id_u8, float angleTarget_f, uint32_t delaySuppMs_u32);
bool ServoControllerSetSpeed(uint8_t id_u8, float speed_f);
bool ServoControllerSetAcceleration(uint8_t id_u8, float acceleration_f);
float ServoControllerGetAngleMin(uint8_t id_u8);
float ServoControllerGetAngleMax(uint8_t id_u8);
bool ServoControllerIsFinished(uint8_t id_u8);
void ServoControllerSetEnable(ServoControllerSt * servoController_st, bool enable_b);
bool ServoControllerGetEnable(ServoControllerSt * servoController_st);

#endif
