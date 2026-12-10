#ifndef servoboard_h_
#define servoboard_h_

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define SERVO_BOARD_ADDRESS       0x40
#define SERVOMIN                  103 // This is the 'minimum' pulse length count (out of 4096) 500us on 20ms
#define SERVOMAX                  512 // This is the 'maximum' pulse length count (out of 4096) 2500us on 20ms
#define SERVO_FREQ                50  // Analog servos run at ~50 Hz updates

#define SERVO_BOARD_NB_SERVO_CONTROLLER         2

#define SERVO_UNIT_DEG                          true
#define SERVO_UNIT_US                           false

#define SERVO_BOARD_WHEEL_BOTTOM_ID             0
#define SERVO_BOARD_WHEEL_BOTTOM_SPEED          1000.0  /* [us/s] */
#define SERVO_BOARD_WHEEL_BOTTOM_SPEED_MAX      1000.0  /* [us/s] */
#define SERVO_BOARD_WHEEL_BOTTOM_ACCEL          750.0   /* [us/s2] */
#define SERVO_BOARD_WHEEL_BOTTOM_ACCEL_MAX      750.0   /* [us/s2] */
#define SERVO_BOARD_WHEEL_BOTTOM_MIN            1000.0  /* [us] */
#define SERVO_BOARD_WHEEL_BOTTOM_MAX            2000.0  /* [us] */
#define SERVO_BOARD_WHEEL_BOTTOM_STOPPED        1000.0  /* [us] */
#define SERVO_BOARD_WHEEL_BOTTOM_SPINNING       1150.0  /* [us] */


#define SERVO_BOARD_WHEEL_TOP_ID                1
#define SERVO_BOARD_WHEEL_TOP_SPEED             1000.0  /* [us/s] */
#define SERVO_BOARD_WHEEL_TOP_SPEED_MAX         1000.0  /* [us/s] */
#define SERVO_BOARD_WHEEL_TOP_ACCEL             750.0   /* [us/s2] */
#define SERVO_BOARD_WHEEL_TOP_ACCEL_MAX         750.0   /* [us/s2] */
#define SERVO_BOARD_WHEEL_TOP_MIN               1000.0  /* [us] */
#define SERVO_BOARD_WHEEL_TOP_MAX               2000.0  /* [us] */
#define SERVO_BOARD_WHEEL_TOP_STOPPED           1000.0  /* [us] */
#define SERVO_BOARD_WHEEL_TOP_SPINNING          1100.0  /* [us] */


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
double ServoControllerGetPosition(uint8_t id_u8);
bool ServoControllerSetSpeed(uint8_t id_u8, float speed_f);
bool ServoControllerSetAcceleration(uint8_t id_u8, float acceleration_f);
float ServoControllerGetAngleMin(uint8_t id_u8);
float ServoControllerGetAngleMax(uint8_t id_u8);
bool ServoControllerIsFinished(uint8_t id_u8);
void ServoControllerSetEnable(ServoControllerSt * servoController_st, bool enable_b);
bool ServoControllerGetEnable(ServoControllerSt * servoController_st);

#endif
