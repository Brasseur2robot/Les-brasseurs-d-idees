/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "controller.h"
#include "com_wifi.h"
#include "eeprom.h"
#include "ihm.h"
#include "io_expander.h"
#include "led.h"
#include "motor.h"
#include "obstacle_sensor.h"
#include "odometry.h"
#include "position_mgr.h"
#include "robot_mgr.h"
#include "sdcard.h"
#include "sensor.h"
#include "servo_board.h"
#include "trajectory_mgr.h"
#include "Wire.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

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

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void setup() {
  Serial.begin(SERIAL_SPEED);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000UL);

  pinMode(SWITCH_COLOR_PIN, INPUT_PULLUP);
  pinMode(SWITCH_MODE_PIN, INPUT_PULLUP);

  /* Init de tous les modules */
  Serial.println();
  Serial.println("Init Pami Brd");
  //ActuatorInit();
  LedInit();
  ActionMgrInit();
  ComWifiInit();
  //ControllerInit(false);
  EepromInit();
  IoExpanderInit();
  MotorInit();
  ObstacleSensorInit();
  OdometryInit();
  PositionMgrInit();
  IhmInit();
  SdcardInit();
  //SensorInit();
  TrajectoryMgrInit();
  RobotMgrInit();

  pinMode(SWITCH_REED_START_PIN, INPUT_PULLUP);
}

void loop() {
  //Serial.println(digitalRead(SWITCH_REED_START_PIN));
  //MotorTest(255);
  //OdometryEncoderTest();
  //ActuatorUpdate(DEBUG_TIME);
  ActionMgrUpdate(DEBUG_TIME);
  //SensorUpdate(DEBUG_TIME);
  //ControllerUpdate(DEBUG_TIME);
  IhmUpdate(DEBUG_TIME); /* Takes too much time, 74ms, now on esp32 26ms */
  LedUpdate(DEBUG_TIME);
  PositionMgrUpdate(DEBUG_TIME);
  RobotMgrUpdate(DEBUG_TIME);
  ServoBoardUpdate(DEBUG_TIME);
  TrajectoryMgrUpdate(DEBUG_TIME);
}
