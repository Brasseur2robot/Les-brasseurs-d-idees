/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include <ItemBool.h>
#include <ItemCommand.h>
#include <ItemLabel.h>
#include <ItemList.h>
#include <ItemRange.h>
#include <ItemSubMenu.h>
#include <ItemToggle.h>
#include <ItemValue.h>
#include <LcdMenu.h>
#include <MenuScreen.h>
#include <display/DFRobot_RGBLCD1602_Adapter.h>
#include <renderer/CharacterDisplayRenderer.h>
#include <SimpleRotary.h>
#include <input/SimpleRotaryAdapter.h>
#include "DFRobot_RGBLCD1602.h"
#include "config.h"
#include "action_mgr.h"
#include "actuator_dxl.h"
#include "controller.h"
#include "color_sensor.h"
#include "eeprom.h"
#include "ihm.h"
#include "io_expander.h"
#include "motor.h"
#include "position_mgr.h"
#include "robot_mgr.h"
#include "servo_board.h"
#include "sound.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define IHM_DEBUG false
#define IHM_UPDATE_PERIOD 0.1 /* Refresh rate of the display 1/0.1 = 10fps */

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
DFRobot_RGBLCD1602 lcd(IHM_LCD_I2C_ADD, 16, 2);
DFRobot_RGBLCD1602_Adapter lcdAdapter(&lcd);
CharacterDisplayRenderer renderer(&lcdAdapter, 16, 2);
LcdMenu menu(renderer);
SimpleRotary encoder(IHM_ENCODER_PIN_A, IHM_ENCODER_PIN_B, IHM_ENCODER_SW_PIN);
SimpleRotaryAdapter encoderA(&menu, &encoder);

bool Input0_b = false;

uint8_t selectedColor = 0;
std::vector<const char*> colors = {"None", "Blue", "Yellow"};

int selectedId = 0;
uint8_t Ids[10] = { 10, 11, 20, 21, 22, 23, 24, 25, 26, 27 };
float dxlPosition = ACTUATOR_DXL_BARREL_START;

bool Autonome = false;

uint16_t colorBlue_u16 = 0;
uint16_t colorYellow_u16 = 0;
bool measureAsked_b = false;

int selectedServoId = 0;

int selectedVolume = SOUND_VOLUME;

double controlDistancePidKp;
double controlDistancePidKi;
double controlDistancePidKd;
double controlOrientationPidKp;
double controlOrientationPidKi;
double controlOrientationPidKd;
uint16_t motorDeadzone;
double servoWheelBottomSpeed_d;
double servoWheelTopSpeed_d;

bool ihmCalibCW_b_g = false;

void changeColor()
{
  /* Set color to none */
  if (selectedColor == 0)
  {
    IhmSetColor(0, 255, 0);
    RobotMgrSetColor(ROBOT_COLOR_NONE);
  } else if (selectedColor == 1)
  {
    /* Set color to blue */
    IhmSetColor(0, 0, 255);
    RobotMgrSetColor(ROBOT_COLOR_BLUE);

  } else if (selectedColor == 2)
  {
    /* Set color to yellow */
    IhmSetColor(255, 255, 0);
    RobotMgrSetColor(ROBOT_COLOR_YELLOW);
  }
}

MENU_SCREEN(CalibrationScreen, CalibrationItems,
            ITEM_BOOL_REF("Direction", ihmCalibCW_b_g, "CW", "CWW", [](const Ref<bool> value) {
              Serial.println(value.value ? "CW" : "CWW");
            }),
            ITEM_COMMAND("Distance", []() {
              /* */
              RobotMgrSetState(ROBOT_STATE_BORDER_CALIB);
              RobotMgrSetMoveOrderArray(calibDistanceMoveOrderArray, CALIB_DISTANCE_MOVE_ORDER_NB);
              RobotMgrSetWaitingTimer(2000);
            }),
            ITEM_COMMAND("Rotation", []() {
              /* */
              RobotMgrSetState(ROBOT_STATE_BORDER_CALIB);
              if (ihmCalibCW_b_g == true)
                RobotMgrSetMoveOrderArray(calibRotationCWMoveOrderArray, CALIB_ROTATION_MOVE_ORDER_NB);
              else
                RobotMgrSetMoveOrderArray(calibRotationCCWMoveOrderArray, CALIB_ROTATION_MOVE_ORDER_NB);
              RobotMgrSetWaitingTimer(2000);
            }),
            ITEM_COMMAND("Square", []() {
              /* */
              RobotMgrSetState(ROBOT_STATE_BORDER_CALIB);
              if (ihmCalibCW_b_g == true)
                RobotMgrSetMoveOrderArray(calibSquareCWMoveOrderArray, CALIB_SQUARE_MOVE_ORDER_NB);
              else
                RobotMgrSetMoveOrderArray(calibSquareCCWMoveOrderArray, CALIB_SQUARE_MOVE_ORDER_NB);
              RobotMgrSetWaitingTimer(2000);
            }),
            );

MENU_SCREEN(DistanceScreen, DistanceItems,
              ITEM_BOOL("Tune Pdist", false, "On", "Off", [](const bool value) {
              /* if true, tune mode is on, if false, normal mode is on*/
              if (value == true) {
                /* tune */
                PositionMgrTuneDistance(true);
              } else {
                /* Disable tune mode */
                PositionMgrTuneDistance(false);
              }
              Serial.println(value ? "Dist tune" : "Dist not tune");
            }),
            ITEM_RANGE_REF<double>("Kp", controlDistancePidKp, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetDistanceCoefficientKp(value_d / 100.0);
              EepromSetDouble("pidDistKP", value_d / 100.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Ki", controlDistancePidKi, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetDistanceCoefficientKi(value_d / 100.0);
              EepromSetDouble("pidDistKI", value_d / 100.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Kd", controlDistancePidKd, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetDistanceCoefficientKd(value_d / 1000.0);
              EepromSetDouble("pidDistKD", value_d / 1000.0);
            }, "%0.1f"),
            );

MENU_SCREEN(OrientationScreen, OrientationItems,
            ITEM_BOOL("Tune POrie", false, "On", "Off", [](const bool value) {
              /* if true, tune mode is on, if false, normal mode is on*/
              if (value == true) {
                /* tune */
                PositionMgrTuneOrientation(true);
              } else {
                /* Disable tune mode */
                PositionMgrTuneOrientation(false);
              }
              Serial.println(value ? "Orie tune" : "Orie not tune");
            }),
            ITEM_RANGE_REF<double>("Kp", controlOrientationPidKp, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKp(value_d / 1000.0);
              EepromSetDouble("pidOrieKP", value_d / 1000.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Ki", controlOrientationPidKi, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKi(value_d / 1000.0);
              EepromSetDouble("pidOrieKI", value_d / 1000.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Kd", controlOrientationPidKd, -0.1, 0.0, 10.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKd(value_d / 10000.0);
              EepromSetDouble("pidOrieKD", value_d / 10000.0);
            }, "%0.1f"),
            );

MENU_SCREEN(DeadzoneScreen, DeadzoneItems,
            ITEM_BOOL("Tune Dzone", false, "On", "Off", [](const bool value) {
              /* if true, tune mode is on, if false, normal mode is on*/
              if (value == true) {
                /* tune */
                PositionMgrTuneDeadzone(true);
              } else {
                /* Disable tune mode */
                PositionMgrTuneDeadzone(false);
              }
              Serial.println(value ? "Dzone tune" : "Dzone not tune");
            }),
            ITEM_RANGE_REF<uint16_t>("Dzone", motorDeadzone, 1, 0, 50, [](const Ref<uint16_t> value_u16) {
              /* Sets the coefficient accordingly and save it */
              MotorSetDeadzone(value_u16);
              EepromSetUInt("motorDeadZone", value_u16);
              Serial.print("Deadzone set to : ");
              Serial.println(value_u16);
            }, "%d"),
            );

MENU_SCREEN(ControlCfgScreen, ControlCfgItems,
            ITEM_SUBMENU("Deadzone", DeadzoneScreen),
            ITEM_SUBMENU("Distance", DistanceScreen),
            ITEM_SUBMENU("Orientation", OrientationScreen),
            ITEM_COMMAND("Reset param", []() {
              /* Reset all gains */
              EepromReset();
            }),
            );

MENU_SCREEN(InputDbgScreen, InputDbgItems,
            ITEM_VALUE("Io 0 ", Input0_b, "%d")
            );

float targetR;
float targetL;
MENU_SCREEN(ServoCfgScreen, ServoCfgItems,
            ITEM_RANGE_REF<double>("Wheel Bt", servoWheelBottomSpeed_d, -10.0, SERVO_BOARD_WHEEL_BOTTOM_MIN, SERVO_BOARD_WHEEL_BOTTOM_MAX, [](const Ref<double> value_d) {
              if(!ServoControllerSetTarget(SERVO_BOARD_WHEEL_BOTTOM_ID, value_d, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY))
              {
                Serial.println("Target impossible.");
              }
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Wheel Tp", servoWheelTopSpeed_d, -10.0, SERVO_BOARD_WHEEL_TOP_MIN, SERVO_BOARD_WHEEL_TOP_MAX, [](const Ref<double> value_d) {
              if(!ServoControllerSetTarget(SERVO_BOARD_WHEEL_TOP_ID, value_d, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY))
              {
                Serial.println("Target impossible.");
              }
            }, "%0.1f"),
            ITEM_COMMAND("Set SHOOT Yellow", []() {
              /* Register both speed in the action catalog, step 0 is bottom wheel spinup, step 1 is top wheel spinup */
              ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 0, servoWheelBottomSpeed_d);
              ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_YELLOW, 1, servoWheelTopSpeed_d);
              /* Register parameters in eeprom */
              EepromSetDouble("actShootYllwBt", servoWheelBottomSpeed_d);
              EepromSetDouble("actShootYllwTp", servoWheelTopSpeed_d);
              /* Slow down the wheels */
              ServoControllerSetTarget(SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY);
              ServoControllerSetTarget(SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_STOPPED, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY);
            }),
            ITEM_COMMAND("Set SHOOT Blue", []() {
              /* Register both speed in the action catalog, step 0 is bottom wheel spinup, step 1 is top wheel spinup */
              ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 0, servoWheelBottomSpeed_d);
              ActionMgrSetActionStepTarget(ACTION_MGR_ID_SHOOT_BLUE, 1, servoWheelTopSpeed_d);
              /* Register parameters in eeprom */
              EepromSetDouble("actShootBlueBt", servoWheelBottomSpeed_d);
              EepromSetDouble("actShootBlueTp", servoWheelTopSpeed_d);
              /* Slow down the wheels */
              ServoControllerSetTarget(SERVO_BOARD_WHEEL_BOTTOM_ID, SERVO_BOARD_WHEEL_BOTTOM_STOPPED, SERVO_BOARD_WHEEL_BOTTOM_SPEED, SERVO_BOARD_WHEEL_BOTTOM_ACCEL, NODELAY);
              ServoControllerSetTarget(SERVO_BOARD_WHEEL_TOP_ID, SERVO_BOARD_WHEEL_TOP_STOPPED, SERVO_BOARD_WHEEL_TOP_SPEED, SERVO_BOARD_WHEEL_TOP_ACCEL, NODELAY);
            }),
            );

MENU_SCREEN(MotorCfgScreen, MotorCfgItems,
            ITEM_RANGE<int>(
              "Left", 0, -5, -255, 255, [](const int value) {
                /* Apply speed */
                MotorLeftSetSpeed(value);
                Serial.print("Left Speed : ");
                Serial.println(value);
              },
              "%d"),
            ITEM_RANGE<int>(
              "Right", 0, -5, -255, 255, [](const int value) {
                /* Apply speed */
                MotorRightSetSpeed(value);
                Serial.print("Right Speed : ");
                Serial.println(value);
              },
              "%d")
            );

MENU_SCREEN(DynamixelCfgScreen, DynamixelID10Items,
            ITEM_RANGE_REF<int>(
              "Dxl Id", selectedId, -1, 0, 9, [](const Ref<int> value) {
                Serial.print("Dxl Id : ");
                //Serial.println(value.value);
                Serial.println(Ids[value.value]);
                // Refresh the data of the currently selected servo
                dxlPosition = ActuatorDxlGetPresentPosition(Ids[value.value]);
                Serial.print("Position read : ");
                Serial.println(dxlPosition);
                // Refresh the menu
                menu.refresh();
              },
              "%d"),
            ITEM_TOGGLE("Led", [](bool state) {
              ActuatorDxlSetLed(Ids[selectedId], state);
            }),
            ITEM_RANGE_REF<float>(
              "Position", dxlPosition, -5.0f, ACTUATOR_DXL_BARREL_MIN, ACTUATOR_DXL_BARREL_MAX, [](const Ref<float> value) {
                ActuatorDxlSetGoalPosition(Ids[selectedId], dxlPosition);
              },
              "%0.1f")
            );

MENU_SCREEN(ColorSensorScreen, ColorSensorItems,
            ITEM_COMMAND("Color measure", []() {
              /* Start a measurement */
              ColorSensorStartMeasure();
              measureAsked_b = true;
            }),
            ITEM_VALUE("Blue  ", colorBlue_u16, "%d"),
            ITEM_VALUE("Yellow", colorYellow_u16, "%d")
            );

MENU_SCREEN(ActionScreen, ActionItems,
            ITEM_COMMAND("Do READY", []() {
              /* Launch action Ready */
              ActionMgrSetNextAction(ACTION_MGR_ID_READY, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do GRAB BOXES", []() {
              /* Launch action Grab boxes */
              ActionMgrSetNextAction(ACTION_MGR_ID_GRAB_BOXES, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do RELEASE BOXES", []() {
              /* Launch action Transport mode */
              ActionMgrSetNextAction(ACTION_MGR_ID_RELEASE_BOXES, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do HOLY GRAIL", []() {
              /* Launch action Sort All */
              ActionMgrSetNextAction(ACTION_MGR_ID_HOLY_GRAIL, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do SHOOT YELLOW", []() {
              /* Launch action Eject */
              ActionMgrSetNextAction(ACTION_MGR_ID_SHOOT_YELLOW, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do SHOOT BLUE", []() {
              /* Launch action Eject */
              ActionMgrSetNextAction(ACTION_MGR_ID_SHOOT_BLUE, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do SHUTDOWN", []() {
              /* Launch action Discard */
              ActionMgrSetNextAction(ACTION_MGR_ID_SHUTDOWN, WAIT_ACTION_END);
            })            
            );

MENU_SCREEN(SoundScreen, SoundItems,
            ITEM_RANGE_REF<int>(
              "Vol", selectedVolume, -1, 0, 30, [](const Ref<int> value) {
                //Serial.print("Dxl Id : ");
                //Serial.println(value.value);
                SoundSetVolume(selectedVolume);
            },"%d"),
            ITEM_COMMAND("Play start", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_START);
            }),
            ITEM_COMMAND("Play walking", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_WALKING);
            }),
            ITEM_COMMAND("Play obstacle", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_OBSTACLE);
            }),
            ITEM_COMMAND("Play loading", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_LOADING);
            }),
            ITEM_COMMAND("Play unloading", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_UNLOADING);
            }),
            ITEM_COMMAND("Play explosion", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_EXPLOSION);
            }),
            ITEM_COMMAND("Play winner", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_WINNER);
            }),
            ITEM_COMMAND("Play game over", []() {
              /* Launch action Ready */
              SoundPlay(SOUND_GAME_OVER);
            })
            );

/* TODO Submenu with files detected to add in the menu */
MENU_SCREEN(SDFilesScreen, SDFilesItems,
            ITEM_LABEL("Files"),
            ITEM_BASIC("No files")
            );

MENU_SCREEN(mainScreen, mainItems,
#if DEBUG_SIMULATION
            ITEM_BASIC("Robot Setup SIM"),
#else
            ITEM_BASIC("Robot Setup"),
#endif
            ITEM_LIST_REF("Color", colors, [](const Ref<uint8_t> color) {
              if (IHM_DEBUG)
              {
                Serial.print("Ihm|Color : ");
                Serial.println(colors[color.value]);
              }
              changeColor();
              }, selectedColor),
            
            ITEM_SUBMENU("SD Files", SDFilesScreen),

            ITEM_BOOL("Mode", true, "Autonome", "Manette", [](const bool value) {
              /* if true, autonomous mode is on, if false, controller mode is on*/
              if (value == true) {
                /* Set the autonomous mode */
                //TODO do an elegant Position Mgr Start (to start pids to the actual point)
                PositionMgrStart();
                /* Disable the controller mode */
                controllerEnable(false);
              } else {
                /* Disable autonomous mode */
                //TODO replace with an elegant PositionMgrStop()
                PositionMgrStop();
                //ActionMgrSetNextAction(ACTION_MGR_ID_TRANSPORT, WAIT_ACTION_END);
                /* Enable controller mode */
                controllerEnable(true);
              }
              Serial.println(value ? "Autonome" : "Manette");
            }),

            ITEM_SUBMENU("Color Sensor", ColorSensorScreen),

            ITEM_SUBMENU("Action", ActionScreen),

            ITEM_SUBMENU("Play sound", SoundScreen),

            ITEM_SUBMENU("Motor Cfg", MotorCfgScreen),

            ITEM_SUBMENU("Dynamixel Cfg", DynamixelCfgScreen),

            ITEM_SUBMENU("Servo Cfg", ServoCfgScreen),

            ITEM_SUBMENU("Input debug", InputDbgScreen),

            ITEM_SUBMENU("Control Cfg", ControlCfgScreen),

            ITEM_SUBMENU("Calibration", CalibrationScreen),
            );

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void IhmInit() {
  renderer.begin();
  menu.setScreen(mainScreen);
  dxlPosition = ActuatorDxlGetPresentPosition(Ids[selectedId]);
  Serial.print("Position read : ");
  Serial.println(dxlPosition);
  /* Set RGB color to orange, signaling that the robot init is not finished */
  IhmSetColor(255, 165, 0);

  /* Set the values of the menu */
  controlDistancePidKp = PositionMgrGetDistanceCoefficientKp() * 100.0;
  controlDistancePidKi = PositionMgrGetDistanceCoefficientKi() * 100.0;
  controlDistancePidKd = PositionMgrGetDistanceCoefficientKd() * 1000.0;
  controlOrientationPidKp = PositionMgrGetOrientationCoefficientKp() * 1000.0;
  controlOrientationPidKi = PositionMgrGetOrientationCoefficientKi() * 1000.0;
  controlOrientationPidKd = PositionMgrGetOrientationCoefficientKd() * 10000.0;
  motorDeadzone = MotorGetDeadzone();
  servoWheelBottomSpeed_d = SERVO_BOARD_WHEEL_BOTTOM_STOPPED;
  servoWheelTopSpeed_d = SERVO_BOARD_WHEEL_TOP_STOPPED;
}

void IhmUpdate(bool timeMeasure_b) {
  uint32_t currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32; /* Quick fix to not have a big time calculated at first execution */

  uint32_t durationMeasureStart_u32 = 0;
  uint32_t durationMeasure_u32 = 0;

  /* Manages the update loop every update period */
  if ((currentTime_u32 - lastExecutionTime_u32) >= (IHM_UPDATE_PERIOD * 1000.0)) {
    /* Store the last execution time */
    lastExecutionTime_u32 = currentTime_u32;

    /* Measure execution time if needed */
    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual Code */
    if (measureAsked_b == true)
    {
      /* test if measure is done */
      if (ColorSensorIsFinished() == true)
      {
        measureAsked_b = false;
        colorBlue_u16 = ColorSensorGetBlue();
        colorYellow_u16 = ColorSensorGetYellow();
      }
    }

    Input0_b = IoExpanderGet(IOX_GRAB_END_STOP);

    menu.poll();

    /* Measure execution time if needed */
    if (timeMeasure_b) {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Ihm loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
    }
  }
  /* Should be done as quick as possible*/
  encoderA.observe();
}

void IhmSetColor(uint8_t red, uint8_t green, uint8_t blue)
{
  lcdAdapter.setRGBcolor(red, green, blue);
  lcdAdapter.show();
}

void IhmClearFileList()
{
  while (SDFilesScreen->size() > 1)
  {
    SDFilesScreen->removeLastItem();
  }
}

void IhmAddFile(const char * filename)
{
  Serial.print("Adding file : ");
  Serial.println(filename);
  SDFilesScreen->addItem( ITEM_BASIC(filename) );
  menu.refresh();
  //Serial.println( SDFilesScreen->getItemAt(1)->getText() );
}
