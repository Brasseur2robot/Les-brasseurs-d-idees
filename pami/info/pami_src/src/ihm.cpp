
/******************************************************************************
  Included Files
******************************************************************************/
#include <Wire.h>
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
#include <U8g2lib.h>
#include <display/U8g2DisplayAdapter.h>
#include <renderer/GraphicalDisplayRenderer.h>
#include <SimpleRotary.h>
#include <input/SimpleRotaryAdapter.h>
#include "config.h"
#include "controller.h"
#include "eeprom.h"
#include "ihm.h"
#include "motor.h"
#include "obstacle_sensor.h"
#include "odometry.h"
#include "position_mgr.h"
#include "robot_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define IHM_DEBUG             false
#define IHM_UPDATE_PERIOD_S   0.1   /* Refresh rate of the display 1/0.1 = 10fps */

/******************************************************************************
   Module Global Variables
 ******************************************************************************/
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
U8g2DisplayAdapter display(&u8g2);
GraphicalDisplayRenderer renderer(&display, u8g2_font_6x10_tf);
LcdMenu menu(renderer);
SimpleRotary encoder(IHM_ENCODER_PIN_A, IHM_ENCODER_PIN_B, IHM_ENCODER_SW_PIN);
SimpleRotaryAdapter encoderA(&menu, &encoder);

//IhmDisplayScreenEn ihmDisplayScreen_en_g;
bool IhmEnable_b = false;

double controlDistancePidKp;
double controlDistancePidKi;
double controlDistancePidKd;
double controlOrientationPidKp;
double controlOrientationPidKi;
double controlOrientationPidKd;
uint16_t motorDeadzone;

bool ihmCalibCW_b_g = false;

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
            ITEM_RANGE_REF<double>("Kp", controlDistancePidKp, -0.1, 0.0, 100.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetDistanceCoefficientKp(value_d / 100.0);
              EepromSetDouble("pidDistKP", value_d / 100.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Ki", controlDistancePidKi, -0.1, 0.0, 100.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetDistanceCoefficientKi(value_d / 100.0);
              EepromSetDouble("pidDistKI", value_d / 100.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Kd", controlDistancePidKd, -0.1, 0.0, 100.0, [](const Ref<double> value_d) {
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
            ITEM_RANGE_REF<double>("Kp", controlOrientationPidKp, -1.0, 0.0, 100.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKp(value_d / 100.0);
              EepromSetDouble("pidOrieKP", value_d / 1000.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Ki", controlOrientationPidKi, -1.0, 0.0, 100.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKi(value_d / 100.0);
              EepromSetDouble("pidOrieKI", value_d / 1000.0);
            }, "%0.1f"),
            ITEM_RANGE_REF<double>("Kd", controlOrientationPidKd, -1.0, 0.0, 100.0, [](const Ref<double> value_d) {
              /* Sets the coefficient accordingly and save it */
              PositionMgrSetOrientationCoefficientKd(value_d / 1000.0);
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

MENU_SCREEN(SDFilesScreen, SDFilesItems,
            ITEM_LABEL("Files"),
            ITEM_BASIC("No files")
            );

            MENU_SCREEN(ActionScreen, ActionItems,
            ITEM_COMMAND("Do READY", []() {
              /* Launch action Ready */
              ActionMgrSetNextAction(ACTION_MGR_ID_READY, WAIT_ACTION_END);
            }),
            ITEM_COMMAND("Do SHUTDOWN", []() {
              /* Launch action Discard */
              ActionMgrSetNextAction(ACTION_MGR_ID_SHUTDOWN, WAIT_ACTION_END);
            })            
            );

uint8_t selectedColor = 0;
std::vector<const char*> colors = {"None", "Blue", "Yellow"};

MENU_SCREEN(mainScreen, mainItems,
#if DEBUG_SIMULATION
            ITEM_BASIC("Pami Setup SIM"),
#else
            ITEM_BASIC("Pami Setup"),
#endif
            ITEM_LIST_REF("Color", colors, [](const Ref<uint8_t> color) {
              if (IHM_DEBUG)
              {
                Serial.print("Ihm|Color : ");
                Serial.println(colors[color.value]);
              }
              IhmChangeColor();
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

            ITEM_SUBMENU("Action", ActionScreen),

            ITEM_SUBMENU("Control Cfg", ControlCfgScreen),

            ITEM_SUBMENU("Calibration", CalibrationScreen),
            );

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void IhmInit()
{
  /* Load the values of the menu */
  controlDistancePidKp = PositionMgrGetDistanceCoefficientKp() * 100.0;
  controlDistancePidKi = PositionMgrGetDistanceCoefficientKi() * 100.0;
  controlDistancePidKd = PositionMgrGetDistanceCoefficientKd() * 1000.0;
  controlOrientationPidKp = PositionMgrGetOrientationCoefficientKp() * 100.0;
  controlOrientationPidKi = PositionMgrGetOrientationCoefficientKi() * 100.0;
  controlOrientationPidKd = PositionMgrGetOrientationCoefficientKd() * 1000.0;
  motorDeadzone = MotorGetDeadzone();

  renderer.begin();
  renderer.setItemFont(mainItems[0], u8g2_font_7x13B_tf);
  renderer.setItemFont(ControlCfgItems[0], u8g2_font_7x13B_tf);
  renderer.setItemFont(DeadzoneItems[0], u8g2_font_7x13B_tf);
  renderer.setItemFont(OrientationItems[0], u8g2_font_7x13B_tf);
  renderer.setItemFont(DistanceItems[0], u8g2_font_7x13B_tf);
  renderer.setItemFont(CalibrationItems[0], u8g2_font_7x13B_tf);

  menu.setScreen(mainScreen);

  IhmStart();
}

void IhmStart()
{
  IhmEnable_b = true;
}

void IhmStop()
{
  IhmEnable_b = false;
}

void IhmUpdate(bool timeMeasure_b)
{
  if (IhmEnable_b == true)
  {
    uint32_t currentTime_u32 = millis();
    static uint32_t lastExecutionTime_u32 = currentTime_u32;  /* Quick fix to not have a big time calculated at first execution */
    static uint8_t trajectoryIndex_u8 = 0;

    uint32_t durationMeasureStart_u32 = 0;
    uint32_t durationMeasure_u32 = 0;

    /* Manages the update loop every update period */
    if ( ( currentTime_u32 - lastExecutionTime_u32 ) >= (IHM_UPDATE_PERIOD_S * 1000.0) )
    {
      /* Store the last execution time */
      lastExecutionTime_u32 = currentTime_u32;
      
      /* Measure execution time if needed */
      if (timeMeasure_b)
        durationMeasureStart_u32 = micros();

      /* Actual code */
      if (IhmEnable_b == true)
      {
        menu.poll();
      }

      /* Measure execution time if needed */
      if (timeMeasure_b)
      {
        durationMeasure_u32 = micros() - durationMeasureStart_u32;
        Serial.print("Ihm loop lasted ");
        Serial.print(durationMeasure_u32);
        Serial.print(" us, ");
      }
    }
    /* Should be done as quick as possible*/
    encoderA.observe();
  }
}

void IhmChangeColor()
{
  /* Set color to none */
  if (selectedColor == 0)
  {
    RobotMgrSetColor(ROBOT_COLOR_NONE);
  } else if (selectedColor == 1)
  {
    /* Set color to blue */
    RobotMgrSetColor(ROBOT_COLOR_BLUE);

  } else if (selectedColor == 2)
  {
    /* Set color to yellow */
    RobotMgrSetColor(ROBOT_COLOR_YELLOW);
  }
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
}
