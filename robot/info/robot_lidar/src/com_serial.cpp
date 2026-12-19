/******************************************************************************
  Included Files
******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "com_serial.h"
#include "led.h"
#include "lidar.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define DEBUG_COM_SERIAL    false

/******************************************************************************
  Types declarations
******************************************************************************/

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
HardwareSerial comSerial(0);

/******************************************************************************
   Module Global Variables
 ******************************************************************************/

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void ComSerialInit() {

  // Start Serial 0 with the defined RX and TX pins and a baud rate of 1000000
  comSerial.begin(1000000, SERIAL_8N1, 44, 43);
  Serial.println("Init done");
}

void ComSerialUpdate() {
  /* test if new message was received */
  ComSerialReceiveMessage();
}

bool ComSerialSendMessage(uint16_t msgId_u16, int16_t playload1_i16, int16_t playload2_i16, int16_t playload3_i16)
{
  bool result_b = false;

  String msg = "";
  msg = (String(msgId_u16) + ";" + String(playload1_i16) + ";" + String(playload2_i16) + ";" + String(playload3_i16) + "\n");

  /* Send the msg */
  comSerial.print(msg);

  if (DEBUG_COM_SERIAL)
  {
    Serial.print("ObsSensor|Sending msg : " + msg);
  }

  return result_b;
}

bool ComSerialReceiveMessage()
{
  bool result_b = false;

  uint16_t msgId_u16 = 0;
  int16_t msgPlayload1_i16 = 0;
  int16_t msgPlayload2_i16 = 0;
  int16_t msgPlayload3_i16 = 0;
  // Point to store adversary pose

  while (comSerial.available() > 0)
  {
    String msg = comSerial.readStringUntil('\n');
    int separatorIndex = msg.indexOf(';');
    int secondSeparatorIndex = msg.indexOf(';',separatorIndex+1);
    int lastSeparatorIndex = msg.lastIndexOf(';');

    msgId_u16 = (uint16_t)msg.substring(0, separatorIndex).toInt();
    msgPlayload1_i16 = (int16_t)msg.substring(separatorIndex + 1, secondSeparatorIndex).toInt();
    msgPlayload2_i16 = (int16_t)msg.substring(secondSeparatorIndex + 1, lastSeparatorIndex).toInt();
    msgPlayload3_i16 = (int16_t)msg.substring(lastSeparatorIndex + 1).toInt();

    switch(msgId_u16)
    {
      case LIDAR_ID_NONE:
        /* error? */
        break;
      
      case LIDAR_ID_PING:
        /* Ping? should answer ping */
        if ( (msgPlayload1_i16 == LIDAR_PLAYLOAD_PING) && ( msgPlayload2_i16== LIDAR_PLAYLOAD_PING) && ( msgPlayload3_i16== LIDAR_PLAYLOAD_PING))
        {
          ComSerialSendMessage(LIDAR_ID_PING, LIDAR_PLAYLOAD_PING, LIDAR_PLAYLOAD_PING, LIDAR_PLAYLOAD_PING);
          if (DEBUG_COM_SERIAL)
          {
            Serial.println("ComSerial|Received ping, answered ping.");
          }
        }
        else
        {
          // incorrect playload
        }
        break;
      
      case LIDAR_ID_START_TRACKING:
        /* Set the expected position of opponent */  
        LidarStartTracking(msgPlayload1_i16, msgPlayload2_i16, msgPlayload3_i16);
        ComSerialSendMessage(LIDAR_ID_PING, LIDAR_PLAYLOAD_PING, LIDAR_PLAYLOAD_PING, LIDAR_PLAYLOAD_PING);
        if (DEBUG_COM_SERIAL)
        {
          Serial.print("ComSerial|start tracking, expecting opponent at x : ");
          Serial.print(msgPlayload1_i16);
          Serial.print(", y : ");
          Serial.print(msgPlayload2_i16);
          Serial.print(", orientation : ");
          Serial.println(msgPlayload3_i16);
        }
        break;

      case LIDAR_ID_OBSTACLE_POS:
        /* robot core is requesting adversary position */
        ComSerialSendMessage(LIDAR_ID_OBSTACLE_POS, LidarGetOpponentX(), LidarGetOpponentY(), LidarGetOpponentOrientation());

        if (DEBUG_COM_SERIAL)
        {
          Serial.print("ComSerial|Requested measurement, sending x : ");
          Serial.print(LidarGetOpponentX());
          Serial.print(", y : ");
          Serial.print(LidarGetOpponentY());
          Serial.print(", orientation : ");
          Serial.println(LidarGetOpponentOrientation());
        }
        break;

      case LIDAR_ID_MY_POS:
        /* robot core is sending its position */
        LidarSetPosition(msgPlayload1_i16, msgPlayload2_i16, msgPlayload3_i16);
        /* sending back obstacle position */
        ComSerialSendMessage(LIDAR_ID_OBSTACLE_POS, LidarGetOpponentX(), LidarGetOpponentY(), LidarGetOpponentOrientation());

        if (DEBUG_COM_SERIAL)
        {
          Serial.print("ComSerial|Receiving postion x : ");
          Serial.print(msgPlayload1_i16);
          Serial.print(", y : ");
          Serial.print(msgPlayload2_i16);
          Serial.print(", theta : ");
          Serial.println(msgPlayload3_i16);
        }
        break;

      case LIDAR_ID_COLOR:
        /* Robot Core is sending the chosen color */
        switch((MatchMgrColorEn)msgPlayload1_i16)
        {
          case MATCH_COLOR_NONE:
            lidarSetRobotColor(CRGB::Green);
            break;

          case MATCH_COLOR_BLUE:
            lidarSetRobotColor(CRGB::Blue);
            break;

          case MATCH_COLOR_YELLOW:
            lidarSetRobotColor(CRGB::Yellow);
            break;

          default:
            lidarSetRobotColor(CRGB::Black);
            break;
        }
        break;
      
      case LIDAR_ID_SHUTDOWN:
        /* Robot Core is telling to shutdown operation */
        lidarSetLedControl(false);
        LedSetAllOff();
        ledcWrite(LD06_PWM_PIN, 116);
        break;

      default:
        if (DEBUG_COM_SERIAL)
        {
          Serial.println("ComSerial|Received garbage.");
        }
        break;
    }
  }

  if (msgId_u16 != 0)
  {
    /* there was a new msg */
    result_b = true;
    /* signal by turning leds to green */
    //LedAllGreen();
  }
  else
  {
    /* noting received, put all leds to orange? */

    if (DEBUG_COM_SERIAL)
    {
      //Serial.println("ComSerial|Received nothing.");
    }
  }

  return result_b;
}