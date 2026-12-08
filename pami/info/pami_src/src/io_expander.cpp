/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include <Adafruit_AW9523.h>
#include "io_expander.h"
#include "config.h"
#include "led.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define IO_EXPANDER_DEBUG true
#define IO_EXPANDER_UPDATE_PERIOD 0.01 /* Refresh rate of the display 1/0.1 = 10fps */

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
Adafruit_AW9523 aw;
bool ioExpanderInput_tb[8];

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void IoExpanderInit() {
  Serial.print("IOexpander|Init : ");
#if DEBUG_SIMULATION == false
  if (aw.begin(IO_EXPANDER_ADD) == false)
  {
    Serial.print("Failed");
    LedSetError(LED_IO_EXP, false);
  }
  else
  {
    Serial.println("OK");
    LedSetError(LED_IO_EXP, true);
  }
  //aw.pinMode(IOX_GRAB_END_STOP, INPUT);
  aw.pinMode(IOX_SD_CS, OUTPUT);
  aw.pinMode(IOX_LORA_CS, OUTPUT);

  /* Set every CS pin to HIGH to disable all devices on SPI bus */
  IoExpanderSet(IOX_SD_CS, HIGH);
  IoExpanderSet(IOX_LORA_CS, HIGH);
#else
  Serial.println("Simulation, no IOexpander connected");
#endif
}

void IoExpanderSet(uint8_t pin, bool state) {
#if DEBUG_SIMULATION == false
  aw.digitalWrite(pin, state);
#else
  Serial.print("IOexpander|Simulation, io ");
  Serial.print(pin);
  Serial.print(" set to ");
  Serial.print(state);
  Serial.println(".");
#endif
}

bool IoExpanderGet(uint8_t pin) {
#if DEBUG_SIMULATION == false
  bool state_b = aw.digitalRead(pin);
  return state_b;
#else
  Serial.print("IOexpander|Simulation, io ");
  Serial.print(pin);
  Serial.print(" read.");
#endif
}
