#ifndef config_h_
#define config_h_

/* Choose which robot is running the code */
#define PAMI_1
//#define PAMI_2
//#define PAMI_3
//#define PAMI_4
//#define PAMI_5
//#define PAMI_6

#include "config_control.h"
#include "config_match.h"
#include "config_meca.h"
#include "config_pins.h"

/* Common parameters */
#define SERIAL_SPEED          1000000
#define DEBUG_TIME            false
#define DEBUG_SIMULATION      false
#define DEBUG_TELEPLOT        false

/* Addresses i2c */
#define SERVOBOARD_ADD        0x40 // can be 0x41 etc...
#define IO_EXPANDER_ADD       0x58

/* Utils */
//#define DEG_TO_RAD PI / 180.0
//#define RAD_TO_DEG 180.0 / PI

#endif
