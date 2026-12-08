#ifndef config_pins_h_
#define config_pins_h_

/* COM PINS */
#define SDA_PIN               22
#define SCL_PIN               21

/* Led pins */
#define LED_WS2812_PIN        15
#define LED_NUMBER            17

/* Switch pins */
#define SWITCH_REED_START_PIN 23
#define SWITCH_COLOR_PIN      4
#define SWITCH_MODE_PIN       4

/* IHM pins */
#define IHM_ENCODER_PIN_A     16
#define IHM_ENCODER_PIN_B     17
#define IHM_ENCODER_SW_PIN    4

/* Motor pins */
#define MOTOR_LEFT_PIN_INA1   33
#define MOTOR_LEFT_PIN_INA2   32
#define MOTOR_RIGHT_PIN_INA1  25
#define MOTOR_RIGHT_PIN_INA2  26

/* Encoder pins */
#define ENCODER_LEFT_PIN_A    39
#define ENCODER_LEFT_PIN_B    36
#define ENCODER_RIGHT_PIN_A   34
#define ENCODER_RIGHT_PIN_B   35

/* Servo pins */
#define SERVO1_PIN             27
#define SERVO2_PIN            2

/* Lora Pins */
#define LORA_IO_0             19
#define LORA_RESET            5

/* IO Expander pins */
#define IOX_INT_PIN           18
#define IOX_SD_CS             0
#define IOX_LORA_CS           1

/* Sensors */
//#define SENSOR_VBATT_PIN      A7

#endif
