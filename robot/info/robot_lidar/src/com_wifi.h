#ifndef com_wifi_h_
#define com_wifi_h_

#include <FastLED.h>

/******************************************************************************
   Constants and Macros
 ******************************************************************************/

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void ComWifiInit();
void send_packet();
void send_cluster(int16_t label, int16_t x, int16_t y);
void send_robot(CRGB color, int16_t x, int16_t y, float orientation_f, int16_t speedX, int16_t speedY);
void get_network_info();

#endif
