#ifndef com_serial_h_
#define com_serial_h_

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define LIDAR_ID_NONE		          0
#define LIDAR_ID_PING		          1
#define LIDAR_ID_COLOR            2
#define LIDAR_ID_START_TRACKING   3
#define LIDAR_ID_OBSTACLE_POS     4
#define LIDAR_ID_MY_POS           5
#define LIDAR_ID_SHUTDOWN         6
#define LIDAR_PLAYLOAD_PING	      42

typedef enum
{
  MATCH_COLOR_NONE = 0u,    /* No color selected */
  MATCH_COLOR_BLUE = 1u,    /* Color blue */
  MATCH_COLOR_YELLOW = 2u,  /* Color yellow */
} MatchMgrColorEn; /* Enumeration used to select the color */

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void ComSerialInit();
void ComSerialUpdate();
bool ComSerialSendMessage(uint16_t msgId_u16, int16_t playload1_i16, int16_t playload2_i16, int16_t playload3_i16);
bool ComSerialReceiveMessage();

#endif
