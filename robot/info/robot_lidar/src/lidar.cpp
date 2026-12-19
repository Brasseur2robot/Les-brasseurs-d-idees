/******************************************************************************
  Included Files
******************************************************************************/
#include <FastLED.h>
#include "config.h"
#include "ld06.h"
#include "lidar.h"
#include "com_wifi.h"
#include "led.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define CLUSTER_TOLERANCE       20 /* [mm] */
#define CLUSTER_MIN_NB_POINTS   5
#define CLUSTER_MAX_NUMBER      50

#define EXPECTED_ROBOT_X    500
#define EXPECTED_ROBOT_Y    1000
#define EXPECTED_WIDTH      80

/******************************************************************************
  Types declarations
******************************************************************************/

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
HardwareSerial lidarSerial(1);
// Constructor with PWM pin
LD06 ld06(lidarSerial, LD06_PWM_PIN);

estimator_t robot_st;
estimator_t robotOpponent_st;

/******************************************************************************
   Module Global Variables
 ******************************************************************************/
CRGB lidarRobotColor_g = CRGB::Green;
CRGB lidarRobotAdversaryColor_g = CRGB::Blue;
bool lidarLedControl_b_g;

lidarCluster_t clusters_st_g[CLUSTER_MAX_NUMBER];
uint8_t clustersIdx_u08_g;

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void LidarInit() {
  pinMode(21, OUTPUT);
  pinMode(LD06_PWM_PIN, OUTPUT);

  // Start Serial 1 with the defined RX and TX pins and a baud rate of 9600
  lidarSerial.setRxBufferSize(2048);
  lidarSerial.begin(921600, SERIAL_8N1, 10, 11);
  Serial.println();
  Serial.println("Serial 1 started at 921600 baud rate");

  ld06.init();  // Initialize LiDAR serial (230400 bauds) and PWM if defined
  Serial.println("Init done");

  LedSetAnimAll(LED_ANIM_STATE_ON);
  lidarLedControl_b_g = true;

// --------------------------------------------------------------------------
// OPTIONAL CONFIGURATION ZONES
// --------------------------------------------------------------------------

// --- PWM speed control ---
#ifdef LD06_PWM_PIN
  ledcAttachPin(LD06_PWM_PIN, 0);
  ledcSetup(0, 30000, 8);           // PWM frequency: 20–50kHz recommended
  ledcWrite(LD06_PWM_PIN, 210);     // Duty cycle (~40%) sets rotation speed 210->4500 °/s
#endif


  // --- LiDAR position configuration ---
  ld06.setOffsetPosition(0, 0, 0);  // X, Y offsets (mm) and angular offset (°)
  ld06.setBasePosition(0, 0, 0);    // Position of the moving base if applicable
  ld06.setUpsideDown(true);         // Invert orientation if LiDAR is mounted upside down


  // --- Data filtering configuration ---
  ld06.enableFiltering();            // Activate filtering
  ld06.setIntensityThreshold(100);   // Filter out low-reflection points (< 200)
  ld06.setDistanceRange(100, 3600);  // Keep points between 0.1–3.6 m
  ld06.setAngleRange(0, 360);        // Keep all points (0–360°)
  // Example for ±10° around 0°: ld06.setAngleRange(350, 10);

  /*
  // --- Other options ---
  ld06.disableCRC();       // Disable CRC check (enabled by default)
  ld06.disableFullScan();  // Stream partial data instead of full 360° scans
  */
  RobotPredictorInit(&robotOpponent_st);
}

void LidarUpdate() {
  toggleBuiltinLed();  // Just to confirm that the MCU is alive

  // If LiDAR is mounted on a moving base, update its position dynamically:
  // ld06.setBasePosition(x, y, angle);

  static long time_prev;
  static long time = micros();

  // Read LiDAR data (returns true when a new full scan is ready)
  if (ld06.readScan()) {
    send_packet();
    time = micros();
    //Serial.print("Since last scan : ");
    //Serial.println(time - time_prev);
    time_prev = time;

    bool result_b = LidarDetectClusters();
    if (result_b)
    {
      LidarAnalyzeClusters();
    } 

    if (lidarLedControl_b_g == true)
    {
      LedSetColorAll(lidarRobotColor_g);
      
      int n = ld06.getNbPointsInScan();
      if (n) {
        for (uint16_t i = 0; i < n; i += 2) {
          const auto *pt = ld06.getPoints(i);
          if (pt->distance < 500) {
            lidarSetLedColorAtAngle(pt->angle, CRGB::Red);
          }
        }
      }

      if (robotOpponent_st.isDetected == true)
      {
        lidarSetLedColorAtAngle(robotOpponent_st.angle_f, lidarRobotAdversaryColor_g);
        send_robot(lidarRobotAdversaryColor_g, robotOpponent_st.x_i16, robotOpponent_st.y_i16, robotOpponent_st.orientation_f, robotOpponent_st.speedX_i16, robotOpponent_st.speedY_i16);
      }
    }

    send_robot(lidarRobotColor_g, robot_st.x_i16, robot_st.y_i16, robot_st.orientation_f, robot_st.speedX_i16, robot_st.speedY_i16);

    Serial.print("lidar loop : ");
    Serial.println(micros() - time);

    //Serial.print("Nb points : ");
    //Serial.print(n);
    //Serial.print("Time while print : ");
    //Serial.println(micros() - time);

    /*
    // --- Alternative display and data access examples ---

    // Print scan as CSV for offline logging
    ld06.printScanCSV(Serial);

    // Check if a new 360° loop has been completed
    if (ld06.isNewScan()) {
      Serial.println(F("New scan completed."));
    }

    // Retrieve LiDAR status information*/
    //Serial.print(F("Rotation speed (°/s): "));
    //Serial.println(ld06.getSpeed(), 1);

    //Serial.print(F("Angle step (°): "));
    //Serial.println(ld06.getAngleStep(), 3);

    /*// Get number of valid points
    uint16_t n = ld06.getNbPointsInScan();
    Serial.print(F("Valid points in scan: "));
    Serial.println(n);

    // Example: access each point
    for (uint16_t i = 0; i < n; i++) {
      const auto* pt = ld06.getPoints(i);
      Serial.print(i);
      Serial.print(F(", angle=")); Serial.print(pt->angle, 2);
      Serial.print(F("°, distance=")); Serial.print(pt->distance);
      Serial.print(F("mm, intensity=")); Serial.println(pt->intensity);
    }
	
	// Example: access last packet
    const LD06Packet* packet = ld06.getPreviousPacket();

    if (packet) {
      Serial.println(F("========== LD06 RAW PACKET =========="));

      Serial.print(F("Header: 0x"));
      Serial.println(packet->header, HEX);

      Serial.print(F("Version/Size: 0x"));
      Serial.println(packet->version_size, HEX);

      Serial.print(F("Speed (°/s): "));
      Serial.println(packet->lidarSpeed);

      Serial.print(F("Start angle (0.01°): "));
      Serial.println(packet->startAngle);

      Serial.println(F("---- Measures (distance mm / intensity) ----"));
      for (uint8_t i = 0; i < LD06_PTS_PER_PACKETS; i++) {
        Serial.print(F("[")); Serial.print(i); Serial.print(F("] "));
        Serial.print(packet->measures[i].distance);
        Serial.print(F(" mm, Intensity: "));
        Serial.println(packet->measures[i].intensity);
      }

      Serial.print(F("End angle (0.01°): "));
      Serial.println(packet->endAngle);

      Serial.print(F("Timestamp (ms): "));
      Serial.println(packet->timeStamp);

      Serial.print(F("CRC: 0x"));
      Serial.println(packet->crc, HEX);

      Serial.println(F("===================================="));
      Serial.println();
    }
    */
  }
}

uint16_t LidarGetNbPoints() {
  return ld06.getNbPointsInScan();
}

DataPoint * LidarGetPoint(uint16_t i) {
  return ld06.getPoints(i);
}

void LidarSetPosition(int16_t x, int16_t y, float theta)
{
  robot_st.x_i16 = x;
  robot_st.y_i16 = y;
  robot_st.orientation_f = theta * DEG_TO_RAD;
  ld06.setBasePosition(x, y, 360.0 - theta);
}

bool LidarDetectClusters()
{
  bool result_b = false;

  /* Get number of points */
  int n = ld06.getNbPointsInScan();

  for (int16_t i; i < CLUSTER_MAX_NUMBER; i++)
  {
    clusters_st_g[i].start_u16 = 0;
    clusters_st_g[i].end_u16 = 0;
    clusters_st_g[i].x_i16 = 0;
    clusters_st_g[i].y_i16 = 0;
    clusters_st_g[i].angle_f = 0;
    clusters_st_g[i].distance_u16 = 0;
  }
  clustersIdx_u08_g = 0;

  if (n) {
    /* If there are any points, iterate on them */

    for (uint16_t i = 1; i < n; i ++) {
      const auto *pt_prev = ld06.getPoints(i-1);
      const auto *pt = ld06.getPoints(i);
      
      int16_t dx = pt->x - pt_prev->x;
      int16_t dy = pt->y - pt_prev->y;

      int16_t dist_d = sqrt(dx * dx + dy * dy);

      if  (dist_d <= CLUSTER_TOLERANCE)
      {
        /* same cluster */
        clusters_st_g[clustersIdx_u08_g].end_u16 = i;
      }
      else
      {
        /* new cluster, previous is validated only if more than CLUSTER_MIN_NB_POINTS in the cluster */
        if (clusters_st_g[clustersIdx_u08_g].end_u16 - clusters_st_g[clustersIdx_u08_g].start_u16 >= CLUSTER_MIN_NB_POINTS)
        {
          if (clustersIdx_u08_g < CLUSTER_MAX_NUMBER - 1)
          {
            /* if there is room to store a new cluster */
            clustersIdx_u08_g ++;
            clusters_st_g[clustersIdx_u08_g].start_u16 = i;
            clusters_st_g[clustersIdx_u08_g].end_u16 = i;
          }
          else
          {
            /* max cluster reached, break process */
            i = n;
          }
        }
        else
        {
          /* Not enough points in cluster, same cluster index, overwrite previous start and end */
          clusters_st_g[clustersIdx_u08_g].start_u16 = i;
          clusters_st_g[clustersIdx_u08_g].end_u16 = i;
        }
      }
    }

    /* Test if last cluster is a part of first cluster */
    const auto *pt_prev = ld06.getPoints(clusters_st_g[0].start_u16);
    const auto *pt = ld06.getPoints(clusters_st_g[clustersIdx_u08_g].end_u16);

    int16_t dx = pt->x - pt_prev->x;
    int16_t dy = pt->y - pt_prev->y;

    int16_t dist_d = sqrt(dx * dx + dy * dy);

    if  (dist_d <= CLUSTER_TOLERANCE)
    {
      /* yes, same cluster */
      clusters_st_g[0].start_u16 = clusters_st_g[clustersIdx_u08_g].start_u16;
      clustersIdx_u08_g -= 1;

      /*Serial.print("Stiching : ");
      Serial.print(clusters_st_g[0].start_u16);
      Serial.print(" to ");
      Serial.println(clusters_st_g[0].end_u16);*/
    }
    else
    {
      /* If last "cluster" does not stitch to first, verify it has sufficient points to be a cluster */
      if (clusters_st_g[clustersIdx_u08_g].end_u16 - clusters_st_g[clustersIdx_u08_g].start_u16 < CLUSTER_MIN_NB_POINTS)
      {
        /* not ok*/
        clusters_st_g[clustersIdx_u08_g].start_u16 = 0;
        clusters_st_g[clustersIdx_u08_g].end_u16 = 0;
        clustersIdx_u08_g -= 1;
      }
    }

    /*Serial.print(n);
    Serial.print(" pts, ");
    Serial.print(clustersIdx_u08_g + 1);
    Serial.print(" clusters detected, ");*/
    result_b = true;
  }
  else
  {
    Serial.println("no points");
  }

  return result_b;
}

void LidarAnalyzeClusters()
{
  /* analyze cluster */
  for (uint8_t i = 0; i < clustersIdx_u08_g + 1; i++)
  {
    /*for (uint16_t j = clusters_st_g[i].start_u16; j <= clusters_st_g[i].end_u16; j++)
    {
      const auto *pt = ld06.getPoints(j);
      clusters_st_g[i].x_i16 += pt->x;
      clusters_st_g[i].y_i16 += pt->y;
    }*/
    const auto *pt_start = ld06.getPoints(clusters_st_g[i].start_u16);
    const auto *pt_end = ld06.getPoints(clusters_st_g[i].end_u16);
    
    /* compute location */
    clusters_st_g[i].x_i16 = (pt_end->x +  pt_start->x) / 2;
    clusters_st_g[i].y_i16 = (pt_end->y +  pt_start->y) / 2;

    /* compute width */
    int16_t dx = pt_end->x - pt_start->x;
    int16_t dy = pt_end->y - pt_start->y;
    uint16_t dist_d = sqrt(dx * dx + dy * dy);
    clusters_st_g[i].width_u16 = dist_d;

    /* compute angle */
    if ( pt_end->angle > pt_start->angle)
    {
      /* normal */
      clusters_st_g[i].angle_f = (pt_end->angle +  pt_start->angle) / 2.0;
    }
    else
    {
      /* case of a last stiched cluster */
      clusters_st_g[i].angle_f = (pt_end->angle + 360.0 +  pt_start->angle) / 2.0;
      if (clusters_st_g[i].angle_f > 360.0)
        clusters_st_g[i].angle_f -= 360.0;
    }

    /*Serial.print(clusters_st_g[i].start_u16);
    Serial.print(" to ");
    Serial.print(clusters_st_g[i].end_u16);
    Serial.print(" on x: ");
    Serial.print(clusters_st_g[i].x_i16);
    Serial.print(", y: ");
    Serial.print(clusters_st_g[i].y_i16);
    Serial.print("; ");*/

    //send_cluster(i, clusters_st_g[i].x_i16, clusters_st_g[i].y_i16);
  }

  /* Association or assignement */
  uint16_t dist2robot[clustersIdx_u08_g + 1];
  uint16_t idx_min = 0;

  for (uint8_t i = 0; i < clustersIdx_u08_g + 1; i++)
  {
    /* compute dist of each cluster to robot */
    int16_t dx = clusters_st_g[i].x_i16 - robotOpponent_st.x_i16;
    int16_t dy = clusters_st_g[i].y_i16 - robotOpponent_st.y_i16;
    uint16_t dist_d = sqrt(dx * dx + dy * dy);
    dist2robot[i] = dist_d;

    /* Compare the distance to find the minimum */
    if ( dist2robot[i] < dist2robot[idx_min] )
    {
      idx_min = i;
    }

    /*Serial.print("Cl ");
    Serial.print(i);
    Serial.print(" on x: ");
    Serial.print(clusters_st_g[i].x_i16);
    Serial.print(", y: ");
    Serial.print(clusters_st_g[i].y_i16);
    Serial.print(" dis2opp ");
    Serial.println(dist2robot[i]);*/
  }
  /*Serial.print("chose Cl ");
  Serial.println(idx_min);*/

  RobotPredictorUpdate(&robotOpponent_st, clusters_st_g[idx_min].x_i16, clusters_st_g[idx_min].y_i16, clusters_st_g[idx_min].width_u16, clusters_st_g[idx_min].angle_f);
}

// ----------------------------------------------------------------------------
// Utility: blink the built-in LED to indicate that the MCU is running
// ----------------------------------------------------------------------------
void toggleBuiltinLed() {
  static bool ledState = false;
  static uint32_t ref = 0;
  if (millis() - ref > 100) {
    ref = millis();
    ledState = !ledState;
    digitalWrite(21, ledState);
  }
}

void lidarSetRobotColor(CRGB color)
{
  lidarRobotColor_g = color;
}

void lidarSetLedControl(bool state_b)
{
  lidarLedControl_b_g = state_b;
}

void LidarStartTracking(int16_t x_i16, int16_t y_i16, int16_t orientation_i16)
{
  RobotPredictorStart(&robotOpponent_st, x_i16, y_i16, orientation_i16);
}

void lidarSetLedColorAtAngle(int16_t angle_i16, CRGB color)
{
  switch (angle_i16) {
    case 0 ... 24:
      LedSetColor(14, color);
      break;
    case 25 ... 48:
      LedSetColor(13, color);
      break;
    case 49 ... 72:
      LedSetColor(12, color);
      break;
    case 73 ... 96:
      LedSetColor(11, color);
      break;
    case 97 ... 120:
      LedSetColor(10, color);
      break;
    case 121 ... 144:
      LedSetColor(9, color);
      break;
    case 145 ... 168:
      LedSetColor(8, color);
      break;
    case 169 ... 192:
      LedSetColor(7, color);
      break;
    case 193 ... 216:
      LedSetColor(6, color);
      break;
    case 217 ... 240:
      LedSetColor(5, color);
      break;
    case 241 ... 264:
      LedSetColor(4, color);
      break;
    case 265 ... 288:
      LedSetColor(3, color);
      break;
    case 289 ... 312:
      LedSetColor(2, color);
      break;
    case 313 ... 336:
      LedSetColor(1, color);
      break;
    case 337 ... 360:
      LedSetColor(0, color);
      break;
    default:
      break;
  }
}

int16_t LidarGetOpponentX()
{
  return RobotPredictorGetX(&robotOpponent_st);
}

int16_t LidarGetOpponentY()
{
  return RobotPredictorGetY(&robotOpponent_st);
}

int16_t LidarGetOpponentOrientation()
{
  return RobotPredictorGetOrientation(&robotOpponent_st);
}

void RobotPredictorInit(estimator_t * estimator_st)
{
  estimator_st->enable_b = false;
  estimator_st->isDetected = false;
  estimator_st->x_i16 = EXPECTED_ROBOT_X;
  estimator_st->y_i16 = EXPECTED_ROBOT_Y;
  estimator_st->xPrev_i16 = estimator_st->x_i16;
  estimator_st->yPrev_i16 = estimator_st->y_i16;
  estimator_st->width_u16 = EXPECTED_WIDTH;
  estimator_st->orientation_f = 0.0;
  estimator_st->speedX_i16 = 0;
  estimator_st->speedY_i16 = 0;
  estimator_st->angle_f = 0;
  estimator_st->distance_u16 = 0;
}

void RobotPredictorStart(estimator_t * estimator_st, int16_t x_i16, int16_t y_i16, int16_t orientation_i16)
{
  estimator_st->enable_b = true;
  estimator_st->x_i16 = x_i16;
  estimator_st->xPrev_i16 = x_i16;
  estimator_st->y_i16 = y_i16;
  estimator_st->yPrev_i16 = y_i16;
  estimator_st->orientation_f = (float)orientation_i16;
  estimator_st->speedX_i16 = 0;
  estimator_st->speedY_i16 = 0;
}

void RobotPredictorStop(estimator_t * estimator_st)
{
  estimator_st->enable_b = false;
}

int16_t RobotPredictorGetX(estimator_t * estimator_st)
{
  return estimator_st->x_i16;
}

int16_t RobotPredictorGetY(estimator_t * estimator_st)
{
  return estimator_st->y_i16;
}

int16_t RobotPredictorGetOrientation(estimator_t * estimator_st)
{
  return estimator_st->orientation_f;
}

bool RobotPredictorUpdate(estimator_t * estimator_st, int16_t x_i16, int16_t y_i16, uint16_t width_u16, int16_t angle_f)
{
  if (estimator_st->enable_b == true)
  {
    /* Movement range init to cover start zone */
    static uint16_t xMovementRange_u16 = 100;
    static uint16_t yMovementRange_u16 = 100;
    static uint16_t widthTolerance_u16 = 30;
    static uint32_t timeLastDetection_u32;

    /* If first detection, update expected width etc */
    if (estimator_st->isDetected == false)
    {
      /* Restrict movement range, 150mm is distance made by a robot at 1.5 m/s in 100ms */
      xMovementRange_u16 = 200;
      yMovementRange_u16 = 200;

      /* Update robot parameters */
      estimator_st->x_i16 = x_i16;
      estimator_st->y_i16 = y_i16;
      estimator_st->width_u16 = width_u16;
      estimator_st->angle_f = angle_f;

      /* log time of detection */
      timeLastDetection_u32 = millis();

      estimator_st->isDetected = true;

      Serial.print("Robot detected, at x=");
      Serial.print(estimator_st->x_i16);
      Serial.print(", y=");
      Serial.print(estimator_st->y_i16);
      Serial.print(", width ");
      Serial.print(estimator_st->width_u16);
      Serial.print(", angle ");
      Serial.print(estimator_st->angle_f);
      Serial.println();
    }
    else
    {
      uint32_t timeCurrentDetection_u32 = millis();

      if (timeCurrentDetection_u32 - timeLastDetection_u32 < 1000)
      {
        /* If already detected and not to long ago */
        if ( (abs(x_i16 - estimator_st->x_i16) < xMovementRange_u16) && (abs(y_i16 - estimator_st->y_i16) < yMovementRange_u16) && (abs(width_u16 - estimator_st->width_u16) < widthTolerance_u16) )
        {
          /* Update robot parameters */
          int16_t speedX_i16;
          int16_t speedY_i16;

          /* No filtering */
          //clusterRobot_st.x_i16 = x_i16;
          //clusterRobot_st.y_i16 = y_i16;
          //clusterRobot_st.width_u16 = width_u16;
          //clusterRobot_st.angle_f = angle_f;

          /* Low pass filtering */
          int16_t alpha = 7;
          estimator_st->x_i16 = (alpha * estimator_st->xPrev_i16 + (10 - alpha) * x_i16) / 10;
          estimator_st->y_i16 = (alpha * estimator_st->yPrev_i16 + (10 - alpha) * y_i16) / 10;
          estimator_st->width_u16 = (alpha * estimator_st->width_u16 + (10 - alpha) * width_u16) / 10;
          estimator_st->angle_f = (alpha * estimator_st->angle_f + (10 - alpha) * angle_f) / 10;

          /* With previous and current measure, compute speed in x and y : Dx [mm] / Dt [ms] * 1000 to have speed [mm/s] */
          int16_t dt = (int16_t)(timeCurrentDetection_u32 - timeLastDetection_u32);
          if (dt > 0)
          {
            speedX_i16 = (estimator_st->x_i16 - estimator_st->xPrev_i16) * 1000 / dt;
            speedY_i16 = (estimator_st->y_i16 - estimator_st->yPrev_i16) * 1000 / dt;
          }
          else
          {
            speedX_i16 =  estimator_st->speedX_i16;
            speedY_i16 =  estimator_st->speedY_i16;
          }

          /* Register speed by averaging */
          alpha = 7;
          estimator_st->speedX_i16 = (alpha * estimator_st->speedX_i16 + (10 - alpha) * speedX_i16) / 10;
          estimator_st->speedY_i16 = (alpha * estimator_st->speedY_i16 + (10 - alpha) * speedY_i16) / 10;

          int16_t speedNorm = sqrt(pow(estimator_st->speedX_i16, 2) + pow(estimator_st->speedY_i16, 2));

          /* If speed is > 5, compute an orientation and update the robot's orientation */
          if (speedNorm > 15)
          {
            float speedAngle_f = atan2(estimator_st->speedY_i16, estimator_st->speedX_i16);
            alpha = 2;
            estimator_st->orientation_f = (alpha * estimator_st->orientation_f + (10 - alpha) * speedAngle_f ) / 10;
          }

          /* log time of detection */
          estimator_st->isDetected = true;
          timeLastDetection_u32 = millis();

          /* store previous values */
          estimator_st->xPrev_i16 = estimator_st->x_i16;
          estimator_st->yPrev_i16 = estimator_st->y_i16;

          Serial.print("Robot tracked, at x=");
          Serial.print(estimator_st->x_i16);
          Serial.print(", y=");
          Serial.print(estimator_st->y_i16);
          Serial.print(", Speed= ");
          Serial.print(speedNorm);
          Serial.print(", Orientation= ");
          Serial.print(estimator_st->orientation_f);
          Serial.print(", dt=");
          Serial.print(dt);
          Serial.print(", width ");
          Serial.print(estimator_st->width_u16);
          //Serial.print(", angle ");
          //Serial.print(estimator_st->angle_f);
          Serial.println();
        }
      }
      else
      {
        estimator_st->isDetected = false;
        
        Serial.println("Robot lost ");
      }
    }
  }

  return estimator_st->isDetected;
}
