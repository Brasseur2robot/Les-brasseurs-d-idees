/******************************************************************************
  Included Files
******************************************************************************/
#include <WiFi.h>
#include <WiFiUdp.h>
#include <FastLED.h>
#include "config.h"
#include "com_wifi.h"
#include "lidar.h"
#include "ld06.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
const char *ssid = "Yggdrasil";
const char *password = "interdit_aux_mioches!";

/******************************************************************************
  Types declarations
******************************************************************************/

/******************************************************************************
   Static Functions Declarations
 ******************************************************************************/

/******************************************************************************
   Global Variables Declarations
 ******************************************************************************/
int port;
WiFiUDP udp;

/******************************************************************************
   Module Global Variables
 ******************************************************************************/

/******************************************************************************
   Functions Definitions
 ******************************************************************************/
void ComWifiInit() {
  if (DEBUG_TELEPLOT)
  {
    // Connexion au WiFi
    WiFi.persistent(false);
    WiFi.begin(ssid, password);
    Serial.print("Tentative de connexion...");

    while (WiFi.status() != WL_CONNECTED) {
      Serial.print(".");
      delay(100);
    }
    Serial.println("\n");

    // Affichage des information de connexion
    get_network_info();

    Serial.println("\n");

    port = 47269;

    // // Attente de la réception du port
    // Serial.println("Indiquez le port du serveur teleplot:\n");
    // while (!Serial.available())
    //   ;
    // // Lecture du port
    // port = 0;
    // while (Serial.available()) {
    //   int chiffre;
    //   chiffre = Serial.read();
    //   if (chiffre < '0' || chiffre > '9') {
    //     break;
    //   }
    //   port = port * 10 + (chiffre - '0');
    // }

    //Serial.printf("port lu:%d\n", port);
  }
}

void send_packet() {
  if (DEBUG_TELEPLOT)
  {
    uint16_t n = LidarGetNbPoints();
    //Serial.print(n);

    const uint16_t nbPacket = (uint16_t)ceil(n / 150.0 / 20.0);
    //Serial.print(nbPacket);
    //ulong time = millis();

    if (n) {
      for (uint16_t ipckt = 0; ipckt < nbPacket; ipckt++) {
        udp.beginPacket("192.168.0.34", port);
        udp.printf("lidar:");
        for (uint16_t i = ipckt * 3000; i < (ipckt + 1) * 3000; i += 20) {
          if (i < n) {
            //Serial.print(" ");
            //Serial.print(i);
            //Serial.print(pt->x);
            //Serial.print(":");
            //Serial.println(pt->y);
            //Serial.println(i);
            DataPoint *pt = LidarGetPoint(i);
            udp.printf("%d:%d:%d;", pt->x, pt->y, 0);
          }
          else
          {
            break;
          }
          //udp.endPacket();
        }
        udp.printf("|pc");
        udp.endPacket();
      }
    }
    //Serial.println();
  }
}

void send_cluster(int16_t label, int16_t x, int16_t y)
{
  if (DEBUG_TELEPLOT)
  {
    udp.beginPacket("192.168.0.34", port);
    udp.printf("2D|spot%d:S:circle:P:", label);
    udp.printf("%d:%d:RA:20", x, y);
    udp.endPacket();
  }
}

void send_robot(CRGB color, int16_t x, int16_t y, float orientation_f, int16_t speedX, int16_t speedY)
{
  if (DEBUG_TELEPLOT)
  {
    udp.beginPacket("192.168.0.34", port);
    
    if(color == CRGB::Blue)
    {
      udp.printf("2D|poseBlue:S:rect:P:%d:%d:R:%f:SC:300:C:blue:O:0.3", x, y, orientation_f);
    }
    else if (color == CRGB::Yellow)
    {
      udp.printf("2D|poseYellow:S:rect:P:%d:%d:R:%f:SC:300:C:yellow:O:0.3", x, y, orientation_f);
    }
    else
    {
      udp.printf("2D|poseUnknown:S:rect:P:%d:%d:R:%f:SC:300:C:green:O:0.3", x, y, orientation_f);
    }
    udp.endPacket();

    /*udp.beginPacket("192.168.0.34", port);
    udp.printf("2D|speed,Opponent:S:arrow:P:%d:%d:V:%d:%d:C:purple", x, y, speedX, speedY);
    udp.endPacket();*/
  }
}

void get_network_info() {
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[*] Network information for ");
    Serial.println(ssid);

    Serial.println("[+] BSSID : " + WiFi.BSSIDstr());
    Serial.print("[+] Gateway IP : ");
    Serial.println(WiFi.gatewayIP());
    Serial.print("[+] Subnet Mask : ");
    Serial.println(WiFi.subnetMask());
    Serial.println((String) "[+] RSSI : " + WiFi.RSSI() + " dB");
    Serial.print("[+] ESP32 IP : ");
    Serial.println(WiFi.localIP());
  }
}

