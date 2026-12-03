/******************************************************************************
   Included Files
 ******************************************************************************/
#include <Arduino.h>
#include "config.h"
#include "event_timer.h"
#include "position_mgr.h"
#include "robot_mgr.h"

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define EVENT_TIMER_DEBUG               false
#define EVENT_TIMER_UPDATE_PERIOD_S     0.1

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

/******************************************************************************
   Functions Definitions
 ******************************************************************************/

/**
   @brief     This function inits the event timer module.


   @param     none

   @result    none

*/
void EventTimerInit(eventTimer_t * eventTimer_pst) {
    eventTimer_pst->eventTimerEnable_b = false;
    eventTimer_pst->eventTimerStartTime_u32 = 0;
    eventTimer_pst->eventTimerTriggerTime_u32 = 0;
    eventTimer_pst->eventTimerTriggeredFlag_b = false;
    eventTimer_pst->moverOrder_pst = NULL;
}

void EventTimerStart(eventTimer_t * eventTimer_pst, uint32_t startTime_u32) {
    eventTimer_pst->eventTimerStartTime_u32 = startTime_u32;
    eventTimer_pst->eventTimerEnable_b = true;
    eventTimer_pst->eventTimerTriggeredFlag_b = false;
}

void EventTimerSetTriggerTime(eventTimer_t * eventTimer_pst, uint32_t triggerTime_u32) {
    eventTimer_pst->eventTimerTriggerTime_u32 = triggerTime_u32;
}

void EventTimerSetMoveOrder(eventTimer_t * eventTimer_pst, moveOrder_t * moverOrder_pst, uint8_t nbMoveOrder_u8) {
    eventTimer_pst->moverOrder_pst = moverOrder_pst;
    eventTimer_pst->nbMoveOrder_u8 = nbMoveOrder_u8;
}

bool EventTimerGetState(eventTimer_t * eventTimer_pst) {
    return eventTimer_pst->eventTimerTriggeredFlag_b;
}

/**
   @brief     This function updates the event timer module, each update time


   @param     none

   @result    none

*/
void EventTimerUpdate(eventTimer_t * eventTimer_pst, bool timeMeasure_b) {
  uint32_t currentTime_u32 = 0;

  currentTime_u32 = millis();
  static uint32_t lastExecutionTime_u32 = currentTime_u32; /* Quick fix to not have a big time calculated at first execution */

  /* Manages the update loop every EVENT_TIMER_UPDATE_PERIOD_S */
  if ((currentTime_u32 - lastExecutionTime_u32) >= (EVENT_TIMER_UPDATE_PERIOD_S * 1000.0)) {

    uint32_t durationMeasureStart_u32 = 0;
    uint32_t durationMeasure_u32 = 0;

    if (timeMeasure_b)
      durationMeasureStart_u32 = micros();

    /* Actual code */
    if (eventTimer_pst->eventTimerEnable_b == true)
    {
        uint32_t elapsedTime_u32 = currentTime_u32 - eventTimer_pst->eventTimerStartTime_u32;

        if (elapsedTime_u32 > eventTimer_pst->eventTimerTriggerTime_u32)
        {
            Serial.print("EventTimer|Event triggered at ");
            Serial.print(elapsedTime_u32);
            Serial.println("ms");

            /* Trigger the flag and disable the timer */
            eventTimer_pst->eventTimerTriggeredFlag_b = true;
            eventTimer_pst->eventTimerEnable_b = false;

            /* Stops the robot if needed and changes the moveOrderArray */
            PositionMgrFullStop();
            if (eventTimer_pst->moverOrder_pst != NULL)
            {
              RobotMgrSetMoveOrderArray(eventTimer_pst->moverOrder_pst, eventTimer_pst->nbMoveOrder_u8);
            }
            // else
            // {
            //   /* fake obstacle */
            //   PositionMgrSetEmergencyState(true);
            //   Serial.println("EventTimer|No move order to set, Fake obs.");
            // }
        }
    }

    if (EVENT_TIMER_DEBUG)
    {
        Serial.print("EventTimer|Enable ");
        Serial.print(eventTimer_pst->eventTimerEnable_b);
        Serial.print(" Start time ");
        Serial.print(eventTimer_pst->eventTimerStartTime_u32);
        Serial.print(" Trigger time ");
        Serial.print(eventTimer_pst->eventTimerTriggerTime_u32);
        Serial.print(" Triggered flag ");
        Serial.print(eventTimer_pst->eventTimerTriggeredFlag_b);
        Serial.println();
    }

    if (timeMeasure_b) {
      durationMeasure_u32 = micros() - durationMeasureStart_u32;
      Serial.print("Timer loop lasted ");
      Serial.print(durationMeasure_u32);
      Serial.print(" us, ");
    }
  }
}

/******************************************************************************
   Private functions definitions
 ******************************************************************************/
