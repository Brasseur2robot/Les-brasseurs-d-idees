#ifndef event_timer_h_
#define event_timer_h_

#include "trajectory_mgr.h"

/******************************************************************************
   Types declarations
 ******************************************************************************/
typedef struct EventTimerStruct {
    // Member definitions
    bool eventTimerEnable_b;                  /* enable the timer or not */
    uint32_t eventTimerStartTime_u32;         /* [ms] time to trigger the timer */
    uint32_t eventTimerTriggerTime_u32;       /* [ms] time to trigger the timer */
    bool eventTimerTriggeredFlag_b;           /* flag to signal triggered event */
    moveOrder_t * moverOrder_pst;             /* moveOrderArray triggered by the timer */
    uint8_t nbMoveOrder_u8;                   /* number of moveOrder */
} eventTimer_t;

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void EventTimerInit(eventTimer_t * eventTimer_pst);
void EventTimerStart(eventTimer_t * eventTimer_pst, uint32_t startTime_u32);
void EventTimerSetTriggerTime(eventTimer_t * eventTimer_pst, uint32_t triggerTime_u32);
void EventTimerSetMoveOrder(eventTimer_t * eventTimer_pst, moveOrder_t * moverOrder_pst, uint8_t nbMoveOrder_u8);
bool EventTimerGetState(eventTimer_t * eventTimer_pst);
void EventTimerUpdate(eventTimer_t * eventTimer_pst, bool timeMeasure_b);

#endif
