#ifndef action_mgr_h_
#define action_mgr_h_

/******************************************************************************
  Included Files
 ******************************************************************************/

/******************************************************************************
   Constants and Macros
 ******************************************************************************/
#define NO_SPEED            0.0
#define NO_ACCEL            0.0
#define WAIT_ACTION_END     true
#define NO_WAIT_ACTION_END  false
#define NODELAY             0u

/******************************************************************************
   Types declarations
 ******************************************************************************/
typedef enum
{
  ACTION_MGR_STATE_NONE = 0u,           /* No state */
  ACTION_MGR_STATE_NEXT_STEP = 1u,      /* An action is in treatment */
  ACTION_MGR_STATE_WAITING = 2u,        /* An action needs to be finshed before launching next step */
  ACTION_MGR_STATE_SUPP_DELAY = 3u,     /* A supplementary delay has to be waited before launching to next step */
  ACTION_MGR_STATE_DONE = 4u,           /* An action is done */
} ActionMgrStateEn;                     /* Enumeration used to select the action mgr state */

typedef enum
{
  ACTION_MGR_ID_NONE = 0u,              /* No Id */
  ACTION_MGR_ID_READY = 1u,             /* Position to start the match*/
  ACTION_MGR_ID_GRAB_BOXES = 2u,        /* Move forward slowly into boxes and grab them */
  ACTION_MGR_ID_RELEASE_BOXES = 3u,     /* Release the boxes and move back */
  ACTION_MGR_ID_HOLY_GRAIL = 4u,        /* Backwards into the grail and raise it above the robot */
  ACTION_MGR_ID_SHOOT_YELLOW = 5u,      /* Move arm to back and sort the boxes while ejecting them */
  ACTION_MGR_ID_SHOOT_BLUE = 6u,        /* Move arm to back and sort the boxes while ejecting them */
  ACTION_MGR_ID_SHUTDOWN = 7u,          /* Shutwdown every actuator */
} ActionMgrIdEn;                        /* Enumeration used to select the action Id */

typedef enum
{
  ACTION_ACTUATOR_TYPE_NONE = 0u,             /* No type */
  ACTION_ACTUATOR_TYPE_SERVO = 1u,            /* Servo from the servo extension board */
  ACTION_ACTUATOR_TYPE_DYNAMIXEL = 2u,        /* Dynamixel servo */
  ACTION_ACTUATOR_TYPE_DYNAMIXEL_WHEEL = 3u,  /* Dynamixel in wheel mode */
  ACTION_ACTUATOR_TYPE_STEPPER = 4u,          /* Stepper motor on the TMC2209 bus */
  ACTION_ACTUATOR_TYPE_MOTOR = 5u,            /* Drive the robot somewhere , id 1 translation, 2 rotation */
  ACTION_SENSOR_TYPE_COLOR = 6u,              /* Do a color measurement */
  ACTION_LED_COLOR = 7u,                      /* Set led color */
  ACTION_LED_ANIM = 8u,                       /* Set led anim */
} ActuatorTypeEn;                             /* Enumeration used to select the actuator type */

typedef struct ActionStepStruct {
    // Member definitions
    ActuatorTypeEn actuatorType_en;     /* Type of the actuator */
    uint8_t id_u8;                      /* Id of the actuator */
    double target_d;                    /* Position to go to */
    double speed_d;                     /* Speed to set */
    double acceleration_d;              /* Acceleration to set */
    uint32_t supplDelayMs_u32;          /* Supplementary delay [ms], to allow for a pause at the end of an action step */
    bool waitToFinish_b;                /* false to not wait, true to wait for the move to finish before doing the next */
} actionStep_t;

/******************************************************************************
   Function Declarations
 ******************************************************************************/
void ActionMgrInit();
void ActionMgrUpdate(bool timeMeasure_b);
bool ActionMgrSetNextAction(uint8_t actionId_u8, bool isWait_b);
void ActionMgrNextStep();
ActionMgrStateEn ActionMgrGetState();
void ActionMgrSetActionStepTarget(ActionMgrIdEn actionId_en, uint8_t actionStepIdx_u8, double target_d);
double ActionMgrGetActionStepTarget(ActionMgrIdEn actionId_en, uint8_t actionStepIdx_u8);

#endif