#ifndef trajectory_mgr_h_
#define trajectory_mgr_h_

typedef enum
{
  TRAJECTORY_WAYPOINT_NONE = 0u,                  /* No state */
  TRAJECTORY_WAYPOINT_LOAD_NEXT = 1u,             /* Load next waypoint */
  TRAJECTORY_WAYPOINT_PROCESS = 2u,               /* Process current waypoint */
  TRAJECTORY_WAYPOINT_AIM = 3u,                   /* First aim towards waypoint */
  TRAJECTORY_WAYPOINT_GO_TO = 4u,                 /* Then go to waypoint */
  TRAJECTORY_WAYPOINT_ROTATION = 5u,              /* Then final orientation */
  TRAJECTORY_WAYPOINT_RELATIVE_DISTANCE = 6u,     /* */
  TRAJECTORY_WAYPOINT_RELATIVE_ORIENTATION = 7u,  /* */
  TRAJECTORY_WAYPOINT_END_STATE = 8u,             /* Then wait for end state */
  TRAJECTORY_WAYPOINT_SUPP_DELAY = 9u,            /* If wanted, wait on destination */
  TRAJECTORY_EMERGENCY_WAIT = 10u,                /* Emergency wait */
  TRAJECTORY_WAYPOINT_ACTION = 11u,               /* Action to do if needed */
  TRAJECTORY_WAYPOINT_ACTION_WAIT = 12u,          /* Action waiting */
  TRAJECTORY_WAYPOINT_GOAL_REACHED = 13u,         /* When goal reached */
} TrajectoryMgrWaypointState;                     /* Enumeration used to select the mvt type */

typedef enum
{
  MOVEMENT_ID_NONE = 0u,                  /* No id */
  MOVEMENT_ID_ABSOLUTE = 1u,              /* Movement absolute (x, y, theta) */
  MOVEMENT_ID_RELATIVE = 2u,              /* Movement relative to actual pose */
  MOVEMENT_ID_RESET_COORD = 3u,           /* Reset coord values */
} MovementIdEn;                           /* Enumeration used to select the movement id */

typedef struct MoveOrderStruct {
    MovementIdEn moveId_en;               /* Move Id (Absolute, relative etc...) */
    double coordXMm_d;                    /* x [mm] or relative qty */
    double coordYMm_d;                    /* y [mm] or which coord to reset*/
    double coordThetaDeg_d;               /* theta [°] or not, or qty to reset coord to */
    bool direction_b;                     /* if true, forward move else backwards */
    double speed_d;                       /* speed [mm/s] */
    double accel_d;                       /* acceleration [mm2/s] */
    PositionManagerStateEn endState_en;   /* should always be stopped, or blocked in case of calib */
    uint32_t waitingTimeMs_u32;           /* if non null, waitingTime after arriving at position */
    bool obstacleSensorEnable_b;          /* if obstacle sensor active or not */
    ActionMgrIdEn actionId_en;            /* Action to do at pose */
    bool actionIsWait_b;                  /* if the robot should wait the action to finish */
} moveOrder_t;

typedef struct ProcessedWaypointStruct {
    double orientationToGoDeg_d_g;        /* orientation to go to aim towards next waypoint */
    double distanceToGoMm_d_g;            /* distance to go to next waypoint */
    double orientationFinalToGoDeg_d_g;   /* final orientation to align with moveOrder requirement */
} processedWaypoint_t;

typedef struct WaypointPile_t
{
  moveOrder_t moveOrder_st;
  struct WaypointPile_t *prec;
} WaypointPile_t;

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void TrajectoryMgrInit();
bool TrajectoryMgrSetGoal(moveOrder_t moveOrderSetGoal_st);
void TrajectoryMgrUpdate(bool timeMeasure_b);
void TrajectoryMgrSetState(TrajectoryMgrWaypointState trajectoryMgrWaypointState_en);
TrajectoryMgrWaypointState TrajectoryMgrGetState();

processedWaypoint_t TrajectoryMgrProcessWaypoint(moveOrder_t moveOrder_st);
void Trajectory();

bool Push(WaypointPile_t **wpPile, moveOrder_t moveOrder_st);
moveOrder_t Pop(WaypointPile_t **wpPile);
bool WaypointFile(WaypointPile_t **wpFile, moveOrder_t moveOrder_st);
bool WaypointFileAtPosition(WaypointPile_t **wpFile, moveOrder_t moveOrder_st, uint16_t position_u16);
moveOrder_t WaypointUnfile(WaypointPile_t **wpFile);
void WaypointFileClear(WaypointPile_t **wpPile);
int WaypointFileGetLength(WaypointPile_t *wpPile);
void WaypointFileView(WaypointPile_t *wpPile);
void TrajectoryMgrWaypointPrint(moveOrder_t moveOrder_st, uint8_t nb_u8);

#endif
