#ifndef trajectory_mgr_h_
#define trajectory_mgr_h_

typedef enum
{
  TRAJECTORY_WAYPOINT_NONE = 0u,              /* No state */
  TRAJECTORY_WAYPOINT_AIM = 1u,               /* First aim towards waypoint */
  TRAJECTORY_WAYPOINT_GO_TO = 2u,             /* Then go to waypoint */
  TRAJECTORY_WAYPOINT_ROTATION = 3u,          /* Then final orientation */
  TRAJECTORY_WAYPOINT_SUPP_DELAY = 4u,        /* If wanted, wait on destination */
  TRAJECTORY_EMERGENCY_WAIT = 5u,             /* Emergency wait */
  TRAJECTORY_EMERGENCY_1ST_ROTATION = 6u,     /* First phase of an emergency */
  TRAJECTORY_EMERGENCY_1ST_TRANSLATION = 7u,  /* Second phase of an emergency */
  TRAJECTORY_EMERGENCY_2ND_ROTATION = 8u,     /* Third phase of an emergency */
  TRAJECTORY_EMERGENCY_2ND_TRANSLATION = 9u,  /* Fourth phase of an emergency */
  TRAJECTORY_WAYPOINT_ACTION = 10u,           /* Action to do if needed */
  TRAJECTORY_WAYPOINT_ACTION_WAIT = 11u,      /* Action waiting */
  TRAJECTORY_WAYPOINT_REACHED = 12u,          /* When goal reached */
} TrajectoryMgrWaypointState;         /* Enumeration used to select the mvt type */

typedef enum
{
  MOVEMENT_ID_NONE = 0u,                  /* No id */
  MOVEMENT_ID_ABSOLUTE = 1u,              /* Movement absolute (x, y, theta) */
  MOVEMENT_ID_RELATIVE_DISTANCE = 2u,     /* Movement Relative to actual pose in distance */
  MOVEMENT_ID_RELATIVE_ORIENTATION = 3u,  /* Movement Relative to actual pose in orientation */
} MovementIdEn;                           /* Enumeration used to select the movement id */

typedef struct MoveOrderStruct {
    MovementIdEn moveId_en;       /* Move Id (Absolute, relative etc...) */
    double coordXMm_d;            /* x [mm] or relative qty */
    double coordYMm_d;            /* y [mm] or which coord to reset*/
    double coordThetaDeg_d;       /* theta [°] or not, or qty to reset coord to */
    bool direction_b;             /* if true, forward move else backwards */
    double speed_d;               /* */
    double accel_d;               /* */
    PositionManagerStateEn endState_en; /* should always be stopped, or blocked in case of calib */
    uint32_t waitingTimeMs_u32;   /* if non null, waitingTime after arriving at position */
    bool obstacleSensorEnable_b;  /* if obstacle sensor active or not */
    ActionMgrIdEn actionId_en;  /* Action to do at pose */
    bool actionIsWait_b;        /* if the robot should wait the action to finish */
} moveOrder_t;

typedef struct WaypointPile_t
{
  moveOrder_t moveOrder_st;
  struct WaypointPile_t *prec;
} WaypointPile_t;

/******************************************************************************
 * Function Declarations
 ******************************************************************************/
void TrajectoryMgrInit();
void TrajectoryBaseInit();
void TrajectoryNewTrajectory();
void TrajectoryNewMoveOrder(moveOrder_t moveOrder_st);
void Trajectory();
void TrajectoryMgrUpdate(bool timeMeasure_b);
TrajectoryMgrWaypointState TrajectoryMgrGetState();
void TrajectoryMgrCalibTrajectory();
void TrajectoryMgrMainTrajectory();
void TrajectoryCalibrateSquare(uint8_t trajectoryIndex_u8, double squareSizeM_d);
void TrajectoryCalibrateBorder(uint8_t trajectoryIndex_u8);
void TrajectoryCalibrateRotation(double angle_d);
void TrajectoryCalibrateDistance(double distance_d);

bool Push(WaypointPile_t **wpPile, moveOrder_t moveOrder_st);
moveOrder_t Pop(WaypointPile_t **wpPile);
bool WaypointFile(WaypointPile_t **wpFile, moveOrder_t moveOrder_st);
moveOrder_t WaypointUnFile(WaypointPile_t **wpFile);
void Clear(WaypointPile_t **wpPile);
int Length(WaypointPile_t *wpPile);
void View(WaypointPile_t *wpPile);

#endif
