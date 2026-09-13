from dataclasses import dataclass

from robodk.robomath import Mat


@dataclass(frozen=True)
class JointPoint:
    name: str
    description: str
    joints_deg: list[float]


@dataclass(frozen=True)
class CartesianPoint:
    name: str
    description: str
    frame: str
    pose: Mat


@dataclass(frozen=True)
class StationTarget:
    name: str
    description: str

################################### Intermediate waypoints ##########################################################

INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[-8.140766, -64.300372, -130.659333, -75.222328, 90.059392, -152.789951]
)

INTERMEDIATE_WAYPOINT_HOME_TASKS_COFFEE_MACHINE = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[-126.745019, -78.269790, -150.610897, 48.880687, 93.257632, 0.000000]

)


################################### Approach Points ##########################################################
APPROACH_POINT_UNLOCK_SCALES = JointPoint(
    name="approach_point_scales",
    description="Approach point for unlocking the scales",
    joints_deg=[-11.896903, -102.140651, -139.768593, 10.382825, 48.735786, -187.776343]
)

APPROACH_POINT_TURN_MAZZER_ON = JointPoint(
    name="approach_point_mazzer_turn_on",
    description="Approach point for turning on the mazzer",
    joints_deg=[-54.325441, -119.781432, -105.783372, -134.046191, -131.723403, -89.857612]
)

APPROACH_POINT_DISPENSE_CUP = JointPoint(
    name="approach_point_mazzer_turn_on",
    description="Approach point for turning on the mazzer",
    joints_deg=[-151.272652, -94.781137, -96.475051, -78.743812, 90.000000, -190.743652]
)


HOME = StationTarget(
    name="Home_R",
    description="Robot home position",
)
