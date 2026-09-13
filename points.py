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
    joints_deg=[22.893772, -99.123871, 115.533043, -106.216924, -92.833892, -294.877961]
)

INTERMEDIATE_WAYPOINT_PLACE_BASKET_ON_SCALE = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[-20.780005, -76.967439, -142.321225, -142.856450, -53.616051, 102.053336]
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
    joints_deg=[7.861302, -88.285456, 123.828591, -215.543134, -98.380943, -180.000000]
)

APPROACH_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="approach_point_mazzer_turn_on",
    description="Approach point for turning on the mazzer",
    joints_deg=[19.305208, -93.713105, -140.101162, -128.981899, -12.000679, 145.798442]
)


HOME = StationTarget(
    name="Home_R",
    description="Robot home position",
)
