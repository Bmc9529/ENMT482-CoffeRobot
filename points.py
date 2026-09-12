from dataclasses import dataclass

from robodk.robomath import Mat


@dataclass(frozen=True)
class JointPoint:
    name: str
    description: str
    joints_deg: tuple[float, ...]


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


INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=(
        -32.12,
        -95.79,
        -129.79,
        -44.42,
        89.89,
        -176.55,
    ),
)

HOME = StationTarget(
    name="Home_R",
    description="Robot home position",
)
