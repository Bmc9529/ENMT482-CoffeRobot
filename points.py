from dataclasses import dataclass

import numpy as np
from robodk.robomath import Mat

################################################################
# DATA CLASSES
################################################################
@dataclass(frozen=True)
class StationTool:
    name: str
    contact_point: tuple[float, float, float]
    contact_rotation: np.ndarray # need to find our selfs i guess

    def convertto_tcp(self):
        tcp_adaptor = Pose(Pose.rotation_matrix(np.radians(50), 'z'), (0, 0, 0)) # TCP transform is the same for all three things only thing that changes is that the length is different
        return Pose(self.contact_rotation, self.contact_point).inverse() @ tcp_adaptor

IDENTITY = np.eye(3)
MAZZER_TIP  = StationTool("mazzer_tip",  (0, 0, 102.82), IDENTITY)          # key 51, pushes along +z
MAZZER_BAR  = StationTool("mazzer_dose_bar",  (-50, 0, 67.06), IDENTITY)         # key 52, dose lever
CUP_OPEN    = StationTool("cup_open",    (-104.5, 0, 186.62), IDENTITY)     # key 48
CUP_SHUT    = StationTool("cup_shut",    (-53.5, 0, 186.62), IDENTITY)      # key 49
RANCILIO    = StationTool("rancilio",    (28.7, 0, 146.3), IDENTITY)        # key 55, VST basket rim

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

#################################################################
# POSE CLASS
#################################################################
class Pose:
    """SEND HELPMY BRAIN CANT TAKW THIS MUCH MATH"""
    def __init__(self, R, translation):
        self.R = np.asarray(R, dtype=float)                         
        self.translation = np.asarray(translation, dtype=float)
    @property
    def mat(self):
        return Mat(self.matrix().tolist())
    
    @staticmethod
    def wrap_to_pi(angle):
        """Wrap an angle in radians to the range (-pi, pi]."""
        return (angle + np.pi) % (2 * np.pi) - np.pi

    @staticmethod
    def rotation_matrix(angle, axis):
        """Create a 3D rotation matrix for a given angle (in radians) and axis ('x', 'y', or 'z')."""
        c, s = np.cos(angle), np.sin(angle)
        if axis == 'z':
            return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        elif axis == 'y':
            return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        elif axis == 'x':
            return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
        raise ValueError("Axis must be 'x', 'y', or 'z'.")

    @staticmethod
    def unit_vector(vector):
        """Normalize a vector to unit length."""
        norm = np.linalg.norm(vector)
        return vector / norm

    @classmethod
    def triad(cls, axis1, axis2):
        """Create a triad (orthonormal basis) from two axes."""
        axis1 = cls.unit_vector(axis1)
        axis2 = cls.unit_vector(axis2)

        axis2 = cls.unit_vector(axis2 - np.dot(axis2, axis1) * axis1)
        axis3 = np.cross(axis1, axis2)

        return np.column_stack((axis1, axis2, axis3))
    @classmethod
    def from_2_points(cls, world_origin, world_point, local_origin, local_point):
        """Create a Pose from a local point and its corresponding world point."""
        world_origin = np.asarray(world_origin, float)
        world_point = np.asarray(world_point, float)
        world_difference = world_point - world_origin

        local_point = np.asarray(local_point, float)
        local_origin =  np.asarray(local_origin, float)
        local_difference = local_point - local_origin
        
        angle = cls.wrap_to_pi(np.arctan2(world_difference[1], world_difference[0]) - np.arctan2(local_difference[1], local_difference[0]))
        rotation_matrix = cls.rotation_matrix(angle, 'z')

        return cls(rotation_matrix, world_origin - rotation_matrix @ local_origin)


    def inverse(self):
        rt = self.R.T
        return Pose(rt, -rt @ self.translation)


    def matrix(self):
        """Return the homogeneous transformation matrix."""
        T = np.eye(4)
        T[:3, :3] = self.R
        T[:3, 3] = self.translation
        return T

    def convert_to_world(self, local_point):
        """Convert a point from local coordinates to world coordinates."""
        return self.R @ np.asarray(local_point, float) + self.translation

    def convert_world_to_local_point(self, world_point):
        """Convert a point from world coordinates to local coordinates."""
        return self.R.T @ (np.asarray(world_point, float) - self.translation) # taking the transpose is the same as taking the inverse
    def __matmul__ (self, other):
        """Define the matrix multiplication operator for Pose objects."""
        return Pose(self.R @ other.R, #rotation matrix multiplication is the same as matrix multiplication
                    self.R @ other.translation + self.translation) # translation is the same as matrix multiplication and addition


#################################################################
# Building Origin Points
#################################################################

MAZZER_SCALE = Pose.from_2_points(
    world_origin=(441.4, -273.5, 41.7), # origin of the mazzerscale frame in the global frame
    world_point=(408.7, -292.4, 41.8), # refference point ie bolt on the mazzer scale in the global frame
    local_origin=(0, 0, 5), # origin of the mazzerscale frame in the local frame
    local_point=(0, -38, 0),
)


# RANCILIO_SCALE = 0.5
# MAZZER = 0
# RANCILIO = 1
# PUQ = 2
# WDT = 3
# TOOL_CLEANER = 0

## converting coordinates
def lever_tcp(point, offset=(0, 0, 0), standoff=0.0):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down, 
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    point = np.asarray(point, float) + np.asarray(offset, float)
    return (MAZZER_SCALE
            @ Pose(Pose.rotation_matrix(np.pi, 'x'), point)
            @ Pose(np.eye(3), (0, 0, -standoff))
            @ MAZZER_TIP.convertto_tcp())

## TASK POINTS
LOCK_LEFT  = (31.5,  21.53, -15)   # key 30
LOCK_RIGHT = (31.5, -59.53, -15)   # 31
STANDOFF_SWITCH = 12
STANDOFF_APPROACH = 50
UNLOCK_MAZZER_SWITCH = -40

MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= lever_tcp(LOCK_RIGHT, standoff=STANDOFF_SWITCH)

)



#####iNtermediate waypoints for tasks
INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[-2.456160, -64.231169, -137.782253, -68.068356, 90.469892, 17.744838]
)

INTERMEDIATE_WAYPOINT_HOME_TASKS_COFFEE_MACHINE = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[22.893772, -99.123871, 115.533043, -106.216924, -92.833892, -294.877961]

)


################################### Approach Points ##########################################################

######### MAZZER SCALE #########
#same as the unlock point justn standoff is 60mm
APPROACH_POINT_UNLOCK_SCALES = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= lever_tcp(LOCK_RIGHT, standoff=STANDOFF_APPROACH)
)
UNLOCK_RIGTH_MAZZER_SCALE = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= lever_tcp(LOCK_RIGHT, standoff=STANDOFF_SWITCH, offset= (UNLOCK_MAZZER_SWITCH,0,0))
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


HOME = StationTarget(
    name="Home_R",
    description="Robot home position",
)





