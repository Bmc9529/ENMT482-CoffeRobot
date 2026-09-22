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

# need to determine the rotations for the ttols only the Mazzer is right
IDENTITY = np.eye(3)
MAZZER_TIP  = StationTool("mazzer_tip",  (0, 0, 102.82), IDENTITY)          # key 51, pushes along +z

MAZZER_BAR  = StationTool("mazzer_dose_bar",  (-50, 0, 67.06), IDENTITY)         # key 52, dose lever
RANCILIO_ADDAPTER_BEARING   = StationTool("rancilio_adaptor",    (-32,	0,	28.07), IDENTITY)        # key 55, VST basket rim

CUP_TOOL_OPEN    = StationTool("cup_open",    (-104.5, 0, 186.62), IDENTITY)     # key 48
CUP_TOOL_CLOSED    = StationTool("cup_shut",  (-53.5, 0, 186.62), IDENTITY)      # key 49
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
    def from_2_points(cls, world_origin, world_point, local_point, known_angle, known_axis, axis="z",local_origin =(0, 0, 0)):
        """Create a Pose from a local point and its corresponding world point."""
        world_origin = np.asarray(world_origin, float)
        world_point = np.asarray(world_point, float)

        world_difference = world_point - world_origin
        local_origin = np.asarray(local_origin, float)
        local_point = np.asarray(local_point, float)

        known_rotation = cls.rotation_matrix(known_angle, known_axis)
        intermediate_local_point = known_rotation @ (local_point - local_origin)  

        axis_index = {"x": 0, "y": 1, "z": 2}[axis] #gets numercial value for axis
        numerator = (axis_index + 2) % 3
        denominator = (axis_index + 1) % 3
        
        angle = cls.wrap_to_pi(np.arctan2(world_difference[numerator], world_difference[denominator]) - np.arctan2(intermediate_local_point[numerator], intermediate_local_point[denominator]))

        residual_rotation = cls.rotation_matrix(angle, axis)
        final_rotation_matrix = residual_rotation @ known_rotation
        
        

        return cls(final_rotation_matrix, world_origin)

    @classmethod
    def rotation_z_frame(cls, task_direction, axis_guess = (1,0,0)):
        """Create a rotation matrix that aligns the z-axis with the given task direction."""
        task_direction = cls.unit_vector(task_direction)

        axis_guess = np.asarray(axis_guess, float)
        if abs(np.dot(axis_guess, task_direction)) > 0.99:
            axis_guess = np.array([0.0, 1.0, 0.0]) # if the axis are the same choose a new one 

        first_axis = cls.unit_vector(axis_guess - np.dot(axis_guess, task_direction) * task_direction) 
        return np.column_stack((first_axis, np.cross(task_direction, first_axis), task_direction))

    @classmethod
    def find_frame_from_three_points(cls, local_points, global_points):
        # Calculate the vectors between the three points
        p0, p1, p2 = np.asarray(local_points)
        g0, g1, g2 = np.asarray(global_points)
        
        local_basis  = cls.triad(p1 - p0, p2 - p0)   # basis built from the LOCAL geometry
        global_basis = cls.triad(g1 - g0, g2 - g0)   # basis built from the GLOBAL geometry
        R = global_basis @ local_basis.T  # rotation matrix from local to world frame
        t = g0 - R @ p0  # translation vector from local to world frame
        
        return cls(R, t)
    
    def inverse(self):
        rt = self.R.T
        return Pose(rt, -rt @ self.translation)

    def matrix(self):
        """Return the homogeneous transformation matrix."""
        T = np.eye(4)
        T[:3, :3] = self.R
        T[:3, 3] = self.translation
        return T
    
    def __matmul__ (self, other):
            """Define the matrix multiplication operator for Pose objects."""
            return Pose(self.R @ other.R, #rotation matrix multiplication is the same as matrix multiplication
                        self.R @ other.translation + self.translation) # translation is the same as matrix multiplication and addition
    
    def convert_to_world(self, local_point):
        """Convert a point from local coordinates to world coordinates."""
        return self.R @ np.asarray(local_point, float) + self.translation

    def convert_world_to_local_point(self, world_point):
        """Convert a point from world coordinates to local coordinates."""
        return self.R.T @ (np.asarray(world_point, float) - self.translation) # taking the transpose is the same as taking the inverse
    
    

#################################################################
# Building Origin Points
#################################################################

MAZZER_SCALE = Pose.from_2_points(
    world_origin=(441.4, -273.5, 41.7), # origin of the mazzerscale frame in the global frame
    world_point=(408.7, -292.4, 41.8), # refference point ie bolt on the mazzer scale in the global frame
    local_origin=(0, 0, 5), # origin of the mazzerscale frame in the local frame
    local_point=(0, -38, 0),
    known_axis='z',
    known_angle=np.radians(0) # no rotatation about the z axis, correctly aligned with the global frame
)
MAZZER = Pose.find_frame_from_three_points(
    local_points=[(0, 0, 0), (-61.73, 0, 0), (0,290.83,0)], # key 21 22 23
    global_points=[(504.4, -419.7, 319.5), (558.4, -389.7, 319.5),(562.7,-524.6,579.2)] # 3 4 5
)

CUP = Pose.from_2_points(
    world_origin = (-589.3,	-221.8,	212.9),
    world_point=(-680.4,	-80.6,	213.2),
    local_point = (0,	142,	90),
    known_axis = 'y',
    known_angle = np.radians(-90) # flipped clockwise about the y axis 
)
COFFEE_MACHINE = Pose.from_2_points(
    world_origin = (-411.3,	-480.2,	348),
    world_point = (-600.5,	-370.8,	348),
    local_origin = (0, 0, 0),
    local_point = (0, 220.42, 0),
    known_axis = 'z',
    known_angle = np.radians(0)
)

COFFEE_MACHINE_SCALE = Pose.from_2_points(
    world_origin= (-385.,	-330.2,	41.7),
    world_point=(-418.2,	-311.2,	41.5),
    local_origin=(0, 0, 0), # origin of the mazzerscale frame in the local frame
    local_point=(0, -38, 0),
    known_axis='z',
    known_angle=np.radians(0) # no rotatation about the z axis, correctly aligned with the global frame
)

WDT_SCALE = Pose.from_2_points(
    world_origin= (590.3,	-98.7,	86), #spreadsheet 14
    world_point= (482.1,	-98.7,	37.3), # 15
    local_origin=(0, 0, 0), # origin of the WDT frame in the local frame
    local_point=(108,	0,	-42.3), #45
    known_axis='y',
    known_angle=np.radians(0) #ben fix from our discussion about this last night
)

# RANCILIO = 1
# PUQ = 2
# WDT = 3
# TOOL_CLEANER = 0

#################################################################
# TASK POINTS
#################################################################

##MAZZER scales
LOCK_LEFT  = (31.5,  21.53, -15)   # key 30
LOCK_RIGHT = (31.5, -59.53, -15)   # 31
STANDOFF_SWITCH = 1
STANDOFF_PRESS_DOWN = -15 # AMMOUNT PRESS DOWN ON THE LEVER TO LOCK THE SCALES
STANDOFF_APPROACH = 50 # 
UNLOCK_MAZZER_SWITCH = -28 #MOVE THIS FAR TO UNLOCK THE MAZZER SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO UNLOCK THE SCALE
LOCK_MAZZER_SWITCH = 15 # MOVE THIS FAR TO LOCK THE MAZZER SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO LOCK THE SCALE
LOCK_SCALES_PRESSDOWN = ()

# mazzer scale place basket
ADDAPTER_BEARING_LOCATION = (-12.2,	-18.8,	15)

OFFSET_BASKET_APPROACH = (20, 0, 0)
OFFSET_BASKET_PLACE = (-5, 0, 0)
#MAZZER
ROTATION_OFFSET_MAZZER = -np.pi/4

TURN_ON_BUTTON_MAZZER = (89.6,	-189.5,	-143)   # key 26 (robot 3)
TURN_OFF_BUTTON_MAZZER = (93.3,	-183,	-159.5)   # key 25 (robot 3)
MAZZER_LEVER = (78.3,	-134.5,	-80.9)

MAZZER_BUTTON_PRESS_DEPTH = 0  # mm pushed in along the button normal (negative standoff)

#Cup pick up
CUP_SHUT_DISPENSER = (-10.2,	71.7,	-36.8)

CUP_OPEN_DISPENSER = (-10.2,	72, 	-71.8)

CUP_SHUT_DISPENSER_APPROACH_OFFSET_LARGE = (40, 0, -40)
CUP_SHUT_DISPENSER_APPROACH_OFFSET = (20, 0, 0)
CUP_SHUT_DISPENSER_OFFSET = (0, 0, -4)
CUP_OPEN_DISPENSER_OFFSET = (0, 0, -4)
ROTATION_OFFSET_CUP_DISPENSER= 0

# PICK UP TOOL 
CUP_PICK_UP_OFFSET = (200, -100, -200) # offset from the cup dispenser to the pick up point for the cup
CENTER_CUP_OFFSET = (-20, 0, -100) # offset from the cup dispenser to the center of the cup for the pick up point for the cup
COLLECT_CUP_OFFSET = (-20, 0, 0) # offset from the cup dispenser to the center of the cup for the pick up point for the cup
REMOVE_CUP_OFFSET = (-5, 0, 0) # offset from the cup dispenser to the center of the cup for the pick up point for the cup
REMOVE_CUP_FINISHED = (10, 0, -100) # offset from the cup dispenser to the center of the cup for the pick up point for the cup
CENTER_OF_RIM_LOCATION = (-148.7,	71.1,	31.5)

# place cup on machine (elliot wants to know what this is)
CENTER_CUP_ON_MACHINE = (0, 0, 0) # offset from the cup dispenser to the center of the cup for the pick up point for the cup


# PLACE CUP ON MACHINE
CUP_ON_MACHINE_LOCATION = (157.52,	-19,	24.24)

PLACE_CUP_ON_MACHINE = (10,6 ,0)
PLACE_CUP_ON_MACHINE_FINISHED = (10,6,-130)


RANCILIO_SCALE_LOCATION = (31.5,	-59.53,	-15)


# WDT stuff
WDT_OFFSET = 0
WDT_STANDOFF = 0
WDT_LOCATION = (0,0,0)



## converting coordinates
def convert_mazzer_frame_using_mazzer_tip(point, offset=(0, 0, 0),  local_task_axis = (0,0,0)):
    """
        Builds a set of orthonormal axis on the button of the mazzer, 
        with the z axis pointing in the direction of the button push,  
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    point = np.asarray(point, float)
    return (MAZZER
            @ Pose(np.eye(3), point) # rotate 6th axis to stop me colliding with shit

            @ Pose(Pose.rotation_matrix((ROTATION_OFFSET_MAZZER), "x"), (0, 0, 0))
            @ Pose(Pose.rotation_z_frame(local_task_axis),(0, 0, 0)) 

            @ Pose(np.eye(3), offset)
            @ MAZZER_TIP.convertto_tcp())
def convert_mazzer_scale_frame_using_mazzer_tip(point, offset=(0, 0, 0), standoff=0.0):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down, 
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    point = np.asarray(point, float) + np.asarray(offset, float)
    return (MAZZER_SCALE
            @ Pose(np.eye(3), point) # rotate 6th axis to stop me colliding with shit
            @ Pose(Pose.rotation_matrix(np.pi, 'x'), (0, 0, 0)) # rotate z axis to point downwards so that the lever has a coordinate frame that is aligned with the robot
            @ Pose(np.eye(3), (0, 0, -standoff))
            @ MAZZER_TIP.convertto_tcp())
def convert_mazzer_scale_frame_using_rancilio_adapter_bearing(point, offset=(0, 0, 0)):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down, 
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """

def convert_cup_frame_using_mazzer_tip(point, offset=(0, 0, 0), standoff=0.0):
    point = np.asarray(point, float) + np.asarray(offset, float)
    return (
        CUP
            @ Pose(np.eye(3), point)
            @ Pose(Pose.rotation_matrix((ROTATION_OFFSET_CUP_DISPENSER), "y"), (0, 0, 0)) # rotate 6th axis to stop me colliding with shit
            @ Pose(np.eye(3), (0, standoff, 0))
            @ MAZZER_TIP.convertto_tcp())   
def convert_cup_frame_using_cup_tool_open(point, offset=(0, 0, 0)):
    point = np.asarray(point, float)
    return (
        CUP
            @ Pose(np.eye(3), point)
            @ Pose(Pose.rotation_matrix((ROTATION_OFFSET_CUP_DISPENSER), "y"), (0, 0, 0)) 
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_OPEN.convertto_tcp())
def convert_cup_frame_using_cup_tool_closed(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    return (
        CUP
            @ Pose(np.eye(3), point)
            @ Pose(Pose.rotation_matrix((ROTATION_OFFSET_CUP_DISPENSER), "y"), (0, 0, 0)) 
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_CLOSED.convertto_tcp())

def convert_coffee_machine_frame_using_mazzer_tip(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    return (
        COFFEE_MACHINE
            @ Pose(np.eye(3), point)
            @ Pose(Pose.rotation_matrix((ROTATION_OFFSET_CUP_DISPENSER), "y"), (0, 0, 0)) 
            @ Pose(np.eye(3), offset)
            @ MAZZER_TIP.convertto_tcp())
    
def convert_coffee_machine_scale_frame_using_cup_tool_open(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    R_combined = Pose.rotation_matrix(np.pi/2, 'y') @ Pose.rotation_matrix(np.pi, 'z') 
    return (
        COFFEE_MACHINE_SCALE
            @ Pose(np.eye(3), point)
            @ Pose(R_combined, (0,0,0))
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_OPEN.convertto_tcp())

def convert_coffee_machine_scale_frame_using_cup_tool_close(point, offset=(0, 0, 0)):
        point = np.asarray(point, float) 
        R_combined = Pose.rotation_matrix(np.pi/2, 'y') @ Pose.rotation_matrix(np.pi, 'z')
        return (
            COFFEE_MACHINE_SCALE
                @ Pose(np.eye(3), point)
                @ Pose(R_combined, (0,0,0))
                @ Pose(np.eye(3), offset)
                @ CUP_TOOL_OPEN.convertto_tcp())

def convert_coffee_machine_scale_frame_using_mazzer_tip(point, offset=(0, 0, 0), standoff=0):
    point = np.asarray(point, float) + np.asarray(offset, float)
    return (
            COFFEE_MACHINE_SCALE
                @ Pose(np.eye(3), point)
                @ Pose(Pose.rotation_matrix(np.pi, 'x'), (0, 0, 0))
                @ Pose(np.eye(3), (0, 0, -standoff))
                @ MAZZER_TIP.convertto_tcp())

def convert_wdt_frame_using_rancilio(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    R_combined = Pose.rotation_matrix(-np.pi/2, 'y') 
    return (
            WDT_SCALE
            @ Pose(np.eye(3), point)
            @ Pose(R_combined, (0,0,0))
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_OPEN.convertto_tcp())

#################################################################
# Approach Points 
#################################################################

######### MAZZER SCALE #########
#same as the unlock point justn standoff is 60mm
MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_SWITCH)
)
APPROACH_POINT_UNLOCK_SCALES = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_APPROACH)
)
APPROACH_POINT_LOCK_SCALES = CartesianPoint(
    name="Mazzer scale switch right side",
        description="point for robot 3 mazzer switch right side of the scale",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_APPROACH, offset = (UNLOCK_MAZZER_SWITCH,0,0))
    )
LOCK_SCALE_MAZZER_START = CartesianPoint(
    name="Mazzer scale switch right side",
        description="point for robot 3 mazzer switch right side of the scale",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_SWITCH, offset = (UNLOCK_MAZZER_SWITCH,0,0))
)
LOCK_SCALE_MAZZER = CartesianPoint(
    name="Mazzer scale switch right side",
        description="point for robot 3 mazzer switch right side of the scale",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_SWITCH, offset = (LOCK_MAZZER_SWITCH,0,0))
    )
TURN_OFF_MAZZER_SCALE_PRESS_DOWN = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_PRESS_DOWN, offset = (LOCK_MAZZER_SWITCH,0,0))
)
APPROACH_POINT_LOCK_SCALES_FINISHED = CartesianPoint(
    name="Mazzer scale switch right side",
        description="point for robot 3 mazzer switch right side of the scale",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_APPROACH, offset = (LOCK_MAZZER_SWITCH,0,0))
    )
UNLOCK_RIGTH_MAZZER_SCALE = CartesianPoint(
    name="Mazzer scale switch right side",
    description="point for robot 3 mazzer switch right side of the scale",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_SWITCH, offset = (UNLOCK_MAZZER_SWITCH,0,0))
)
TURN_ON_MAZZER_SCALE_PRESS_DOWN = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_PRESS_DOWN, offset = (UNLOCK_MAZZER_SWITCH,0,0))
)
TURN_ON_MAZZER_SCALE_FINSIH = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, standoff=STANDOFF_APPROACH, offset = (UNLOCK_MAZZER_SWITCH,0,0))
)

#################### MAZZER SCALE PLACE BASKET #################### 

INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="Intermediate approach point for placing basket on scales",
    description="point for robot 3 to approach the scales with the basket",
    joints_deg=[2.582071, -88.533560, -135.911331, -136.051725, -27.037551, 140.599130]
)
APPROACH_POINT_PLACE_BASKET_ON_SCALES = CartesianPoint(
    name="Approach point for placing basket on scales",
    description="point for robot 3 to approach the scales with the basket",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_rancilio_adapter_bearing(ADDAPTER_BEARING_LOCATION, offset=OFFSET_BASKET_APPROACH)
)
PLACE_BASKET_ON_SCALES = CartesianPoint(
    name="Approach point for placing basket on scales",
    description="point for robot 3 to approach the scales with the basket",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_rancilio_adapter_bearing(ADDAPTER_BEARING_LOCATION, offset=OFFSET_BASKET_PLACE))

#################### Mazzer ####################

key26_world = MAZZER.convert_to_world(np.array(TURN_ON_BUTTON_MAZZER))   # key 26 = on button
key25_world = MAZZER.convert_to_world(np.array(TURN_OFF_BUTTON_MAZZER))  # key 25 = off button

t = 100
key_synthetic_world = key26_world + np.array([0, 0, t])

button_axis_world = Pose.unit_vector(key25_world - key26_world)  # on -> off
up_axis_world     = Pose.unit_vector(key_synthetic_world - key26_world)
push_z_world       = Pose.unit_vector(np.cross(button_axis_world, up_axis_world))


origin_world = MAZZER.convert_to_world(np.array([0.0, 0.0, 0.0]))
push_z_local = (MAZZER.convert_world_to_local_point(origin_world + push_z_world)
                - MAZZER.convert_world_to_local_point(origin_world))

button_axis_local = Pose.unit_vector(np.array(TURN_OFF_BUTTON_MAZZER) - np.array(TURN_ON_BUTTON_MAZZER))  # already local, no conversion needed


MAZZER_PUSH_BUTTON_AXIS_APPROACH = tuple(-push_z_local)

APPROACH_POINT_MAZZER_TURN_ON = CartesianPoint(
    name="approach_point_mazzer_turn_on",
    description="Approach point for turning on the mazzer",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_ON_BUTTON_MAZZER,local_task_axis=MAZZER_PUSH_BUTTON_AXIS_APPROACH)
)
TURN_ON_MAZZER = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_ON_BUTTON_MAZZER, local_task_axis=MAZZER_PUSH_BUTTON_AXIS_APPROACH)
)
TURN_OFF_MAZZER = CartesianPoint(
    name="Mazzer_turn_off",
    description="point for robot 3 to turn off the mazzer",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_OFF_BUTTON_MAZZER, local_task_axis=MAZZER_PUSH_BUTTON_AXIS_APPROACH)
)

#################### Cup_despense ####################
CUP_APPROACH = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_APPROACH_OFFSET_LARGE, 
    
        )
)
APPROACH_POINT_DISPENSE_CUP = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_APPROACH_OFFSET, 
    
        )
)
SHUT_POSITION_CUP_DISPENSER = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_OFFSET, 
        )
)
OPEN_POSITION_CUP_DISPENSER = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="mazzer",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_OPEN_DISPENSER, 
        offset=CUP_OPEN_DISPENSER_OFFSET, 
        )
)
## collect cup
PICK_UP_CUP_OFFSET = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=CUP_PICK_UP_OFFSET, 
        )
)

APPRAOCH_POINT_PICK_UP_CUP = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=CENTER_CUP_OFFSET, 
        )
)
COLLECT_CUP = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=COLLECT_CUP_OFFSET, 
        ))

REMOVE_CUP = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=REMOVE_CUP_OFFSET, 
        ))
APPRAOCH_POINT_REMOVE_CUP = CartesianPoint(
    name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=REMOVE_CUP_FINISHED, 
        )
)
#place cup on machine
###########################################################################################################################
APPROACH_POINT_PLACE_CUP_AT_MACHINE = CartesianPoint(
  name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_coffee_machine_scale_frame_using_cup_tool_close(
        point=CUP_ON_MACHINE_LOCATION, 
        offset=PLACE_CUP_ON_MACHINE, 
        )
)

FINAL_POINT_PLACE_CUP_AT_MACHINE = CartesianPoint(
  name="Mazzer_turn_on",
    description="point for robot 3 to turn on the mazzer",
    frame="CUP",
    pose = convert_coffee_machine_scale_frame_using_cup_tool_open(
        point=CUP_ON_MACHINE_LOCATION, 
        offset=PLACE_CUP_ON_MACHINE_FINISHED, 
        )
)


# Unlock rancilio scales
APPROACH_POINT_UNLOCK_RANCILIO_SCALES = CartesianPoint(
    name="Rancilio scale switch right side approach",
    description="point for robot 3 to approach the rancilio scale switch right side",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_APPROACH,
        )
)

RANCILIO_SWITCH_SCALE_ON_RIGHT_SIDE = CartesianPoint(
    name="Rancilio scale switch right side",
    description="point for robot 3 rancilio switch right side of the scale",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=0,
        )
)
UNLOCK_RIGTH_RANCILIO_SCALE = CartesianPoint(
    name="Rancilio scale unlock right side",
    description="point for robot 3 rancilio switch right side of the scale, unlocked",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_SWITCH,
        offset=(UNLOCK_MAZZER_SWITCH, 0, 0),
        )
)

TURN_ON_RANCILIO_SCALE_PRESS_DOWN = CartesianPoint(
    name="Rancilio_turn_on_press_down",
    description="point for robot 3 to press down and turn on the rancilio scale",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_PRESS_DOWN,
        offset=(UNLOCK_MAZZER_SWITCH, 0, 0),
        )
)

TURN_ON_RANCILIO_SCALE_FINISH = CartesianPoint(
    name="Rancilio_turn_on_finish",
    description="point for robot 3 to retract after turning on the rancilio scale",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_APPROACH,
        offset=(UNLOCK_MAZZER_SWITCH, 0, 0),
        )
)

# Lock rancilio scales
APPROACH_POINT_LOCK_RANCILIO_SCALES = CartesianPoint(
    name="Rancilio scale lock approach",
    description="point for robot 3 to approach the rancilio scale switch right side, unlocked",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_APPROACH,
        offset=(UNLOCK_MAZZER_SWITCH, 0, 0),
        )
)

LOCK_SCALE_RANCILIO_START = CartesianPoint(
    name="Rancilio scale lock start",
    description="point for robot 3 rancilio switch right side of the scale, unlocked",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_SWITCH,
        offset=(UNLOCK_MAZZER_SWITCH, 0, 0),
        )
)

LOCK_SCALE_RANCILIO = CartesianPoint(
    name="Rancilio scale lock",
    description="point for robot 3 rancilio switch right side of the scale, locked",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_SWITCH,
        offset=(LOCK_MAZZER_SWITCH, 0, 0),
        )
)

TURN_OFF_RANCILIO_SCALE_PRESS_DOWN = CartesianPoint(
    name="Rancilio_turn_off_press_down",
    description="point for robot 3 to press down and lock the rancilio scale",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_PRESS_DOWN,
        offset=(LOCK_MAZZER_SWITCH, 0, 0),
        )
)

APPROACH_POINT_LOCK_RANCILIO_SCALES_FINISHED = CartesianPoint(
    name="Rancilio scale lock finish",
    description="point for robot 3 to retract after locking the rancilio scale",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(
        point=RANCILIO_SCALE_LOCATION,
        standoff=STANDOFF_APPROACH,
        offset=(LOCK_MAZZER_SWITCH, 0, 0),
        )
)


#################################################################
# Intermediate Waypoints
#################################################################
HOME = StationTarget(
    name="Home_R",
    description="Robot home position",
)
FIRST_APPROACH_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="approach_point_mazzer_turn_on",
    description="Approach point for turning on the mazzer",
    joints_deg=[19.305208, -93.713105, -140.101162, -128.981899, -12.000679, 145.798442]
)

INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK = JointPoint(
    name="intermediate_waypoint",
    description="Refference home for all tasks including puck preparation",
    joints_deg=[-2.456160, -64.231169, -137.782253, -68.068356, 90.469892, 17.744838]
)

INTERMEDIATE_WAYPOINT_COFFEE_MACHINE = JointPoint(
    name="coffee_machine",
    description="RHS of the table coffee machine tasks",
    # joints_deg= [57.630000, -97.160000, 83.820000, -77.650000, -89.860000, -42.990000] # left hand mode
    joints_deg= [-99.410000, -90.000000, -82.320000, -107.410000, 90.000000, -19.620000]
)

APPROACH_POINT_COFFEE_MACHINE = JointPoint(
    name="coffee_machine",
    description="RHS of the table coffee machine tasks",
    # joints_deg= [24.562603, -74.962125, 103.386256, -118.424131, -90.000000, -65.437397] # Left hand mode
    joints_deg = [-133.464477, -102.219381, -107.930860, -60.288521, 90.000000, -53.682439]
)


################################################## WDT Stuff (ik this breaks the convention of the file but ceebs) ################################
APPROACH_POINT_WDT = JointPoint(
    name="WDT",
    description="RHS of the table coffee machine tasks",
    joints_deg = [7.241466, -79.465476, -143.908451, -136.626074, -82.758534, 141.742146]
)

PLACE_BASKET_ON_WDT = CartesianPoint(
    name="place_basket_on_WDT",
    description="point for robot 3 to press down and lock the rancilio scale",
    frame="WDT scale",
    pose= convert_wdt_frame_using_rancilio(
        point=WDT_LOCATION,
        #standoff=WDT_STANDOFF,
        offset=(WDT_OFFSET, 0, 0),
        )

)