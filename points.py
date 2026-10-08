from dataclasses import dataclass

import numpy as np
from robodk.robomath import Mat
# from transformations import *

################################################################
# DATA CLASSES
################################################################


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
        #Rotation matrix of the local frame to the world frame
        self.R = np.asarray(R, dtype=float)                     
        #translation vector from world frame to local frame expressed in world frame coordinates 
        self.translation = np.asarray(translation, dtype=float)
    @property
    def mat(self):
        return Mat(self.get_homogenous_matrix().tolist())
    

    @staticmethod
    def rotation_matrix(angle, axis:str):
        """Create a 3D rotation matrix for a given angle (in radians) and axis ('x', 'y', or 'z')."""
        c, s = np.cos(angle), np.sin(angle)
        if axis.lower() == 'z':
            return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        elif axis.lower() == 'y':
            return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        elif axis.lower() == 'x':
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

        #ensures axis 2 is orthonormal to axis 1
        axis2 = cls.unit_vector(axis2 - np.dot(axis2, axis1) * axis1)
        axis3 = np.cross(axis1, axis2)

        return np.column_stack((axis1, axis2, axis3))


    @classmethod
    def from_2_points(cls, world_origin, world_point, local_point, known_axis_angle, known_axis='z',local_origin =(0, 0, 0)):
        """Create a Pose from a local point and its corresponding world point."""
        world_origin = np.asarray(world_origin, float)
        world_point = np.asarray(world_point, float)
        world_difference = world_point - world_origin
                
        local_origin = np.asarray(local_origin, float)
        local_point = np.asarray(local_point, float)
        local_difference = local_point - local_origin

        if not np.isclose(np.dot(world_difference, world_difference), np.dot(local_difference, local_difference), rtol=0.1):
            raise ValueError("From two point: Vector Difference not within tolerance.")

        known_rotation = cls.rotation_matrix(known_axis_angle, known_axis)

        intermidiate_local_difference = known_rotation @ local_difference

        cross = np.cross(intermidiate_local_difference, world_difference)
        dot = np.dot(intermidiate_local_difference, world_difference)

        #fix
        if known_axis.lower() == 'y':
            # In this case the "z" axis is of the intermediate which now matches the {UR}, ignore the y which was an initial rotation about
            known_axis = 'z'
        elif known_axis.lower() == 'z':
            #in this case its z of {UR} and the tool, as there would be 0 rotation
            known_axis = 'z'
        #intermidiate_axis 
        axis_index = {"x": 0, "y": 1, "z": 2}[known_axis.lower()]
        signed_cross = cross[axis_index]

        angle = np.arctan2(signed_cross, dot)

        residual_rotation = cls.rotation_matrix(angle, known_axis)
        final_rotation_matrix = residual_rotation @ known_rotation        
        return cls(final_rotation_matrix, world_origin)

    
    @classmethod
    def find_frame_from_three_points(cls, local_points, global_points):

        p0, p1, p2 = np.asarray(local_points, dtype=float)
        g0, g1, g2 = np.asarray(global_points, dtype=float)

        # +X points away from the -X reference point
        local_x = p1 - p0
        world_x = g1 - g0

        # +Y points towards the +Y reference point
        local_y = p2 - p0
        world_y = g2 - g0

        # Build orthonormal frames
        local_basis = cls.triad(local_x, local_y)
        world_basis = cls.triad(world_x, world_y)

        # Mazzer frame -> UR5/world frame
        R = world_basis @ local_basis.T

        # Mazzer origin -> UR5/world
        t = g0

        return cls(R, t)

    def inverse(self):
        rt = self.R.T
        return Pose(rt, rt @ -self.translation)

    def get_homogenous_matrix(self):
        """Return the homogeneous transformation matrix."""
        T = np.eye(4)
        T[:3, :3] = self.R
        T[:3, 3] = self.translation
        return T
    
    def __matmul__ (self, other):
            """Define the matrix multiplication operator for Pose objects."""
            return Pose(self.R @ other.R, #rotation matrix multiplication is the same as matrix multiplication
                        self.R @ other.translation + self.translation) # translation is the same as matrix multiplication and addition
    
@dataclass(frozen=True)
class StationTool:
    name: str
    contact_point: tuple[float, float, float]
    contact_rotation: np.ndarray # need to find our selfs i guess

    def convertto_tcp(self):
        tcp_adaptor = Pose(Pose.rotation_matrix(np.deg2rad(50), 'z'), (0, 0, 0)) # TCP transform is the same for all three things only thing that changes is that the length is different
        return Pose(self.contact_rotation, self.contact_point).inverse() @ tcp_adaptor

# need to determine the rotations for the ttols only the Mazzer is right
IDENTITY = np.eye(3)

# Mazzer (Poking) Tool - Local points
MAZZER_TIP  = StationTool("mazzer_tip",  (0, 0, 102.82), IDENTITY)          # key 51, pushes along +z
MAZZER_BAR  = StationTool("mazzer_dose_bar",  (-50, 0, 67.06), IDENTITY)    # key 52, dose lever

# Rancilio (Coffee Ground Holder) Tool - Local points
RANCILIO_ADDAPTER_BEARING   = StationTool("rancilio_adaptor",    (-32,	0,	28.07), IDENTITY)        # key 55, VST basket rim


RANCILLIO_ROTATION = Pose.rotation_matrix(np.deg2rad(-1.7), 'y')
RANCILIO            = StationTool("rancilio",   (28.7, 0, 146.3), RANCILLIO_ROTATION)        # key 55, VST basket rim

# Cup Tool - Local points
CUP_TOOL_OPEN       = StationTool("cup_open",   (-104.5, 0, 186.62), IDENTITY)     # key 48
CUP_TOOL_CLOSED     = StationTool("cup_shut",   (-53.5, 0, 186.62), IDENTITY)      # key 49
#################################################################
# Building Workstation Origin Points
#################################################################

MAZZER_SCALE = Pose.from_2_points(
    world_origin=(441.4, -273.5, 41.7), # key 6: origin of the mazzerscale frame in the global frame
    world_point=(408.7, -292.4, 41.8), # key 7: refference point ie bolt on the mazzer scale in the global frame
    local_origin=(0, 0, 5), # key 27: origin of the mazzerscale frame in the local frame
    local_point=(0, -38, 0), # key 28:
    known_axis='z',
    known_axis_angle=np.deg2rad(0) # no rotatation about the z axis, correctly aligned with the global frame
)

MAZZER = Pose.find_frame_from_three_points(
    local_points=[(0, 0, 0), (-61.73, 0, 0), (0,290.83,0)], # key 21 22 23
    global_points=[(504.4, -419.7, 319.5), (558.4, -389.7, 319.5),(562.7,-524.6,579.2)] # 3 4 5
)

CUP = Pose.from_2_points(
    world_origin = (-589.3,	-221.8,	212.9),
    world_point=(-680.4,	-80.6,	213.2),
    local_origin = (0, 0, 0),
    local_point = (0,	142,	90),
    known_axis = 'y',
    known_axis_angle = np.deg2rad(-90) # flipped clockwise about the y axis 
)

RANCILIO_FRAME = Pose.from_2_points(
    world_origin = (-411.3,	-480.2,	348),
    world_point = (-600.5,	-370.8,	348),
    local_origin = (0, 0, 0),
    local_point = (0, 220.42, 0),
    known_axis = 'z',
    known_axis_angle = np.deg2rad(0)

)

RANCILIO_SCALE_FRAME = Pose.from_2_points(
    world_origin=(-385.8, -330.2, 41.7),
    world_point=(-418.2,	-311.2,	41.5),
    local_origin=(0, 0, 0), # origin of the mazzerscale frame in the local frame
    local_point=(0, -38, 0),
    known_axis='z',
    known_axis_angle=np.radians(0) # no rotatation about the z axis, correctly aligned with the global frame
)

PUQ = Pose.from_2_points(
    world_origin=(384.8, 84.4, 270.9),
    world_point=(344.7, 124.4, 270.9),
    local_origin=(0, 0, 0),
    local_point=(0, -56.38, 0),
    known_axis='z',
    known_axis_angle=np.radians(0)
)

WDT = Pose.from_2_points(
    world_origin=(590.3, -98.7, 86),
    world_point=(482.1, -98.7, 37.3),
    local_origin=(0, 0, 0),
    local_point=(108, 0, -42.3),
    known_axis='z',
    known_axis_angle=np.radians(0)
)

RANCILIO_TOOL_CLEANER = Pose.from_2_points(
    world_origin=(-150.8, -549.1, 179),
    world_point=(-150.8, -651, 198),
    local_origin=(0, 0, 0),
    local_point=(0, -101.7, 17.3),
    known_axis='z',
    known_axis_angle=np.radians(0)
)

FRAMES = {"Mazzer Scale frame":MAZZER_SCALE, 
          "Mazzer frame":MAZZER, 
          "Cup Station frame":CUP, 
          "Coffee Machine frame":RANCILIO_FRAME, 
          "Coffee Machine Scale frame":RANCILIO_SCALE_FRAME, 
          "Puck Stamper frame":PUQ, 
          "Coffee Distributer frame":WDT, 
          "Tool Cleaning frame":RANCILIO_TOOL_CLEANER}

# Backward-compatible names used by the existing coordinate converters.
COFFEE_MACHINE = RANCILIO_FRAME
COFFEE_MACHINE_SCALE = RANCILIO_SCALE_FRAME

# RANCILIO = 1
# PUQ = 2
# WDT = 3
# TOOL_CLEANER = 0

#################################################################
# Known Local TASK POINTS
#################################################################

##MAZZER scales
LOCK_LEFT  = (31.5,  21.53, -15)   # key 30
LOCK_RIGHT = (31.5, -59.53, -15)   # 31

STANDOFF_SWITCH = (0, 0, 0)
SAFE_STANDOFF = (0, 0, -10) # AMMOUNT OF STANDOFF FROM THE LEVER TO THE ROBOT TCP
STANDOFF_APPROACH = (0, 0, -40) 
UNLOCK_MAZZER_SWITCH = (-28, 0, 0) #MOVE THIS FAR TO UNLOCK THE MAZZER SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO UNLOCK THE SCALE
STANDOFF_PRESS_DOWN = (-28, 0, 15) # AMMOUNT PRESS DOWN ON THE LEVER TO LOCK THE SCALES
STANDOFF_PRESS_DOWN_LOCK = (15, 0, 12) # AMMOUNT PRESS DOWN ON THE LEVER TO LOCK THE SCALES
LOCK_MAZZER_SWITCH = (15, 0, -9) # MOVE THIS FAR TO LOCK THE MAZZER SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO LOCK THE SCALE
LOCK_MAZZER_SWITCH_START = (-28, 0, -40)

RANCILIO_STANDOFF_APPROACH = (0,-40, -40)

##RANCILIO scales - duplicated from the MAZZER scale offsets above so they can be tuned
## independently now that the offset is applied in the adjusted (post-rotation) frame
RANCILIO_STANDOFF_SWITCH = (20, 0, 0)
RANCILIO_SAFE_STANDOFF = (0, 0, -15) # AMMOUNT OF STANDOFF FROM THE LEVER TO THE ROBOT TCP
RANCILIO_UNLOCK_MAZZER_SWITCH = (-27, 0, 0) #MOVE ACROSS TO UNLOCK THE MAZZER SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO UNLOCK THE SCALE
RANCILIO_STANDOFF_PRESS_DOWN = (-27, 0, 17) # AMMOUNT PRESS DOWN ON THE LEVER TO LOCK THE SCALES
RANCILIO_STANDOFF_PRESS_DOWN_LOCK = (15, 0, 8) # AMMOUNT PRESS DOWN ON THE LEVER TO LOCK THE SCALES
RANCILIO_LOCK_MAZZER_SWITCH = (15, 0, 0) # MOVE THIS FAR TO LOCK THE RANCILIO SCALE, THIS IS THE AMMOUNT OF MOVEMENT NEEDED TO LOCK THE SCALE
# mazzer scale place basket
ADDAPTER_BEARING_LOCATION = (-12.2,	-18.8,	15)

OFFSET_BASKET_APPROACH = (20, 0, 0)
OFFSET_BASKET_PLACE = (-5, 0, 0)
OFFSET_BASKET_PLACED_MOVEAWAY = (-5,0,-15)

#MAZZER
ROTATION_OFFSET_MAZZER = -np.pi/4

TURN_ON_BUTTON_MAZZER = (89.6,	-189.5,	-143)   # key 26 (robot 3)
TURN_OFF_BUTTON_MAZZER = (93.3,	-183,	-159.5)   # key 25 (robot 3)


MAZZER_BUTTON_PRESS_DEPTH = (-10, 5, 10)  # mm pushed in along the button normal (negative standoff)
STANDOFF_MAZZER_BUTTON = (-20, 20, -20)  # mm standoff from the button to the robot TCP
MAZZER_BUTTON_PRESS_DEPTH_TURN_OFF = (-10, 10, 7)  # mm pushed in along the button normal (negative standoff)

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

CENTER_CUP_ON_MACHINE = (0, 0, 0) # offset from the cup dispenser to the center of the cup for the pick up point for the cup


# PLACE CUP ON MACHINE
CUP_ON_MACHINE_LOCATION = (157.52,	-19,	24.24)

PLACE_CUP_ON_MACHINE = (80,0 ,0)
PLACE_CUP_ON_MACHINE_FINISHED = (40,0,-130)

# ROTATION_OFFSET_CUP_ON_MACHINE = -np.deg2rad(65)
# CUP_ON_MACHINE_ROTATION = Pose(Pose.rotation_matrix(ROTATION_OFFSET_CUP_ON_MACHINE, 'x'), (0, 0, 0))


RANCILIO_SCALE_LOCATION = LOCK_LEFT  # switched from LOCK_RIGHT to the left side of the switch - the right-side approach was routing through too much stuff


# WDT stuff
WDT_OFFSET =                (2,     1.3,        35)
WDT_LOCATION =              (0,     0,          0)
WDT_SPIN_LOCATION =         (28,	1.4,	    84.2)

WDT_OFFSET_APPROACH =       (2,     1.3,        29.3 +40) #approach from above
WDT_OFFSET_DETACH =         (25,    1.3,        35) 

WDT_SPIN_OFFSET =           (0,     0,          1)
WDT_SPIN_OFFSET_SAFE_POS =  (28,	1.4,	    84.2 + 40) #approach from above
WDT_SPIN_OPPOSITE_SIDE =    (-27.6,	-0.9,	    84)
WDT_SPIN_LEFT =             (0,	    -0.9-27.6-5,	84)
WDT_SPIN_RIGHT =            (0,	    -0.9+27.6+5,	84)

############### PUQ ################

PUQ_LOCATION = (9.9,	-0.3,	-133.5)

PUQ_OFFSET = (-1.5, -2, -2) 
PUQ_OFFSET_APPROACH = (150, -2.5, -3) 

#########################  Coffee Machine ############################
COFFEE_MACHINE_RANCILIO_LOCATION = (-14.2 , 68.7, -145.4) #38
COFFEE_MACHINE_INSERT_OFFSET = (-18, 0 , -100)
COFFEE_MACHINE_APPROACH_OFFSET = (-18,0,0)
COFFEE_MACHINE_RANCILIO_OFFSET = (3, 0, 1)

COFFEE_MACHINE_RANCILIO_OFFSET_REMOVE = (1, -2, 1)

COFFEE_MACHINE_RANCILIO_DETACH_OFFSET = (0,0,-100) # definetly needs checking, this offset doesnt use the frame i think (confused)
RANCILIO_LOCK_TWIST_DEG = 40 #to lock it on there properly  

RANCILIO_BUTTON = (46.8, 38.3, -63.2)

################### Delivery ##############################
DELIVERY_POINT = (-420,	150,	0)

######################### Cleaning ##############################
SILICON_BRUSH = (-45, -51.2, 8.2)
BRISTLE_BRUSH = (45, -51.2, 8.2)

## converting coordinates
def convert_mazzer_frame_using_mazzer_tip(local_point, offset=(0, 0, 0)):
    """
        Builds a set of orthonormal axis on the button of the mazzer, 
        with the z axis pointing in the direction of the button push,  
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    local_point = np.asarray(local_point, float)
    return (MAZZER
            @ Pose(np.eye(3), local_point) # rotate 6th axis to stop me colliding with shit
            @ Pose(Pose.rotation_matrix(-2*np.pi/3, 'y'), (0, 0, 0)) # rotate z axis to point downwards so that the lever has a coordinate frame that is aligned with the robot
            @ Pose(np.eye(3), offset)
            @ MAZZER_TIP.convertto_tcp())

def convert_mazzer_scale_frame_using_mazzer_tip(point, offset=(0, 0, 0)):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down, 
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    rotation  = Pose(Pose.rotation_matrix(np.pi/4, 'x'), (0, 0, 0)) @ Pose(Pose.rotation_matrix(-np.pi/8, 'y'), (0, 0, 0)) 


    return (MAZZER_SCALE
            @ Pose(np.eye(3), point) # rotate 6th axis to stop me colliding with shit
            @ Pose(Pose.rotation_matrix(np.pi, 'x'), (0, 0, 0)) # rotate z axis to point downwards so that the lever has a coordinate frame that is aligned with the robot
            @ Pose(np.eye(3), offset)
            @ rotation
            
            @ MAZZER_TIP.convertto_tcp())

def convert_mazzer_scale_frame_using_rancilio_adapter_bearing(point, offset=(0, 0, 0)):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down, 
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    point = np.asarray(point, float)
    # Combine the required rotations into a single rotation matrix, then
    # create a Pose that places `point` as the translation in that rotated
    # frame (consistent with convert_mazzer_scale_frame_using_mazzer_tip).
    R_combined = Pose.rotation_matrix(np.pi/2, 'y') @ Pose.rotation_matrix(np.pi, 'z')
    return (
        MAZZER_SCALE
        @ Pose(np.eye(3), point)
        @ Pose(R_combined, (0,0,0))
        @ Pose(np.eye(3), offset)
        @ RANCILIO_ADDAPTER_BEARING.convertto_tcp()
    )  

def convert_cup_frame_using_mazzer_tip(point, offset=(0, 0, 0)):
    return (
        CUP
            @ Pose(np.eye(3), point)
            # @ Pose(Pose.rotation_matrix())
            @ Pose(np.eye(3), offset)
            @ MAZZER_TIP.convertto_tcp())   

def convert_cup_frame_using_cup_tool_open(point, offset=(0, 0, 0)):
    point = np.asarray(point, float)
    return (
        CUP
            @ Pose(np.eye(3), point)
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_OPEN.convertto_tcp())

def convert_cup_frame_using_cup_tool_closed(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    return (
        CUP
            @ Pose(np.eye(3), point)
            @ Pose(np.eye(3), offset)
            @ CUP_TOOL_CLOSED.convertto_tcp())

def convert_coffee_machine_frame_using_mazzer_tip(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    return (
        COFFEE_MACHINE
            @ Pose(np.eye(3), point)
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
           # @ CUP_ON_MACHINE_ROTATION
            @ CUP_TOOL_OPEN.convertto_tcp())

def convert_coffee_machine_scale_frame_using_cup_tool_close(point, offset=(0, 0, 0)):
        R_combined = Pose.rotation_matrix(np.pi/2, 'y') @ Pose.rotation_matrix(np.pi, 'z')
        return (
            COFFEE_MACHINE_SCALE
                @ Pose(np.eye(3), point)
                @ Pose(R_combined, (0,0,0))
                @ Pose(np.eye(3), offset)
              #  @ CUP_ON_MACHINE_ROTATION
                @ CUP_TOOL_CLOSED.convertto_tcp())

def convert_coffee_machine_scale_frame_using_mazzer_tip(point, offset=(0, 0, 0)):
    """
        plant a frame on the lever at -180 flipping the axis so its pointing down,
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
        (same form as convert_mazzer_scale_frame_using_mazzer_tip, just a bigger x
        rotation since the coffee machine has something in the way)
    """
    rotation = Pose(Pose.rotation_matrix(-np.pi/4, 'x'), (0, 0, 0)) @ Pose(Pose.rotation_matrix(np.pi/6, 'y'), (0, 0, 0))

    return (COFFEE_MACHINE_SCALE
            @ Pose(np.eye(3), point) # rotate 6th axis to stop me colliding with shit
            @ Pose(Pose.rotation_matrix(np.pi, 'x'), (0, 0, 0)) # rotate z axis to point downwards so that the lever has a coordinate frame that is aligned with the robot
            @ Pose(np.eye(3), offset)
            @ rotation
            @ MAZZER_TIP.convertto_tcp())

def convert_wdt_frame_using_rancilio(point, offset=(0, 0, 0)):
    point = np.asarray(point, float)
    R_combined = Pose.rotation_matrix(-np.pi/2 + np.deg2rad(2.84), 'y')
    return (
            WDT
            @ Pose(np.eye(3), point)
            @ Pose(np.eye(3), offset)
            @ Pose(R_combined, (0,0,0))
            @ RANCILIO.convertto_tcp())
def convert_wdt_frame_using_mazzer_tool(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    R_combined = Pose.rotation_matrix(-np.pi, 'y') 
    return (
            WDT
            @ Pose(np.eye(3), point)
            @ Pose(np.eye(3), offset)
            @ Pose(R_combined, (0,0,0))
            @ MAZZER_TIP.convertto_tcp())
    
def convert_puq_frame_using_rancilio(point, offset=(0, 0, 0)):
    point = np.asarray(point, float) 
    R_combined = Pose.rotation_matrix(-np.pi/2 + np.deg2rad(2.84), 'y') 
    return (
            PUQ
            @ Pose(np.eye(3), point)
            @ Pose(np.eye(3), offset)

            @ Pose(R_combined, (0,0,0))
            @ RANCILIO.convertto_tcp())

def convert_coffee_machine_frame_using_rancilio(point, offset=(0,0,0), twist_deg=0):
    point = np.asarray(point, float)
    R_combined = Pose.rotation_matrix(-np.pi/4+np.deg2rad(1), 'z') @ Pose.rotation_matrix(-np.pi/2 + np.deg2rad(2.84), 'y')
    twist = Pose(Pose.rotation_matrix(np.deg2rad(twist_deg), 'x'), (0, 0, 0))
    return (
            RANCILIO_FRAME
            @ Pose(np.eye(3), point)
            @ Pose(R_combined, (0,0,0))
            @ twist
            @ Pose(np.eye(3), offset)
            @ RANCILIO.convertto_tcp())

def convert_coffee_machine_frame_using_mazzer(point, offset= (0,0,0)):
    point = np.asarray(point, float)
    R_combined = Pose.rotation_matrix(-np.pi/2, 'y')
    return (
            RANCILIO_FRAME
            @ Pose(np.eye(3), point)
            @ Pose(R_combined, (0,0,0))
            @ Pose(np.eye(3), offset)
            @ MAZZER_TIP.convertto_tcp())

def convert_world_frame_cup_closed(point, offset=(0, 0, 0)):
        R_combined = Pose.rotation_matrix(-np.pi/2, 'y') @ Pose.rotation_matrix(-np.deg2rad(60), 'x')
        return (
                Pose(np.eye(3), point)
                @ Pose(R_combined, (0,0,0))
                @ Pose(np.eye(3), offset)
                @ CUP_TOOL_CLOSED.convertto_tcp())

def convert_mazzer_frame_using_mazzer_bar(local_point, offset=(0, 0, 0)):
    """
        Builds a set of orthonormal axis on the button of the mazzer, 
        with the z axis pointing in the direction of the button push,  
        adjusting standoff parameter to tune, placng the reference frame interms of tcp
    """
    MAZZER_TILT = -np.arctan2(MAZZER.R[2,1], MAZZER.R[2,2])
    MAZZER_LEVEL = Pose(Pose.rotation_matrix(MAZZER_TILT-np.pi/2, 'x'), (0,0,0)) @ Pose(Pose.rotation_matrix(np.deg2rad(-17.9), 'y'), (0,0,0)) 
    local_point = np.asarray(local_point, float)
    return (MAZZER
            @ Pose(np.eye(3), local_point) # rotate 6th axis to stop me colliding with shit
            @ MAZZER_LEVEL
            
            @ Pose(np.eye(3), offset)

            @ MAZZER_BAR.convertto_tcp())

def convert_cleaning_for_rancilio(point, offset=(0, 0, 0)):
    R_combined = Pose.rotation_matrix(np.pi/2, 'z') @ Pose.rotation_matrix(-np.pi/2, 'y') @ Pose.rotation_matrix(np.pi, 'z')
    return (
            RANCILIO_TOOL_CLEANER
            @ Pose(np.eye(3), point)
            @ Pose(R_combined, (0,0,0))
            @ Pose(np.eye(3), offset)
            @ RANCILIO.convertto_tcp())
#################################################################
# Approach Points 
#################################################################

######### MAZZER SCALE #########
#same as the unlock point justn standoff is 60mm
MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE = CartesianPoint(
    name="Mazzer scale right-side contact point",
    description="Right-side Cartesian contact point for the Mazzer scale switch.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=STANDOFF_SWITCH)
)
APPROACH_POINT_UNLOCK_SCALES = JointPoint(
    name="Mazzer scale unlock approach (joint)",
    description="Joint waypoint used to approach the Mazzer scale switch before unlocking it.",
    joints_deg=[-37.042546, -84.627246, -113.870728, -70.231589, 90.185599, -182.423115]
)

MAZZER_SWITCH_SCALE_SAFE_START = CartesianPoint(
    name="Mazzer scale unlock safe start",
    description="Safe Cartesian start position before moving into the Mazzer scale unlock contact point.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=SAFE_STANDOFF)
)

MOVE_UNLOCK_POINT_SCALES = CartesianPoint(
        name="Mazzer scale unlock contact point",
        description="Cartesian position aligned with the Mazzer scale switch before applying the unlock press.",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=UNLOCK_MAZZER_SWITCH)
    )
PRESS_DOWN_MAZZER_SCALE = CartesianPoint(
        name="Mazzer scale unlock press",
        description="Cartesian press-down move used to unlock the Mazzer scale switch.",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=STANDOFF_PRESS_DOWN)
    )
LOCK_SCALE_MAZZER_START = CartesianPoint(
    name="Mazzer scale lock start",
    description="Cartesian start point for the Mazzer scale locking motion.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=LOCK_MAZZER_SWITCH_START)
)
LOCK_SCALE_MAZZER = CartesianPoint(
    name="Mazzer scale lock contact point",
        description="Cartesian position used to move the Mazzer scale switch into the locked state.",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=LOCK_MAZZER_SWITCH)
    )
TURN_OFF_MAZZER_SCALE_PRESS_DOWN = CartesianPoint(
    name="Mazzer scale lock press",
    description="Cartesian press-down point used when locking the Mazzer scale.",
    frame="mazzer",
    pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=STANDOFF_PRESS_DOWN)
)

PRESS_DOWN_MAZZER_SCALE_LOCK = CartesianPoint(
        name="Mazzer scale final lock press",
        description="Final press-down Cartesian point for completing the Mazzer scale locking motion.",
        frame="mazzer scale",
        pose= convert_mazzer_scale_frame_using_mazzer_tip(LOCK_RIGHT, offset=STANDOFF_PRESS_DOWN_LOCK)
    )

#################### MAZZER SCALE PLACE BASKET #################### 

INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="Mazzer basket placement intermediate approach (joint)",
    description="Joint intermediate waypoint used while approaching the Mazzer scale basket placement.",
    joints_deg=[2.582071, -88.533560, -135.911331, -136.051725, -27.037551, 140.599130]
)

APPROACH_POINT_PLACE_BASKET_ON_SCALES = CartesianPoint(
    name="Mazzer basket placement approach",
    description="Cartesian approach point for placing the basket on the Mazzer scales.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_rancilio_adapter_bearing(ADDAPTER_BEARING_LOCATION, offset=OFFSET_BASKET_APPROACH)
)

PLACE_BASKET_ON_SCALES = CartesianPoint(
    name="Mazzer basket placement",
    description="Cartesian point where the basket is placed on the Mazzer scales.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_rancilio_adapter_bearing(ADDAPTER_BEARING_LOCATION, offset=OFFSET_BASKET_PLACE))


MOVE_TCP_FROM_BASKET_ON_SCALES = CartesianPoint(
    name="Mazzer basket placement move-away",
    description="Move-away Cartesian point after setting the basket on the Mazzer scales.",
    frame="mazzer scale",
    pose= convert_mazzer_scale_frame_using_rancilio_adapter_bearing(ADDAPTER_BEARING_LOCATION, offset=OFFSET_BASKET_PLACED_MOVEAWAY))

INTERMEDIATE_BACKUP_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="Mazzer basket placement exit waypoint (joint)",
    description="Joint waypoint used after the basket is placed to clear the work area.",
    joints_deg=[-1.910000, -91.760000, -129.980000, -125.150000, -31.460000, 140.360000]
)

COLLECT_BASKET_FIRST_MOVE = JointPoint(
    name="Mazzer basket placement exit waypoint (joint)",
    description="Joint waypoint used after the basket is placed to clear the work area.",
    joints_deg=[-3.553918, -102.458894, -128.533591, -125.511515, -33.441133, 140.096000]
)
COLLECT_BASKET_SPIN_5TH_AXIS = JointPoint(
    name="Mazzer basket placement exit waypoint (joint)",
    description="Joint waypoint used after the basket is placed to clear the work area.",
    joints_deg=[-3.550000, -102.450000, -128.530000, -125.510000, -73.170000, 140.090000]
)

COLLECT_BASKET_APPROACH_WDT = JointPoint(
    name="Mazzer basket placement exit waypoint (joint)",
    description="Joint waypoint used after the basket is placed to clear the work area.",
    joints_deg=[-7.791350, -77.973776, -153.159595, -125.424191, -77.403554, 140.355829]
)







#################### Mazzer ####################


ORITENTATE_JOINTS_FOR_DISPENSE_COFFEE = JointPoint(
    name="Mazzer power button approach (joint)",
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[96.379971, -75.727338, 107.349263, -13.404749, -8.325727, -283.937532]
)
ORITENTATE_JOINTS_FOR_DISPENSE_COFFEE_SECOND = JointPoint(
    name="Mazzer power button approach (joint)",
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[99.617135, -98.330186, 124.479923, -26.149739, 52.662529, -129.999999]
)
# ORITENTATE_JOINTS_FOR_LOCK_SCALES = JointPoint(
#     name="Mazzer power button approach (joint)",
#     description="Joint approach point before pressing the Mazzer power button.",
#     joints_deg=[99.170258, -91.051578, 98.244422, 79.465600, 87.412715, -167.708865]
# )

ORITENTATE_JOINTS_FOR_LOCK_SCALES = JointPoint(
    name="Mazzer power button approach (joint)",   
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[92.702679, -102.712847, 138.018833, -33.660132, 54.537290, -131.040225]
)

ORITENTATE_JOINTS_FOR_LOCK_SCALES_SECOND = JointPoint(
    name="Mazzer power button approach (joint)",
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[81.843855, -106.361139, 127.917626, -108.462150, -78.547311, -134.365871]
)

ORITENTATE_JOINTS_FOR_LOCK_SCALES_THIRD = JointPoint(
    name="Mazzer power button approach (joint)",
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[5.940000, -104.290000, 77.460000, -60.070000, -78.540000, -134.360000]
)


APPROACH_POINT_MAZZER_TURN_ON = JointPoint(
    name="Mazzer power button approach (joint)",
    description="Joint approach point before pressing the Mazzer power button.",
    joints_deg=[92.429127, -85.089941, 139.453542, -149.169016, -12.150821, -193.273411]
)

APPROACH_POINT_MAZZER_TURN_ON_STANDOFF = CartesianPoint(
    name="Mazzer power button approach standoff",
    description="Cartesian standoff point before the Mazzer power button is pressed.",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_ON_BUTTON_MAZZER, offset=STANDOFF_MAZZER_BUTTON)
)
TURN_ON_MAZZER = CartesianPoint(
    name="Mazzer power button press - ON",
    description="Cartesian press point used to turn the Mazzer on.",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_ON_BUTTON_MAZZER, offset=MAZZER_BUTTON_PRESS_DEPTH)
)
TURN_OFF_MAZZER = CartesianPoint(
    name="Mazzer power button press - OFF",
    description="Cartesian press point used to turn the Mazzer off.",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_tip(TURN_OFF_BUTTON_MAZZER, offset=MAZZER_BUTTON_PRESS_DEPTH_TURN_OFF)
)

###### pull thingy ######
MAZZER_LEVER_PULL_DEG = 65
MAZZER_DOSE_TARGET_G = 20  # grams of coffee in the basket
OFFSET_LEAVER = (0, -25, 17)
OFFSET_LEAVER_APPROACH = (-3, -50, 17)

MAZZER_LEVER = (78.3,	-134.5,	-80.9) # key

MAZZER_PULL_LEAVER = CartesianPoint(
    name="Mazzer power button press - OFF",
    description="Cartesian press point used to turn the Mazzer off.",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_bar(MAZZER_LEVER, offset=OFFSET_LEAVER)
)
MAZZER_PULL_LEAVER_APPROACH = CartesianPoint(
    name="Mazzer power button press - OFF",
    description="Cartesian press point used to turn the Mazzer off.",
    frame="mazzer",
    pose= convert_mazzer_frame_using_mazzer_bar(MAZZER_LEVER, offset=OFFSET_LEAVER_APPROACH)
)

# the doser (and lever) spins about the vertical axis through the dose hopper lid apex (MAZZER origin), ~80 mm radius
MAZZER_LEVER_PULL_DIR = -1  # -1 swings toward the front of the mazzer, flip to 1 if it pushes the wrong way

def rotate_about_mazzer_doser(pose, deg):
    """Swing a pose about the doser's vertical axis by deg (tool orientation swings with it so the bar stays flush)."""
    axis = Pose(np.eye(3), MAZZER.translation)
    return (axis
            @ Pose(Pose.rotation_matrix(np.deg2rad(MAZZER_LEVER_PULL_DIR * deg), 'z'), (0, 0, 0))
            @ axis.inverse()
            @ pose)


#################### Cup_despense ####################
CUP_APPROACH = CartesianPoint(
    name="Cup dispenser wide approach",
    description="Wide Cartesian approach point for the cup dispenser.",
    frame="CUP",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_APPROACH_OFFSET_LARGE, 
    
        )
)
APPROACH_POINT_DISPENSE_CUP = CartesianPoint(
    name="Cup dispenser approach",
    description="Cartesian approach point before operating the cup dispenser.",
    frame="CUP",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_APPROACH_OFFSET, 
    
        )
)
SHUT_POSITION_CUP_DISPENSER = CartesianPoint(
    name="Cup dispenser closed position",
    description="Cartesian point where the cup dispenser is in the closed position.",
    frame="CUP",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_SHUT_DISPENSER, 
        offset=CUP_SHUT_DISPENSER_OFFSET, 
        )
)
OPEN_POSITION_CUP_DISPENSER = CartesianPoint(
    name="Cup dispenser open position",
    description="Cartesian point where the cup dispenser is in the open position.",
    frame="CUP",
    pose = convert_cup_frame_using_mazzer_tip(
        point=CUP_OPEN_DISPENSER, 
        offset=CUP_OPEN_DISPENSER_OFFSET, 
        )
)
## collect cup
PICK_UP_CUP_OFFSET = CartesianPoint(
    name="Cup pickup tool offset",
    description="Cartesian offset used to position the cup pickup tool above the cup before collection.",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=CUP_PICK_UP_OFFSET, 
        )
)

APPRAOCH_POINT_PICK_UP_CUP = CartesianPoint(
    name="Cup pickup approach",
    description="Cartesian point for aligning the open cup tool with the cup before pickup.",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=CENTER_CUP_OFFSET, 
        )
)
COLLECT_CUP = CartesianPoint(
    name="Cup pickup and close",
    description="Cartesian point where the cup tool closes around the cup for collection.",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=COLLECT_CUP_OFFSET, 
        ))

REMOVE_CUP = CartesianPoint(
    name="Cup removal from dispenser",
    description="Cartesian point used to pull the collected cup clear of the dispenser.",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=REMOVE_CUP_OFFSET, 
        ))
APPRAOCH_POINT_REMOVE_CUP = CartesianPoint(
    name="Cup removal retreat",
    description="Cartesian retreat point after collecting the cup and clearing the dispenser.",
    frame="CUP",
    pose = convert_cup_frame_using_cup_tool_open(
        point=CENTER_OF_RIM_LOCATION, 
        offset=REMOVE_CUP_FINISHED, 
        )
)

APPROACH_POINT_PLACE_CUP_AT_MACHINE = JointPoint(
    name="Coffee machine cup placement approach (joint)",
    description="Joint approach waypoint used before placing the cup at the coffee machine.",
    joints_deg=[-23.524711, -109.243959, 139.288289, -30.044337, -353.136510, -219.999994]
)
#place cup on machine
###########################################################################################################################

ORIENT_ROBOT_PULL_LEVER = JointPoint(
        name="Coffee machine cup placement approach (joint)",
    description="Joint approach waypoint used before placing the cup at the coffee machine.",
    joints_deg=[-40.546961, 259.322744, -93.140370, 193.817626, -87.501565, -130.000000]
)

PLACE_CUP_AT_MACHINE = CartesianPoint(
    name="Coffee machine cup approach",
    description="Cartesian approach point for positioning the cup at the coffee machine.",
    frame="coffee machine scale",
    pose=convert_coffee_machine_scale_frame_using_cup_tool_close(
        point=CUP_ON_MACHINE_LOCATION,
        offset=PLACE_CUP_ON_MACHINE,
    )
)

FINAL_POINT_PLACE_CUP_AT_MACHINE = CartesianPoint(
    name="Coffee machine cup final placement",
    description="Cartesian final placement point where the cup is set on the coffee machine.",
    frame="coffee machine scale",
    pose=convert_coffee_machine_scale_frame_using_cup_tool_open(
        point=CUP_ON_MACHINE_LOCATION,
        offset=PLACE_CUP_ON_MACHINE_FINISHED,
    )
)


################################################## Unlock rancilio scales ##############################################
# same form/offsets as the MAZZER SCALE block above, just on the coffee machine scale
# frame - the extra x rotation in convert_coffee_machine_scale_frame_using_mazzer_tip
# (bigger than the mazzer's) is needed to clear an obstruction on the coffee machine
APPROACH_POINT_UNLOCK_RANCILIO_SCALES = CartesianPoint(
    name="Rancilio scale unlock approach",
    description="Cartesian approach point for unlocking the Rancilio scale switch.",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_STANDOFF_APPROACH)
)
RANCILIO_SWITCH_SCALE_SAFE_START = CartesianPoint(
    name="Rancilio scale unlock safe start",
    description="Safe Cartesian start position before moving into the Rancilio scale unlock contact point.",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_SAFE_STANDOFF)
)

RANCILIO_SWITCH_SCALE_ON_LEFT_SIDE = CartesianPoint(
    name="Rancilio scale left-side contact point",
    description="Left-side Cartesian contact point for the Rancilio scale switch.",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_STANDOFF_SWITCH)
)

MOVE_UNLOCK_POINT_RANCILIO_SCALES = CartesianPoint(
        name="Rancilio scale unlock contact point",
        description="Cartesian position aligned with the Rancilio scale switch before applying the unlock press.",
        frame="coffee machine scale",
        pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_UNLOCK_MAZZER_SWITCH)
    )
PRESS_DOWN_RANCILIO_SCALE = CartesianPoint(
        name="Rancilio scale unlock press",
        description="Cartesian press-down move used to unlock the Rancilio scale switch.",
        frame="coffee machine scale",
        pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_STANDOFF_PRESS_DOWN)
)
LOCK_SCALE_RANCILIO_START = CartesianPoint(
    name="Rancilio scale lock start",
    description="Cartesian start point for the Rancilio scale locking motion.",
    frame="coffee machine scale",
    pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_UNLOCK_MAZZER_SWITCH)
)
LOCK_SCALE_RANCILIO = CartesianPoint(
    name="Rancilio scale lock contact point",
        description="Cartesian position used to move the Rancilio scale switch into the locked state.",
        frame="coffee machine scale",
        pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_LOCK_MAZZER_SWITCH)
    )

PRESS_DOWN_RANCILIO_SCALE_LOCK = CartesianPoint(
        name="Rancilio scale final lock press",
        description="Final press-down Cartesian point for completing the Rancilio scale locking motion.",
        frame="coffee machine scale",
        pose= convert_coffee_machine_scale_frame_using_mazzer_tip(RANCILIO_SCALE_LOCATION, offset=RANCILIO_STANDOFF_PRESS_DOWN_LOCK)
    )

RETURN_POINT_MAZZER_FROM_COFFEE_MACHINE = JointPoint(
    name="WDT approach waypoint (joint)",
    description="Joint waypoint for the WDT basket placement task.",
    joints_deg = [-71.886164, -65.382176, -106.874177, -91.650536, 48.543798, -52.026796]
)
################################################## WDT Stuff (ik this breaks the convention of the file but ceebs) ################################
APPROACH_POINT_WDT = JointPoint(
    name="WDT approach waypoint (joint)",
    description="Joint waypoint for the WDT basket placement task.",
    joints_deg = [9.563618, -69.456322, -150.043965, -140.499714, -80.436382, 141.742146]
)

PLACE_BASKET_ON_WDT_APPROACH = CartesianPoint(
    name="WDT basket placement approach",
    description="Cartesian approach point before placing the basket on the WDT.",
    frame="WDT scale",
    pose= convert_wdt_frame_using_rancilio(
        point=WDT_LOCATION,
        offset=WDT_OFFSET_APPROACH,
        )

)
PLACE_BASKET_ON_WDT = CartesianPoint(
    name="WDT basket placement",
    description="Cartesian point where the basket is placed on the WDT.",
    frame="WDT scale",
    pose= convert_wdt_frame_using_rancilio(
        point=WDT_LOCATION,
        offset=WDT_OFFSET,
        )
)

PLACE_BASKET_ON_WDT_DETACH = CartesianPoint(
    name="WDT basket placement detach",
    description="Cartesian detach point after the basket has been placed on the WDT.",
    frame="WDT scale",
    pose= convert_wdt_frame_using_rancilio(
        point=WDT_LOCATION,
        offset=WDT_OFFSET_DETACH,
        ))

###################################### SPIN wdt ######################################

APPROACH_WDT_SPIN = JointPoint(
    name="WDT spin approach (joint)",
    description="Joint approach waypoint for the WDT spin task.",
    joints_deg=[6.990000, -83.290000, -88.940000, -100.240000, 91.000000, 134.120000]
) 

WDT_SPIN_SAFE_POS = CartesianPoint(
    name="WDT spin safe position",
    description="Safe Cartesian position before the WDT spin motion begins.",
    frame="WDT",
    pose= convert_wdt_frame_using_mazzer_tool(
        point=WDT_SPIN_LOCATION,
        offset=WDT_SPIN_OFFSET_SAFE_POS,
        ))

WDT_SPIN = CartesianPoint(
    name="WDT spin start",
    description="Cartesian start position for the WDT spin motion.",
    frame="WDT",
    pose= convert_wdt_frame_using_mazzer_tool(
        point=WDT_SPIN_LOCATION,
        offset=WDT_SPIN_OFFSET,
        ))

WDT_SPIN_LEFT = CartesianPoint(
    name="WDT spin left position",
    description="Cartesian left-side position for the WDT spin movement.",
    frame="WDT",
    pose= convert_wdt_frame_using_mazzer_tool(
        point=WDT_SPIN_LEFT,
        offset=WDT_SPIN_OFFSET,
        ))
WDT_SPIN_RIGHT = CartesianPoint(
    name="WDT spin right position",
    description="Cartesian right-side position for the WDT spin movement.",
    frame="WDT",
    pose= convert_wdt_frame_using_mazzer_tool(
        point=WDT_SPIN_RIGHT,
        offset=WDT_SPIN_OFFSET,
        ))

WDT_END = CartesianPoint(
    name="WDT spin end position",
    description="Cartesian end position for the WDT spin operation.",
    frame="WDT",
    pose= convert_wdt_frame_using_mazzer_tool(
        point=WDT_SPIN_OPPOSITE_SIDE,
        offset=WDT_SPIN_OFFSET,
))

###################################### PUQ ######################################

POINT_PUQ_APPROACH_INTERMEDIATE = JointPoint(
    name="PUQ approach intermediate (joint)",
    description="Joint intermediate waypoint used while approaching the PUQ.",
    joints_deg=[-37.294237, -85.670650, -156.874912, -86.587486, -171.124701, 170.563885]
)
POINT_PUQ_RETREAT = JointPoint(
    name="PUQ retract waypoint (joint)",
    description="Joint retract position used after completing the PUQ operation.",
    joints_deg=[-23.351017, -84.898135, -154.351626, -108.566320, -157.972428, 151.318357]
)
POINT_PUQ_FINAL_POS = JointPoint(
    name="PUQ final position (joint)",
    description="Joint final position for the PUQ operation.",
    joints_deg=[-128.460000, -85.670000, -156.870000, -114.350000, -91.760000, 134.120000]
)

POINT_PUQ = CartesianPoint(
    name="PUQ press point",
    description="Cartesian press point for the PUQ operation.",
    frame="PUQ",
    pose= convert_puq_frame_using_rancilio(
        point=PUQ_LOCATION,
        offset=PUQ_OFFSET,
        ))

POINT_PUQ_APPROACH = CartesianPoint(
    name="PUQ approach point",
    description="Cartesian approach point leading into the PUQ press position.",
    frame="PUQ",
    pose= convert_puq_frame_using_rancilio(
        point=PUQ_LOCATION,
        offset=PUQ_OFFSET_APPROACH,
        ))

################################## Rancilio Coffee Machine #######################################
INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO2 = JointPoint(
    name="Coffee machine rancilio intermediate approach (joint)",
    description="Joint intermediate waypoint used while approaching the coffee machine to insert the rancilio portafilter.",
    joints_deg=[-93.168434, -65.784096, -134.899250, -160.096970, -92.278370, 139.76]
)
INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO3 = JointPoint(
    name="Coffee machine rancilio intermediate approach (joint)",
    description="Joint intermediate waypoint used while approaching the coffee machine to insert the rancilio portafilter.",
    joints_deg=[-101.726022, -85.741604, -114.748630, -160.303620, -100.835152, 139.76]
)
INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO4 = JointPoint(
    name="Coffee machine rancilio intermediate approach (joint)",
    description="Joint intermediate waypoint used while approaching the coffee machine to insert the rancilio portafilter.",
    joints_deg=[-101.284426, -87.570835, -113.073244, -160.148629, -100.393597, -39.755692]
)
INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO = JointPoint(
    name="Coffee machine rancilio intermediate approach (joint)",
    description="Joint intermediate waypoint used while approaching the coffee machine to insert the rancilio portafilter.",
    joints_deg=[-83.493811, -96.854318, -134.258283, -100.520345, -9.590028, 111.967471]
)
INSERT_POINT_COFFEE_MACHINE_RANCILIO = CartesianPoint(
    name="Coffee machine rancilio insert point",
    description="Cartesian point where the rancilio portafilter is aligned with the coffee machine group head before twisting it into place.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_INSERT_OFFSET,
        ))
APPROACH_POINT_COFFEE_MACHINE_RANCILIO = CartesianPoint(
    name="Coffee machine rancilio insert point",
    description="Cartesian point where the rancilio portafilter is aligned with the coffee machine group head before twisting it into place.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_APPROACH_OFFSET,
        ))

POINT_COFFEE_MACHINE_RANCILIO = CartesianPoint(
    name="Coffee machine rancilio insert point",
    description="Cartesian point where the rancilio portafilter is aligned with the coffee machine group head before twisting it into place.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_RANCILIO_OFFSET,
        ))

MIDPOINT_COFFEE_MACHINE_RANCILIO_LOCK = CartesianPoint(
    name="Coffee machine rancilio lock twist (via)",
    description="Cartesian via point, halfway through twisting the portafilter to lock it into the group head.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_RANCILIO_OFFSET,
        twist_deg=RANCILIO_LOCK_TWIST_DEG / 2,
        ))

POINT_COFFEE_MACHINE_RANCILIO_LOCKED = CartesianPoint(
    name="Coffee machine rancilio locked",
    description="Cartesian end point with the portafilter twisted fully into the locked position.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_RANCILIO_OFFSET,
        twist_deg=RANCILIO_LOCK_TWIST_DEG,
        ))

POINT_COFFEE_MACHINE_RANCILIO_LOCKED_REMOVE = CartesianPoint(
    name="Coffee machine rancilio locked",
    description="Cartesian end point with the portafilter twisted fully into the locked position.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_RANCILIO_OFFSET_REMOVE,
        twist_deg=RANCILIO_LOCK_TWIST_DEG,
        ))

POINT_COFFEE_MACHINE_RANCILIO_DETACH = CartesianPoint(
    name="Coffee machine rancilio detach retreat",
    description="Cartesian point retreated straight back off the group head after detaching the tool.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_rancilio(
        point=COFFEE_MACHINE_RANCILIO_LOCATION,
        offset=COFFEE_MACHINE_RANCILIO_DETACH_OFFSET,
        twist_deg=RANCILIO_LOCK_TWIST_DEG,
        ))

RETURN_POINT_COFFEE_MACHINE = JointPoint(
    name="Coffee machine rancilio return waypoint (joint)",
    description="Joint waypoint used to retreat from the coffee machine group head after detaching the tool.",
    joints_deg=[-120.710001, -79.985308, -105.927198, -169.397494, -75.720002, 90.000000]
)


################## Coffee Machine Hot Water ########################
POINT_COFFEE_MACHINE_BUTTON = CartesianPoint(
    name="Coffee machine hot water button standoff",
    description="Cartesian standoff point in front of the coffee machine hot water button, used before and after pressing it.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_mazzer(
        point=RANCILIO_BUTTON,
        offset=(0,0,-20),
        ))


POINT_COFFEE_MACHINE_BUTTON_ON = CartesianPoint(
    name="Coffee machine hot water button press - ON",
    description="Cartesian press point used to turn on the coffee machine hot water dispenser.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_mazzer(
        point=RANCILIO_BUTTON,
        offset=(10,0,5),
        ))



POINT_COFFEE_MACHINE_BUTTON_OFF = CartesianPoint(
    name="Coffee machine hot water button press - OFF",
    description="Cartesian press point used to turn off the coffee machine hot water dispenser.",
    frame="rancilio",
    pose= convert_coffee_machine_frame_using_mazzer(
        point=RANCILIO_BUTTON,
        offset=(-4,0,5),
        ))

INTERMEDIATE_WAYPOINT_RETURN_FROM_COFFEE_MACHINE = JointPoint(
    name="Coffee machine hot water return waypoint (joint)",
    description="Joint waypoint used to retreat from the coffee machine after pressing the hot water button.",
    joints_deg=[-133.537696, -68.185171, -89.384354, -22.430477, 103.497696, -40.096912]
)

###################### Deliver cup to customer ###########################

APPROACH_PONT_COFFEE_PICKUP = JointPoint(
    name="Deliver from coffee machine",
    description="give rodney a coffee (hopefully).",
    joints_deg=[65.607602, -95.223578, 134.728840, -44.393554, -90, -225.472977]
)
APPROACH_PONT_COFFEE_PICKUP_2 = JointPoint(
    name="Coffee delivery approach (joint)",
    description="Joint approach waypoint used before delivering the finished coffee cup to the customer.",
    joints_deg=[65.607602, -95.223578, 134.728840, -44.393554, -220.859981, -225.472977]
)

INTERMEDIATE_WAYPOINT_COFFEE_DELIVERY = JointPoint(
    name="Deliver from coffee machine",
    description="give rodney a coffee (hopefully).",
    joints_deg=[-5.250000, -115.990000, 147.700000, -31.720000, -233.500000, -220.000000]
)

APPROACH_POINT_COFFEE_DELIVERY2 = JointPoint (
     name="Coffee delivery final approach (joint)",
        description="Joint approach waypoint used immediately before placing the cup at the delivery point.",
        # joints_deg=[16.256520, -83.766591, 123.145628, -5.791252, -184.749434, -184.769633]
        joints_deg=[4.328199, -123.533427, 145.774173, -21.988879, -269.536429, -220.375144]

)

APPROACH_POINT_COFFEE_DELIVERY = JointPoint (
     name="Coffee delivery final approach (joint)",
        description="Joint approach waypoint used immediately before placing the cup at the delivery point.",
        # joints_deg=[16.256520, -83.766591, 123.145628, -5.791252, -184.749434, -184.769633]
        joints_deg=[19.155261, -90.939385, 135.936409, -44.456802, -190.882892, -220.806884]

)

POINT_COFFEE_DELIVERY = CartesianPoint(
    name="Coffee delivery point",
    description="Cartesian point where the finished coffee cup is placed for the customer to collect.",
    frame="rancilio",
    pose= convert_world_frame_cup_closed(
        point=DELIVERY_POINT,
        offset=(80,0,0),
        ))
POINT_COFFEE_DELIVERY_BACKOFF = CartesianPoint(
    name="Coffee delivery retreat",
    description="Cartesian point retreated back from the coffee delivery point after releasing the cup.",
    frame="rancilio",
    pose= convert_world_frame_cup_closed(
        point=DELIVERY_POINT,
        offset=(80,0,-70),
        ))

APPROACH_POINT_SILICON_BRUSH_CLEAN = CartesianPoint(
    name="Coffee delivery retreat",
    description="Cartesian point retreated back from the coffee delivery point after releasing the cup.",
    frame="rancilio",
    pose= convert_cleaning_for_rancilio(
        point=SILICON_BRUSH,
        offset= (-50,0,0)
        ))

POINT_SILICON_BRUSH_CLEAN = CartesianPoint(
    name="Coffee delivery retreat",
    description="Cartesian point retreated back from the coffee delivery point after releasing the cup.",
    frame="rancilio",
    pose= convert_cleaning_for_rancilio(
        point=SILICON_BRUSH,
        offset= (28,0,0)
        ))

APPROACH_POINT_BRISTLE_BRUSH_CLEAN = CartesianPoint(
    name="Coffee delivery retreat",
    description="Cartesian point retreated back from the coffee delivery point after releasing the cup.",
    frame="rancilio",
    pose= convert_cleaning_for_rancilio(
        point=BRISTLE_BRUSH,
        offset= (-50,0,0)
        ))

POINT_BRISTLE_BRUSH_CLEAN = CartesianPoint(
    name="Coffee delivery retreat",
    description="Cartesian point retreated back from the coffee delivery point after releasing the cup.",
    frame="rancilio",
    pose= convert_cleaning_for_rancilio(
        point=BRISTLE_BRUSH,
        offset= (22,0,0)
        ))

RETURN_POINT_RANCILIO_CLEAN = JointPoint(
    name="Mazzer basket placement first approach (joint)",
    description="Initial joint approach used before placing the basket on the Mazzer scales.",
    joints_deg=[-90.988479, -91.247894, -63.036132, -114.903928, 91.581650, 179.080750]
)
###################### Group Head ##########################
######################################
#################################################################
# Intermediate Waypoints
#################################################################
HOME = StationTarget(
    name="Home position",
    description="Robot home position for the coffee task sequence.",
)
FIRST_APPROACH_POINT_PLACE_BASKET_ON_SCALES = JointPoint(
    name="Mazzer basket placement first approach (joint)",
    description="Initial joint approach used before placing the basket on the Mazzer scales.",
    joints_deg=[19.305208, -93.713105, -140.101162, -128.981899, -12.000679, 145.798442]
)

INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK = JointPoint(
    name="Puck preparation intermediate waypoint",
    description="Intermediate joint waypoint used before puck preparation tasks.",
    joints_deg=[-2.456160, -64.231169, -137.782253, -68.068356, 90.469892, 17.744838]
)

INTERMEDIATE_WAYPOINT_CUP_TASKS = JointPoint(
    name="Cup handling intermediate waypoint",
    description="Joint intermediate waypoint for the cup handling workflow.",
    joints_deg=[37.852426, -117.965374, 137.662267, -18.791429, -225.989447, -221.812885]
)


# INTERMEDIATE_WAYPOINT_CUP_TASKS= JointPoint(
#     name="Cup workstation intermediate waypoint",
#     description="Joint intermediate waypoint for cup workstation tasks",
#     joints_deg=[6.911193, -66.851663, 131.360934, -244.873534, -97.418990, -39.830216]
# )

INTERMEDIATE_WAYPOINT_COFFEE_MACHINE_WITH_CUP = JointPoint(
    name="Coffee machine approach with cup (joint)",
    description="Joint approach waypoint for the coffee machine when a cup is being carried.",
    joints_deg= [-4.454771, -91.923732, 133.628752, -43.552484, 41.607617, 140.672378]
)

INTERMEDIATE_WAYPOINT_COFFEE_MACHINE = JointPoint(
    name="Coffee machine intermediate waypoint",
    description="Joint midpoint used while moving to the coffee machine task area.",
    # joints_deg= [57.630000, -97.160000, 83.820000, -77.650000, -89.860000, -42.990000] # left hand mode
    joints_deg= [-99.410000, -90.000000, -82.320000, -107.410000, 90.000000, -19.620000]
)
INTERMEDIATE_WAYPOINT_RANCILIO_CLEAN = JointPoint(
    name="Coffee machine intermediate waypoint",
    description="Joint midpoint used while moving to the coffee machine task area.",
    # joints_deg= [57.630000, -97.160000, 83.820000, -77.650000, -89.860000, -42.990000] # left hand mode
    joints_deg= [-99.410001, -97.367953, -57.012589, -125.349458, 90.000000, -19.620001]
)


APPROACH_POINT_COFFEE_MACHINE = JointPoint(
    name="Coffee machine approach (joint)",
    description="Joint approach point for the coffee machine task sequence.",
    # joints_deg= [24.562603, -74.962125, 103.386256, -118.424131, -90.000000, -65.437397] # Left hand mode
    joints_deg = [-121.630665, -67.991618, -137.031234, -30.142082, 66.846080, -43.672912]
)

APPROACH_POINT_CUP_DISPENSE = JointPoint(
    name="Cup dispense approach (joint)",
    description="Joint approach point for the cup dispense operation.",
    joints_deg = [6.817177, -93.118161, 119.047994, -25.984985, -263.182826, -266.876560]
)

# RETURN_POINT_PLACE_CUP_AT_MACHINE = JointPoint (
#     name="Coffee machine return waypoint",
#     description="Joint return waypoint after placing the cup at the coffee machine.",
#     joints_deg = [-10.993630, -106.922334, 92.140719, 11.836063, -339.529960, -261.116589]
# )

RETURN_CUP_TOOL = JointPoint (
    name="Coffee machine return waypoint",
    description="Joint return waypoint after placing the cup at the coffee machine.",
    joints_deg = [18.339196, -123.643720, 121.082189, 2.561530, -311.272603, -220.000000]
)

TRANSITION_POINT_POINT_DISPENSE_CUP = JointPoint (
    name="Coffee machine return waypoint",
    description="Joint return waypoint after placing the cup at the coffee machine.",
    joints_deg = [77.967922, -98.713323, 112.285093, -82.350756, -92.146121, -228.041653]
)

