from robodk.robolink import *

from points import *
import time
import tools


class CoffeeRobot:
    def __init__(self, run_mode=RUNMODE_SIMULATE):
        self.rdk = Robolink()
        self.rdk.setRunMode(run_mode)
        self.robot = self.rdk.Item("UR5", ITEM_TYPE_ROBOT)
        self.tools = tools.Tools(self.rdk)
        self.testing_mode = False

    ##### Robot Functions #####
    
    def reset(self):
        program = self.rdk.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
        program.RunCode()
        program.WaitFinished()

    def set_testing_mode(self, bool:bool):
        self.testing_mode = bool

    def move_home(self):
        home = self.rdk.Item("Home_R", ITEM_TYPE_TARGET)
        self.robot.MoveJ(home, blocking=True)
    

    def move_to_joint_position(self, target_name, sleep = 1):
        self.robot.MoveJ(target_name, blocking=True)
        time.sleep(sleep)

    def move_to_joint_position_verbose(self, target_name, **kwargs):
        print(f"Moving to: {target_name.description}")
        self.move_to_joint_position(target_name, **kwargs)

        
    def linear_move(self, target_name, sleep = 1):
        self.robot.MoveL(target_name.pose.mat, blocking=True)
        time.sleep(sleep)

    def linear_move_verbose(self, target_name, **kwargs):
        print(f"Moving to: {target_name.description}")
        self.linear_move(target_name, **kwargs)


    ##### END Robot Functions ##########

    ##### Tasks #####

    def unlock_scales_mazzer(self):
        """
        Unlock the mazzer tool.
        """
        # self.move_to_joint_position(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg)
        # time.sleep(1)
        self.linear_move_verbose(APPROACH_POINT_UNLOCK_SCALES)
        self.linear_move_verbose(MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE)
        self.linear_move_verbose(UNLOCK_RIGTH_MAZZER_SCALE)
        self.linear_move_verbose(TURN_ON_MAZZER_SCALE_PRESS_DOWN)
        self.linear_move_verbose(TURN_ON_MAZZER_SCALE_FINSIH)
        # self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg)


        # self.robot.MoveL(APPROACH_POINT_UNLOCK_SCALES.pose.mat, blocking=True)
        # time.sleep(1)
        # self.robot.MoveL(MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE.pose.mat, blocking=True)
        # time.sleep(1)
        # self.robot.MoveL(UNLOCK_RIGTH_MAZZER_SCALE.pose.mat, blocking=True)
        # time.sleep(1)
        # self.robot.MoveL(TURN_ON_MAZZER_SCALE_PRESS_DOWN.pose.mat, blocking=True)
        # time.sleep(1)
        # self.robot.MoveL(TURN_ON_MAZZER_SCALE_FINSIH.pose.mat, blocking=True)
        # time.sleep(1)


    def lock_scales_mazzer(self):
        # Just reversed the order of the points for the unlock function
        self.tools.mazzer_tool_attach_r_ati()
        self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveL(APPROACH_POINT_LOCK_SCALES.pose.mat, blocking=True) #REUSED CAUSE IM LAZU 
        time.sleep(1)
        self.robot.MoveL(LOCK_SCALE_MAZZER_START.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(LOCK_SCALE_MAZZER.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(TURN_OFF_MAZZER_SCALE_PRESS_DOWN.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(APPROACH_POINT_LOCK_SCALES_FINISHED.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        
    def turn_mazzer_on(self):
        """
        Unlock the scales
        """
        self.tools.mazzer_tool_attach_r_ati()
        # self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        # time.sleep(1)
        # self.robot.MoveL(APPROACH_POINT_MAZZER_TURN_ON.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(TURN_ON_MAZZER.pose.mat, blocking=True)
        # time.sleep(1)
        # self.robot.MoveJ(APPROACH_POINT_MAZZER_TURN_ON.pose.mat, blocking=True)
    def turn_mazzer_off(self):
        """
        Unlock the scales
        """
        self.tools.mazzer_tool_attach_r_ati()
        self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPROACH_POINT_MAZZER_TURN_ON.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(TURN_OFF_MAZZER.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPROACH_POINT_MAZZER_TURN_ON.pose.mat, blocking=True)
    
    def dispense_cup(self):
        """
        Dispense cup
        """
        
        self.tools.mazzer_tool_attach_l_ati()
        time.sleep(1)
        self.robot.MoveJ(INTERMEDIATE_WAYPOINT_CUP_TASKS.joints_deg, blocking=True)

        time.sleep(1)
        self.robot.MoveL(SHUT_POSITION_CUP_DISPENSER.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(OPEN_POSITION_CUP_DISPENSER.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(SHUT_POSITION_CUP_DISPENSER.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(APPROACH_POINT_DISPENSE_CUP.pose.mat, blocking=True)
        self.tools.mazzer_tool_detach_l_ati()
        
    def collect_cup(self):
        """
        Collect the cup
        """
        # self.tools.cup_tool_attach_l_ati()
        self.robot.MoveJ(PICK_UP_CUP_OFFSET.pose.mat, blocking=True)
        self.tools.cup_tool_open_ur5()
        time.sleep(1)
        self.robot.MoveJ(APPRAOCH_POINT_PICK_UP_CUP.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(COLLECT_CUP.pose.mat, blocking=True)
        self.tools.cup_tool_shut_ur5()
        time.sleep(1)
        self.robot.MoveJ(REMOVE_CUP.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPRAOCH_POINT_REMOVE_CUP.pose.mat, blocking=True)
        time.sleep(1)

    def place_cup(self):
        """
        Assumes collect cup is ran beforehand
        """
        # self.robot.MoveJ(APPRAOCH_POINT_REMOVE_CUP.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPROACH_POINT_PLACE_CUP_AT_MACHINE.pose.mat, blocking=True)
        time.sleep(1)
        self.tools.cup_tool_open_ur5()
        time.sleep(1)
        self.robot.MoveJ(FINAL_POINT_PLACE_CUP_AT_MACHINE.pose.mat, blocking=True)

    def unlock_scales_rancilio(self):
        """
        Unlock the mazzer tool.
        """

        self.robot.MoveJ(FINAL_POINT_PLACE_CUP_AT_MACHINE.pose.mat, blocking=True) #Starting point after finishing placing the cup
        # self.tools.mazzer_tool_attach_r_ati()

        # self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveL(APPROACH_POINT_UNLOCK_RANCILIO_SCALES.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(RANCILIO_SWITCH_SCALE_ON_RIGHT_SIDE.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(UNLOCK_RIGTH_RANCILIO_SCALE.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(TURN_ON_RANCILIO_SCALE_PRESS_DOWN.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveL(TURN_ON_RANCILIO_SCALE_FINISH.pose.mat, blocking=True)
        time.sleep(1)
        # self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
    def clean_basket(self):
        pass
    def tamping_coffee_pucq(self):
        pass
    def wdt_coffee_task(self):
        pass
    def put_basket_in_machine(self):
        pass
    def turn_coffee_machine_on(self):
        pass
    def despense_water_coffee_machine(self):
        pass

    def place_basket_on_scales(self):
        """
        Drop the coffee gorunds cup thing on the scales
        """
        self.tools.rancilio_tool_attach_r_ati()
        
        
        #self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPROACH_POINT_PLACE_BASKET_ON_SCALES.joints_deg, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)
        self.robot.MoveJ(APPROACH_POINT_PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)
        self.robot.MoveL(PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)
        time.sleep(1)
        self.tools.student_tool_detach()
        self.robot.MoveJ(APPROACH_POINT_PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)

        time.sleep(1)
        self.robot.MoveJ(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)
        time.sleep(1)
        self.robot.MoveJ(APPROACH_POINT_PLACE_BASKET_ON_SCALES.pose.mat, blocking=True)

    ##### END Tasks

        
