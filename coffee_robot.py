from robodk.robolink import *
from robodk.robomath import UR_2_Pose, Pose_2_UR
from points import *
import time
import tools
from modbus_scale_client import modbus_scale_client


IP_RANCILIO_3 = "192.168.22.4"
IP_MAZZER_3 = "192.168.22.3"


class CoffeeRobot:
    def __init__(self, run_mode=RUNMODE_SIMULATE):
        self.rdk = Robolink()
        self.rdk.setRunMode(run_mode)
        self.robot = self.rdk.Item("UR5", ITEM_TYPE_ROBOT)
        self.tools = tools.Tools(self.rdk)
        self.testing_mode = False
        self.mazzer_scale = modbus_scale_client.ModbusScaleClient(host=IP_MAZZER_3)
        self.rancilio_scale = modbus_scale_client.ModbusScaleClient(host=IP_RANCILIO_3)
        self.current_angle_for_mazzer_dose = 0
    ##### Robot Functions #####

    def show_frames(self):
        for frame_name, frame_pose in FRAMES.items():
            frame = self.rdk.Item(frame_name, ITEM_TYPE_FRAME)
            if not frame.Valid():
                frame = self.rdk.AddFrame(frame_name)
            frame.setPose(Mat(frame_pose.get_homogenous_matrix().tolist()))
            frame.setVisible(True)
            

    def hide_frames(self):
        for frame_name, frame_pose in FRAMES.items():
            frame = self.rdk.Item(frame_name, ITEM_TYPE_FRAME)
            if frame.Valid():
                frame.setVisible(False)

    def delete_frames(self):
        for frame_name, frame_pose in FRAMES.items():
            frame = self.rdk.Item(frame_name, ITEM_TYPE_FRAME)
            if frame.Valid():
                self.rdk.Delete(frame)
 
    def reset(self):
        program = self.rdk.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
        program.RunCode()
        program.WaitFinished()

    def set_testing_mode(self, bool:bool):
        self.testing_mode = bool

    def move_home_right(self):
        home = self.rdk.Item("Home_R", ITEM_TYPE_TARGET)
        self.robot.MoveJ(home, blocking=True)
    def move_home_left(self):
        home = self.rdk.Item("Home_L", ITEM_TYPE_TARGET)
        self.robot.MoveJ(home, blocking=True)
    def move_to_joint_position(self, target_name, sleep = 0):
        self.robot.MoveJ(target_name.joints_deg, blocking=True)
        time.sleep(sleep)

    def move_to_joint_position_verbose(self, target_name, **kwargs):
        print(f"Moving to: {target_name.description}")
        self.move_to_joint_position(target_name, **kwargs)
      
    def linear_move(self, target_name, sleep = 0):
        self.robot.MoveL(target_name.pose.mat, blocking=True)
        time.sleep(sleep)

    def linear_move_verbose(self, target_name, **kwargs):
        print(f"Moving to: {target_name.description}")
        self.linear_move(target_name, **kwargs)

    
    def circular_move(self, target_name_1, target_name_2, sleep = 0):
        self.robot.MoveC(target1=target_name_1.pose.mat, target2=target_name_2.pose.mat, blocking=True)
        time.sleep(sleep)

    def circular_move_verbose(self, target_name_1, target_name_2, **kwargs):
        print(f"Moving to: {target_name_2.description}")
        self.circular_move(target_name_1, target_name_2, **kwargs)

    def linear_move_safe(self, target_name, sleep = 0):
        """Round-trips the pose through UR_2_Pose/Pose_2_UR to work around a real-robot
        fault caused by floating-point drift in the pose Mat."""
        safe_pose = UR_2_Pose(Pose_2_UR(target_name.pose.mat))
        self.robot.MoveL(safe_pose, blocking=True)
        time.sleep(sleep)

    def linear_move_safe_verbose(self, target_name, **kwargs):
        print(f"Moving to: {target_name.description}")
        self.linear_move_safe(target_name, **kwargs)

    ##### END Robot Functions ##########

    ##### Tasks #####

    def unlock_scales_mazzer(self):
        """
        Unlock the mazzer tool.
        """
        self.move_to_joint_position_verbose(APPROACH_POINT_UNLOCK_SCALES)
        self.linear_move_verbose(MAZZER_SWITCH_SCALE_SAFE_START)
        self.linear_move_verbose(MAZZER_SWITCH_SCALE_ON_RIGHT_SIDE)
        self.linear_move_verbose(MOVE_UNLOCK_POINT_SCALES)
        self.linear_move_verbose(PRESS_DOWN_MAZZER_SCALE)        
        self.linear_move_verbose(MOVE_UNLOCK_POINT_SCALES)
        self.move_to_joint_position_verbose(APPROACH_POINT_UNLOCK_SCALES)

    def lock_scales_mazzer(self):
        """
        Lock the mazzer scales
        """
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_LOCK_SCALES_SECOND)
        self.linear_move_safe_verbose(LOCK_SCALE_MAZZER_START)
        self.linear_move_safe_verbose(MOVE_UNLOCK_POINT_SCALES)
        self.linear_move_safe_verbose(LOCK_SCALE_MAZZER)
        self.linear_move_safe_verbose(PRESS_DOWN_MAZZER_SCALE_LOCK)   
        self.linear_move_safe_verbose(LOCK_SCALE_MAZZER)
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_LOCK_SCALES_SECOND)
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_LOCK_SCALES_THIRD)

    def turn_mazzer_on(self):
        """
        Turn the mazzer on.
        """

        self.move_to_joint_position_verbose(APPROACH_POINT_MAZZER_TURN_ON)
        self.linear_move_verbose(APPROACH_POINT_MAZZER_TURN_ON_STANDOFF)
        self.linear_move_verbose(TURN_ON_MAZZER)
        self.linear_move_verbose(APPROACH_POINT_MAZZER_TURN_ON_STANDOFF)

    def turn_mazzer_off(self):
        """
        Turn the mazzer off.
        """
        self.linear_move_verbose(TURN_OFF_MAZZER)
        self.linear_move_verbose(APPROACH_POINT_MAZZER_TURN_ON_STANDOFF)
        self.move_to_joint_position_verbose(APPROACH_POINT_MAZZER_TURN_ON)

    def run_turn_on_mazzer_task(self):
        """
        Run the task to turn on the mazzer.
        """
        self.turn_mazzer_on()
        time.sleep(15)  # Wait for the mazzer to turn on
        self.turn_mazzer_off()
    
    def dispense_cup(self):
        """
        Dispense cup
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_CUP_TASKS)
        self.move_to_joint_position_verbose(APPROACH_POINT_CUP_DISPENSE)
        self.linear_move_safe_verbose(SHUT_POSITION_CUP_DISPENSER)
        self.linear_move_safe_verbose(OPEN_POSITION_CUP_DISPENSER)
        self.linear_move_safe_verbose(SHUT_POSITION_CUP_DISPENSER)
        self.linear_move_safe_verbose(APPROACH_POINT_DISPENSE_CUP)  
        self.move_to_joint_position_verbose(TRANSITION_POINT_POINT_DISPENSE_CUP)  

    def collect_cup(self):
        """
        Collect the cup
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_CUP_TASKS)
        self.tools.cup_tool_open_ur5()
        time.sleep(1)
        self.linear_move_safe_verbose(APPRAOCH_POINT_PICK_UP_CUP)
        self.linear_move_safe_verbose(COLLECT_CUP)
        self.tools.cup_tool_shut_ur5()
        time.sleep(1)
        self.linear_move_safe_verbose(REMOVE_CUP)
        self.linear_move_safe_verbose(APPRAOCH_POINT_REMOVE_CUP)

    def place_cup(self):
        """
        Assumes collect cup is ran beforehand
        """
        #### FOR TESTING
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_CUP_TASKS)

        self.move_to_joint_position_verbose(APPROACH_POINT_PLACE_CUP_AT_MACHINE)

        self.linear_move_verbose(PLACE_CUP_AT_MACHINE)

        self.tools.cup_tool_open_ur5()

        self.linear_move_verbose(FINAL_POINT_PLACE_CUP_AT_MACHINE)
        self.tools.cup_tool_shut_ur5()
        self.move_to_joint_position_verbose(RETURN_CUP_TOOL) # Needs fixing

    def unlock_scales_rancilio(self):
        """
        Unlock the scales on the coffee machine.
        """

        # self.linear_move_verbose(FINAL_POINT_PLACE_CUP_AT_MACHINE) #Starting point after finishing placing the cup
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_COFFEE_MACHINE)
        self.linear_move_verbose(APPROACH_POINT_UNLOCK_RANCILIO_SCALES)
        self.linear_move_verbose(RANCILIO_SWITCH_SCALE_SAFE_START)
        self.linear_move_verbose(RANCILIO_SWITCH_SCALE_ON_LEFT_SIDE)
        self.linear_move_verbose(MOVE_UNLOCK_POINT_RANCILIO_SCALES)
        self.linear_move_verbose(PRESS_DOWN_RANCILIO_SCALE)
        # self.linear_move_verbose(MOVE_UNLOCK_POINT_RANCILIO_SCALES)
        self.linear_move_verbose(APPROACH_POINT_UNLOCK_RANCILIO_SCALES)


    def lock_scales_rancilio(self):
        """
        Lock the scales on the coffee machine.
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_COFFEE_MACHINE)
        self.linear_move_verbose(APPROACH_POINT_UNLOCK_RANCILIO_SCALES)
        self.linear_move_verbose(MOVE_UNLOCK_POINT_RANCILIO_SCALES)
        self.linear_move_verbose(LOCK_SCALE_RANCILIO)
        self.linear_move_verbose(PRESS_DOWN_RANCILIO_SCALE_LOCK)
        self.linear_move_verbose(LOCK_SCALE_RANCILIO)
        self.linear_move_verbose(APPROACH_POINT_UNLOCK_RANCILIO_SCALES)
        self.move_to_joint_position_verbose(RETURN_POINT_MAZZER_FROM_COFFEE_MACHINE)

    def place_rancilio_in_WDT(self):

        ############# got to the endpoint of the rancilio t
        # self.move_to_joint_position_verbose(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES)
        self.move_to_joint_position_verbose(APPROACH_POINT_WDT)
        self.tools.wdt_open()
        self.linear_move_verbose(PLACE_BASKET_ON_WDT_APPROACH)
        self.linear_move_verbose(PLACE_BASKET_ON_WDT)
        self.tools.student_tool_detach()
        self.linear_move_verbose(PLACE_BASKET_ON_WDT_DETACH)
        self.tools.wdt_shut()
        self.move_to_joint_position_verbose(APPROACH_POINT_WDT)
        
    def spin_WDT(self):
        self.tools.wdt_shut()
        self.move_to_joint_position_verbose(APPROACH_WDT_SPIN)
        self.linear_move_verbose(WDT_SPIN_SAFE_POS)
        self.linear_move_verbose(WDT_SPIN)
        
        for i in range(5):
            self.circular_move_verbose(target_name_1=WDT_SPIN_LEFT, target_name_2=WDT_END)
            self.circular_move_verbose(target_name_1=WDT_SPIN_RIGHT, target_name_2=WDT_SPIN)
        
        self.linear_move_verbose(WDT_SPIN_SAFE_POS)
        self.move_to_joint_position_verbose(APPROACH_WDT_SPIN)

    def reattach_rancilio_tool_WDT(self):
        self.move_to_joint_position_verbose(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES)
        self.move_to_joint_position_verbose(APPROACH_POINT_WDT)
        self.linear_move_verbose(PLACE_BASKET_ON_WDT_DETACH)
        self.linear_move_verbose(PLACE_BASKET_ON_WDT)
        self.tools.student_tool_attach()
        self.tools.wdt_open()
        self.linear_move_verbose(PLACE_BASKET_ON_WDT_APPROACH)
        self.move_to_joint_position_verbose(APPROACH_POINT_WDT)
        self.tools.wdt_shut()
        
    def run_rancilio(self):
        self.collect_basket_from_scales()
        self.place_rancilio_in_WDT()
        self.tools.mazzer_tool_attach_r_ati()
        self.spin_WDT()
        self.tools.mazzer_tool_detach_r_ati()
        self.reattach_rancilio_tool_WDT()
        self.tamping_coffee_puck()
        self.place_rancilio_in_coffee_machine()  #this function drops the rancilio

    def run_start_squence(self):
        self.tools.rancilio_tool_attach_r_ati()
        self.place_basket_on_scales()
        self.tools.mazzer_tool_attach_r_ati()
        self.unlock_scales_mazzer()
        self.move_home_right()
        self.move_home_left()
        self.dispense_cup()
        self.turn_mazzer_on()
        time.sleep(14)
        self.turn_mazzer_off()
        self.dispense_coffee_from_mazzer()
        self.lock_scales_mazzer()
        self.tools.mazzer_tool_detach_l_ati()    
        self.tools.cup_tool_attach_l_ati()
        self.collect_cup()
        self.place_cup()
        self.tools.cup_tool_detach_l_ati()
        self.move_home_right()
    
    def run_coffee_making_and_delivery(self):
        self.tools.mazzer_tool_attach_r_ati()
        self.unlock_scales_rancilio()
        self.despense_water_coffee_machine()
        self.lock_scales_rancilio()
        self.tools.mazzer_tool_detach_r_ati()    
        self.remove_rancilio_from_coffee_machine()
        self.clean_rancilio_tool()
        self.tools.rancilio_tool_detach_r_ati()
        self.tools.cup_tool_attach_l_ati()
        self.pickup_finished_coffee()
        self.tools.cup_tool_detach_l_ati()
        self.move_home_right()
           
    def tamping_coffee_puck(self):
        self.move_to_joint_position_verbose(APPROACH_POINT_WDT)
        self.move_to_joint_position_verbose(POINT_PUQ_APPROACH_INTERMEDIATE)
        self.move_to_joint_position_verbose(POINT_PUQ_RETREAT)
        self.robot.MoveL(POINT_PUQ.pose.mat, blocking=True)
        time.sleep(2)
        self.move_to_joint_position_verbose(POINT_PUQ_RETREAT)
        self.move_to_joint_position_verbose(POINT_PUQ_FINAL_POS)

    def place_rancilio_in_coffee_machine(self):
        # # self.move_to_joint_position_verbose(POINT_PUQ_FINAL_POS) #REMOVE
        self.move_to_joint_position_verbose(INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO)
        self.linear_move_safe_verbose(INSERT_POINT_COFFEE_MACHINE_RANCILIO)   
        self.linear_move_safe_verbose(APPROACH_POINT_COFFEE_MACHINE_RANCILIO)

        self.linear_move_safe_verbose(POINT_COFFEE_MACHINE_RANCILIO)
        self.twist_lock_rancilio_into_coffee_machine()
        self.tools.student_tool_detach()
        print("Successfully detached rancillio tool from machine")
        self.linear_move_safe_verbose(POINT_COFFEE_MACHINE_RANCILIO_DETACH)
        self.move_to_joint_position_verbose(RETURN_POINT_COFFEE_MACHINE)
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_COFFEE_MACHINE)

    def twist_lock_rancilio_into_coffee_machine(self, steps=10):
        print("Moving to: Coffee machine rancilio locked")
        for step in range(1, steps + 1):
            twist_deg = RANCILIO_LOCK_TWIST_DEG * step / steps
            pose = convert_coffee_machine_frame_using_rancilio(
                COFFEE_MACHINE_RANCILIO_LOCATION,
                offset=COFFEE_MACHINE_RANCILIO_OFFSET,
                twist_deg=twist_deg,            )
            safe_pose = UR_2_Pose(Pose_2_UR(pose.mat))
            self.robot.MoveL(safe_pose, blocking=True)
            
    def twist_unlock_rancilio_from_coffee_machine(self, steps=10):
        print("Moving to: Coffee machine rancilio unlocked")
        for step in range(1, steps + 1):
            # start from the locked pose (+LOCK_TWIST) and unwind back to 0
            twist_deg = RANCILIO_LOCK_TWIST_DEG * (1 - step / steps)
            pose = convert_coffee_machine_frame_using_rancilio(
                COFFEE_MACHINE_RANCILIO_LOCATION,
                offset=COFFEE_MACHINE_RANCILIO_OFFSET,
                twist_deg=twist_deg,            )
            safe_pose = UR_2_Pose(Pose_2_UR(pose.mat))
            self.robot.MoveL(safe_pose, blocking=True)
        time.sleep(1)
        
    def remove_rancilio_from_coffee_machine(self):
        self.move_to_joint_position_verbose(RETURN_POINT_COFFEE_MACHINE)
        self.linear_move_safe_verbose(POINT_COFFEE_MACHINE_RANCILIO_DETACH)
        self.linear_move_safe_verbose(POINT_COFFEE_MACHINE_RANCILIO_LOCKED_REMOVE)
        self.tools.student_tool_attach()
        self.twist_unlock_rancilio_from_coffee_machine()
        self.linear_move_verbose(APPROACH_POINT_COFFEE_MACHINE_RANCILIO)
        self.linear_move_safe_verbose(INSERT_POINT_COFFEE_MACHINE_RANCILIO)   
        self.move_to_joint_position_verbose(INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO)

    def despense_water_coffee_machine(self):
        self.move_to_joint_position_verbose(APPROACH_POINT_COFFEE_MACHINE)
        self.linear_move_verbose(POINT_COFFEE_MACHINE_BUTTON)
        self.linear_move_verbose(POINT_COFFEE_MACHINE_BUTTON_ON)
        self.linear_move_verbose(POINT_COFFEE_MACHINE_BUTTON)

        #idk about this bit tbh but she'll be right - talk to rodney/TA about how we are actually meant to set this up
        self.rancilio_scale.tare()
        value =0
        while value <30:
            value = self.rancilio_scale.read()
            print(value)
            # value +=1


        self.linear_move_verbose(POINT_COFFEE_MACHINE_BUTTON_OFF)
        self.linear_move_verbose(POINT_COFFEE_MACHINE_BUTTON)
        self.move_to_joint_position_verbose(APPROACH_POINT_COFFEE_MACHINE)

        # self.move_to_joint_position(INTERMEDIATE_WAYPOINT_RETURN_FROM_COFFEE_MACHINE)


    def pickup_finished_coffee(self):
        #######shuft to RH mode
        self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_CUP_TASKS)
        self.move_to_joint_position_verbose(APPROACH_PONT_COFFEE_PICKUP_2)

        self.tools.cup_tool_open_ur5()
        self.linear_move_verbose(FINAL_POINT_PLACE_CUP_AT_MACHINE)
        self.linear_move_verbose(PLACE_CUP_AT_MACHINE)
        self.tools.cup_tool_shut_ur5()
        self.linear_move_verbose(FINAL_POINT_PLACE_CUP_AT_MACHINE)


        # ### deliver stuff
        self.move_to_joint_position_verbose(APPROACH_POINT_COFFEE_DELIVERY2)
        self.move_to_joint_position_verbose(APPROACH_POINT_COFFEE_DELIVERY)
        self.linear_move_verbose(POINT_COFFEE_DELIVERY)


        self.tools.cup_tool_open_ur5()
        self.linear_move_verbose(POINT_COFFEE_DELIVERY_BACKOFF)
        self.tools.cup_tool_shut_ur5()


    def place_basket_on_scales(self):
        """
        Drop the coffee gorunds cup thing on the scales
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES)
        self.linear_move_safe_verbose(APPROACH_POINT_PLACE_BASKET_ON_SCALES)
        self.linear_move_safe_verbose(PLACE_BASKET_ON_SCALES)
        self.tools.student_tool_detach()
        self.linear_move_safe_verbose(MOVE_TCP_FROM_BASKET_ON_SCALES)
        self.move_to_joint_position_verbose(INTERMEDIATE_BACKUP_POINT_PLACE_BASKET_ON_SCALES)
        self.move_to_joint_position_verbose(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES)

    def collect_basket_from_scales(self):
        """
        Pick up the coffee gorunds cup thing from the scales
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_APPROACH_POINT_PLACE_BASKET_ON_SCALES)
        self.robot.MoveJ(MOVE_TCP_FROM_BASKET_ON_SCALES.pose.mat, blocking=True)
        self.linear_move_safe_verbose(PLACE_BASKET_ON_SCALES)
        self.tools.student_tool_attach()
        self.move_to_joint_position_verbose(COLLECT_BASKET_FIRST_MOVE)
        self.move_to_joint_position_verbose(COLLECT_BASKET_SPIN_5TH_AXIS)
        self.move_to_joint_position_verbose(COLLECT_BASKET_APPROACH_WDT)
        
    def clean_rancilio_tool(self):
        """
        Assumes remove_rancilio_from_coffee_machine has been run (tool still attached).
        """
        self.move_to_joint_position_verbose(INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO2)
        self.move_to_joint_position_verbose(INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO3)
        self.move_to_joint_position_verbose(INTERMEDIATE_POINT_COFFEE_MACHINE_RANCILIO4)
        # self.move_to_joint_position_verbose(INTERMEDIATE_WAYPOINT_RANCILIO_CLEAN)
        self.linear_move_verbose(APPROACH_POINT_SILICON_BRUSH_CLEAN)
        self.linear_move_verbose(POINT_SILICON_BRUSH_CLEAN)
        time.sleep(5)
        self.linear_move_verbose(APPROACH_POINT_SILICON_BRUSH_CLEAN)
        self.linear_move_verbose(APPROACH_POINT_BRISTLE_BRUSH_CLEAN)
        self.linear_move_verbose(POINT_BRISTLE_BRUSH_CLEAN)
        time.sleep(5)
        self.linear_move_verbose(APPROACH_POINT_BRISTLE_BRUSH_CLEAN)
        self.move_to_joint_position_verbose(RETURN_POINT_RANCILIO_CLEAN)


    def pull_mazzer_lever(self, start_deg=0, end_deg=MAZZER_LEVER_PULL_DEG, steps=10):
        """Swing the mazzer dose bar about the lever pivot in small linear steps (same pattern as the rancilio twist)."""
        print(f"Moving to: Mazzer dose lever {end_deg} deg")
        for step in range(1, steps + 1):
            pull_deg = start_deg + (end_deg - start_deg) * step / steps
            self.current_angle_for_mazzer_dose = pull_deg
            pose = rotate_about_mazzer_doser(MAZZER_PULL_LEAVER.pose, pull_deg)
            safe_pose = UR_2_Pose(Pose_2_UR(pose.mat))
            self.robot.MoveL(safe_pose, blocking=True)
        
    def dispense_coffee_from_mazzer(self):
        """
        Dispense coffee from Mazzer.

        - Pull normally while below 14 g.
        - Once the dose reaches 14 g, slow the lever movement down.
        - Stop when the dose reaches 20 g.
        - Return the lever to the starting position.
        """

        TARGET_G = 20.0
        SLOWDOWN_G = 14.0

        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_DISPENSE_COFFEE)
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_DISPENSE_COFFEE_SECOND)
        self.linear_move_safe_verbose(MAZZER_PULL_LEAVER_APPROACH)
        self.linear_move_safe_verbose(MAZZER_PULL_LEAVER)

        # ---------------------------------------------------------
        # First two pulls
        # ---------------------------------------------------------
        self.mazzer_scale.tare()  # Tare the scale before starting the pulls
        for pull_number in range(5):
            coffee_g = self.mazzer_scale.read()
            print(f"Mazzer scale before pull {pull_number + 1}: {coffee_g:.1f} g")

            # If we are already close to target, don't do another full pull
            if coffee_g >= SLOWDOWN_G:
                break

            print(f"Mazzer full pull {pull_number + 1}/2")

            self.pull_mazzer_lever(start_deg=0,end_deg=MAZZER_LEVER_PULL_DEG,steps=10)

            coffee_g = self.mazzer_scale.read()
            print(f"Mazzer scale after pull {pull_number + 1}: {coffee_g:.1f} g")

            # Return lever to starting position
            if coffee_g < TARGET_G:
                self.pull_mazzer_lever(start_deg=self.current_angle_for_mazzer_dose,end_deg=-5,steps=10)
        coffee_g = self.mazzer_scale.read()
        print(f"Mazzer scale before slow mode: {coffee_g:.1f} g")

        while coffee_g < TARGET_G:

            coffee_g = self.mazzer_scale.read()
            print(f"Mazzer scale: {coffee_g:.1f} g")

            if coffee_g >= TARGET_G:
                break
            # Small lever movement in slow mode
            next_angle = min(self.current_angle_for_mazzer_dose + 5.0,MAZZER_LEVER_PULL_DEG)
            self.pull_mazzer_lever(start_deg=self.current_angle_for_mazzer_dose,end_deg=next_angle,steps=1)
            
            time.sleep(0.25)
            
        print(f"Target reached: {coffee_g:.1f} g")
        self.pull_mazzer_lever(start_deg=self.current_angle_for_mazzer_dose,end_deg=-5,steps=10)
        self.linear_move_safe_verbose(MAZZER_PULL_LEAVER_APPROACH)
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_DISPENSE_COFFEE_SECOND)
        # self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_LOCK_SCALES)
        self.move_to_joint_position_verbose(ORITENTATE_JOINTS_FOR_LOCK_SCALES)

        
