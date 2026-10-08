from coffee_robot import CoffeeRobot

import numpy as np
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm


############# 
#RUNMODE_SIMULATE
#RUNMODE_RUN_ROBOT
robot = CoffeeRobot(run_mode=RUNMODE_RUN_ROBOT)

debug = False
demoing = True


if __name__ == "__main__":
    #remove tool and reset the postion of the robot
    print("starting tasks...")
    robot.reset()

    #CAREFUL WITH SHOW FRAMES, ADD SLEEP, NEVER SAVE THE RDK FILE UNLESS DELETE FRAMES HAS BEEN CALLED
    #MAKE SURE TO ONLY RUN ONE AFTER THE OTHER WITH A SLEEP, DONT FORCE QUIT PYTHON
    if debug:
        robot.show_frames()
        time.sleep(10)
        # DO NOT DELETE THIS OR COMMENT IT OUT, ADD SLEEP TO SHOWFRAMES IF NEEDED BUT NEVER REMOVE THIS GARBGE COLLECTION
        robot.delete_frames() 
        pass

    # RUN THESE FOR DEMO
    if demoing:
        robot.run_start_squence()
        robot.run_rancilio()
        robot.run_coffee_making_and_delivery()
    else:

        ###################### Mazzer Scales #####################################
        # robot.tools.rancilio_tool_attach_r_ati()
        # robot.place_basket_on_scales()
        
        # robot.tools.mazzer_tool_attach_r_ati()

        # robot.unlock_scales_mazzer()

        # robot.move_home_right()
        # robot.move_home_left()
        # robot.dispense_cup()
        
        

        # robot.turn_mazzer_on()
        # # time.sleep(14)
        # robot.turn_mazzer_off()


        ####################
        ####### TEST #######
        ####################
        
        # robot.tools.mazzer_tool_attach_l_ati()
        # robot.dispense_coffee_from_mazzer()
        # robot.lock_scales_mazzer()
        # robot.tools.mazzer_tool_detach_r_ati()
        
        
        # robot.tools.rancilio_tool_attach_r_ati()
        # robot.tamping_coffee_puck()
        # robot.place_rancilio_in_coffee_machine()  #this function drops the rancilio
        # robot.remove_rancilio_from_coffee_machine()
        # robot.clean_rancilio_tool()

        # robot.tools.rancilio_tool_attach_r_ati()

        # robot.place_rancilio_in_coffee_machine()

        ####################### USE THIS TO RUN START SEQUNCE #############
        

    
        ####### USE this to run rancilio task does all WDT PUQ AND PLACE RANCILIO IN GROUP HEAD 
        robot.place_rancilio_in_coffee_machine()  #this function drops the rancilio
        robot.remove_rancilio_from_coffee_machine()

        
        
        

        ######################## Cup things ############################
        # robot.tools.mazzer_tool_attach_l_ati()
        
        # robot.tools.mazzer_tool_detach_l_ati()


        
        ##################### WDT TOOL #####################
        # robot.tools.rancilio_tool_attach_r_ati()
        # robot.collect_basket_from_scales()
        # robot.place_rancilio_in_WDT()
        # robot.tools.mazzer_tool_attach_r_ati()
        # robot.spin_WDT()
        # robot.tools.mazzer_tool_detach_r_ati()
        # robot.reattach_rancilio_tool_WDT()
        
        
        # ##################### PUQ #####################
        # robot.tools.rancilio_tool_attach_r_ati()
        # robot.tamping_coffee_puck()

    



        ######################### Coffee Machine Place Cup #######################

        
    ####################### Coffee Machine Rancilio ###################### 
        ### I THINK WE RUN PLACE RANCILIO, GET CUP, UNLOCK SCALES, HOT WATER
        # robot.tools.rancilio_tool_attach_r_ati()
        # robot.place_rancilio_in_coffee_machine()  #this function drops the rancilio
        

        ##################### Coffee Machine scales ########################
        # robot.tools.mazzer_tool_attach_r_ati()
        # robot.unlock_scales_rancilio()

        # # ####################### Coffee Machine Buttons ######################
        # robot.tools.mazzer_tool_attach_r_ati()
        # robot.despense_water_coffee_machine()

        # robot.lock_scales_rancilio()


        # robot.tools.mazzer_tool_detach_r_ati()
        
        # ######################## remove rancilo and clean it #######################
        # robot.remove_rancilio_from_coffee_machine()
        # robot.clean_rancilio_tool()
        # robot.tools.rancilio_tool_detach_r_ati()
        # ######################## Pickup finished coffee and place in done zone #######################
        # robot.tools.cup_tool_attach_l_ati()
        # robot.pickup_finished_coffee()
        # robot.tools.cup_tool_detach_l_ati()

"""
use this 
>>> cd "apps\RoboDK\Python-Embedded"

then
>>> python {filepath}

Use this to run multiple tasks
>>> tasks = {
    "cup": robot.run_cup_task,
    "reset": robot.reset,
    "home": robot.move_home,
    "collect": robot.collect_cup,
    "dispense": robot.dispense_coffee,
}
>>> tasks["collect"]()


"""
