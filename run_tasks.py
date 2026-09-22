from coffee_robot import CoffeeRobot

import numpy as np
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm


############# 
#RUNMODE_SIMULATE
#RUNMODE_RUN_ROBOT
robot = CoffeeRobot(run_mode=RUNMODE_SIMULATE)


if __name__ == "__main__":
    #remove tool and reset the postion of the robot
    print("starting tasks...")
    robot.reset()
    # robot.tools.cup_tool_attach_l_ati()

    # robot.tools.mazzer_tool_attach_r_ati()

    ######################## Different robot commands ############################
    # robot.tools.cup_tool_attach_l_ati()
    # robot.tools.mazzer_tool_attach_r_ati()
    # robot.lock_scales_mazzer()
    # robot.turn_mazzer_on()
    # robot.turn_mazzer_off()

    # robot.unlock_scales_mazzer()
    


    ##################################### 2 girls one Cup stuff #####################################
    robot.tools.mazzer_tool_attach_l_ati()
    robot.dispense_cup()


    # robot.tools.cup_tool_attach_l_ati()
    # robot.collect_cup()
    # robot.place_cup()

    # robot.tools.mazzer_tool_attach_r_ati()
    # robot.unlock_scales_rancilio()

    ################################# Other Stuff ######################################
    # robot.place_basket_on_scales()
    #robot.turn_mazzer_off()
    # robot.lock_scales_mazzer()
    # robot.dispense_cup()
# 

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
