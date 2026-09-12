from coffee_robot import CoffeeRobot

import numpy as np
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm



robot = CoffeeRobot(run_mode=RUNMODE_SIMULATE)

robot.reset()
robot.unlock_mazzer_tool()

# use this 
# cd "apps\RoboDK\Python-Embedded"

# Use this to run multiple tasks
# tasks = {
#     "cup": robot.run_cup_task,
#     "reset": robot.reset,
#     "home": robot.move_home,
#     "collect": robot.collect_cup,
#     "dispense": robot.dispense_coffee,
# }

# tasks["collect"]()