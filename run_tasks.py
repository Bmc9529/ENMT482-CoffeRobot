from robodk.robolink import RUNMODE_SIMULATE
from coffee_robot import CoffeeRobot


robot = CoffeeRobot(run_mode=RUNMODE_SIMULATE)

robot.reset()
robot.unlock_mazzer_tool()

# Use this to run multiple tasks
# tasks = {
#     "cup": robot.run_cup_task,
#     "reset": robot.reset,
#     "home": robot.move_home,
#     "collect": robot.collect_cup,
#     "dispense": robot.dispense_coffee,
# }

# tasks["collect"]()