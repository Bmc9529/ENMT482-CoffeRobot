from robodk.robolink import RUNMODE_SIMULATE
from coffee_robot import CoffeeRobot


robot = CoffeeRobot(run_mode=RUNMODE_SIMULATE)

robot.reset()