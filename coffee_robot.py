from robodk.robolink import (
    ITEM_TYPE_PROGRAM,
    ITEM_TYPE_ROBOT,
    ITEM_TYPE_TARGET,
    ITEM_TYPE_TOOL,
    Robolink,
    RUNMODE_SIMULATE,
)

from points import (
    INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK,
    HOME
)
import tools


class CoffeeRobot:
    def __init__(self, run_mode=RUNMODE_SIMULATE):
        self.rdk = Robolink()
        
        self.rdk.setRunMode(run_mode)

        self.robot = self.rdk.Item("UR5", ITEM_TYPE_ROBOT)
        self.tools = tools.Tools(self.rdk)
    def reset(self):
        program = self.rdk.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
        program.RunCode()
        program.WaitFinished()

    def move_home(self):
        home = self.rdk.Item("Home_R", ITEM_TYPE_TARGET)
        self.robot.MoveJ(home, blocking=True)

    def move_to(self, target_name):
        target = self.rdk.Item(target_name, ITEM_TYPE_TARGET)
        self.robot.MoveJ(target, blocking=True)
    
    def unlock_mazzer_tool(self):
        """
        Unlock the mazzer tool.
        """

        self.tools.mazzer_tool_attach_r_ati()
        #self.robot.MoveJ(INTERMEDIATE_WAYPOINT_HOME_TASKS_PREP_PUCK.joints_deg, blocking=True)
        