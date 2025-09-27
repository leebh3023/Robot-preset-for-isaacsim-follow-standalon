from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from isaacsim.core.api import World
from tasks.follow_target import FollowTarget
import numpy as np
from ik_solver import KinematicsSolver
from robots_preset import ROBOT_PRESETS
import carb

#-- 여기에서 로봇을 선택하세요 --
# 사용 가능한 프리셋: "franka", "ur10_2f85", "denso_rg6" (robots_preset.py 참고)
CHOSEN_ROBOT = "denso_rg6"
#-------------------------

my_world = World(stage_units_in_meters=1.0)



task_name = f"{CHOSEN_ROBOT}_follow_target"
robot_prim_path = f"/World/{CHOSEN_ROBOT}"

my_task = FollowTarget(
    name=task_name,
    robot_preset_key=CHOSEN_ROBOT,
    robot_name=CHOSEN_ROBOT,
    robot_prim_path=robot_prim_path,
    target_position=np.array([0.5, 0, 0.5])
)
my_world.add_task(my_task)
my_world.reset()


task_params = my_world.get_task(task_name).get_params()
target_name = task_params["target_name"]["value"]
robot_name = task_params["robot_name"]["value"] 
my_robot = my_world.scene.get_object(robot_name)

# Get the preset for the chosen robot
robot_preset = ROBOT_PRESETS[CHOSEN_ROBOT]

#initialize the controller
my_controller = KinematicsSolver(
    robot_articulation=my_robot,
    urdf_path=robot_preset["urdf_path"],
    robot_description_path=robot_preset["robot_description_path"],
    end_effector_frame_name=robot_preset["ik_end_effector_frame_name"]
)
articulation_controller = my_robot.get_articulation_controller()

while simulation_app.is_running():
    my_world.step(render=True)
    if my_world.is_playing():
        if my_world.current_time_step_index == 0:
            my_world.reset()
        observations = my_world.get_observations()
        actions, succ = my_controller.compute_inverse_kinematics(
            target_position=observations[target_name]["position"],
            target_orientation=observations[target_name]["orientation"],
        )
        if succ:
            articulation_controller.apply_action(actions)
        else:
            carb.log_warn("IK did not converge to a solution.  No action is being taken.")
simulation_app.close()
