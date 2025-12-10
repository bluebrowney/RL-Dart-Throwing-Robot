# System Imports
import time
import math

# PyBullet Imports
import pybullet as p
import pybullet_data as p_data

# Custom Imports
from simulation.Robot import RobotAgent
from simulation import asset_path
from lerobot.robots.so101_follower import SO101FollowerConfig
from robot_control import SO101FollowerII

config = SO101FollowerConfig(id="zbot", port="/dev/ttyACM0")
robot = SO101FollowerII(config)

use_real_robot = True if input("Connect to real robot?[y/n]: ") == "y" else False


if use_real_robot:
    robot.connect()
    robot.reset()


# Create the physics client
cid = p.connect(p.GUI)

p.setAdditionalSearchPath(asset_path, cid)
print(p_data.getDataPath())

# Load SO101-Arm (Fix Base Frame)
board_id = p.loadURDF("./env_objects/board.urdf", basePosition=[1, 0, 1], useFixedBase=1)
dart_id = p.loadURDF("./env_objects/dart.urdf", [1, 0, 3])
ground_id = p.loadSDF(p_data.getDataPath() + "/stadium.sdf")
print(p_data.getDataPath())

# Setup Simulation Environment
p.setGravity(0, 0, -9.81, cid)

num_steps = -1 
frames = 0

robot_agent = RobotAgent(dart_id, base_orientation=[0, 0, math.pi])

robot_agent.print_info()
robot_agent.reset()
obs = robot_agent.get_observation()
# print(obs)

shoulder_pan = p.addUserDebugParameter(
    "shoulder_pan",
    -110,
    110,
    math.degrees(robot_agent.init_pos[0])
)
shoulder_lift = p.addUserDebugParameter(
    "shoulder_lift",
    -100,
    100,
    math.degrees(robot_agent.init_pos[1])
)
elbow_flex = p.addUserDebugParameter(
    "elbow_flex",
    -96.83,
    96.83,
    math.degrees(robot_agent.init_pos[2])
)
wrist_flex = p.addUserDebugParameter(
    "wrist_flex",
    -95,
    95,
    math.degrees(robot_agent.init_pos[3])
)
wrist_roll = p.addUserDebugParameter(
    "wrist_roll",
    -180,
    180,
    math.degrees(robot_agent.init_pos[4])
)


dart_roll = p.addUserDebugParameter(
    "dart_roll",
    -math.pi,
    math.pi,
    math.degrees(robot_agent.init_pos[2])
)
dart_pitch = p.addUserDebugParameter(
    "dart_pitch",
    -math.pi,
    math.pi,
    math.degrees(robot_agent.init_pos[3])
)
dart_yaw = p.addUserDebugParameter(
    "dart_yaw",
    -math.pi,
    math.pi,
    math.degrees(robot_agent.init_pos[4])
)


release = p.addUserDebugParameter("release", 1., -1., 0.)
quit_program = p.addUserDebugParameter("quit", 1., -1., 0.)

qp = p.readUserDebugParameter(quit_program)

max_velocity = math.sqrt(sum([vel ** 2 for vel in p.getBaseVelocity(dart_id)[0]]))


def print_dart_stats(max_velocity):
    print("\033[2K", end="", flush=True)
    print("\033[0E", end="", flush=True)
    angles = p.getEulerFromQuaternion(p.getBasePositionAndOrientation(dart_id)[1])
    angular_vels = p.getBaseVelocity(dart_id)[1]

    print(f"""{math.degrees(angles[0]):.2f}, {math.degrees(angles[1]):.2f}, {math.degrees(angles[2]):.2f}""", end="", flush=True)

    print(" | ", end="")
    
    
    print(f"""{math.degrees(angular_vels[0]):.2f}, {math.degrees(angular_vels[1]):.2f}, {math.degrees(angular_vels[2]):.2f}""", end="", flush=True)

    print(" | ", end="")

    velocity = math.sqrt(sum([vel ** 2 for vel in p.getBaseVelocity(dart_id)[0]]))

    if max_velocity < velocity:
        max_velocity = velocity

    print(f"""{max_velocity:.2f}""", end="", flush=True)


def print_rb_contacts():
    print("\033[2K", end="")
    print("\033[0E", end="")

    rb_contact1 = p.getContactPoints(
        robot_agent.robot_id,
        ground_id[0]
    )
    rb_contact2 = p.getContactPoints(
        robot_agent.robot_id,
        ground_id[1]
    )
    rb_contact3 = p.getContactPoints(
        robot_agent.robot_id,
        ground_id[2]
    )

    rb_contact_points = rb_contact1 + rb_contact2 + rb_contact3

    print(len(rb_contact_points), end="", flush=True)





# Run Simulation
while qp < 0.5:
    p.stepSimulation()
    time.sleep(1./240.)

    sp = p.readUserDebugParameter(shoulder_pan)
    sl = p.readUserDebugParameter(shoulder_lift)
    ef = p.readUserDebugParameter(elbow_flex)

    wf = p.readUserDebugParameter(wrist_flex)
    wr = p.readUserDebugParameter(wrist_roll)
    r = (p.readUserDebugParameter(release) % 2)
    qp = p.readUserDebugParameter(quit_program)

    dr = p.readUserDebugParameter(dart_roll)
    dp = p.readUserDebugParameter(dart_pitch)
    dy = p.readUserDebugParameter(dart_yaw)



    pos = {
            'shoulder_pan.pos': sp,
            'shoulder_lift.pos': sl,
            'elbow_flex.pos': ef,
            'wrist_flex.pos': wf,
            'wrist_roll.pos': wr,
         }

    robot_agent.send_action(pos, r > 0.5, reHold=True, inDegrees=True)

    print_rb_contacts() 

    if use_real_robot:

        open_deg = math.degrees(robot_agent.grip_open_deg)
        closed_deg = math.degrees(robot_agent.grip_closed_deg)

        pos = {
                'shoulder_pan.pos': sp,
                'shoulder_lift.pos': sl,
                'elbow_flex.pos': ef,
                'wrist_flex.pos': wf,
                'wrist_roll.pos': wr,
                'gripper.pos': closed_deg if r < 0.5 else open_deg
             }

        robot.send_action(pos)

        # Num Steps Setting
    if num_steps >= 0:
        num_steps -= 1
        if num_steps < 0:
            break
    

    frames += 1

    # p.resetBasePositionAndOrientation(
    #         dart_id, 
    #         [0, 0, 1],
    #         p.getQuaternionFromEuler([dr, dp, dy])
    # )

    
if use_real_robot:
    robot.disconnect()
p.disconnect(cid)

