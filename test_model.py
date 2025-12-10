import sys
import os
import math
import time

import gymnasium as gym 
from stable_baselines3 import PPO
from simulation import asset_path

from simulation.Robot import RobotAgent
import pybullet as p
import pybullet_data as p_data

from lerobot.robots.so101_follower import SO101FollowerConfig
from robot_control import SO101FollowerII

# create new package called robot_control
# - monkey taping the lerobot get_observation function


# Load the model from local ./model directory
if len(sys.argv) >= 2:
    MODEL_NAME = sys.argv[1]
else:
    MODEL_NAME = "sf_"

model = PPO.load(f"./models/{MODEL_NAME}.zip")


elbow_bump = 0

# Determine Simulation or Real and Initialize
is_sim = True if input("Use real robot? [y/n] ") == "n" else False
is_reversed = True if input("Reverse robot? [y/n] ") == "y" else False


if is_reversed:
    init_pos = {
        'shoulder_pan.pos': 0.0,
        'shoulder_lift.pos': 65,
        'elbow_flex.pos': -75,
        'wrist_flex.pos': 25,
        'wrist_roll.pos': 90,
    }
else:
    init_pos = {
        'shoulder_pan.pos': 0.0,
        'shoulder_lift.pos': -70,
        'elbow_flex.pos': -95,
        'wrist_flex.pos': -90,
        'wrist_roll.pos': -90,
    }


if is_sim:
    # CHECK IF REVERSED SO YOU SET THE NEW INITS
    init_pos = {name: math.radians(val) for name, val in init_pos.items()}

    cid = p.connect(p.GUI)
    p.setGravity(0, 0, -9.81, cid)
    p.setAdditionalSearchPath(asset_path)
    p.loadSDF(os.path.join(p_data.getDataPath(), "stadium.sdf"))
    
    if is_reversed:
        base_orientation = [0, 0, math.pi]
    else:
        base_orientation = [0, 0, 0]

    robot_agent = RobotAgent(base_orientation=base_orientation, init_pos=init_pos)
    robot_agent.reset()
else:
    # CHECK IF REVERESED SO YOU SET THE NEW INITS
    config = SO101FollowerConfig(id="zbot", port="/dev/ttyACM0")
    robot_arm = SO101FollowerII(config, init_pos=init_pos)
    robot_arm.connect()
    robot_arm.reset()

cmd = ""
release = False

while True:

    # Reset Robot
    if is_sim:
        robot_agent.reset()
    else:
        robot_arm.reset()

    cmd = input("Press enter to run model or [q] to quit: ")
    if cmd.strip() == "q":
        break

    while True:
        # Grab observation from lerobot .get_observatio
        if is_sim:
            obs = robot_agent.get_observation(cid)[0]
        else:
            obs = robot_arm.get_observation()

        obs_dict = [
            # Positions
            # obs['shoulder_pan.pos'],
            obs['shoulder_lift.pos'],
            obs['elbow_flex.pos'],
            obs['wrist_flex.pos'],
            # Velocities
            # obs['shoulder_pan.vel'],
            obs['shoulder_lift.vel'],
            obs['elbow_flex.vel'],
            obs['wrist_flex.vel'],
        ]

        action, _state = model.predict(obs_dict, deterministic=False)

        action_dict = {
            'shoulder_pan.pos': 0.0, # action[0],
            'shoulder_lift.pos': action[0],
            'elbow_flex.pos': action[1],
            'wrist_flex.pos': action[2],
            'wrist_roll.pos': None,
            'gripper.pos': None
        }
        

        release = (action[3] > 0.5)

        if is_sim:
            action_dict['wrist_roll.pos'] = robot_agent.init_pos[4]

            if release:

                action_dict = {key: value for key, value in obs.items() if key.endswith(".pos")}
                action_dict['elbow_flex.pos'] += math.radians(elbow_bump)

                action_dict['shoulder_pan.pos'] = 0.0
                
            robot_agent.send_action(action_dict, release, physicsClientId=cid)

            if release:
                print("BREAKING")
                break
        else:
            action_dict = {name: math.degrees(val) for name, val in action_dict.items() if val != None} 
            action_dict['wrist_roll.pos'] = robot_arm.WRIST_ROLL_HOLD
            action_dict['gripper.pos'] = robot_arm.GRIPPER_CLOSED_DEG

            if release:
                action_dict = {key: value for key, value in obs.items() if key.endswith(".pos")}
                action_dict['elbow_flex.pos'] += elbow_bump

                action_dict['shoulder_pan.pos'] = 0.0
                action_dict['gripper.pos'] = robot_arm.GRIPPER_OPEN_DEG

            robot_arm.send_action(action_dict)

            if release:
                break

        if is_sim:
            p.stepSimulation(cid)

        time.sleep(1./240.)

    if is_sim:
        t = 0
        while t < 360:
            p.stepSimulation()
            time.sleep(1./240.)
            t += 1
    else:
        time.sleep(1.5)

    input("To continue press enter")


if is_sim:
    p.disconnect()
else:
    robot_arm.disconnect()
