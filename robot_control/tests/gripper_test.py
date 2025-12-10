from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig
import time


robot_config = SO101FollowerConfig(port="/dev/ttyACM0", id="zbot")
robot = SO101Follower(robot_config)
robot.connect()

cmd = 0.0 


def calibrate_joint(joint):
    print(f"Calibration for {joint}\n--------------")
    
    pos = {
                'shoulder_pan.pos': 0.0,
                'shoulder_lift.pos': 0.0,
                'elbow_flex.pos': 0.0,
                'wrist_flex.pos': 0.0,
                'wrist_roll.pos': 0.0,
                'gripper.pos': 0.0 
        }


    deg = 0.0

    while deg != "q":
        deg = int(deg) 
        pos[joint] = deg
        robot.send_action(pos)

        deg = input("Degree to move to: ")

    return pos[joint] 



# Initial Positions For testing
set_position = {
                'shoulder_pan.pos': 0.0,
                'shoulder_lift.pos': 0.0,
                'elbow_flex.pos': 0.0,
                'wrist_flex.pos': 0.0,
                'wrist_roll.pos': 0.0,
                'gripper.pos': 0.0 
        }

move_pose = {
            'shoulder_pan.pos': calibrate_joint("shoulder_pan.pos"),
            'shoulder_lift.pos': calibrate_joint("shoulder_lift.pos"),
            'elbow_flex.pos': calibrate_joint("elbow_flex.pos"),
            'wrist_flex.pos': calibrate_joint("wrist_flex.pos"),
            'wrist_roll.pos': calibrate_joint("wrist_roll.pos"),
            'gripper.pos': calibrate_joint("gripper.pos") 
        }

print("Move Position Set----------------------------")

while cmd != "q":
    
    if cmd == "m":

        robot.send_action(move_pose)
        time.sleep(5)
        robot.send_action(set_position)

        

    else:
        cmd = int(cmd)
        set_position['gripper.pos'] = cmd
        robot.send_action(set_position)

    

    cmd = input("Input next value to try (range I don't know): ")

print(robot.get_observation())

