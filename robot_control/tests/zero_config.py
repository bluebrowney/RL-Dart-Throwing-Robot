from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig

robot_config = SO101FollowerConfig(port="/dev/ttyACM0", id="zbot")
robot = SO101Follower(robot_config)
robot.connect()

set_position = {
        'shoulder_pan.pos': 0.0,
        'shoulder_lift.pos': 0.0,
        'elbow_flex.pos': 0.0,
        'wrist_flex.pos': 0.0,
        'wrist_roll.pos': 0.0,
        'gripper.pos': 100.0 
}

robot.send_action(set_position)

print(robot.get_observation())

input("Press Enter to continue to the next position")
