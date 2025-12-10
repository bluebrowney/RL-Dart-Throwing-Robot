from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig
import time


robot_config = SO101FollowerConfig(port="/dev/ttyACM0", id="zbot")
robot = SO101Follower(robot_config)
robot.connect()

positions = [[0.0, -30.0, 30.0, 70.0, 0.0, 0.0],
             [45.0, -20.0, 30.0, 60.0, -30.0, 50.0],
             [-45.0, -10.0, 0.0, -30.0, 30.0, 30.0]]

for pos in positions:
    # t_0 = datetime.datetime.now()
    set_position = {
            'shoulder_pan.pos': pos[0],
            'shoulder_lift.pos': pos[1],
            'elbow_flex.pos': pos[2],
            'wrist_flex.pos': pos[3],
            'wrist_roll.pos': pos[4],
            'gripper.pos': pos[5] 
    }

    robot.send_action(set_position)

    tolerance = 100.0 
    t_0 = time.time()

    while tolerance > 3.0:

        curr_pos = robot.get_observation()
        curr_pos_values = list(curr_pos.values())
        
        diff = [abs(pos[idx] - curr_pos_values[idx]) for idx in range(len(pos))]

        tolerance = max(diff) 
        
        print(f"Current Difference: {tolerance}\n")

        print(f"""Shoulder Pan: {curr_pos["shoulder_pan.pos"]}
Shoulder Lift: {curr_pos["shoulder_lift.pos"]}
Elbow Flex: {curr_pos["elbow_flex.pos"]}
Wrist Flex: {curr_pos["wrist_flex.pos"]}
Wrist Roll: {curr_pos["wrist_roll.pos"]}
Gripper: {curr_pos["gripper.pos"]}""", end="")

        print("\033[8A\033[30D")
    
    print("\033[10B")
    
    print(f"Time Elapsed: {time.time() - t_0}")
    input("Press Enter to continue to the next position")
