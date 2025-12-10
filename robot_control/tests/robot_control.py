from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig
import keyboard
import time

cmd = ""

shoulder_pan = 0.0
shoulder_lift = 0.0
elbow_flex = 0.0
wrist_flex = 0.0
wrist_roll = 0.0
gripper = 0.0 

config = SO101FollowerConfig(id="zbot", port="/dev/ttyACM0")
robot = SO101Follower(config)
robot.connect()


while not keyboard.is_pressed("z"):
    if keyboard.is_pressed("w"):
        shoulder_lift = min(shoulder_lift + 1, 30)
    if keyboard.is_pressed("s"):
        shoulder_lift = max(shoulder_lift - 1, -100)

    if keyboard.is_pressed("a"):
        shoulder_pan = max(shoulder_pan - 1, -110)
    if keyboard.is_pressed("d"):
        shoulder_pan = min(shoulder_pan + 1, 110)

    if keyboard.is_pressed("e"):
        wrist_roll = min(wrist_roll + 1, 162.79)
    if keyboard.is_pressed("q"):
        wrist_roll = max(wrist_roll - 1, -157.17)

    if keyboard.is_pressed("u"):
        elbow_flex = min(elbow_flex + 1, 96.83)
    if keyboard.is_pressed("j"):
        elbow_flex = max(elbow_flex - 1, -96.83)

    if keyboard.is_pressed("i"):
        wrist_flex = min(wrist_flex + 1, 95)
    if keyboard.is_pressed("k"):
        wrist_flex = max(wrist_flex - 1, -95)
    
    if keyboard.is_pressed("o"):
        gripper = min(gripper + 1, 100)
    if keyboard.is_pressed("l"):
        gripper = max(gripper - 1, -10)


    pos = {
            'shoulder_pan.pos': shoulder_pan,
            'shoulder_lift.pos': shoulder_lift,
            'elbow_flex.pos': elbow_flex,
            'wrist_flex.pos': wrist_flex,
            'wrist_roll.pos': wrist_roll,
            'gripper.pos': gripper 
        }
    print("""






            """)

    print("\033[9A")


    print(f"""
Shoulder Pan: {shoulder_pan},
Shoulder Lift: {shoulder_lift}
Elbow Flex: {elbow_flex}
Wrist Flex: {wrist_flex}
Wrist Roll: {wrist_roll}
Gripper: {gripper}
            """)

    print("\033[9A")
    robot.send_action(pos)

    time.sleep(0.01)

print("\033[9A")

robot.disconnect()
