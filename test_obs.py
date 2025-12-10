from robot_control import SO101FollowerII
from lerobot.robots.so101_follower import SO101FollowerConfig

import logging
import sys

# Initialize Logging (I just wanted to learn how to do this for the future)
logger = logging.getLogger(__name__)
logger.setLevel(logging.DEBUG)

log_handler = logging.StreamHandler(sys.stdout)
log_handler.setLevel(logging.DEBUG)

format = logging.Formatter("%(name)s | %(levelname)s: %(message)s")
log_handler.setFormatter(format)
logger.addHandler(log_handler)

# Connect the robot
config = SO101FollowerConfig(id="zbot", port="/dev/ttyACM0")
robot = SO101FollowerII(config)
robot.connect()

# Test if observation works
print(robot.get_observation())


logger.debug("Robot was initialized")

robot.disconnect()
