import os
import gymnasium as gym
from .SoftTrainEnv import SoftTrainEnv

# Data Paths
PACKAGE_ROOT_DIR = os.path.dirname(os.path.abspath(__file__))

asset_path = os.path.join(PACKAGE_ROOT_DIR, "urdf")

# Register Environment

gym.register(
    id="SoftTraining",
    entry_point=SoftTrainEnv,
    max_episode_steps=350
)


