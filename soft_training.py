import sys
import os

import gymnasium as gym
from stable_baselines3 import PPO
from simulation import asset_path

# For saving the model
if len(sys.argv) >= 2:
    MODEL_NAME = sys.argv[1]
else:
    MODEL_NAME = "sf_"

human_view = False
reverse=False

if "-v" in sys.argv:
    human_view = True

if "-r" in sys.argv:
    reverse = True

SAVE_PATH = f"./models/{MODEL_NAME}.zip"

MODEL_DIR_PATH = os.path.join(os.path.dirname(os.path.abspath(SAVE_PATH)))
os.makedirs(MODEL_DIR_PATH, exist_ok=True)



env = gym.make("SoftTraining", asset_path=asset_path, human_view=human_view, reverse=reverse)

model = PPO("MlpPolicy", env, verbose=1)


try:
    model.learn(total_timesteps=700_000)
except KeyboardInterrupt:
    print("Interrupt Recieved: Saving Model")
    model.save(SAVE_PATH)
    print(f"Saved at {SAVE_PATH}")

    sys.exit(0)


model.save(SAVE_PATH)


