import logging
import math
from lerobot.robots.so101_follower import SO101Follower
import time

logger = logging.getLogger(__name__)


class SO101FollowerII(SO101Follower):

    def __init__(
        self,
        config,
        wrist_roll_hold=-45.,
        gripper_open_deg=100.,
        gripper_closed_deg=1.,
        init_pos={
            'shoulder_pan.pos': 0.0,
            'shoulder_lift.pos': -70.,
            'elbow_flex.pos': -95.,
            'wrist_flex.pos': -90.,
        }
    ):
        super().__init__(config)

        self.WRIST_ROLL_HOLD = wrist_roll_hold
        self.GRIPPER_OPEN_DEG = gripper_open_deg
        self.GRIPPER_CLOSED_DEG = gripper_closed_deg
        
        self.init_pos = init_pos

        self.init_pos['wrist_roll.pos'] = self.WRIST_ROLL_HOLD
        self.init_pos['gripper.pos'] = self.GRIPPER_CLOSED_DEG

    # Inhereit Init Function
    def get_observation(self):

        obs_dict = super().get_observation()

        # Read arm velocity  
        start = time.perf_counter()
        obs_dict_v = self.bus.sync_read("Present_Velocity")
        obs_dict_v = {f"{motor}.vel": val for motor, val in obs_dict_v.items()}
        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")

        obs_dict = obs_dict | obs_dict_v  # Combine Two Dictionaries

        return obs_dict


    def get_rl_observation(self):
        """
            Return a list containing IN RADIANS (Is given in radians)
            [
                shoulder_pan.pos,
                shoulder_lift.pos,
                elbow_flex.pos,
                wrist_flex.pos,
                shoulder_pan.vel,
                shoulder_lift.vel,
                elbow_flex.vel,
                wrist_flex.vel,
            ]

        """
        pass

    def send_rl_action(self, action):
        """
        Convert action into dictionary and then send to robot (CONVERT TO DEGREES)
        [
            shoulder_pan.pos,
            shoulder_lift.pos,
            elbow_flex.pos,
            wrist_flex.pos,
            wrist_roll.pos, # Set to constant
            gripper.pos # Set based on release 1.0 or 0.0
        ]
            
        """
        pass

    def reset(self):
        
        self.bus.sync_write(
            "Goal_Velocity",
            {
                "shoulder_pan": 150,
                "shoulder_lift":  150,
                "elbow_flex": 150,
                "wrist_flex": 150,
                "wrist_roll": 150,
                "gripper": 150,
            }
        )
        
        print("Reducing to a safe velocity")
        time.sleep(5)
        

        self.send_action(self.init_pos)

        time.sleep(2)
        # Wait while moving
        while 1 in self.bus.sync_read("Moving").values():
            time.sleep(0.5)

        self.bus.sync_write(
            "Goal_Velocity",
            {
                "shoulder_pan": 0,
                "shoulder_lift":  0,
                "elbow_flex": 0,
                "wrist_flex": 0,
                "wrist_roll": 0,
                "gripper": 0,
            }
        )
