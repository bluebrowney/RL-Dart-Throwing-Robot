# System Imports
import math
import time
import numpy as np
from typing import Optional

# PyBullet Imports
import pybullet as p
import pybullet_data as p_data

# Import Gymnasium
import gymnasium as gym

# Local Imports
from .Robot import RobotAgent

SHOULDER_PAN = 0
SHOULDER_LIFT = 1
ELBOW_FLEX = 2
WRIST_FLEX = 3



class SoftTrainEnv(gym.Env):

    def __init__(
        self,
        asset_path="/home/bluebrowney/current_sem/robotics/robot_project/rl_simulation/urdf",
        human_view=False,
        *,
        reverse=False,
        timeout=5.0,
        throw_timeout=5.0,
        throw_buffer_time=0.1,
        rb_collision_cost=500,
        elbow_bump=0,
        alpha_landx=750,
        alpha_landy=100,
        alpha_rel_velx=1500,
        df_coeff=0.75,
        alpha_xpos=3.0,
        alpha_zpos=5.0,
        alpha_vel=3.5,
        alpha_zvel=15.0,
        alpha_xvel=15.0,
        alpha_wy=2.0,
        alpha_pitch=10.0,
        alpha_yaw=2.0,
        alpha_time=15 # Maybe change this?


    ):
        # Should simulations be visible in real-time
        self.human_view = human_view 
        self.timeout = timeout
        self.throw_timeout = throw_timeout
        self.throw_buffer_time = throw_buffer_time

        self.rb_collision_cost = rb_collision_cost 
        self.elbow_bump = elbow_bump
        self.alpha_landx = alpha_landx 
        self.alpha_landy = alpha_landy
        self.alpha_rel_velx = alpha_rel_velx

        self.df_coeff = df_coeff
        self.alpha_xpos = alpha_xpos
        self.alpha_zpos = alpha_zpos
        self.alpha_vel = alpha_vel
        self.alpha_zvel = alpha_zvel
        self.alpha_xvel = alpha_xvel
        self.alpha_wy = alpha_wy 
        self.alpha_pitch = alpha_pitch 
        self.alpha_yaw = alpha_yaw 
        self.alpha_time = alpha_time



        # PyBullet Setup

        # Connect to physics server
        self.cid = p.connect(p.GUI)
        
        # Add asset path to physics server
        p.setAdditionalSearchPath(asset_path, physicsClientId=self.cid)

        # Import simulation objects into physics server
        
        self.ground_id = p.loadSDF(
            p_data.getDataPath() + "/stadium.sdf",
            physicsClientId=self.cid
        )

        # self.board_id = p.loadURDF(
        #     "./env_objects/board.urdf",
        #     basePosition=[1, 0, 1],
        #     useFixedBase=1
        # )

        self.dart_id = p.loadURDF(
            "./env_objects/dart.urdf",
            basePosition=[1, 0, 3],
            physicsClientId=self.cid
        )
        

        # Setup simulation parameters
        p.setGravity(0, 0, -9.81, physicsClientId=self.cid)

        if reverse:
            base_orientation = [0, 0, math.pi]
            init_pos = {
                'shoulder_pan.pos': 0.0,
                'shoulder_lift.pos': math.radians(65),
                'elbow_flex.pos': math.radians(-75),
                'wrist_flex.pos': math.radians(25),
                'wrist_roll.pos': math.radians(90),
            }
            elbow_bump *= -1
        else:
            base_orientation = [0, 0, 0]
            init_pos = {
                'shoulder_pan.pos': 0.0,
                'shoulder_lift.pos': math.radians(-70),
                'elbow_flex.pos': math.radians(-95),
                'wrist_flex.pos': math.radians(-90),
                'wrist_roll.pos': math.radians(-90),
            }

        # Import robot to physics server
        self.robot = RobotAgent(
            self.dart_id,
            base_orientation=base_orientation,
            init_pos=init_pos,
            physicsClientId=self.cid
        )
        
        num_joints = p.getNumJoints(self.robot.robot_id, physicsClientId=self.cid)
        joint_info = {}

        for joint_idx in range(num_joints):
            info = p.getJointInfo(self.robot.robot_id, joint_idx, physicsClientId=self.cid)
            # joint_info[joint_name] = (lower_limits, upper_limit, max_vel)
            joint_info[info[1]] = (info[8], info[9], info[11])

        # print(joint_info)
        

        # Define Spaces

        # FOR FUTURE USE 
        # "box.pos": gym.spaces.Box(
        #         low=np.array([]),
        #         high=np.array([]) ,
        #         dtype=np.float32
        #     ),
        # "box.ori": gym.spaces.Box(
        #         low=np.array([]),
        #         high=np.array([]),
        #         dtype=np.float32
        #     ),


        # Stable Baseline3 works best with flattened boxes
       
        # Observation Space
        self.observation_space = gym.spaces.Box(
                low=np.array([
                    # Positions
                    # joint_info[b"shoulder_pan"][0],
                    joint_info[b"shoulder_lift"][0],
                    joint_info[b"elbow_flex"][0],
                    joint_info[b"wrist_flex"][0],
                    # Velocities
                    # -joint_info[b"shoulder_pan"][2],
                    -joint_info[b"shoulder_lift"][2],
                    -joint_info[b"elbow_flex"][2],
                    -joint_info[b"wrist_flex"][2],

                ]),
                high=np.array([
                    # Positions
                    # joint_info[b"shoulder_pan"][1],
                    joint_info[b"shoulder_lift"][1],
                    joint_info[b"elbow_flex"][1],
                    joint_info[b"wrist_flex"][1],
                    # Velocities
                    # joint_info[b"shoulder_pan"][2],
                    joint_info[b"shoulder_lift"][2],
                    joint_info[b"elbow_flex"][2],
                    joint_info[b"wrist_flex"][2],

                ]),
                dtype=np.float32
        )


        # Action Space
        self.action_space = gym.spaces.Box(
            low=np.array([
                # Positions
                # joint_info[b"shoulder_pan"][0],
                joint_info[b"shoulder_lift"][0],
                joint_info[b"elbow_flex"][0],
                joint_info[b"wrist_flex"][0],
                0.0
            ]),
            high=np.array([
                # Positions
                # joint_info[b"shoulder_pan"][1],
                joint_info[b"shoulder_lift"][1],
                joint_info[b"elbow_flex"][1],
                joint_info[b"wrist_flex"][1],
                1.0
            ]),
            dtype=np.float32
        )

        self.dt = 1./240.
        self.current_timestep = 0

    def _get_obs(self):
        """Return observations from robot in form (joints_dict, release boolean)"""
        
        # Get Joint Positions from the robot
        obs = self.robot.get_observation(physicsClientId=self.cid)[0]
        obs = [
                # Positions
                # obs['shoulder_pan.pos'],
                obs['shoulder_lift.pos'],
                obs['elbow_flex.pos'],
                obs['wrist_flex.pos'],
                # Velocities
                # obs['shoulder_pan.vel'],
                obs['shoulder_lift.vel'],
                obs['elbow_flex.vel'],
                obs['wrist_flex.vel']
        ]
 


        return np.array(obs)

    def _get_info(self):
        # Implement more information for debugging later
        return {}

    def reset(self, seed: Optional[int] = None, options: Optional[dict] = None):
        # Initialize Environement on random seed
        super().reset(seed=seed)

        self.robot.reset()

        observation = self._get_obs()
        info = self._get_info()
        self.current_timestep = 0

        return observation, info

    def get_dart_pos_ori(self):
        pos_ori = p.getBasePositionAndOrientation(
            self.dart_id,
            physicsClientId=self.cid
        )
        return pos_ori

    def get_dart_vel(self):
        return p.getBaseVelocity(self.dart_id, physicsClientId=self.cid)

    def calculate_contact_points(self):
        p.performCollisionDetection(physicsClientId=self.cid)

    # def get_board_pos_ori(self):

    def calculate_d_reward(self, d_pos, d_ori, d_lin_vel, d_ang_vel):
        reward = 0

        # Can relate to time using self.current_timestep * self.dt

        # Discount factor
        df = self.df_coeff / ((self.current_timestep + 1) * self.dt)
        t = self.current_timestep * self.dt

        # Rewards Before Release

        # Positional Rewards
        if d_pos[0] > 0.0:
            reward += df * self.alpha_xpos * d_pos[0] # x: Encourage forward motion
        reward += df * self.alpha_zpos * d_pos[2]  # z: Encourage arc motion

        # Velocity Rewards
        vel_mag = math.sqrt(sum([vel ** 2 for vel in d_lin_vel]))  
        reward += t * self.alpha_vel * vel_mag  # Need speed

        if d_lin_vel[2] < 0.0:
            reward += self.alpha_zvel * d_lin_vel[2] # z velocity
        if d_lin_vel[0] < 0.0:
            reward -= self.alpha_xvel * d_lin_vel[0] # x velocity

        # Alignment Reward

        # Angular Velocity in WCS: wy > 0 | Orientation in LCS: roll (-py)

        reward += self.alpha_wy * d_ang_vel[1]  # wy: Forward Rotation
        # reward -= t * self.alpha_pitch * d_ori[1]  # pitch: Discourage unalignment
        # reward -= t * self.alpha_yaw * d_ori[2]  # yaw: Discourage unalignment
        
        
        # reward -= self.alpha_time * t
        # Time for holding penalty

        return reward


            

    def step(self, action):

        # Get observations
        obs = self._get_obs()
        # Determine Reward
        reward = 0
        truncated = False
        terminated = False

        # Get relevent variables
        self.calculate_contact_points()
        
        # (
        #   (x, y, z),
        #   (x, y, z, w),
        # )
        d_pos_ori = self.get_dart_pos_ori()
        d_pos = d_pos_ori[0]
        d_ori = p.getEulerFromQuaternion(d_pos_ori[1])

        # (
        # )
        d_lin_vel, d_ang_vel = self.get_dart_vel()

        rb_contact1 = p.getContactPoints(
            self.robot.robot_id,
            self.ground_id[0]
        )
        rb_contact2 = p.getContactPoints(
            self.robot.robot_id,
            self.ground_id[1]
        )
        rb_contact3 = p.getContactPoints(
            self.robot.robot_id,
            self.ground_id[2]
        )

        rb_contact_points = rb_contact1 + rb_contact2 + rb_contact3

        if not self.robot.is_released:

            joint_pos = action[:-1]

            new_pos = {
                        'shoulder_pan.pos': 0.0,
                        'shoulder_lift.pos': joint_pos[0],
                        'elbow_flex.pos': joint_pos[1],
                        'wrist_flex.pos': joint_pos[2],
                     }
            
            # 4 is the index for wrist roll
            new_pos['wrist_roll.pos'] = self.robot.init_pos[4]
            release = False if action[-1] < 0.5 else True

            self.robot.send_action(new_pos, release, physicsClientId=self.cid)

            # Doesn't really need the dt_cp and d_cp
            reward += self.calculate_d_reward(
                d_pos,
                d_ori,
                d_lin_vel,
                d_ang_vel,
            )

            # Robot Contact Points

        else:
            # Run simulation till terminiation or time out
            # If robot hits dart => high negative
            # If robot hits ground => high negative 
            
            pos = {
                    "shoulder_pan.pos": 0.0,
                    "shoulder_lift.pos": obs[0],
                    "elbow_flex.pos": obs[1] + math.radians(self.elbow_bump),
                    "wrist_flex.pos": obs[2],
                    "wrist_roll.pos": self.robot.init_pos[4],
            }

            release = True

            
            self.robot.send_action(pos, release, physicsClientId=self.cid)
            release_timestep = self.current_timestep

            d_lin_vel = p.getBaseVelocity(self.dart_id)[0]
            # vel_mag = math.sqrt(sum([vel ** 2 for vel in d_lin_vel])) 
            reward += self.alpha_rel_velx * d_lin_vel[0]

            # Termination: dart hit, robot hit, timeout, (robot hit dart)
            
            while True:

                rb_contact_points = p.getContactPoints(self.robot.robot_id)

                # dt_cp = p.getContactPoints(
                #     self.dart_id,
                #     linkIndexA=0,
                #     physicsClientId=self.cid
                # )[0]

                d_cp1 = p.getContactPoints(self.dart_id, self.ground_id[0])
                d_cp2 = p.getContactPoints(self.dart_id, self.ground_id[1])
                d_cp3 = p.getContactPoints(self.dart_id, self.ground_id[2])

                num_d_cp = len(d_cp1 + d_cp2 + d_cp3)

                d_pos_ori = p.getBasePositionAndOrientation(self.dart_id)
                d_pos = d_pos_ori[0]
                d_ori = p.getEulerFromQuaternion(d_pos_ori[1])

                timestep_delta = self.current_timestep - release_timestep
                is_releasing = (timestep_delta * self.dt) < self.throw_buffer_time

                if not is_releasing and len(rb_contact_points) > 0:
                    # Handled Below 
                    break
                if self.dt * self.current_timestep > self.throw_timeout:
                    # Handles Below
                    break

                if d_lin_vel[0] < 0.0:
                    terminated = True
                    break

                if num_d_cp > 0: 
                    reward += self.alpha_landx * d_pos[0]
                    reward -= self.alpha_landy * abs(d_pos[1])
                    terminated = True
                    break
                    

                p.stepSimulation(self.cid)
                # Run Simulation
                if self.human_view:
                    time.sleep(1./240.)
                
                self.current_timestep += 1


        # Determine termination or truncation

        # Incorrect Trajectory
        if len(rb_contact_points) > 0:
            reward -= self.rb_collision_cost 
            terminated = True

        # Make it so that the simulation is viewable
        if self.human_view:
            time.sleep(1./240.)

        p.stepSimulation(self.cid)

        if self.dt * self.current_timestep > self.timeout:
            truncated = True

        self.current_timestep += 1

        info = self._get_info()

        return obs, reward, terminated, truncated, info
