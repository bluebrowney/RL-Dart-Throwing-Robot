# System Imports
import time
import math

# PyBullet Imports
import pybullet as p

# DOCUMENT THIS LATER!!!!!
class RobotAgent():
    """
    The RobotAgent class represents a so101robot arm in the PyBullet
    environment that you can control for movements in the action space
    and get observations from the observation space

    ASSUMES THE PHYSICSCLIENT HAS BEEN SETUP WITH CORRECT DATAPATH
    """


    
    def __init__(self,
                 dart_id=-1,
                 physicsClientId=0,
                 filename="so101_new_calib.urdf",
                 base_position=[0, 0, 0],
                 base_orientation=[0, 0, 0],
                 init_pos={
                    'shoulder_pan.pos': 0.0,
                    'shoulder_lift.pos': math.radians(-70),
                    'elbow_flex.pos': math.radians(-95),
                    'wrist_flex.pos': math.radians(-90),
                    'wrist_roll.pos': math.radians(-90),
                 },
                 init_released=False,
                 *,
                 grip_open_deg=1.74533,
                 grip_closed_deg=0.2
                ):
        base_orientation = p.getQuaternionFromEuler(base_orientation)
        self.robot_id = p.loadURDF(filename, base_position, base_orientation,  useFixedBase=1)
        self.dart_id = dart_id
        self.is_released = False,
        self.init_pos = [
            init_pos['shoulder_pan.pos'],
            init_pos['shoulder_lift.pos'],
            init_pos['elbow_flex.pos'],
            init_pos['wrist_flex.pos'],
            init_pos['wrist_roll.pos'],
            grip_closed_deg if not init_released else grip_open_deg
        ]

        self.num_joints = p.getNumJoints(self.robot_id)
        self.grip_open_deg = grip_open_deg 
        self.grip_closed_deg = grip_closed_deg

        self.joint_indicies = [i for i in range(self.num_joints)]
        self.joint_indicies.remove(5)
        self.dart_constraint_id = None

    def send_action(self, pos, release, reHold=False, inDegrees=False, physicsClientId=0):
        # Compute Joint Indicies
        joint_indicies = self.joint_indicies

        if not reHold and self.is_released:
            release = True

        # Remove Joint Index of Static Joint "Gripper Frame"
        gripper_deg = (self.grip_open_deg if release
                       else self.grip_closed_deg)

        targetPositions = [
            pos['shoulder_pan.pos'],
            pos['shoulder_lift.pos'],
            pos['elbow_flex.pos'],
            pos['wrist_flex.pos'],
            pos['wrist_roll.pos'],
        ]

        if inDegrees: 
            targetPositions = [math.radians(x) for x in targetPositions]
        targetPositions.append(gripper_deg)

        if release and not self.is_released:
            if self.dart_constraint_id is not None:
                p.removeConstraint(self.dart_constraint_id, physicsClientId=physicsClientId)
                self.dart_constraint_id = None

            self.is_released = True


        p.setJointMotorControlArray(
            self.robot_id,  # bodyUniqueId
            joint_indicies,
            p.POSITION_CONTROL,
            targetPositions,
            targetVelocities=[0.01] * 6,
            positionGains=([0.015] * 5 + [0.02]),
            physicsClientId=physicsClientId
        )

        pos['gripper.pos'] = gripper_deg

        return pos

    def hold_dart(self,
                  xyz_link=[-0.01, 0., -0.003],
                  rpy_link=[math.pi / 2., 0., 0.],
                  physicsClientId=0):

        if self.dart_id == -1:
            print("INFO: NO DART ID SPECIFIED")
            return


        quat_xyzw = p.getQuaternionFromEuler(rpy_link)
        link_pos, link_orientation = p.getLinkState(
            self.robot_id,
            5,
            physicsClientId=physicsClientId
        )[0:2]
        
        set_pos_xyz, set_quat_xyzw = p.multiplyTransforms(
            link_pos,
            link_orientation,
            xyz_link,
            quat_xyzw
        )

        p.resetBasePositionAndOrientation(
            self.dart_id,
            set_pos_xyz,
            set_quat_xyzw,
            physicsClientId
        )

        self.dart_constraint_id = p.createConstraint(
             self.robot_id,
             5,
             self.dart_id,
             -1,
             p.JOINT_FIXED,
             jointAxis=[1, 0, 0],
             parentFramePosition=xyz_link,
             childFramePosition=[0, 0, 0],
             parentFrameOrientation=quat_xyzw,
             physicsClientId=physicsClientId
         )

        self.is_released = False



    def get_observation(self, physicsClientId=0):
        obs = p.getJointStates(
            self.robot_id,
            self.joint_indicies,
            physicsClientId=physicsClientId
        )
        obs_dict = {
                'shoulder_pan.pos': obs[0][0],
                'shoulder_lift.pos': obs[1][0],
                'elbow_flex.pos': obs[2][0],
                'wrist_flex.pos': obs[3][0],
                'wrist_roll.pos': obs[4][0],
                'shoulder_pan.vel': obs[0][1],
                'shoulder_lift.vel': obs[1][1],
                'elbow_flex.vel': obs[2][1],
                'wrist_flex.vel': obs[3][1],
                'wrist_roll.vel': obs[4][1],
            }
        rel_dict = (False if obs[5][0] <= self.grip_closed_deg else True)

        return (obs_dict, rel_dict)

    def reset(self, physicsClientId=0):

        # p.setJointMotorControlArray(
        #     self.robot_id,
        #     self.joint_indicies,
        #     p.VELOCITY_CONTROL,
        #     forces=[0.0] * len(self.joint_indicies)
        # )

        for idx in range(len(self.joint_indicies)):
            p.resetJointState(
                self.robot_id,
                self.joint_indicies[idx],
                self.init_pos[idx],
                physicsClientId=physicsClientId
            )

        self.is_released = False
                
        self.hold_dart(physicsClientId=physicsClientId)




    def print_info(self, physicsClientId=0):
        for idx in range(self.num_joints):
            info = p.getJointInfo(
                self.robot_id,
                idx,
                physicsClientId=physicsClientId
            )
            print(f"""
Joint Index: {info[0]}
Joint Name: {info[1]}
---------------------------------------------------
Joint Type: {info[2]}
qIndex: {info[3]}
uIndex: {info[4]}
Flags: {info[5]}
Joint Dampling: {info[6]} 
Joint Friction: {info[7]}
Joint Lower Limit: {info[8]}
Joint Upper Limit: {info[9]}
Joint Max Force: {info[10]}
Joint Max Velocity: {info[11]}
Link Name: {info[12]}
Joint Axis: {info[13]}
Parent Frame Pos: {info[14]}
Parent Frame Orientation: {info[15]}
Parent Index: {info[16]}
\n\n\n\n
            """)

    """def show_end_effector_coordinates(self):
        p.addUserDebugLine(
                [0, 0, 0],
                [1, 0, 0],
                [1, 0, 0],
                10,
                0,
                self.robot_id,
                5,
        )"""
