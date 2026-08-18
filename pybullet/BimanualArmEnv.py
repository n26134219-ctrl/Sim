import sys
import os

current_dir = os.path.dirname(os.path.abspath(__file__))
if current_dir not in sys.path:
    sys.path.append(current_dir)

import gymnasium as gym
from gymnasium import spaces
import numpy as np
import pybullet as pb
import pybullet_data
import time
from math import *

import Robot

class BimanualArmEnv(gym.Env):
    metadata = {"render_modes": ["human", "direct"]}

    def __init__(self, render_mode="direct"):
        super(BimanualArmEnv, self).__init__()
        self.render_mode = render_mode
        
        # 1. 關節極限 (+/-100度 ≒ +/-1.75 rad)
        lim_100deg = 100.0 * np.pi / 180.0
        lim_10deg = 10.0 * np.pi / 180.0
        
        self.left_joint_min = np.array([-np.pi, -lim_100deg, -lim_100deg, -np.pi, -lim_100deg, -np.pi])
        self.left_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
        
        self.right_joint_min = np.array([-np.pi, -lim_100deg, -np.pi/2, -np.pi, -lim_100deg, -np.pi])
        self.right_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
        
        # 2. 空間定義：Actions 12 維 (不人為反轉)，Observations 嚴格對齊 30 維
        self.action_space = spaces.Box(
            low=-0.05, high=0.05, shape=(12,), dtype=np.float32
        )
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(30,), dtype=np.float32
        )
        
        # 3. 模擬器初始化
        if self.render_mode == "human":
            self.physicsClient = pb.connect(pb.GUI, options='--background_color_red=0.0 --background_color_green=0.66 --background_color_blue=0.66')
        else:
            self.physicsClient = pb.connect(pb.DIRECT)
            
        pb.setGravity(0, 0, 0)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        self.planeId = pb.loadURDF("plane.urdf")
        
        self.chest_position = 1.1
        self.StartPos = [0, 0, self.chest_position]
        self.StartOrientation = pb.getQuaternionFromEuler([0, 0, 0])
        
        self.urdf_path = '/home/aiRobots/Software/pybullet/全身URDF_第二版20250923.SLDASM/urdf/全身URDF_第二版20250923.SLDASM.urdf'
        self.RobotId = pb.loadURDF(self.urdf_path, self.StartPos, self.StartOrientation, useFixedBase=True)
        
        self.Nova_Robot = Robot.Robot()
        
        self.left_box_id = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.015, 0.015, 0.015], rgbaColor=[0, 0, 0, 0.8])
        self.right_box_id = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.015, 0.015, 0.015], rgbaColor=[1, 0, 0, 0.8])
        self.left_target_visual = None
        self.right_target_visual = None

        self.max_steps = 350
        self.current_step = 0
        
        self.left_target_world = np.zeros(3)
        self.right_target_world = np.zeros(3)
        
        self.prev_left_dist = 0.0
        self.prev_right_dist = 0.0

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.current_step = 0
        
        # 正確載入 Robot.py 完美的 Home 初始姿勢
        for i in range(0, 6):
            pb.resetJointState(self.RobotId, jointIndex=i, targetValue=self.Nova_Robot.initial_angle[i])
            pb.resetJointState(self.RobotId, jointIndex=i+6, targetValue=self.Nova_Robot.right_initial_angle[i])
            
        self._update_robot_state()
        
        default_ori_left = np.array([-180, 0, 0])
        default_ori_right = np.array([0, 180, 0])
        default_type = "side"
        
        # 採樣前方舒適且完全避開胸口的空間 (單位 mm)
        candidate_left  = np.random.uniform(low=[320, 100, -100], high=[520, 250, 50])
        candidate_right = np.random.uniform(low=[320, -250, -100], high=[520, -100, 50])

        valid_left_pos, _, _ = self.Nova_Robot.check_position_workspace(
            candidate_left, default_ori_left, default_type, arm="left"
        )
        valid_right_pos, _, _ = self.Nova_Robot.check_position_workspace(
            candidate_right, default_ori_right, default_type, arm="right"
        )
        
        self.left_target_world = valid_left_pos
        self.right_target_world = valid_right_pos
        
        if self.left_target_visual is not None:
            pb.removeBody(self.left_target_visual)
            pb.removeBody(self.right_target_visual)
            
        self.left_target_visual = pb.createMultiBody(
            baseMass=0, baseVisualShapeIndex=self.left_box_id,
            basePosition=[self.left_target_world[0]/1000.0, self.left_target_world[1]/1000.0, (self.left_target_world[2]/1000.0) + self.chest_position]
        )
        self.right_target_visual = pb.createMultiBody(
            baseMass=0, baseVisualShapeIndex=self.right_box_id,
            basePosition=[self.right_target_world[0]/1000.0, self.right_target_world[1]/1000.0, (self.right_target_world[2]/1000.0) + self.chest_position]
        )
        
        left_xyz = self.Nova_Robot.left_world_pos[:3]
        right_xyz = self.Nova_Robot.right_world_pos[:3]
        self.prev_left_dist = np.linalg.norm(self.left_target_world - left_xyz)
        self.prev_right_dist = np.linalg.norm(self.right_target_world - right_xyz)
        
        obs = self._get_obs()
        return obs, {}

    def _update_robot_state(self):
        for i in range(0, 6):
            self.Nova_Robot.left_arm.set_motor_angles(i, pb.getJointState(self.RobotId, i)[0])
            self.Nova_Robot.right_arm.set_motor_angles(i, pb.getJointState(self.RobotId, i+6)[0])
        
        self.Nova_Robot.left_arm.set_delta_angle(self.Nova_Robot.left_arm.motor_angles)
        self.Nova_Robot.right_arm.set_delta_angle(self.Nova_Robot.right_arm.motor_angles)
        self.Nova_Robot.update_robot_pose()

    def _get_obs(self):
        # 1. 關節角度/pi 正規化至 [-1, 1] 區間 (12維)
        left_normalized = self.Nova_Robot.left_arm.motor_angles / np.pi
        right_normalized = self.Nova_Robot.right_arm.motor_angles / np.pi
        
        # 2. 末端與目標座標 (mm -> m) (12維)
        left_pos_m = self.Nova_Robot.left_world_pos[:3] / 1000.0
        right_pos_m = self.Nova_Robot.right_world_pos[:3] / 1000.0
        
        left_target_m = self.left_target_world / 1000.0
        right_target_m = self.right_target_world / 1000.0
        
        # 3. 相對向量 (6維)
        left_rel_m = left_target_m - left_pos_m
        right_rel_m = right_target_m - right_pos_m

        # 精確拼接為 30 維 Observations
        return np.concatenate([
            left_normalized, right_normalized, 
            left_pos_m, right_pos_m, 
            left_target_m, right_target_m,
            left_rel_m, right_rel_m
        ]).astype(np.float32)

    def step(self, action):
        self.current_step += 1
        
        left_action = action[:6]
        right_action = action[6:]
        
        # 核心修復：直接疊加 Action，絕不在這裡對 right_action 加負號！
        raw_left_angles = self.Nova_Robot.left_arm.motor_angles + left_action
        raw_right_angles = self.Nova_Robot.right_arm.motor_angles + right_action
        
        new_left_angles = np.clip(raw_left_angles, self.left_joint_min, self.left_joint_max)
        new_right_angles = np.clip(raw_right_angles, self.right_joint_min, self.right_joint_max)
        
        for i in range(6):
            pb.setJointMotorControl2(
                self.RobotId, jointIndex=i,
                controlMode=pb.POSITION_CONTROL, targetPosition=new_left_angles[i], force=1500
            )
            pb.setJointMotorControl2(
                self.RobotId, jointIndex=i+6,
                controlMode=pb.POSITION_CONTROL, targetPosition=new_right_angles[i], force=1500
            )
            
        pb.stepSimulation()
        self._update_robot_state()
        
        # 1. 計算雙手距離 (mm)
        left_current_xyz = self.Nova_Robot.left_world_pos[:3]
        right_current_xyz = self.Nova_Robot.right_world_pos[:3]

        left_dist = np.linalg.norm(self.left_target_world - left_current_xyz)
        right_dist = np.linalg.norm(self.right_target_world - right_current_xyz)

        # 2. 進步獎勵 (Progress-based Shaping)
        progress_left = (self.prev_left_dist - left_dist) * 0.1
        progress_right = (self.prev_right_dist - right_dist) * 0.1
        
        # 3. 距離拉力與 Exponential 引力
        r_dist = -(left_dist + right_dist) / 100.0
        r_close_left = 4.0 * np.exp(-left_dist / 60.0)
        r_close_right = 4.0 * np.exp(-right_dist / 60.0)

        # 微量動作懲罰
        r_action_penalty = -0.05 * np.sum(np.square(action))

        reward = r_dist + r_close_left + r_close_right + progress_left + progress_right + r_action_penalty

        # 4. 通關條件 (30mm 門檻)
        success_threshold = 30.0 
        left_success = left_dist < success_threshold
        right_success = right_dist < success_threshold

        if left_success:
            reward += 15.0
        if right_success:
            reward += 15.0

        terminated = False
        if left_success and right_success:
            reward += 200.0  # 通關大獎
            terminated = True

        truncated = self.current_step >= self.max_steps
        
        self.prev_left_dist = left_dist
        self.prev_right_dist = right_dist

        obs = self._get_obs()
        info = {
            "left_distance": left_dist,
            "right_distance": right_dist,
            "is_success": (left_success and right_success)
        }
        
        return obs, reward, terminated, truncated, info

    def close(self):
        pb.disconnect(physicsClientId=self.physicsClient)