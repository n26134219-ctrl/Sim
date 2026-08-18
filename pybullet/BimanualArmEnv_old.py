import sys
import os

# 將當前檔案所在的目錄加入 Python 搜尋路徑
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

# 導入你寫好的 Robot 類別
import Robot

class BimanualArmEnv(gym.Env):
    metadata = {"render_modes": ["human", "direct"]}
    def __init__(self, render_mode="direct"):
        super(BimanualArmEnv, self).__init__()
        self.render_mode = render_mode
        
        # --- 根據實體馬達實際允許角度 (+/-100度 ≒ +/-1.75 rad) ---
        lim_100deg = 100.0 * np.pi / 180.0
        lim_10deg = 10.0 * np.pi / 180.0
        
        self.left_joint_min = np.array([-np.pi, -lim_100deg, -lim_100deg, -np.pi, -lim_100deg, -np.pi])
        self.left_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
        
        self.right_joint_min = np.array([-np.pi, -lim_100deg, -np.pi/2, -np.pi, -lim_100deg, -np.pi])
        self.right_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
        
        self.action_space = spaces.Box(
            low=-0.05, high=0.05, shape=(12,), dtype=np.float32
        )
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(30,), dtype=np.float32
        )
        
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
        
        # 關鍵紀錄：記錄上一步的距離，用來計算進步/退步
        self.prev_left_dist = None
        self.prev_right_dist = None
    # def __init__(self, render_mode="direct"):
    #     super(BimanualArmEnv, self).__init__()
    #     self.render_mode = render_mode
    #     # --- 定義雙手 6 個關節的角度極限 (rad) ---
    #     lim_100deg = 100.0 * np.pi / 180.0  # 約 1.745 rad
    #     lim_10deg = 10.0 * np.pi / 180.0    # 約 0.1745 rad
    #     # 建議比 URDF 物理極限稍微縮小一點點 (作為安全緩衝區)
    #     self.left_joint_min = np.array([-np.pi, -lim_100deg, -lim_100deg, -np.pi, -lim_100deg, -np.pi])
    #     self.left_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
        
    #     self.right_joint_min = np.array([-np.pi, -lim_100deg, -np.pi/2, -np.pi, -lim_100deg, -np.pi])
    #     self.right_joint_max = np.array([ np.pi,  lim_100deg,  np.pi*3/4+lim_10deg,  np.pi,  lim_100deg,  np.pi])
    #     # --- 1. 定義動作空間 (Action Space) ---
    #     # 雙手共 12 個關節，我們控制的是每個關節的角度增量 (弧度)
    #     # 範圍限制在 -0.05 ~ 0.05 弧度之間 (避免動作過於劇烈)
    #     self.action_space = spaces.Box(
    #         low=-0.05, high=0.05, shape=(12,), dtype=np.float32
    #     )
        
    #     # # --- 2. 定義狀態空間 (Observation Space) ---
    #     # # 移除了末端世界座標的齊次項，總維度回到 6 + 6 + 3 + 3 + 3 + 3 = 24 維
    #     # self.observation_space = spaces.Box(
    #     #     low=-np.inf, high=np.inf, shape=(24,), dtype=np.float32
    #     # )
    #     # 12 關節 + 6 末端位置 + 6 目標位置 + 6 相對距離向量 = 30 維
    #     self.observation_space = spaces.Box(
    #         low=-np.inf, high=np.inf, shape=(30,), dtype=np.float32
    #     )
    #     # --- 3. 初始化 PyBullet 模擬環境 ---
    #     if self.render_mode == "human":
    #         self.physicsClient = pb.connect(pb.GUI, options='--background_color_red=0.0 --background_color_green=0.66 --background_color_blue=0.66')
    #     else:
    #         self.physicsClient = pb.connect(pb.DIRECT) # 訓練時用 DIRECT 速度極快
            
    #     pb.setGravity(0, 0, 0)
    #     pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    #     self.planeId = pb.loadURDF("plane.urdf")
        
    #     # 載入你的機器人 URDF (路徑與起點設定與你 simulator.py 相同)
    #     self.chest_position = 1.1
    #     self.StartPos = [0, 0, self.chest_position]
    #     self.StartOrientation = pb.getQuaternionFromEuler([0, 0, 0])
        
    #     # 讀取你的全身 URDF (請確保此路徑與你本地電腦一致，或改成相對路徑)
    #     self.urdf_path = '/home/aiRobots/Software/pybullet/全身URDF_第二版20250923.SLDASM/urdf/全身URDF_第二版20250923.SLDASM.urdf'
    #     self.RobotId = pb.loadURDF(self.urdf_path, self.StartPos, self.StartOrientation, useFixedBase=True)
        
    #     # 宣告機器人核心控制器
    #     self.Nova_Robot = Robot.Robot()
        
    #     # 建立兩個視覺化小盒子（代表左右手的目標位置）
    #     self.left_box_id = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.015, 0.015, 0.015], rgbaColor=[0, 0, 0, 0.8])  # 黑色
    #     self.right_box_id = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.015, 0.015, 0.015], rgbaColor=[1, 0, 0, 0.8]) # 紅色
    #     self.left_target_visual = None
    #     self.right_target_visual = None

    #     self.max_steps = 350  # 每一輪訓練最多允許跑 350 步
    #     self.current_step = 0
        
    #     # 儲存目標點 (世界座標，單位: mm)
    #     self.left_target_world = np.zeros(3)
    #     self.right_target_world = np.zeros(3)

    # def reset(self, seed=None, options=None):
    #     super().reset(seed=seed)
    #     self.current_step = 0
        
    #     # --- 1. 重置機器人到初始姿勢 ---
    #     right_ini_ang = np.array([-3.47893164, -2.18037179,  3.41286134,  3.14146773,  1.23196564,  2.8003281])
    #     for i in range(0, 6):
    #         pb.resetJointState(self.RobotId, jointIndex=i, targetValue=self.Nova_Robot.initial_angle[i])
    #         pb.resetJointState(self.RobotId, jointIndex=i+6, targetValue=right_ini_ang[i])
            
    #     self._update_robot_state()
        
    #     # --- 2. 隨機產生雙手可達的目標位置 (單位: mm) ---
    #     # 準備帶入 check_position_workspace 的預設姿態與類型
    #     default_ori_left = np.array([-180, 0, 0])
    #     default_ori_right = np.array([0, 180, 0])
    #     default_type = "side"
        
    #     # 隨機採樣目標點
    #     candidate_left = np.random.uniform(low=[280, 50, -150], high=[550, 180, 80])
    #     candidate_right = np.random.uniform(low=[280, -180, -150], high=[550, -50, 80])

    #     # 透過 Robot.py 的 check_position_workspace 進行工作空間修正與驗證
    #     # 注意：此函數會回傳 (adjusted_pos, adjusted_ori, adjusted_ptype)
    #     valid_left_pos, _, _ = self.Nova_Robot.check_position_workspace(
    #         candidate_left, default_ori_left, default_type, arm="left"
    #     )
    #     valid_right_pos, _, _ = self.Nova_Robot.check_position_workspace(
    #         candidate_right, default_ori_right, default_type, arm="right"
    #     )
        
        
    #     # self.left_target_world 存的是純粹的「胸口系 mm 座標」
    #     self.left_target_world = valid_left_pos
    #     self.right_target_world = valid_right_pos
    #     # 3. 只有畫在 PyBullet 畫面時，跟你的 add_object 一樣：除以 1000 + chest_position
    #     if self.left_target_visual is not None:
    #         pb.removeBody(self.left_target_visual)
    #         pb.removeBody(self.right_target_visual)
            
    #     self.left_target_visual = pb.createMultiBody(
    #         baseMass=0,
    #         baseVisualShapeIndex=self.left_box_id,
    #         basePosition=[
    #             self.left_target_world[0] / 1000.0, 
    #             self.left_target_world[1] / 1000.0, 
    #             (self.left_target_world[2] / 1000.0) + self.chest_position
    #         ]
    #     )
    #     self.right_target_visual = pb.createMultiBody(
    #         baseMass=0,
    #         baseVisualShapeIndex=self.right_box_id,
    #         basePosition=[
    #             self.right_target_world[0] / 1000.0, 
    #             self.right_target_world[1] / 1000.0, 
    #             (self.right_target_world[2] / 1000.0) + self.chest_position
    #         ]
    #     )
        
    #     obs = self._get_obs()
    #     return obs, {}
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.current_step = 0
        
        for i in range(0, 6):
            pb.resetJointState(self.RobotId, jointIndex=i, targetValue=self.Nova_Robot.initial_angle[i])
            pb.resetJointState(self.RobotId, jointIndex=i+6, targetValue=self.Nova_Robot.initial_angle[i])
            
        self._update_robot_state()
        
        default_ori_left = np.array([-180, 0, 0])
        default_ori_right = np.array([0, 180, 0])
        default_type = "side"
        
        candidate_left = np.random.uniform(low=[300, 50, -150], high=[550, 200, 80])
        candidate_right = np.random.uniform(low=[300, -200, -150], high=[550, -50, 80])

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
        
        # 初始化上一步距離
        left_xyz = self.Nova_Robot.left_world_pos[:3]
        right_xyz = self.Nova_Robot.right_world_pos[:3]
        self.prev_left_dist = np.linalg.norm(self.left_target_world - left_xyz)
        self.prev_right_dist = np.linalg.norm(self.right_target_world - right_xyz)
        
        obs = self._get_obs()
        return obs, {}

    def _update_robot_state(self):
        """讀取 PyBullet 當前的關節狀態，並同步更新至 Nova_Robot 控制器中"""
        for i in range(0, 6):
            self.Nova_Robot.left_arm.set_motor_angles(i, pb.getJointState(self.RobotId, i)[0])
            self.Nova_Robot.right_arm.set_motor_angles(i, pb.getJointState(self.RobotId, i+6)[0])
        
        self.Nova_Robot.left_arm.set_delta_angle(self.Nova_Robot.left_arm.motor_angles)
        self.Nova_Robot.right_arm.set_delta_angle(self.Nova_Robot.right_arm.motor_angles)
        self.Nova_Robot.update_robot_pose()

    def _get_obs(self):
        # 1. 關節角度除以 pi -> 縮放至 [-1.0, 1.0] 左右
        left_angles = self.Nova_Robot.left_arm.motor_angles / np.pi
        right_angles = self.Nova_Robot.right_arm.motor_angles / np.pi
        
        # 2. 末端與目標座標除以 1000.0 (mm -> m) -> 縮放至 [-0.7, 0.7] 左右
        left_pos_m = self.Nova_Robot.left_world_pos[:3] / 1000.0
        right_pos_m = self.Nova_Robot.right_world_pos[:3] / 1000.0
        
        left_target_m = self.left_target_world / 1000.0
        right_target_m = self.right_target_world / 1000.0
        
        # 4. 關鍵亮點：相對位移向量 (目標 - 當前位置)
        # 這給予神經網路最直接的方向導引！
        left_rel_m = left_target_m - left_pos_m
        right_rel_m = right_target_m - right_pos_m

        # 拼接 30 維向量
        return np.concatenate([
            left_angles, right_angles, 
            left_pos_m, right_pos_m, 
            left_target_m, right_target_m,
            left_rel_m, right_rel_m
        ]).astype(np.float32)
    
    # def step(self, action):
    #     self.current_step += 1
        
    #     # 1. 執行 Action 增量
    #     left_action = action[:6]
    #     right_action = action[6:]
        
    #     raw_left_angles = self.Nova_Robot.left_arm.motor_angles + left_action
    #     raw_right_angles = self.Nova_Robot.right_arm.motor_angles + right_action
        
    #     # 硬限制 (Clip) 確保 100% 在 +/- 100 度實體安全範圍內
    #     new_left_angles = np.clip(raw_left_angles, self.left_joint_min, self.left_joint_max)
    #     new_right_angles = np.clip(raw_right_angles, self.right_joint_min, self.right_joint_max)
        
    #     for i in range(6):
    #         pb.setJointMotorControl2(
    #             self.RobotId, jointIndex=i,
    #             controlMode=pb.POSITION_CONTROL, targetPosition=new_left_angles[i], force=1500
    #         )
    #         pb.setJointMotorControl2(
    #             self.RobotId, jointIndex=i+6,
    #             controlMode=pb.POSITION_CONTROL, targetPosition=new_right_angles[i], force=1500
    #         )
            
    #     pb.stepSimulation()
    #     self._update_robot_state()
        
    #     # 2. 計算雙手末端與目標距離 (mm)
    #     left_current_xyz = self.Nova_Robot.left_world_pos[:3]
    #     right_current_xyz = self.Nova_Robot.right_world_pos[:3]

    #     left_dist = np.linalg.norm(self.left_target_world - left_current_xyz)
    #     right_dist = np.linalg.norm(self.right_target_world - right_current_xyz)

    #     # 3. 設計 Reward
    #     r_dist = -(left_dist + right_dist) / 100.0  # 基礎距離懲罰
        
    #     # Exponential 近距離引力 (提升涵蓋範圍)
    #     r_close_left = 5.0 * np.exp(-left_dist / 100.0)
    #     r_close_right = 5.0 * np.exp(-right_dist / 100.0)

    #     # 觸邊微量懲罰 (避免卡死邊界)
    #     left_clipped = np.abs(raw_left_angles - new_left_angles) > 1e-4
    #     right_clipped = np.abs(raw_right_angles - new_right_angles) > 1e-4
    #     r_joint_limit = -0.1 * (np.sum(left_clipped) + np.sum(right_clipped))

    #     reward = r_dist + r_close_left + r_close_right + r_joint_limit

    #     # 4. 單手與雙手通關獎勵機制 (解決單手被拖累問題)
    #     success_threshold = 25.0  # 25mm
    #     left_success = left_dist < success_threshold
    #     right_success = right_dist < success_threshold
        
    #     if left_success:
    #         reward += 10.0   # 左手獨立到位獎勵
    #     if right_success:
    #         reward += 10.0   # 右手獨立到位獎勵

    #     terminated = False
    #     if left_success and right_success:
    #         reward += 150.0  # 雙手同時到位大獎
    #         terminated = True

    #     truncated = self.current_step >= self.max_steps
        
    #     obs = self._get_obs()
    #     info = {
    #         "left_distance": left_dist,
    #         "right_distance": right_dist,
    #         "is_success": (left_success and right_success)
    #     }
        
    #     return obs, reward, terminated, truncated, info
    def step(self, action):
        self.current_step += 1
        
        left_action = action[:6]
        right_action = action[6:]
        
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
        
        left_current_xyz = self.Nova_Robot.left_world_pos[:3]
        right_current_xyz = self.Nova_Robot.right_world_pos[:3]

        left_dist = np.linalg.norm(self.left_target_world - left_current_xyz)
        right_dist = np.linalg.norm(self.right_target_world - right_current_xyz)

        r_dist = -(left_dist + right_dist) / 100.0
        r_close_left = 3.0 * np.exp(-left_dist / 80.0)
        r_close_right = 3.0 * np.exp(-right_dist / 80.0)

        r_action_penalty = -0.5 * np.sum(np.square(action))

        # 35mm 門檻
        success_threshold = 35.0 
        left_success = left_dist < success_threshold
        right_success = right_dist < success_threshold

        r_hold_left = 3.0 * np.exp(-np.linalg.norm(left_action) / 0.01) if left_success else 0.0
        r_hold_right = 3.0 * np.exp(-np.linalg.norm(right_action) / 0.01) if right_success else 0.0

        left_clipped = np.abs(raw_left_angles - new_left_angles) > 1e-4
        right_clipped = np.abs(raw_right_angles - new_right_angles) > 1e-4
        r_joint_limit = -0.1 * (np.sum(left_clipped) + np.sum(right_clipped))

        reward = r_dist + r_close_left + r_close_right + r_action_penalty + r_hold_left + r_hold_right + r_joint_limit

        if left_success:
            reward += 10.0
        if right_success:
            reward += 10.0

        terminated = False
        # 雙手皆進入 35mm，或總誤差小於 60mm 即視為通關
        if (left_success and right_success) or ((left_dist + right_dist) < 60.0):
            reward += 200.0
            terminated = True

        truncated = self.current_step >= self.max_steps
        
        obs = self._get_obs()
        info = {
            "left_distance": left_dist,
            "right_distance": right_dist,
            "is_success": (left_success and right_success)
        }
        
        return obs, reward, terminated, truncated, info
    def close(self):
        pb.disconnect(physicsClientId=self.physicsClient)