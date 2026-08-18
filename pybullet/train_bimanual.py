from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import CheckpointCallback
from BimanualArmEnv import BimanualArmEnv
# tensorboard --logdir=./tensorboard_logs/ --host=0.0.0.0 --port=6008
# 1. 建立「無 GUI」訓練環境 (訓練速度大約會快 5~10 倍)
env = BimanualArmEnv(render_mode="direct")

# # 2. 設定 Checkpoint（每 20,000 步存檔一次，避免訓練中斷）
# checkpoint_callback = CheckpointCallback(
#     save_freq=20000,
#     save_path="./models/",
#     name_prefix="bimanual_sac"
# )
# 2. 更改每萬步自動備份的資料夾名稱
checkpoint_callback = CheckpointCallback(
    save_freq=20000,
    save_path="./models_v7/",
    name_prefix="bimanual_sac_v7"
    
)


# 3. 初始化 SAC 模型
# policy_kwargs 可以用來調整內部的神經網路深度，預設 [256, 256] 對雙手來說通常很足夠
model = SAC(
    "MlpPolicy",
    env,
    learning_rate=3e-4,
    buffer_size=100000,
    batch_size=256,
    tau=0.005,
    gamma=0.99,
    verbose=1,
    ent_coef=0.01,         # 鎖定低熵，收斂時不再大幅隨機抖動
    tensorboard_log="./tensorboard_logs/"
)



# 4. 開始訓練 45 萬步 (根據需要你可以增加到 50 萬步)
print("開始訓練雙手機器人...")


model.learn(total_timesteps=450000, callback=checkpoint_callback)
# 5. 保存最終模型
model.save("bimanual_robot_final_v7")
env.close()
print("訓練完成且模型已儲存！")