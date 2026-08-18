import time
from stable_baselines3 import SAC
from BimanualArmEnv import BimanualArmEnv

# 1. 開啟具有視覺化 GUI 的環境
env = BimanualArmEnv(render_mode="human")

# 2. 載入你訓練好的神經網絡權重
model = SAC.load("bimanual_robot_final_v7", env=env)

print("開始測試模型...")
obs, info = env.reset()

for episode in range(8): # 測試    8 輪
    print(f"--- 測試回合 {episode + 1} ---")
    terminated = False
    truncated = False
    
    while not (terminated or truncated):
        # 讓模型預測下一步關節動作
        action, _states = model.predict(obs, deterministic=True)
        
        # 執行動作並取得新狀態
        obs, reward, terminated, truncated, info = env.step(action)
        
        # 打印當前誤差
        print(f"步數: {env.current_step} | 左手誤差: {info['left_distance']:.1f} mm | 右手誤差: {info['right_distance']:.1f} mm", end="\r")
        
        # 控制畫面刷新頻率 (50Hz)
        time.sleep(0.02)
        
    if info["is_success"]:
        print("\n[成功] 雙手皆順利抵達目標點！")
    else:
        print("\n[超時] 未能在時限內到達目標。")
        
    obs, info = env.reset()

env.close()