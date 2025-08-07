from stable_baselines3 import PPO
from nav_footbot_env import NavFootbotEnv
import random
# Create environment
env = NavFootbotEnv()

# Load the trained model
model = PPO.load("ppo_nav_footbot_2", device="cpu")

actions = [
    [0.0, 0.0],
    [0.0, 0.1],
    [0.0, 0.2],
    [0.0, 0.3],
    [0.0, 0.4],
    [0.0, 0.5],
    [0.0, 0.6],
    [0.0, 0.7],
    [0.0, 0.8],
    [0.0, 0.9],
]
# Run the model
obs, _ = env.reset()
for _ in range(1000):
    action, _ = model.predict(obs)
    # action = random.choice(actions)
    
    # Scale actions to reasonable ranges
    scaled_action = [
        float(action[0]),   # linear.x
        float(action[1])   # angular.z
    ]
    
    # print(f"Action: linear.x={scaled_action[0]:.2f}, angular.z={scaled_action[1]:.2f}")
    obs, reward, terminated, truncated, info = env.step(scaled_action)
    
    # Print progress
    print(f"Step: {info['step_count']}, Distance to goal: {info['dist']:.2f}")
    print(f"Reward: {reward}")
    
    if terminated or truncated:
        print("Episode finished!")
        obs, _ = env.reset()

env.close()
