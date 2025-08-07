import gymnasium as gym
import numpy as np
from stable_baselines3 import PPO
from nav_footbot_env import NavFootbotEnv

# Create environment
env = NavFootbotEnv()

# Create and train the model
model = PPO(
    "MlpPolicy",
    env,
    verbose=1,
    device="cpu",
    learning_rate=0.0003,
    n_steps=2048,
    batch_size=64,
    n_epochs=10,
    gamma=0.99,
    gae_lambda=0.95,
    clip_range=0.2,
    ent_coef=0.0,
    vf_coef=0.5,
    max_grad_norm=0.5
)

# Train the model
model.learn(total_timesteps=1000000, progress_bar=True)

# Save the model
model.save("ppo_nav_footbot_2")

# Test the trained model
# obs, _ = env.reset()
# for _ in range(1000):
#     action, _ = model.predict(obs)
#     obs, reward, terminated, truncated, info = env.step(action)
#     if terminated or truncated:
#         obs, _ = env.reset()

env.close()
