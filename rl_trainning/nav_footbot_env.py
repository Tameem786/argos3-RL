import gymnasium as gym
from gymnasium import spaces
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped

class NavFootbotEnv(gym.Env):
    def __init__(self):
        # Initialize ROS 2 node
        if not rclpy.ok():
            rclpy.init()
        self.node = Node("nav_rl_node")
        self.vel_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.scan_sub = self.node.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.pose_sub = self.node.create_subscription(PoseStamped, "/pose", self.pose_callback, 10)

        # Define observation and action spaces
        # 24 proximity sensors + 2D position + 2D goal position
        self.observation_space = spaces.Box(low=0, high=1, shape=(24 + 4,), dtype=np.float32)
        self.action_space = spaces.Box(low=-50, high=50, shape=(2,), dtype=np.float32)  # Linear x, Angular z

        # State variables
        self.proximity = np.zeros(24)
        self.position = np.zeros(2)
        self.goal_position = np.array([2.0, 2.0])  # Goal at (2,2)
        self.step_count = 0
        self.current_distance = float('inf')

    def scan_callback(self, msg):
        # Normalize proximity readings to [0, 1]
        self.proximity = np.array(msg.ranges) / msg.range_max

    def pose_callback(self, msg):
        self.position = np.array([msg.pose.position.x, msg.pose.position.y])

    def step(self, action):
        # Scale actions to reasonable ranges
        msg = Twist()
        msg.linear.x = float(action[0])
        msg.angular.z = float(action[1])
        self.vel_pub.publish(msg)

        # Process ROS 2 callbacks
        rclpy.spin_once(self.node, timeout_sec=0.1)

        # Create observation
        obs = np.concatenate([self.proximity, self.position, self.goal_position])

        # Calculate distance to goal
        dist = np.linalg.norm(self.position - self.goal_position)
        
        # Calculate reward
        collision_penalty = -5.0 if np.max(self.proximity) > 0.25 else 0.0
        # reward = -dist * 0.1 + collision_penalty + 0.1
        reward = 0.0
        # if dist < self.current_distance:
        #     reward = 0.5
        #     self.current_distance = dist
        # else:
        #     reward = -0.2
        
        goal_reached = False
        if np.allclose(self.position, self.goal_position, atol=0.1):
            reward = 5.0
            goal_reached = True
        elif dist < self.current_distance:
            reward = 0.5
            self.current_distance = dist
        else:
            reward = -0.2
        

        

        # Check termination conditions
        terminated = dist < 0.3 or goal_reached # Close enough to goal
        self.step_count += 1
        truncated = self.step_count >= 100000  # Max steps

        info = {
            "step_count": self.step_count,
            "dist": dist,
            "position": self.position.tolist(),
            "goal_position": self.goal_position.tolist()
        }

        return obs, reward, terminated, truncated, info

    def reset(self, seed=None, options=None):
        # Reset ROS 2 node
        if not rclpy.ok():
            rclpy.init()
            self.node = Node("nav_rl_node")
            self.vel_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
            self.scan_sub = self.node.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
            self.pose_sub = self.node.create_subscription(PoseStamped, "/pose", self.pose_callback, 10)

        # Reset state variables
        self.proximity = np.zeros(24)
        self.position = np.zeros(2)
        self.goal_position = np.array([2.0, 2.0])  # Reset goal position
        self.step_count = 0

        # Wait for initial sensor readings
        rclpy.spin_once(self.node, timeout_sec=1.0)

        # Create initial observation
        obs = np.concatenate([self.proximity, self.position, self.goal_position])

        return obs, {}

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
