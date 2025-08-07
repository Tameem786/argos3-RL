#ifndef SIMPLE_RL_CONTROLLER_H
#define SIMPLE_RL_CONTROLLER_H

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_proximity_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>
#include <rclcpp/rclcpp.hpp>              // ROS 2 core
#include <geometry_msgs/msg/twist.hpp>    // ROS 2 Twist message
#include <sensor_msgs/msg/laser_scan.hpp> // ROS 2 LaserScan message
#include <geometry_msgs/msg/pose_stamped.hpp> // ROS 2 PoseStamped message

class CSimpleRLController : public argos::CCI_Controller {
public:
   CSimpleRLController();
   virtual ~CSimpleRLController();
   void Init(argos::TConfigurationNode& t_node) override;
   void ControlStep() override;
   void Reset() override;

private:
   argos::CCI_DifferentialSteeringActuator* m_pcWheels;
   argos::CCI_FootBotProximitySensor* m_pcProximity;
   argos::CCI_PositioningSensor* m_pcPosition;
   std::shared_ptr<rclcpp::Node> m_rosNode; // ROS 2 node
   rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr m_scanPub;
   rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_posePub;
   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr m_cmdSub;
   geometry_msgs::msg::Twist m_lastCmd;
   bool m_cmdReceived;
   void CmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
};

REGISTER_CONTROLLER(CSimpleRLController, "rl_controller")
#endif