#ifndef NAV_RL_CONTROLLER_H
#define NAV_RL_CONTROLLER_H

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_proximity_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace argos;

class CNavRLController : public CCI_Controller {
public:
    CNavRLController();
    virtual ~CNavRLController();
    void Init(TConfigurationNode& t_node) override;
    void ControlStep() override;
    void Reset() override;

private:
    CCI_DifferentialSteeringActuator* m_pcWheels;
    CCI_FootBotProximitySensor* m_pcProximity;
    CCI_PositioningSensor* m_pcPosition;
    std::shared_ptr<rclcpp::Node> m_rosNode;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr m_scanPub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_posePub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr m_cmdSub;
    geometry_msgs::msg::Twist m_lastCmd;
    bool m_cmdReceived;
    int m_cmdTimeout;  // Counter for command timeout
    void CmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
};

REGISTER_CONTROLLER(CNavRLController, "nav_rl_controller")

#endif
