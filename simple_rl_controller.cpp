#include "simple_rl_controller.h"
#include <argos3/core/utility/configuration/argos_configuration.h>

CSimpleRLController::CSimpleRLController() :
   m_pcWheels(nullptr),
   m_pcProximity(nullptr),
   m_pcPosition(nullptr),
   m_cmdReceived(false) {}

CSimpleRLController::~CSimpleRLController() {
   rclcpp::shutdown(); // Shutdown ROS 2
}

void CSimpleRLController::Init(argos::TConfigurationNode& t_node) {
   m_pcWheels = GetActuator<argos::CCI_DifferentialSteeringActuator>("differential_steering");
   m_pcProximity = GetSensor<argos::CCI_FootBotProximitySensor>("footbot_proximity");
   m_pcPosition = GetSensor<argos::CCI_PositioningSensor>("positioning");

   // ROS 2 initialization
   if(!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
   }
   m_rosNode = std::make_shared<rclcpp::Node>("footbot_rl_controller");
   m_scanPub = m_rosNode->create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);
   m_posePub = m_rosNode->create_publisher<geometry_msgs::msg::PoseStamped>("/pose", 10);
   m_cmdSub = m_rosNode->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&CSimpleRLController::CmdCallback, this, std::placeholders::_1));
}

void CSimpleRLController::ControlStep() {
   // Publish sensor data
   auto scan = sensor_msgs::msg::LaserScan();
   scan.header.stamp = m_rosNode->get_clock()->now();
   scan.header.frame_id = "base_link";
   scan.angle_min = -M_PI;
   scan.angle_max = M_PI;
   scan.angle_increment = 2 * M_PI / 24;
   scan.range_min = 0.0;
   scan.range_max = 0.3;
   const argos::CCI_FootBotProximitySensor::TReadings& readings = m_pcProximity->GetReadings();
   scan.ranges.resize(24);
   for(size_t i = 0; i < 24; ++i) {
      scan.ranges[i] = readings[i].Value;
   }
   m_scanPub->publish(scan);

   auto pose = geometry_msgs::msg::PoseStamped();
   pose.header.stamp = m_rosNode->get_clock()->now();
   pose.header.frame_id = "world";
   const argos::CVector3& pos = m_pcPosition->GetReading().Position;
   pose.pose.position.x = pos.GetX();
   pose.pose.position.y = pos.GetY();
   pose.pose.position.z = pos.GetZ();
   const argos::CQuaternion& orient = m_pcPosition->GetReading().Orientation;
   pose.pose.orientation.x = orient.GetX();
   pose.pose.orientation.y = orient.GetY();
   pose.pose.orientation.z = orient.GetZ();
   pose.pose.orientation.w = orient.GetW();
   m_posePub->publish(pose);

   // Process ROS 2 callbacks
   rclcpp::spin_some(m_rosNode);

   // Apply velocities
   if(m_cmdReceived) {
      m_pcWheels->SetLinearVelocity(m_lastCmd.linear.x, m_lastCmd.angular.z);
      m_cmdReceived = false;
   } else {
      m_pcWheels->SetLinearVelocity(0.0f, 0.0f); // Default: no movement
   }
}

void CSimpleRLController::Reset() {
   m_pcWheels->SetLinearVelocity(0.0f, 0.0f);
}

void CSimpleRLController::CmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
   m_lastCmd = *msg;
   m_cmdReceived = true;
}