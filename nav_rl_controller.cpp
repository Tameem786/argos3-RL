#include "nav_rl_controller.h"
#include <argos3/core/utility/configuration/argos_configuration.h>

CNavRLController::CNavRLController() :
   m_pcWheels(nullptr),
   m_pcProximity(nullptr),
   m_pcPosition(nullptr),
   m_cmdReceived(false),
   m_cmdTimeout(0) {}

CNavRLController::~CNavRLController() {
   rclcpp::shutdown(); // Shutdown ROS 2
}

void CNavRLController::Init(argos::TConfigurationNode& t_node) {
   m_pcWheels = GetActuator<argos::CCI_DifferentialSteeringActuator>("differential_steering");
   m_pcProximity = GetSensor<argos::CCI_FootBotProximitySensor>("footbot_proximity");
   m_pcPosition = GetSensor<argos::CCI_PositioningSensor>("positioning");

   // ROS 2 initialization
   if(!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
   }
   m_rosNode = std::make_shared<rclcpp::Node>("nav_rl_controller");
   m_scanPub = m_rosNode->create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);
   m_posePub = m_rosNode->create_publisher<geometry_msgs::msg::PoseStamped>("/pose", 10);
   m_cmdSub = m_rosNode->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&CNavRLController::CmdCallback, this, std::placeholders::_1));
}

void CNavRLController::ControlStep() {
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

   if(m_cmdReceived) {
      std::cout << "Received command: linear.x=" << m_lastCmd.linear.x 
                << ", angular.z=" << m_lastCmd.angular.z << std::endl;
   }

   // Apply velocities with timeout mechanism
   if(m_cmdReceived && m_cmdTimeout < 50) {  // 50 steps = 5 seconds at 10 ticks/sec
      // Scale the velocities to make the robot move faster
      float linear_scale = 10.0f;  // Adjust this value to control linear speed
      float angular_scale = 10.0f; // Adjust this value to control angular speed
      
      m_pcWheels->SetLinearVelocity(
          m_lastCmd.linear.x * linear_scale, 
          m_lastCmd.angular.z * angular_scale
      );
      m_cmdTimeout++;  // Increment timeout counter
   } else {
      m_pcWheels->SetLinearVelocity(0.0f, 0.0f); // Default: no movement
      m_cmdReceived = false;  // Reset command flag when timeout
      m_cmdTimeout = 0;       // Reset timeout counter
   }
}

void CNavRLController::Reset() {
   m_pcWheels->SetLinearVelocity(0.0f, 0.0f);
}

void CNavRLController::CmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
   m_lastCmd = *msg;
   m_cmdReceived = true;
   m_cmdTimeout = 0;  // Reset timeout when new command is received
}
