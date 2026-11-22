#pragma once

#include <chrono>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>

#include <ypspur.h>

class IcartDriver : public rclcpp::Node
{
public:
  explicit IcartDriver(const rclcpp::NodeOptions & options);
  ~IcartDriver();

private:
  void init_params();
  void apply_limits();
  void bringup_ypspur();
  void loop();
  void publish_status();
  void publish_odom();

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void restart_callback(const std_msgs::msg::Empty::SharedPtr msg);
  void emergency_callback(const std_msgs::msg::Empty::SharedPtr msg);

  int interval_ms;
  int cmd_vel_timeout_ms;
  double linear_max_vel;
  double linear_max_acc;
  double angular_max_vel;
  double angular_max_acc;
  double p_gain_;
  double i_gain_;
  double d_gain_;
  double drive_yaw_correction_limit_;
  // yaw角速度ローパスの時定数[s]
  static constexpr double YAW_RATE_FILTER_TAU = 0.1;
  double yaw_rate_ = 0.0;
  double yaw_error_integral_ = 0.0;
  double last_yaw_error_ = 0.0;
  std::chrono::steady_clock::time_point last_imu_;
  rclcpp::Time last_imu_stamp_{0, 0, RCL_ROS_TIME};
  std::string odom_frame_id_;
  std::string base_frame_id_;
  bool ypspur_flag_ = false;
  int loop_count_ = 0;
  double last_odom_stamp_ = 0.0;
  bool cmd_vel_active_ = false;
  std::chrono::steady_clock::time_point last_cmd_vel_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr restart_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr emergency_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_ref_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
