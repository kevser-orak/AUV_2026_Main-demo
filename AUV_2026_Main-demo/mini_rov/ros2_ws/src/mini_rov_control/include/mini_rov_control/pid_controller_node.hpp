// Copyright 2026 Huma AUV

#ifndef MINI_ROV_CONTROL__PID_CONTROLLER_NODE_HPP_
#define MINI_ROV_CONTROL__PID_CONTROLLER_NODE_HPP_

#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "mini_rov_control/pid.hpp"
#include "mini_rov_msgs/msg/rov_status.hpp"

namespace mini_rov_control
{

/// Turns pilot intent plus IMU attitude into a 6-DOF body wrench.
///
/// Translation axes are open loop: with no DVL, no depth sensor and no usable
/// magnetometer there is nothing to close a velocity loop against, so surge /
/// sway / heave are scaled straight through to force. The closed loops are the
/// ones the MPU9250 can actually support:
///
///   * roll and pitch  -> always driven back to level (self-righting assist)
///   * yaw             -> rate command while the pilot is turning, heading hold
///                        the moment they let go
///
/// Heading hold uses gyro-integrated yaw, so it holds a *relative* heading and
/// drifts slowly. That is the honest limit of the sensor suite; it still removes
/// most of the tether-induced weathervaning a pilot has to fight.
class PidControllerNode : public rclcpp::Node
{
public:
  explicit PidControllerNode(const rclcpp::NodeOptions & options);

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void on_status(const mini_rov_msgs::msg::RovStatus::SharedPtr msg);
  void tick();
  void reset_controllers();

  PidGains load_gains(
    const std::string & prefix, double kp, double ki, double kd,
    double deadzone_deg, double limit, bool angular);

  // --- Parameters ---
  bool stabilize_roll_{true};
  bool stabilize_pitch_{true};
  bool hold_heading_{true};
  double roll_setpoint_{0.0};
  double pitch_setpoint_{0.0};
  double yaw_command_deadzone_{0.05};
  double max_surge_force_{30.0};
  double max_sway_force_{30.0};
  double max_heave_force_{30.0};
  double max_yaw_torque_{5.0};
  double imu_timeout_{0.5};

  // --- Controllers ---
  Pid roll_pid_;
  Pid pitch_pid_;
  Pid yaw_pid_;

  // --- State ---
  geometry_msgs::msg::Twist cmd_;
  double roll_{0.0};
  double pitch_{0.0};
  double yaw_{0.0};
  double yaw_hold_setpoint_{0.0};
  bool holding_heading_{false};
  bool have_imu_{false};
  bool armed_{false};
  rclcpp::Time last_imu_time_;
  rclcpp::Time last_tick_time_;
  bool have_last_tick_{false};

  // --- ROS entities ---
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<mini_rov_msgs::msg::RovStatus>::SharedPtr status_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr wrench_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mini_rov_control

#endif  // MINI_ROV_CONTROL__PID_CONTROLLER_NODE_HPP_
