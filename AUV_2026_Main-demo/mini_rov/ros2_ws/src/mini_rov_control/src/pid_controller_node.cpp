// Copyright 2026 Huma AUV

#include "mini_rov_control/pid_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <rclcpp_components/register_node_macro.hpp>

namespace mini_rov_control
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;

/// Extract roll/pitch/yaw (ZYX) from a quaternion.
void quaternion_to_rpy(
  double w, double x, double y, double z, double & roll, double & pitch, double & yaw)
{
  roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));

  const double sinp = 2.0 * (w * y - z * x);
  pitch = std::abs(sinp) >= 1.0 ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

  yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
}  // namespace

PidGains PidControllerNode::load_gains(
  const std::string & prefix, double kp, double ki, double kd,
  double deadzone_deg, double limit, bool angular)
{
  PidGains gains;
  gains.kp = declare_parameter<double>(prefix + ".kp", kp);
  gains.ki = declare_parameter<double>(prefix + ".ki", ki);
  gains.kd = declare_parameter<double>(prefix + ".kd", kd);
  gains.deadzone = declare_parameter<double>(prefix + ".deadzone_deg", deadzone_deg) * kDegToRad;
  gains.output_limit = declare_parameter<double>(prefix + ".output_limit", limit);
  gains.integral_limit = declare_parameter<double>(prefix + ".integral_limit", 0.0);
  gains.angular = angular;
  return gains;
}

PidControllerNode::PidControllerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("pid_controller", options)
{
  stabilize_roll_ = declare_parameter<bool>("stabilize_roll", true);
  stabilize_pitch_ = declare_parameter<bool>("stabilize_pitch", true);
  hold_heading_ = declare_parameter<bool>("hold_heading", true);
  roll_setpoint_ = declare_parameter<double>("roll_setpoint_deg", 0.0) * kDegToRad;
  pitch_setpoint_ = declare_parameter<double>("pitch_setpoint_deg", 0.0) * kDegToRad;
  yaw_command_deadzone_ = declare_parameter<double>("yaw_command_deadzone", 0.05);
  max_surge_force_ = declare_parameter<double>("max_surge_force", 30.0);
  max_sway_force_ = declare_parameter<double>("max_sway_force", 30.0);
  max_heave_force_ = declare_parameter<double>("max_heave_force", 30.0);
  max_yaw_torque_ = declare_parameter<double>("max_yaw_torque", 5.0);
  imu_timeout_ = declare_parameter<double>("imu_timeout", 0.5);

  const double rate_hz = declare_parameter<double>("control_rate_hz", 50.0);

  roll_pid_.set_gains(load_gains("roll", 2.0, 0.05, 0.5, 2.0, 5.0, true));
  pitch_pid_.set_gains(load_gains("pitch", 2.0, 0.05, 0.5, 2.0, 5.0, true));
  yaw_pid_.set_gains(load_gains("yaw", 3.0, 0.10, 0.8, 2.0, 5.0, true));

  const auto qos = rclcpp::QoS(10);
  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/mini_rov/cmd_vel/safe", qos,
    std::bind(&PidControllerNode::on_cmd_vel, this, std::placeholders::_1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/mini_rov/mpu9250/data", qos,
    std::bind(&PidControllerNode::on_imu, this, std::placeholders::_1));
  status_sub_ = create_subscription<mini_rov_msgs::msg::RovStatus>(
    "/mini_rov/status", rclcpp::QoS(10),
    std::bind(&PidControllerNode::on_status, this, std::placeholders::_1));

  wrench_pub_ = create_publisher<geometry_msgs::msg::Wrench>("/mini_rov/control/wrench", qos);

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz)),
    std::bind(&PidControllerNode::tick, this));

  RCLCPP_INFO(
    get_logger(), "PID controller up at %.0f Hz (roll:%s pitch:%s heading-hold:%s)",
    rate_hz, stabilize_roll_ ? "on" : "off",
    stabilize_pitch_ ? "on" : "off", hold_heading_ ? "on" : "off");
}

void PidControllerNode::on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  cmd_ = *msg;
}

void PidControllerNode::on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  // orientation_covariance[0] < 0 is the ROS convention for "no orientation".
  if (msg->orientation_covariance[0] < 0.0) {
    return;
  }
  quaternion_to_rpy(
    msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z,
    roll_, pitch_, yaw_);
  last_imu_time_ = now();
  have_imu_ = true;
}

void PidControllerNode::on_status(const mini_rov_msgs::msg::RovStatus::SharedPtr msg)
{
  if (armed_ && !msg->armed) {
    // Dump accumulated integral so a re-arm does not start with a kick.
    reset_controllers();
  }
  armed_ = msg->armed;
}

void PidControllerNode::reset_controllers()
{
  roll_pid_.reset();
  pitch_pid_.reset();
  yaw_pid_.reset();
  holding_heading_ = false;
}

void PidControllerNode::tick()
{
  const auto stamp = now();
  double dt = 0.0;
  if (have_last_tick_) {
    dt = (stamp - last_tick_time_).seconds();
  }
  last_tick_time_ = stamp;
  have_last_tick_ = true;
  if (dt <= 0.0 || dt > 0.5) {
    return;  // first tick, or a scheduling gap too large to differentiate across
  }

  geometry_msgs::msg::Wrench wrench;

  if (!armed_) {
    reset_controllers();
    wrench_pub_->publish(wrench);  // all zeros
    return;
  }

  // --- Open-loop translation ---
  wrench.force.x = cmd_.linear.x * max_surge_force_;
  wrench.force.y = cmd_.linear.y * max_sway_force_;
  wrench.force.z = cmd_.linear.z * max_heave_force_;

  const bool imu_fresh = have_imu_ && (stamp - last_imu_time_).seconds() <= imu_timeout_;
  if (!imu_fresh) {
    // No attitude: fall back to pure pass-through so the pilot keeps control,
    // and say so loudly rather than silently dropping stabilisation.
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "IMU stale - stabilisation disabled, passing pilot commands straight through");
    reset_controllers();
    wrench.torque.x = cmd_.angular.x * max_yaw_torque_;
    wrench.torque.y = cmd_.angular.y * max_yaw_torque_;
    wrench.torque.z = cmd_.angular.z * max_yaw_torque_;
    wrench_pub_->publish(wrench);
    return;
  }

  // --- Roll / pitch levelling ---
  wrench.torque.x = stabilize_roll_ ?
    roll_pid_.compute(roll_setpoint_ - roll_, dt) :
    cmd_.angular.x * max_yaw_torque_;
  wrench.torque.y = stabilize_pitch_ ?
    pitch_pid_.compute(pitch_setpoint_ - pitch_, dt) :
    cmd_.angular.y * max_yaw_torque_;

  // --- Yaw: rate command while turning, hold heading when released ---
  const double yaw_demand = cmd_.angular.z;
  if (!hold_heading_ || std::abs(yaw_demand) > yaw_command_deadzone_) {
    wrench.torque.z = yaw_demand * max_yaw_torque_;
    // Keep re-latching the setpoint while the pilot turns so the hold engages
    // at wherever they stopped, not at where they started.
    yaw_hold_setpoint_ = yaw_;
    holding_heading_ = false;
    yaw_pid_.reset();
  } else {
    if (!holding_heading_) {
      yaw_hold_setpoint_ = yaw_;
      holding_heading_ = true;
    }
    wrench.torque.z = yaw_pid_.compute(yaw_hold_setpoint_ - yaw_, dt);
  }

  wrench_pub_->publish(wrench);
}

}  // namespace mini_rov_control

RCLCPP_COMPONENTS_REGISTER_NODE(mini_rov_control::PidControllerNode)
