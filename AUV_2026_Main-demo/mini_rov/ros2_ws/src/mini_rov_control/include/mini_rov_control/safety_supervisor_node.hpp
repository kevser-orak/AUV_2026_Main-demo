// Copyright 2026 Huma AUV

#ifndef MINI_ROV_CONTROL__SAFETY_SUPERVISOR_NODE_HPP_
#define MINI_ROV_CONTROL__SAFETY_SUPERVISOR_NODE_HPP_

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

#include "mini_rov_msgs/msg/rov_status.hpp"
#include "mini_rov_msgs/msg/stm_telemetry.hpp"

namespace mini_rov_control
{

/// Owns the arm state and every watchdog on the vehicle.
///
/// It is the only node allowed to say "armed". Everything downstream simply
/// obeys, which keeps the safety argument to a single file rather than spread
/// across the control chain.
///
/// Inputs : /mini_rov/cmd_vel      pilot intent forwarded by the Jetson
///          /mini_rov/arm          operator arm request (latched Bool)
///          /mini_rov/estop        emergency stop (latching until re-armed)
///          /mini_rov/stm32/telemetry, /mini_rov/imu/data   liveness sources
/// Outputs: /mini_rov/cmd_vel/safe sanitised, rate-regulated pilot command
///          /mini_rov/status       RovStatus at `status_rate_hz`
class SafetySupervisorNode : public rclcpp::Node
{
public:
  explicit SafetySupervisorNode(const rclcpp::NodeOptions & options);

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void on_arm(const std_msgs::msg::Bool::SharedPtr msg);
  void on_estop(const std_msgs::msg::Bool::SharedPtr msg);
  void on_telemetry(const mini_rov_msgs::msg::StmTelemetry::SharedPtr msg);
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void tick();

  /// Seconds since `stamp`, or -1.0 if the event never happened.
  double age_of(const rclcpp::Time & stamp, bool seen) const;

  // --- Parameters ---
  double pilot_timeout_{0.5};
  double stm32_timeout_{1.0};
  double imu_timeout_{1.0};
  bool require_imu_{false};
  double max_linear_{1.0};
  double max_angular_{1.0};

  // --- State ---
  geometry_msgs::msg::Twist last_cmd_;
  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_telemetry_time_;
  rclcpp::Time last_imu_time_;
  bool seen_cmd_{false};
  bool seen_telemetry_{false};
  bool seen_imu_{false};
  bool arm_requested_{false};
  bool estop_latched_{false};
  bool was_armed_{false};
  uint8_t last_failsafe_{0};

  // --- ROS entities ---
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<mini_rov_msgs::msg::StmTelemetry>::SharedPtr telemetry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_cmd_pub_;
  rclcpp::Publisher<mini_rov_msgs::msg::RovStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mini_rov_control

#endif  // MINI_ROV_CONTROL__SAFETY_SUPERVISOR_NODE_HPP_
