// Copyright 2026 Huma AUV

#ifndef MINI_ROV_HW__STM32_BRIDGE_NODE_HPP_
#define MINI_ROV_HW__STM32_BRIDGE_NODE_HPP_

#include <array>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>

#include "mini_rov_hw/serial_port.hpp"
#include "mini_rov_hw/stm32_protocol.hpp"
#include "mini_rov_msgs/msg/stm_telemetry.hpp"
#include "mini_rov_msgs/msg/thruster_command.hpp"

namespace mini_rov_hw
{

/// Bidirectional UART bridge between the Pi and the STM32F103.
///
/// Downlink : /mini_rov/thrusters/cmd -> MSG_ID_MOTOR_CMD at `tx_rate_hz`
/// Uplink   : MSG_ID_TELEMETRY  -> /mini_rov/stm32/telemetry
///            MSG_ID_BATTERY_RES -> /mini_rov/battery
///
/// The node re-sends the most recent thruster command on every TX tick rather
/// than only on receipt, because the firmware's 1 s failsafe is fed by *frame
/// arrival*, not by command changes. A pilot holding the stick still must keep
/// the link visibly alive.
class Stm32BridgeNode : public rclcpp::Node
{
public:
  explicit Stm32BridgeNode(const rclcpp::NodeOptions & options);

private:
  void on_thruster_cmd(const mini_rov_msgs::msg::ThrusterCommand::SharedPtr msg);
  void tx_tick();
  void rx_tick();
  void battery_tick();

  void handle_frame(const stm32::Frame & frame);
  bool ensure_port_open();
  void publish_battery(const stm32::BatteryPayload & payload);

  // --- Parameters ---
  std::string port_;
  int baudrate_{115200};
  double command_timeout_{0.3};
  double startup_delay_{4.0};
  bool cells_are_cumulative_{true};
  double cell_full_v_{4.20};
  double cell_empty_v_{3.30};

  // --- Serial state ---
  SerialPort serial_;
  stm32::FrameParser parser_;
  rclcpp::Time port_ready_time_;
  rclcpp::Time last_reopen_attempt_;
  bool warned_port_closed_{false};

  // --- Latest command from the allocator ---
  std::array<float, stm32::kThrusterCount> thrust_{{0.0f, 0.0f, 0.0f, 0.0f}};
  bool armed_{false};
  rclcpp::Time last_cmd_time_;
  bool have_cmd_{false};
  bool cmd_stale_warned_{false};

  // --- ROS entities ---
  rclcpp::Subscription<mini_rov_msgs::msg::ThrusterCommand>::SharedPtr cmd_sub_;
  rclcpp::Publisher<mini_rov_msgs::msg::StmTelemetry>::SharedPtr telemetry_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
  rclcpp::TimerBase::SharedPtr rx_timer_;
  rclcpp::TimerBase::SharedPtr battery_timer_;
};

}  // namespace mini_rov_hw

#endif  // MINI_ROV_HW__STM32_BRIDGE_NODE_HPP_
