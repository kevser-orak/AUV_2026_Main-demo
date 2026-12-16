// Copyright 2026 Huma AUV

#include "mini_rov_hw/stm32_bridge_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <vector>

#include <rclcpp_components/register_node_macro.hpp>

using namespace std::chrono_literals;

namespace mini_rov_hw
{

namespace
{
constexpr std::size_t kReadChunk = 256;
}  // namespace

Stm32BridgeNode::Stm32BridgeNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("stm32_bridge", options)
{
  port_ = declare_parameter<std::string>("port", "/dev/ttyAMA0");
  baudrate_ = declare_parameter<int>("baudrate", 115200);
  command_timeout_ = declare_parameter<double>("command_timeout", 0.3);
  // The firmware spends ~3 s holding every ESC at neutral to arm them and does
  // not drain its 128-byte RX ring during that window. Staying quiet until it
  // is finished avoids the STM32 acting on a backlog of stale commands.
  startup_delay_ = declare_parameter<double>("startup_delay", 4.0);
  cells_are_cumulative_ = declare_parameter<bool>("cells_are_cumulative", true);
  cell_full_v_ = declare_parameter<double>("cell_full_voltage", 4.20);
  cell_empty_v_ = declare_parameter<double>("cell_empty_voltage", 3.30);

  const double tx_rate = declare_parameter<double>("tx_rate_hz", 50.0);
  const double rx_rate = declare_parameter<double>("rx_poll_rate_hz", 200.0);
  const double battery_rate = declare_parameter<double>("battery_poll_rate_hz", 1.0);

  telemetry_pub_ = create_publisher<mini_rov_msgs::msg::StmTelemetry>(
    "~/telemetry", rclcpp::QoS(10));
  battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>(
    "/mini_rov/battery", rclcpp::QoS(10));

  cmd_sub_ = create_subscription<mini_rov_msgs::msg::ThrusterCommand>(
    "/mini_rov/thrusters/cmd", rclcpp::QoS(10),
    std::bind(&Stm32BridgeNode::on_thruster_cmd, this, std::placeholders::_1));

  const auto now = this->now();
  last_cmd_time_ = now;
  last_reopen_attempt_ = now;
  port_ready_time_ = now + rclcpp::Duration::from_seconds(startup_delay_);

  tx_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, tx_rate)),
    std::bind(&Stm32BridgeNode::tx_tick, this));
  rx_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, rx_rate)),
    std::bind(&Stm32BridgeNode::rx_tick, this));
  battery_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(0.1, battery_rate)),
    std::bind(&Stm32BridgeNode::battery_tick, this));

  RCLCPP_INFO(
    get_logger(), "STM32 bridge starting on %s @ %d baud (holding TX for %.1f s)",
    port_.c_str(), baudrate_, startup_delay_);
}

void Stm32BridgeNode::on_thruster_cmd(const mini_rov_msgs::msg::ThrusterCommand::SharedPtr msg)
{
  for (std::size_t i = 0; i < stm32::kThrusterCount; ++i) {
    thrust_[i] = msg->thrust[i];
  }
  armed_ = msg->armed;
  last_cmd_time_ = now();
  have_cmd_ = true;
  cmd_stale_warned_ = false;
}

bool Stm32BridgeNode::ensure_port_open()
{
  if (serial_.is_open()) {
    return true;
  }

  // Rate-limit reopen attempts so a missing device does not spin the CPU.
  const auto now_time = now();
  if ((now_time - last_reopen_attempt_).seconds() < 1.0) {
    return false;
  }
  last_reopen_attempt_ = now_time;

  std::string error;
  if (!serial_.open(port_, baudrate_, error)) {
    if (!warned_port_closed_) {
      RCLCPP_ERROR(get_logger(), "Cannot open %s: %s", port_.c_str(), error.c_str());
      warned_port_closed_ = true;
    }
    return false;
  }

  parser_.reset();
  warned_port_closed_ = false;
  RCLCPP_INFO(get_logger(), "Serial port %s opened", port_.c_str());
  return true;
}

void Stm32BridgeNode::tx_tick()
{
  if (!ensure_port_open()) {
    return;
  }
  if (now() < port_ready_time_) {
    return;  // still inside the firmware's ESC arming window
  }

  // Decide what to actually send. A stale or missing command is treated as a
  // disarm: the allocator/supervisor upstream may have died, and the firmware's
  // own 1 s failsafe is far slower than we want to react.
  std::array<float, stm32::kThrusterCount> tx_thrust = thrust_;
  bool tx_armed = armed_;

  const double age = (now() - last_cmd_time_).seconds();
  if (!have_cmd_ || age > command_timeout_) {
    tx_thrust.fill(0.0f);
    tx_armed = false;
    if (have_cmd_ && !cmd_stale_warned_) {
      RCLCPP_WARN(
        get_logger(), "Thruster command stale (%.2f s > %.2f s) - sending disarm",
        age, command_timeout_);
      cmd_stale_warned_ = true;
    }
  }

  const auto frame = stm32::build_motor_cmd(tx_thrust, tx_armed);
  if (!serial_.write(frame.data(), frame.size())) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000, "UART write failed - reopening port");
    serial_.close();
  }
}

void Stm32BridgeNode::rx_tick()
{
  if (!serial_.is_open()) {
    return;
  }

  uint8_t buffer[kReadChunk];
  while (true) {
    const ssize_t n = serial_.read(buffer, sizeof(buffer));
    if (n < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "UART read failed - reopening port");
      serial_.close();
      return;
    }
    if (n == 0) {
      break;
    }
    for (const auto & frame : parser_.push(buffer, static_cast<std::size_t>(n))) {
      handle_frame(frame);
    }
    if (static_cast<std::size_t>(n) < sizeof(buffer)) {
      break;  // drained the kernel queue
    }
  }
}

void Stm32BridgeNode::handle_frame(const stm32::Frame & frame)
{
  stm32::TelemetryPayload telem{};
  if (frame.as_telemetry(telem)) {
    mini_rov_msgs::msg::StmTelemetry msg;
    msg.header.stamp = now();
    msg.header.frame_id = "mini_rov_stm32";
    for (std::size_t i = 0; i < stm32::kThrusterCount; ++i) {
      msg.esc_erpm[i] = telem.esc_erpm[i];
    }
    msg.armed = telem.is_armed != 0;
    telemetry_pub_->publish(msg);
    return;
  }

  stm32::BatteryPayload battery{};
  if (frame.as_battery(battery)) {
    publish_battery(battery);
    return;
  }

  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "Unhandled frame: msg_id=0x%02X payload_len=%zu",
    frame.msg_id, frame.payload.size());
}

void Stm32BridgeNode::publish_battery(const stm32::BatteryPayload & payload)
{
  sensor_msgs::msg::BatteryState msg;
  msg.header.stamp = now();
  msg.header.frame_id = "mini_rov_battery";

  msg.cell_voltage.resize(stm32::kBatteryCellCount);

  if (cells_are_cumulative_) {
    // Balance-tap wiring: channel i measures pack-negative to the top of cell i,
    // so an individual cell is the difference between adjacent taps.
    float previous = 0.0f;
    for (std::size_t i = 0; i < stm32::kBatteryCellCount; ++i) {
      msg.cell_voltage[i] = payload.cell_voltages[i] - previous;
      previous = payload.cell_voltages[i];
    }
    msg.voltage = payload.cell_voltages[stm32::kBatteryCellCount - 1];
  } else {
    for (std::size_t i = 0; i < stm32::kBatteryCellCount; ++i) {
      msg.cell_voltage[i] = payload.cell_voltages[i];
    }
    msg.voltage = std::accumulate(
      payload.cell_voltages.begin(), payload.cell_voltages.end(), 0.0f);
  }

  // Rough linear state-of-charge from the weakest cell. Good enough for a
  // "come back up" warning; it is not a coulomb counter.
  const auto weakest = *std::min_element(msg.cell_voltage.begin(), msg.cell_voltage.end());
  const double span = std::max(0.01, cell_full_v_ - cell_empty_v_);
  msg.percentage = static_cast<float>(
    std::clamp((weakest - cell_empty_v_) / span, 0.0, 1.0));

  msg.current = std::numeric_limits<float>::quiet_NaN();
  msg.charge = std::numeric_limits<float>::quiet_NaN();
  msg.capacity = std::numeric_limits<float>::quiet_NaN();
  msg.design_capacity = std::numeric_limits<float>::quiet_NaN();
  msg.temperature = std::numeric_limits<float>::quiet_NaN();
  msg.present = true;
  msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
  msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
  msg.location = "mini_rov";

  battery_pub_->publish(msg);
}

void Stm32BridgeNode::battery_tick()
{
  if (!serial_.is_open() || now() < port_ready_time_) {
    return;
  }
  const auto frame = stm32::build_battery_request();
  if (!serial_.write(frame.data(), frame.size())) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Battery request write failed");
  }
}

}  // namespace mini_rov_hw

RCLCPP_COMPONENTS_REGISTER_NODE(mini_rov_hw::Stm32BridgeNode)
