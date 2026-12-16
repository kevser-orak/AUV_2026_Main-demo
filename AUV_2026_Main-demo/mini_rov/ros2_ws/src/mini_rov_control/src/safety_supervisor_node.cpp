// Copyright 2026 Huma AUV

#include "mini_rov_control/safety_supervisor_node.hpp"

#include <algorithm>
#include <chrono>

#include <rclcpp_components/register_node_macro.hpp>

namespace mini_rov_control
{

using RovStatus = mini_rov_msgs::msg::RovStatus;

SafetySupervisorNode::SafetySupervisorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("safety_supervisor", options)
{
  pilot_timeout_ = declare_parameter<double>("pilot_timeout", 0.5);
  stm32_timeout_ = declare_parameter<double>("stm32_timeout", 1.0);
  imu_timeout_ = declare_parameter<double>("imu_timeout", 1.0);
  // Default false: the ROV is pilot-flyable without stabilisation, and refusing
  // to arm on a dead IMU would strand it on the bottom.
  require_imu_ = declare_parameter<bool>("require_imu", false);
  max_linear_ = declare_parameter<double>("max_linear", 1.0);
  max_angular_ = declare_parameter<double>("max_angular", 1.0);

  const double rate_hz = declare_parameter<double>("status_rate_hz", 50.0);

  // Reliable, depth 10 across the whole stack. The tether is wired Ethernet and
  // every message here is tens of bytes, so reliability is effectively free -
  // and it keeps `ros2 topic echo` working without QoS flags, which matters
  // when someone is debugging poolside. If this ever moves to a lossy wireless
  // link, switch the high-rate topics to SensorDataQoS.
  const auto cmd_qos = rclcpp::QoS(10);

  // Arm and estop use the SAME plain reliable/volatile profile, deliberately.
  //
  // Transient-local looks tempting here ("a late subscriber should learn the
  // arm state"), but it is wrong twice over. Safety: if this node restarts
  // mid-dive it would immediately latch onto a stale arm=true and re-arm the
  // thrusters with nobody asking. Usability: `ros2 topic pub` publishes
  // volatile by default, so a transient-local subscription silently ignores
  // the exact command every operator types first - the vehicle just sits there
  // with no error anywhere. Requiring a fresh arm after a restart is the
  // fail-safe direction.
  const auto latch_qos = cmd_qos;

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/mini_rov/cmd_vel", cmd_qos,
    std::bind(&SafetySupervisorNode::on_cmd_vel, this, std::placeholders::_1));
  arm_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/mini_rov/arm", latch_qos,
    std::bind(&SafetySupervisorNode::on_arm, this, std::placeholders::_1));
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/mini_rov/estop", latch_qos,
    std::bind(&SafetySupervisorNode::on_estop, this, std::placeholders::_1));
  telemetry_sub_ = create_subscription<mini_rov_msgs::msg::StmTelemetry>(
    "/mini_rov/stm32_bridge/telemetry", cmd_qos,
    std::bind(&SafetySupervisorNode::on_telemetry, this, std::placeholders::_1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/mini_rov/mpu9250/data", cmd_qos,
    std::bind(&SafetySupervisorNode::on_imu, this, std::placeholders::_1));

  safe_cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/mini_rov/cmd_vel/safe", cmd_qos);
  status_pub_ = create_publisher<RovStatus>("/mini_rov/status", rclcpp::QoS(10));

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz)),
    std::bind(&SafetySupervisorNode::tick, this));

  RCLCPP_INFO(
    get_logger(),
    "Safety supervisor up. Timeouts: pilot %.2fs, stm32 %.2fs, imu %.2fs (required: %s)",
    pilot_timeout_, stm32_timeout_, imu_timeout_, require_imu_ ? "yes" : "no");
}

void SafetySupervisorNode::on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  last_cmd_ = *msg;
  last_cmd_time_ = now();
  seen_cmd_ = true;
}

void SafetySupervisorNode::on_arm(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data && estop_latched_) {
    // Re-arming is the operator's explicit acknowledgement of the estop.
    RCLCPP_WARN(get_logger(), "Arm request clears the latched emergency stop");
    estop_latched_ = false;
  }
  if (msg->data != arm_requested_) {
    RCLCPP_INFO(get_logger(), "Operator %s", msg->data ? "ARM request" : "DISARM request");
  }
  arm_requested_ = msg->data;
}

void SafetySupervisorNode::on_estop(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data && !estop_latched_) {
    RCLCPP_ERROR(get_logger(), "EMERGENCY STOP latched - thrusters disabled until re-arm");
  }
  if (msg->data) {
    estop_latched_ = true;
    arm_requested_ = false;
  }
}

void SafetySupervisorNode::on_telemetry(const mini_rov_msgs::msg::StmTelemetry::SharedPtr)
{
  last_telemetry_time_ = now();
  seen_telemetry_ = true;
}

void SafetySupervisorNode::on_imu(const sensor_msgs::msg::Imu::SharedPtr)
{
  last_imu_time_ = now();
  seen_imu_ = true;
}

double SafetySupervisorNode::age_of(const rclcpp::Time & stamp, bool seen) const
{
  if (!seen) {
    return -1.0;
  }
  return (now() - stamp).seconds();
}

void SafetySupervisorNode::tick()
{
  const double pilot_age = age_of(last_cmd_time_, seen_cmd_);
  const double stm32_age = age_of(last_telemetry_time_, seen_telemetry_);
  const double imu_age = age_of(last_imu_time_, seen_imu_);

  const bool pilot_ok = seen_cmd_ && pilot_age <= pilot_timeout_;
  const bool stm32_ok = seen_telemetry_ && stm32_age <= stm32_timeout_;
  const bool imu_ok = seen_imu_ && imu_age <= imu_timeout_;

  // Priority order matters: the operator sees the single most urgent reason.
  uint8_t failsafe = RovStatus::FAILSAFE_NONE;
  if (estop_latched_) {
    failsafe = RovStatus::FAILSAFE_ESTOP;
  } else if (!pilot_ok) {
    failsafe = RovStatus::FAILSAFE_PILOT_TIMEOUT;
  } else if (!stm32_ok) {
    failsafe = RovStatus::FAILSAFE_STM32_TIMEOUT;
  } else if (require_imu_ && !imu_ok) {
    failsafe = RovStatus::FAILSAFE_IMU_TIMEOUT;
  }

  const bool armed = arm_requested_ && failsafe == RovStatus::FAILSAFE_NONE;

  // Forget the stick position while disarmed. Otherwise re-arming instantly
  // re-applies whatever the pilot was last holding: disarm with the stick
  // forward, arm again, and the ROV lurches before the next command lands.
  // Zeroing here means a freshly armed vehicle sits still until the pilot
  // sends something new, which at 20 Hz is the very next cycle.
  if (!armed) {
    last_cmd_ = geometry_msgs::msg::Twist();
  }

  geometry_msgs::msg::Twist safe_cmd;
  if (armed) {
    // Clamp rather than trust the sender; a malformed joystick packet must not
    // become a full-power command.
    safe_cmd.linear.x = std::clamp(last_cmd_.linear.x, -max_linear_, max_linear_);
    safe_cmd.linear.y = std::clamp(last_cmd_.linear.y, -max_linear_, max_linear_);
    safe_cmd.linear.z = std::clamp(last_cmd_.linear.z, -max_linear_, max_linear_);
    safe_cmd.angular.x = std::clamp(last_cmd_.angular.x, -max_angular_, max_angular_);
    safe_cmd.angular.y = std::clamp(last_cmd_.angular.y, -max_angular_, max_angular_);
    safe_cmd.angular.z = std::clamp(last_cmd_.angular.z, -max_angular_, max_angular_);
  }
  // else: all-zero Twist, which is the default-constructed value.
  safe_cmd_pub_->publish(safe_cmd);

  RovStatus status;
  status.header.stamp = now();
  status.header.frame_id = "mini_rov";
  status.armed = armed;
  status.failsafe = failsafe;
  status.pilot_link_ok = pilot_ok;
  status.stm32_link_ok = stm32_ok;
  status.imu_ok = imu_ok;
  status.pilot_link_age = static_cast<float>(pilot_age);
  status.stm32_link_age = static_cast<float>(stm32_age);
  status.imu_age = static_cast<float>(imu_age);
  status_pub_->publish(status);

  if (armed != was_armed_) {
    RCLCPP_WARN(get_logger(), "Vehicle is now %s", armed ? "ARMED" : "DISARMED");
    was_armed_ = armed;
  }
  if (failsafe != last_failsafe_ && failsafe != RovStatus::FAILSAFE_NONE) {
    RCLCPP_ERROR(
      get_logger(),
      "Failsafe %u engaged (pilot %.2fs, stm32 %.2fs, imu %.2fs)",
      failsafe, pilot_age, stm32_age, imu_age);
  }
  last_failsafe_ = failsafe;
}

}  // namespace mini_rov_control

RCLCPP_COMPONENTS_REGISTER_NODE(mini_rov_control::SafetySupervisorNode)
