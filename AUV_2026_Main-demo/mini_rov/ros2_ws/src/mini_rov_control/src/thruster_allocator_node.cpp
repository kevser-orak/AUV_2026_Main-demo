// Copyright 2026 Huma AUV

#include "mini_rov_control/thruster_allocator_node.hpp"

#include <algorithm>
#include <sstream>

#include <rclcpp_components/register_node_macro.hpp>

namespace mini_rov_control
{

ThrusterAllocatorNode::ThrusterAllocatorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("thruster_allocator", options)
{
  config_.max_thrust = declare_parameter<double>("max_thrust_newtons", 30.0);
  config_.deadband = declare_parameter<double>("output_deadband", 0.02);
  report_unachievable_ = declare_parameter<bool>("report_unachievable", true);

  const auto saturation = declare_parameter<std::string>("saturation", "clamp");
  bool saturation_ok = false;
  config_.saturation = saturation_from_string(saturation, saturation_ok);
  if (!saturation_ok) {
    RCLCPP_ERROR(
      get_logger(), "saturation must be 'clamp' or 'scale', got '%s'; using clamp",
      saturation.c_str());
  }

  const auto flat_tam = declare_parameter<std::vector<double>>("tam", default_tam());
  const auto directions = declare_parameter<std::vector<double>>(
    "thruster_directions", std::vector<double>{1.0, 1.0, 1.0, 1.0});

  if (!load_tam(flat_tam)) {
    RCLCPP_ERROR(
      get_logger(), "tam must have %d values (%dx%d); falling back to the default layout",
      kDof * kThrusters, kDof, kThrusters);
    load_tam(default_tam());
  }

  if (directions.size() == static_cast<std::size_t>(kThrusters)) {
    for (int i = 0; i < kThrusters; ++i) {
      // Only the sign is meaningful; a magnitude would silently rescale thrust.
      config_.directions[static_cast<std::size_t>(i)] = directions[i] >= 0.0 ? 1.0 : -1.0;
    }
  } else {
    RCLCPP_ERROR(
      get_logger(), "thruster_directions must have %d values; assuming all +1", kThrusters);
  }

  const auto qos = rclcpp::QoS(10);
  wrench_sub_ = create_subscription<geometry_msgs::msg::Wrench>(
    "/mini_rov/control/wrench", qos,
    std::bind(&ThrusterAllocatorNode::on_wrench, this, std::placeholders::_1));
  status_sub_ = create_subscription<mini_rov_msgs::msg::RovStatus>(
    "/mini_rov/status", rclcpp::QoS(10),
    std::bind(&ThrusterAllocatorNode::on_status, this, std::placeholders::_1));
  // Optional direct per-motor contribution. The mixer sums it with the wrench
  // path, which is how a caller can push individual motors (balance trim, a
  // bench test, a future per-motor behaviour) without inventing a wrench for it.
  trim_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
    "/mini_rov/thrusters/trim", qos,
    std::bind(&ThrusterAllocatorNode::on_trim, this, std::placeholders::_1));
  cmd_pub_ = create_publisher<mini_rov_msgs::msg::ThrusterCommand>(
    "/mini_rov/thrusters/cmd", qos);

  std::ostringstream report;
  static const char * kDofNames[kDof] = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
  for (int dof = 0; dof < kDof; ++dof) {
    if (tam_.row(dof).cwiseAbs().sum() > 1e-9) {
      report << ' ' << kDofNames[dof];
    }
  }
  RCLCPP_INFO(
    get_logger(),
    "Thruster allocator up. Reachable DOF:%s (max %.1f N per thruster, saturation: %s)",
    report.str().c_str(), config_.max_thrust,
    config_.saturation == Saturation::Clamp ? "clamp" : "scale");
}

bool ThrusterAllocatorNode::load_tam(const std::vector<double> & flat)
{
  if (!tam_from_flat(flat, tam_)) {
    return false;
  }
  tam_pinv_ = pseudo_inverse(tam_);
  return true;
}

void ThrusterAllocatorNode::on_status(const mini_rov_msgs::msg::RovStatus::SharedPtr msg)
{
  armed_ = msg->armed;
}

void ThrusterAllocatorNode::on_trim(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  if (msg->data.size() != static_cast<std::size_t>(kThrusters)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "thrusters/trim needs exactly %d values, got %zu - ignoring",
      kThrusters, msg->data.size());
    return;
  }
  for (int i = 0; i < kThrusters; ++i) {
    trim_(i) = msg->data[static_cast<std::size_t>(i)];
  }
}

void ThrusterAllocatorNode::publish_zero()
{
  mini_rov_msgs::msg::ThrusterCommand msg;
  msg.header.stamp = now();
  msg.header.frame_id = "mini_rov";
  msg.thrust = {0.0f, 0.0f, 0.0f, 0.0f};
  msg.armed = false;
  cmd_pub_->publish(msg);
}

void ThrusterAllocatorNode::on_wrench(const geometry_msgs::msg::Wrench::SharedPtr msg)
{
  if (!armed_) {
    publish_zero();
    return;
  }

  WrenchVector tau;
  tau << msg->force.x, msg->force.y, msg->force.z,
    msg->torque.x, msg->torque.y, msg->torque.z;

  if (report_unachievable_) {
    const double fraction = unachievable_fraction(tam_, tam_pinv_, tau);
    if (fraction > 0.1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "%.0f%% of the demanded wrench is unreachable with this thruster layout",
        100.0 * fraction);
    }
  }

  // THE MIXER: pilot + stabilisation (already summed into `tau` upstream, in
  // wrench space) plus any direct per-motor trim, then clamped to [-1, 1].
  const auto commands = allocate(tam_pinv_, tau, config_, trim_);

  mini_rov_msgs::msg::ThrusterCommand out;
  out.header.stamp = now();
  out.header.frame_id = "mini_rov";
  out.armed = true;
  for (int i = 0; i < kThrusters; ++i) {
    out.thrust[i] = commands[static_cast<std::size_t>(i)];
  }
  cmd_pub_->publish(out);
}

}  // namespace mini_rov_control

RCLCPP_COMPONENTS_REGISTER_NODE(mini_rov_control::ThrusterAllocatorNode)
