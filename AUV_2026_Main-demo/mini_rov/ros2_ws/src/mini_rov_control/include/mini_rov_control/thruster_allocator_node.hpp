// Copyright 2026 Huma AUV

#ifndef MINI_ROV_CONTROL__THRUSTER_ALLOCATOR_NODE_HPP_
#define MINI_ROV_CONTROL__THRUSTER_ALLOCATOR_NODE_HPP_

#include <vector>

#include <geometry_msgs/msg/wrench.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "mini_rov_control/allocation.hpp"
#include "mini_rov_msgs/msg/rov_status.hpp"
#include "mini_rov_msgs/msg/thruster_command.hpp"

namespace mini_rov_control
{

/// Maps a 6-DOF body wrench onto the Mini ROV's four thrusters.
///
/// The Thruster Allocation Matrix (TAM) is 6x4: row = DOF
/// [Fx, Fy, Fz, Mx, My, Mz], column = motor in DShot channel order
/// (M0=PA8, M1=PA9, M2=PA10, M3=PA11). See allocation.hpp for the maths.
class ThrusterAllocatorNode : public rclcpp::Node
{
public:
  explicit ThrusterAllocatorNode(const rclcpp::NodeOptions & options);

private:
  void on_wrench(const geometry_msgs::msg::Wrench::SharedPtr msg);
  void on_status(const mini_rov_msgs::msg::RovStatus::SharedPtr msg);
  void on_trim(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void publish_zero();
  bool load_tam(const std::vector<double> & flat);

  TamMatrix tam_;
  TamPinv tam_pinv_;
  AllocationConfig config_;
  bool report_unachievable_{true};
  bool armed_{false};

  /// Optional direct per-motor contribution, summed in by the mixer.
  ThrustVector trim_{ThrustVector::Zero()};

  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr wrench_sub_;
  rclcpp::Subscription<mini_rov_msgs::msg::RovStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr trim_sub_;
  rclcpp::Publisher<mini_rov_msgs::msg::ThrusterCommand>::SharedPtr cmd_pub_;
};

}  // namespace mini_rov_control

#endif  // MINI_ROV_CONTROL__THRUSTER_ALLOCATOR_NODE_HPP_
