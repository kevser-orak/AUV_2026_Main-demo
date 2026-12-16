// Copyright 2026 Huma AUV

#ifndef MINI_ROV_HW__MPU9250_NODE_HPP_
#define MINI_ROV_HW__MPU9250_NODE_HPP_

#include <array>
#include <string>

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "mini_rov_hw/i2c_bus.hpp"
#include "mini_rov_hw/madgwick.hpp"

namespace mini_rov_hw
{

/// MPU9250 (or MPU6500/MPU9255) driver with on-board Madgwick attitude fusion.
///
/// Publishes:
///   ~/data_raw  sensor_msgs/Imu        accel + gyro, no orientation
///   ~/data      sensor_msgs/Imu        accel + gyro + fused orientation
///   ~/attitude  geometry_msgs/Vector3Stamped   roll/pitch/yaw in DEGREES
///
/// Fusion lives in this node rather than a downstream imu_filter_madgwick
/// process because on a Pi Zero 2W an extra node costs real RAM, and running
/// the filter at the exact sample instant avoids queue jitter in the estimate.
/// Set `publish_attitude:=false` to fall back to an external filter.
class Mpu9250Node : public rclcpp::Node
{
public:
  explicit Mpu9250Node(const rclcpp::NodeOptions & options);

private:
  bool init_sensor(std::string & error);
  bool read_sample(
    std::array<double, 3> & accel, std::array<double, 3> & gyro, double & temperature);
  void sample_tick();
  void calibrate_gyro();
  void mock_sample(std::array<double, 3> & accel, std::array<double, 3> & gyro);

  // --- Parameters ---
  std::string i2c_device_;
  int i2c_address_{0x68};
  std::string frame_id_;
  bool use_mock_{false};
  bool publish_attitude_{true};
  int accel_range_g_{4};
  int gyro_range_dps_{500};
  int dlpf_cfg_{3};
  int calibration_samples_{200};
  std::array<double, 3> gyro_bias_{{0.0, 0.0, 0.0}};
  double accel_stddev_{0.05};
  double gyro_stddev_{0.01};
  double orientation_stddev_{0.05};

  // Derived scale factors
  double accel_scale_{0.0};  // LSB -> m/s^2
  double gyro_scale_{0.0};   // LSB -> rad/s

  // --- State ---
  I2cBus bus_;
  MadgwickFilter filter_;
  bool sensor_ready_{false};
  rclcpp::Time last_sample_time_;
  bool have_last_sample_{false};
  uint64_t mock_tick_{0};
  double sample_period_{0.01};

  // --- ROS entities ---
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mini_rov_hw

#endif  // MINI_ROV_HW__MPU9250_NODE_HPP_
