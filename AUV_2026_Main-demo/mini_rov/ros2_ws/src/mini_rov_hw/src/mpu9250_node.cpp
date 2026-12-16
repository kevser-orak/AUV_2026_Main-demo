// Copyright 2026 Huma AUV

#include "mini_rov_hw/mpu9250_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <rclcpp_components/register_node_macro.hpp>

using namespace std::chrono_literals;

namespace mini_rov_hw
{

namespace
{

// MPU9250 register map (subset)
constexpr uint8_t kRegSmplrtDiv = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelConfig2 = 0x1D;
constexpr uint8_t kRegIntPinCfg = 0x37;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegPwrMgmt2 = 0x6C;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr double kGravity = 9.80665;
constexpr double kDegToRad = M_PI / 180.0;

int16_t be16(const uint8_t * p)
{
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

/// Full-scale select bits and LSB-per-unit for the supported ranges.
bool accel_range_bits(int range_g, uint8_t & bits, double & lsb_per_g)
{
  switch (range_g) {
    case 2: bits = 0x00; lsb_per_g = 16384.0; return true;
    case 4: bits = 0x08; lsb_per_g = 8192.0; return true;
    case 8: bits = 0x10; lsb_per_g = 4096.0; return true;
    case 16: bits = 0x18; lsb_per_g = 2048.0; return true;
    default: return false;
  }
}

bool gyro_range_bits(int range_dps, uint8_t & bits, double & lsb_per_dps)
{
  switch (range_dps) {
    case 250: bits = 0x00; lsb_per_dps = 131.0; return true;
    case 500: bits = 0x08; lsb_per_dps = 65.5; return true;
    case 1000: bits = 0x10; lsb_per_dps = 32.8; return true;
    case 2000: bits = 0x18; lsb_per_dps = 16.4; return true;
    default: return false;
  }
}

}  // namespace

Mpu9250Node::Mpu9250Node(const rclcpp::NodeOptions & options)
: rclcpp::Node("mpu9250", options)
{
  i2c_device_ = declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
  i2c_address_ = declare_parameter<int>("i2c_address", 0x68);
  frame_id_ = declare_parameter<std::string>("frame_id", "mini_rov_imu");
  use_mock_ = declare_parameter<bool>("use_mock", false);
  publish_attitude_ = declare_parameter<bool>("publish_attitude", true);
  accel_range_g_ = declare_parameter<int>("accel_range_g", 4);
  gyro_range_dps_ = declare_parameter<int>("gyro_range_dps", 500);
  dlpf_cfg_ = declare_parameter<int>("dlpf_cfg", 3);  // ~41 Hz bandwidth
  calibration_samples_ = declare_parameter<int>("calibration_samples", 200);
  accel_stddev_ = declare_parameter<double>("accel_stddev", 0.05);
  gyro_stddev_ = declare_parameter<double>("gyro_stddev", 0.01);
  orientation_stddev_ = declare_parameter<double>("orientation_stddev", 0.05);

  const double rate_hz = declare_parameter<double>("sample_rate_hz", 100.0);
  const double beta = declare_parameter<double>("madgwick_beta", 0.1);
  sample_period_ = 1.0 / std::max(1.0, rate_hz);
  filter_.set_beta(beta);

  imu_raw_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/data_raw", rclcpp::QoS(10));
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/data", rclcpp::QoS(10));
  if (publish_attitude_) {
    attitude_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "~/attitude", rclcpp::QoS(10));
  }

  double lsb_per_g = 8192.0;
  double lsb_per_dps = 65.5;
  uint8_t unused_bits = 0;
  if (!accel_range_bits(accel_range_g_, unused_bits, lsb_per_g)) {
    RCLCPP_WARN(get_logger(), "Invalid accel_range_g %d, falling back to 4g", accel_range_g_);
    accel_range_g_ = 4;
    accel_range_bits(4, unused_bits, lsb_per_g);
  }
  if (!gyro_range_bits(gyro_range_dps_, unused_bits, lsb_per_dps)) {
    RCLCPP_WARN(get_logger(), "Invalid gyro_range_dps %d, falling back to 500", gyro_range_dps_);
    gyro_range_dps_ = 500;
    gyro_range_bits(500, unused_bits, lsb_per_dps);
  }
  accel_scale_ = kGravity / lsb_per_g;
  gyro_scale_ = kDegToRad / lsb_per_dps;

  if (use_mock_) {
    RCLCPP_WARN(get_logger(), "MPU9250 running in MOCK mode - publishing synthetic data");
    sensor_ready_ = true;
  } else {
    std::string error;
    if (init_sensor(error)) {
      sensor_ready_ = true;
      calibrate_gyro();
    } else {
      RCLCPP_ERROR(get_logger(), "MPU9250 init failed: %s", error.c_str());
    }
  }

  timer_ = create_wall_timer(
    std::chrono::duration<double>(sample_period_),
    std::bind(&Mpu9250Node::sample_tick, this));
}

bool Mpu9250Node::init_sensor(std::string & error)
{
  if (!bus_.open(i2c_device_, error)) {
    return false;
  }
  if (!bus_.set_address(static_cast<uint8_t>(i2c_address_), error)) {
    return false;
  }

  uint8_t who = 0;
  if (!bus_.read_register(kRegWhoAmI, who)) {
    error = "WHO_AM_I read failed (is the sensor wired to " + i2c_device_ + "?)";
    return false;
  }
  // 0x71 = MPU9250, 0x73 = MPU9255, 0x70 = MPU6500 (no magnetometer).
  if (who != 0x71 && who != 0x73 && who != 0x70) {
    error = "unexpected WHO_AM_I 0x" + std::to_string(who);
    return false;
  }
  RCLCPP_INFO(get_logger(), "MPU detected, WHO_AM_I=0x%02X", who);

  // Reset, then select the best available clock (PLL with x-axis gyro ref).
  if (!bus_.write_register(kRegPwrMgmt1, 0x80)) {
    error = "device reset failed";
    return false;
  }
  std::this_thread::sleep_for(100ms);
  bus_.write_register(kRegPwrMgmt1, 0x01);
  std::this_thread::sleep_for(10ms);
  bus_.write_register(kRegPwrMgmt2, 0x00);  // all axes enabled

  uint8_t accel_bits = 0, gyro_bits = 0;
  double dummy = 0.0;
  accel_range_bits(accel_range_g_, accel_bits, dummy);
  gyro_range_bits(gyro_range_dps_, gyro_bits, dummy);

  const uint8_t dlpf = static_cast<uint8_t>(std::clamp(dlpf_cfg_, 0, 6));
  bus_.write_register(kRegConfig, dlpf);          // gyro DLPF
  bus_.write_register(kRegSmplrtDiv, 0x00);       // internal 1 kHz, no division
  bus_.write_register(kRegGyroConfig, gyro_bits);
  bus_.write_register(kRegAccelConfig, accel_bits);
  bus_.write_register(kRegAccelConfig2, dlpf);    // accel DLPF
  bus_.write_register(kRegIntPinCfg, 0x02);       // I2C bypass (exposes AK8963)
  std::this_thread::sleep_for(50ms);

  RCLCPP_INFO(
    get_logger(), "MPU9250 configured: +-%dg, +-%d dps, DLPF=%d, %.0f Hz",
    accel_range_g_, gyro_range_dps_, dlpf, 1.0 / sample_period_);
  return true;
}

void Mpu9250Node::calibrate_gyro()
{
  if (calibration_samples_ <= 0) {
    return;
  }
  RCLCPP_INFO(
    get_logger(), "Calibrating gyro bias over %d samples - keep the ROV still",
    calibration_samples_);

  std::array<double, 3> sum{{0.0, 0.0, 0.0}};
  int collected = 0;
  for (int i = 0; i < calibration_samples_; ++i) {
    std::array<double, 3> accel{}, gyro{};
    double temperature = 0.0;
    if (read_sample(accel, gyro, temperature)) {
      for (std::size_t axis = 0; axis < 3; ++axis) {
        sum[axis] += gyro[axis];
      }
      ++collected;
    }
    std::this_thread::sleep_for(2ms);
  }

  if (collected < calibration_samples_ / 2) {
    RCLCPP_WARN(get_logger(), "Gyro calibration got only %d samples - skipping", collected);
    return;
  }
  for (std::size_t axis = 0; axis < 3; ++axis) {
    gyro_bias_[axis] = sum[axis] / collected;
  }
  RCLCPP_INFO(
    get_logger(), "Gyro bias: [%.5f, %.5f, %.5f] rad/s",
    gyro_bias_[0], gyro_bias_[1], gyro_bias_[2]);
}

bool Mpu9250Node::read_sample(
  std::array<double, 3> & accel, std::array<double, 3> & gyro, double & temperature)
{
  // ACCEL_XOUT_H .. GYRO_ZOUT_L is one contiguous 14-byte burst:
  // accel[6] | temp[2] | gyro[6]
  uint8_t raw[14];
  if (!bus_.read_registers(kRegAccelXoutH, raw, sizeof(raw))) {
    return false;
  }

  accel[0] = be16(&raw[0]) * accel_scale_;
  accel[1] = be16(&raw[2]) * accel_scale_;
  accel[2] = be16(&raw[4]) * accel_scale_;

  temperature = be16(&raw[6]) / 333.87 + 21.0;

  gyro[0] = be16(&raw[8]) * gyro_scale_;
  gyro[1] = be16(&raw[10]) * gyro_scale_;
  gyro[2] = be16(&raw[12]) * gyro_scale_;
  return true;
}

void Mpu9250Node::mock_sample(std::array<double, 3> & accel, std::array<double, 3> & gyro)
{
  // Gentle roll oscillation about level so downstream stabilisation PIDs have
  // something non-trivial to chew on during hardware-free testing.
  const double t = static_cast<double>(mock_tick_++) * sample_period_;
  const double roll = 0.15 * std::sin(2.0 * M_PI * 0.2 * t);
  const double roll_rate = 0.15 * 2.0 * M_PI * 0.2 * std::cos(2.0 * M_PI * 0.2 * t);

  accel[0] = 0.0;
  accel[1] = -kGravity * std::sin(roll);
  accel[2] = kGravity * std::cos(roll);

  gyro[0] = roll_rate;
  gyro[1] = 0.0;
  gyro[2] = 0.0;
}

void Mpu9250Node::sample_tick()
{
  if (!sensor_ready_) {
    // Retry the bring-up rather than staying dead for the whole dive.
    if (!use_mock_) {
      std::string error;
      if (init_sensor(error)) {
        sensor_ready_ = true;
        calibrate_gyro();
      } else {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "MPU9250 still unavailable: %s", error.c_str());
      }
    }
    return;
  }

  std::array<double, 3> accel{}, gyro{};
  double temperature = 0.0;

  if (use_mock_) {
    mock_sample(accel, gyro);
  } else if (!read_sample(accel, gyro, temperature)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "MPU9250 read failed");
    sensor_ready_ = false;
    bus_.close();
    return;
  } else {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      gyro[axis] -= gyro_bias_[axis];
    }
  }

  const auto stamp = now();
  double dt = sample_period_;
  if (have_last_sample_) {
    const double measured = (stamp - last_sample_time_).seconds();
    // Guard against clock jumps and scheduler hiccups poisoning the filter.
    if (measured > 0.0 && measured < 0.5) {
      dt = measured;
    }
  }
  last_sample_time_ = stamp;
  have_last_sample_ = true;

  sensor_msgs::msg::Imu raw_msg;
  raw_msg.header.stamp = stamp;
  raw_msg.header.frame_id = frame_id_;
  raw_msg.linear_acceleration.x = accel[0];
  raw_msg.linear_acceleration.y = accel[1];
  raw_msg.linear_acceleration.z = accel[2];
  raw_msg.angular_velocity.x = gyro[0];
  raw_msg.angular_velocity.y = gyro[1];
  raw_msg.angular_velocity.z = gyro[2];

  const double accel_var = accel_stddev_ * accel_stddev_;
  const double gyro_var = gyro_stddev_ * gyro_stddev_;
  raw_msg.linear_acceleration_covariance[0] = accel_var;
  raw_msg.linear_acceleration_covariance[4] = accel_var;
  raw_msg.linear_acceleration_covariance[8] = accel_var;
  raw_msg.angular_velocity_covariance[0] = gyro_var;
  raw_msg.angular_velocity_covariance[4] = gyro_var;
  raw_msg.angular_velocity_covariance[8] = gyro_var;
  // -1 in element 0 is the ROS convention for "orientation not provided".
  raw_msg.orientation_covariance[0] = -1.0;

  imu_raw_pub_->publish(raw_msg);

  filter_.update(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2], dt);

  sensor_msgs::msg::Imu fused = raw_msg;
  fused.orientation.w = filter_.w();
  fused.orientation.x = filter_.x();
  fused.orientation.y = filter_.y();
  fused.orientation.z = filter_.z();
  const double orient_var = orientation_stddev_ * orientation_stddev_;
  fused.orientation_covariance[0] = orient_var;
  fused.orientation_covariance[4] = orient_var;
  // Yaw is gyro-only (no magnetometer fusion), so advertise it as far less
  // trustworthy than roll/pitch instead of pretending it is equally good.
  fused.orientation_covariance[8] = orient_var * 100.0;
  imu_pub_->publish(fused);

  if (attitude_pub_) {
    geometry_msgs::msg::Vector3Stamped attitude;
    attitude.header.stamp = stamp;
    attitude.header.frame_id = frame_id_;
    attitude.vector.x = filter_.roll() / kDegToRad;
    attitude.vector.y = filter_.pitch() / kDegToRad;
    attitude.vector.z = filter_.yaw() / kDegToRad;
    attitude_pub_->publish(attitude);
  }
}

}  // namespace mini_rov_hw

RCLCPP_COMPONENTS_REGISTER_NODE(mini_rov_hw::Mpu9250Node)
