#ifndef UL_BCP_BRIDGE__CHASSIS_DATA_ADAPTER_HPP_
#define UL_BCP_BRIDGE__CHASSIS_DATA_ADAPTER_HPP_

#include <optional>

#include "ul_bcp_bridge/bcp_codec.hpp"

namespace ul_bcp
{

struct QuaternionValue
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct ChassisOdometryValue
{
  double velocity_x{0.0};
  double velocity_y{0.0};
  double angular_velocity{0.0};
  double position_x{0.0};
  double position_y{0.0};
  double yaw{0.0};
  QuaternionValue orientation;
};

struct ChassisImuValue
{
  double yaw{0.0};
  double pitch{0.0};
  double roll{0.0};
  QuaternionValue orientation;
  double gyro_x{0.0};
  double gyro_y{0.0};
  double gyro_z{0.0};
  double accel_x{0.0};
  double accel_y{0.0};
  double accel_z{0.0};
};

struct ChassisDataAdapterConfig
{
  double odom_x_sign{1.0};
  double odom_y_sign{1.0};
  double odom_yaw_sign{1.0};
  double imu_roll_sign{1.0};
  double imu_pitch_sign{1.0};
  double imu_yaw_sign{1.0};
  double imu_gyro_x_sign{1.0};
  double imu_gyro_y_sign{1.0};
  double imu_gyro_z_sign{1.0};
  double imu_accel_x_sign{1.0};
  double imu_accel_y_sign{1.0};
  double imu_accel_z_sign{1.0};
  double max_abs_odom_linear_velocity{10.0};
  double max_abs_odom_angular_velocity{20.0};
  double max_abs_gyro_rad_s{40.0};
  double max_abs_accel_mps2{200.0};
};

class ChassisDataAdapter
{
public:
  explicit ChassisDataAdapter(ChassisDataAdapterConfig config = {});
  bool valid_configuration() const noexcept;
  std::optional<ChassisOdometryValue> odometry(
    const ChassisOdometryRaw & raw) const;
  std::optional<ChassisImuValue> imu(const ChassisImuRaw & raw) const;

private:
  ChassisDataAdapterConfig config_;
  bool valid_configuration_{false};
};

}  // namespace ul_bcp

#endif
