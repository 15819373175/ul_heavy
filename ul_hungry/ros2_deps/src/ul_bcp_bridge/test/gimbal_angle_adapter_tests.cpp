#include "ul_bcp_bridge/gimbal_angle_adapter.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

namespace
{

constexpr double kPi = 3.14159265358979323846;
int failures = 0;

void expect(bool condition, const std::string & name)
{
  if (condition) {
    std::cout << "[PASS] " << name << '\n';
  } else {
    std::cerr << "[FAIL] " << name << '\n';
    ++failures;
  }
}

bool near(double a, double b, double tolerance = 2.0e-5)
{
  return std::abs(a - b) <= tolerance;
}

void test_nearest_continuous_yaw()
{
  const auto positive = ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle(
    8.0 * kPi / 180.0, 725.0 * kPi / 180.0);
  expect(positive && near(*positive, 728.0 * kPi / 180.0),
    "wrapped target maps near positive multi-turn yaw");

  const auto negative = ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle(
    -179.0 * kPi / 180.0, -541.0 * kPi / 180.0);
  expect(negative && near(*negative, -539.0 * kPi / 180.0),
    "wrapped target maps near negative multi-turn yaw");

  const auto crossing = ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle(
    -179.0 * kPi / 180.0, 179.0 * kPi / 180.0);
  expect(crossing && near(*crossing, 181.0 * kPi / 180.0),
    "target crosses pi without a full-turn command jump");

  expect(!ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle(
      std::numeric_limits<double>::quiet_NaN(), 0.0),
    "non-finite planner target is rejected");
}

void test_units_signs_offsets_and_limits()
{
  ul_bcp::GimbalAdapterConfig config;
  config.yaw_sign = -1.0;
  config.pitch_sign = -1.0;
  config.yaw_zero_offset_rad = 10.0 * kPi / 180.0;
  config.pitch_zero_offset_rad = -2.0 * kPi / 180.0;
  ul_bcp::GimbalAngleAdapter adapter(config);
  expect(adapter.valid_configuration(), "valid signs and offsets are accepted");

  ul_bcp::LogicalGimbalCommand logical;
  logical.mode = ul_bcp::VisionMode::kAim;
  logical.yaw = 30.0 * kPi / 180.0;
  logical.yaw_velocity = 90.0 * kPi / 180.0;
  logical.yaw_acceleration = -180.0 * kPi / 180.0;
  logical.pitch = 5.0 * kPi / 180.0;
  logical.spin_target = true;
  const auto encoded = adapter.command_to_protocol(logical);
  expect(encoded.value.has_value(), "finite logical command is accepted");
  expect(encoded.value && std::abs(encoded.value->yaw_mdeg - (-20000)) <= 1,
    "yaw sign and zero offset apply before degree*1000 encoding");
  expect(encoded.value && encoded.value->yaw_velocity_mdeg_s == -90000,
    "yaw velocity uses degree/s*1000 and sign without offset");
  expect(encoded.value && encoded.value->yaw_acceleration_mdeg_s2 == 180000,
    "yaw acceleration uses degree/s^2*1000 and sign without offset");
  expect(encoded.value && encoded.value->pitch_mdeg == -7000,
    "pitch sign and zero offset encode correctly");
  expect(encoded.value && encoded.value->spin_target,
    "spin_target passes through the logical-to-protocol adapter");

  ul_bcp::GimbalFeedback raw;
  raw.gimbal_mode = 1;
  raw.yaw_mdeg = -20000;
  raw.pitch_mdeg = -7000;
  raw.yaw_velocity_mdeg_s = -90000;
  raw.yaw_acceleration_mdeg_s2 = 180000;
  const auto decoded = adapter.feedback_from_protocol(raw);
  expect(decoded.value && near(decoded.value->yaw, logical.yaw),
    "feedback conversion reverses yaw sign and zero offset");
  expect(decoded.value && near(decoded.value->pitch, logical.pitch),
    "feedback conversion reverses pitch sign and zero offset");

  logical.pitch = 80.0 * kPi / 180.0;
  expect(adapter.command_to_protocol(logical).error ==
    ul_bcp::GimbalAdapterError::kPitchOutOfRange,
    "out-of-range pitch command is rejected");

  config.yaw_sign = 0.5;
  expect(!ul_bcp::GimbalAngleAdapter(config).valid_configuration(),
    "non-unit sign configuration is rejected");
}

void test_feedback_anomalies()
{
  ul_bcp::GimbalAngleAdapter adapter;
  ul_bcp::GimbalFeedback first;
  first.gimbal_mode = 1;
  first.yaw_mdeg = 1080000;
  const auto accepted = adapter.feedback_from_protocol(first);
  expect(accepted.value && accepted.value->yaw > 6.0 * kPi - 1.0e-5,
    "continuous yaw over 360 degrees remains valid");

  auto bad_pitch = first;
  bad_pitch.pitch_mdeg = 90000;
  expect(adapter.feedback_from_protocol(bad_pitch).error ==
    ul_bcp::GimbalAdapterError::kPitchOutOfRange,
    "implausible feedback pitch is rejected");

  auto limit_pitch = first;
  limit_pitch.pitch_mdeg = -60000;
  expect(adapter.feedback_from_protocol(limit_pitch).value.has_value(),
    "feedback pitch at protocol limit is accepted");

  auto bad_velocity = first;
  bad_velocity.yaw_velocity_mdeg_s = 900000;
  expect(adapter.feedback_from_protocol(bad_velocity).error ==
    ul_bcp::GimbalAdapterError::kYawVelocityOutOfRange,
    "implausible feedback yaw velocity is rejected");

  auto jumped = first;
  jumped.yaw_mdeg += 180000;
  expect(adapter.feedback_from_protocol(jumped, accepted.value, 0.01).error ==
    ul_bcp::GimbalAdapterError::kYawDiscontinuity,
    "continuous-yaw discontinuity is rejected using elapsed time");

  expect(adapter.feedback_from_protocol(jumped, accepted.value, 0.5).value.has_value(),
    "continuity comparison resets after a long feedback gap");
}

}  // namespace

int main()
{
  test_nearest_continuous_yaw();
  test_units_signs_offsets_and_limits();
  test_feedback_anomalies();
  if (failures != 0) {
    std::cerr << failures << " gimbal adapter test(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "All gimbal adapter tests passed\n";
  return EXIT_SUCCESS;
}
