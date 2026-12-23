#include "ul_bcp_bridge/chassis_control_mux.hpp"
#include "ul_bcp_bridge/chassis_data_adapter.hpp"
#include "ul_bcp_bridge/realtime_command_slots.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace
{
int failures = 0;
void expect(bool ok, const std::string & name)
{
  if (ok) std::cout << "[PASS] " << name << '\n';
  else {std::cerr << "[FAIL] " << name << '\n'; ++failures;}
}
bool near(double a, double b, double e = 1e-6) {return std::abs(a - b) < e;}

ul_bcp::ChassisCommand command(double x, double y = 0.0, double w = 0.0)
{
  ul_bcp::ChassisCommand result;
  result.linear_x = x;
  result.linear_y = y;
  result.angular_z = w;
  return result;
}

void test_mux()
{
  ul_bcp::ChassisMuxConfig config;
  config.switch_debounce_s = 0.02;
  config.switch_stop_cycles = 1;
  ul_bcp::ChassisControlMux mux(config);
  expect(mux.valid_configuration(), "chassis mux configuration is valid");

  expect(mux.update(ul_bcp::ChassisControlSource::kNavigation, command(1.0), 0.0),
    "navigation update accepted");
  expect(!mux.select(0.0).valid_source, "new source waits for debounce");
  expect(mux.select(0.03).stopped_for_switch, "owner switch inserts a zero-speed cycle");
  auto selected = mux.select(0.05);
  expect(selected.valid_source && selected.owner == ul_bcp::ChassisControlSource::kNavigation,
    "navigation owns chassis after debounce and stop cycle");

  mux.update(ul_bcp::ChassisControlSource::kVoice, command(0.5), 0.06);
  expect(mux.select(0.06).owner == ul_bcp::ChassisControlSource::kNavigation,
    "higher priority source is debounced without abrupt takeover");
  expect(mux.select(0.09).stopped_for_switch, "priority switch first commands zero speed");
  selected = mux.select(0.11);
  expect(selected.owner == ul_bcp::ChassisControlSource::kVoice,
    "voice takes priority over navigation");

  mux.update(ul_bcp::ChassisControlSource::kKeyboard, command(9.0, -9.0, 9.0), 0.12);
  mux.select(0.12);
  mux.select(0.15);
  selected = mux.select(0.18);
  expect(selected.owner == ul_bcp::ChassisControlSource::kKeyboard,
    "keyboard has highest configured priority");
  expect(selected.input_was_limited && near(selected.command.linear_x, 2.0) &&
    near(selected.command.linear_y, -2.0) && near(selected.command.angular_z, 4.0),
    "selected command is limited before transmission");

  mux.update(ul_bcp::ChassisControlSource::kKeyboard, command(0.0), 0.19);
  selected = mux.select(0.19);
  expect(selected.valid_source && selected.owner == ul_bcp::ChassisControlSource::kKeyboard &&
    near(selected.command.linear_x, 0.0),
    "fresh zero command retains authority and cannot expose a lower-priority source");
  selected = mux.select(1.0);
  expect(!selected.valid_source && near(selected.command.linear_x, 0.0),
    "all timed-out sources continuously select zero speed");

  ul_bcp::ChassisMuxConfig disabled = config;
  disabled.keyboard.enabled = false;
  ul_bcp::ChassisControlMux disabled_mux(disabled);
  disabled_mux.update(ul_bcp::ChassisControlSource::kKeyboard, command(1.0), 0.0);
  expect(!disabled_mux.select(1.0).valid_source, "disabled control source cannot own chassis");
}

void test_odometry_and_imu()
{
  ul_bcp::ChassisDataAdapter adapter;
  ul_bcp::ChassisOdometryRaw raw_odom{10000, -20000, 5000, 12500, -35000, 15708};
  const auto encoded_odom = ul_bcp::Codec::encode_chassis_odometry_provisional(raw_odom);
  ul_bcp::StreamParser parser;
  const auto frames = parser.feed(encoded_odom);
  const auto decoded_odom = ul_bcp::Codec::decode_chassis_odometry_provisional(frames.at(0));
  expect(encoded_odom.size() == 30U && decoded_odom.has_value(),
    "provisional 0x11 is a 24-byte payload and decodes");
  const auto odom = adapter.odometry(*decoded_odom);
  expect(odom && near(odom->velocity_x, 1.0) && near(odom->position_y, -3.5),
    "0x11 scale 10000 is applied");
  expect(odom && near(odom->yaw, 1.5708), "0x11 yaw remains radians after scaling");

  ul_bcp::ChassisImuRaw raw_imu;
  raw_imu.yaw_deg_scaled = 900000;
  raw_imu.pitch_deg_scaled = -100000;
  raw_imu.roll_deg_scaled = 50000;
  raw_imu.gyro_x_scaled = 12500;
  raw_imu.gyro_y_scaled = -25000;
  raw_imu.gyro_z_scaled = 37500;
  raw_imu.accel_z_scaled = 98100;
  parser.reset();
  const auto imu_frames = parser.feed(ul_bcp::Codec::encode_chassis_imu(raw_imu));
  const auto decoded_imu = ul_bcp::Codec::decode_chassis_imu(imu_frames.at(0));
  const auto imu = adapter.imu(*decoded_imu);
  expect(imu && near(imu->yaw, 3.14159265358979323846 / 2.0),
    "0x13 Euler degree*10000 converts to radians");
  expect(imu && near(imu->gyro_x, 1.25) && near(imu->gyro_y, -2.5),
    "0x13 gyro is already rad/s and is not converted twice");
  expect(imu && near(imu->accel_z, 9.81), "0x13 acceleration is m/s^2");
}

void test_realtime_latest_and_safety_slots()
{
  ul_bcp::RealtimeCommandSlots slots;
  slots.set(ul_bcp::RealtimeChannel::kChassis, {0x12, 1}, false);
  slots.set(ul_bcp::RealtimeChannel::kChassis, {0x12, 2}, false);
  auto frame = slots.pop();
  expect(frame && frame->at(1) == 2, "0x12 latest value replaces an unsent older command");

  slots.set(ul_bcp::RealtimeChannel::kVision, {0x22, 1}, false);
  slots.set(ul_bcp::RealtimeChannel::kChassis, {0x12, 0}, true);
  slots.set(ul_bcp::RealtimeChannel::kChassis, {0x12, 9}, false);
  frame = slots.pop();
  expect(frame && frame->at(0) == 0x12 && frame->at(1) == 0,
    "safety zero cannot be overwritten and preempts normal realtime traffic");
  frame = slots.pop();
  expect(frame && frame->at(0) == 0x22,
    "other realtime channel remains available after safety preemption");
}
}

int main()
{
  test_mux();
  test_odometry_and_imu();
  test_realtime_latest_and_safety_slots();
  if (failures) return EXIT_FAILURE;
  std::cout << "All stage-2 chassis tests passed\n";
  return EXIT_SUCCESS;
}
