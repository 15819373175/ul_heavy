#include "ul_bcp_bridge/bcp_codec.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

namespace
{
int failures = 0;
void expect(bool value, const std::string & name)
{
  if (value) std::cout << "[PASS] " << name << '\n';
  else {std::cerr << "[FAIL] " << name << '\n'; ++failures;}
}

ul_bcp::Frame one(const std::vector<std::uint8_t> & bytes)
{
  ul_bcp::StreamParser parser;
  const auto frames = parser.feed(bytes);
  return frames.at(0);
}
}

int main()
{
  using ul_bcp::Codec;
  auto imu = Codec::decode_generic_imu(one(Codec::encode_generic_imu({-1, 2, -3})));
  expect(imu && imu->yaw == -1 && imu->roll == -3, "0x01 generic IMU round trip");

  auto feedback = Codec::decode_chassis_command_feedback(
    one(Codec::encode_chassis_command_feedback({10000, -20000, 30000})));
  expect(feedback && feedback->velocity_y == -20000,
    "0x10 MCU velocity-command feedback round trip");

  auto keyboard = Codec::decode_keyboard_data(one(Codec::encode_keyboard_data({0xA55A})));
  expect(keyboard && keyboard->bits == 0xA55A, "0x14 uint16 round trip");

  auto robot = Codec::decode_robot_command(
    one(Codec::encode_robot_command({-10, 20, -30, 4, 0x1234})));
  expect(robot && robot->target_x == -10 && robot->keyboard_command == 4 &&
    robot->target_robot_id == 0x1234, "0x34 exact 15-byte layout round trip");

  auto map = Codec::decode_client_map_command(
    one(Codec::encode_client_map_command({0x2345, 0x89ABCDEFU, 0x01234567U})));
  expect(map && map->target_robot_id == 0x2345 && map->target_x == 0x89ABCDEFU,
    "0x35 unsigned layout round trip");

  auto voice = Codec::decode_voice_control(
    one(Codec::encode_voice_control({10000, -20000, 30000})));
  expect(voice && voice->velocity_y == -20000, "0x38 legacy voice codec round trip");

  auto shooter = Codec::decode_legacy_shooter(
    one(Codec::encode_legacy_shooter({1, -123456, -7})));
  expect(shooter && shooter->is_shoot == 1 && shooter->bullet_velocity == -123456 &&
    shooter->remaining_bullets == -7, "0x40 legacy shooter codec round trip");

  expect(Codec::decode_manifold_control(one(Codec::encode_manifold_control(2))).value() == 2,
    "0x50 control byte round trip");
  expect(Codec::decode_control_mode(one(Codec::encode_control_mode(3))).value() == 3,
    "0x60 control byte round trip");

  auto error = Codec::decode_device_error(one(Codec::encode_device_error({2, 3, 4})));
  expect(error && error->level == 2 && error->module == 3 && error->code == 4,
    "0xE0 error feedback round trip");
  expect(Codec::decode_heartbeat(one(Codec::encode_heartbeat(1))).value() == 1,
    "0xF0 heartbeat round trip");

  const auto keyboard_frame = one(Codec::encode_keyboard_data({1}));
  const auto voice_frame = one(Codec::encode_voice_control({1, 2, 3}));
  expect(keyboard_frame.payload.size() == 2 && voice_frame.payload.size() == 12,
    "0x14/0x38 compatibility codecs preserve Python payload sizes");

  if (failures) return EXIT_FAILURE;
  std::cout << "All legacy non-arm codec tests passed\n";
  return EXIT_SUCCESS;
}
