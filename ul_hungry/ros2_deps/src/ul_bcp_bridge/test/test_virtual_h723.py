#!/usr/bin/env python3

import importlib.util
import pathlib
import struct
import unittest


SCRIPT = pathlib.Path(__file__).parents[1] / "scripts" / "virtual_h723.py"
SPEC = importlib.util.spec_from_file_location("virtual_h723", str(SCRIPT))
virtual_h723 = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(virtual_h723)


class VirtualH723Test(unittest.TestCase):
    def test_embedded_self_test(self):
        self.assertEqual(virtual_h723.self_test(), 0)

    def test_default_never_grants_fire(self):
        simulator = virtual_h723.VirtualH723(allow_fire_permit=False, stage_period=1.0)
        locked_time = simulator.start_time + 2.1
        parser = virtual_h723.StreamParser()
        frames = parser.feed(simulator.shoot_status_frame(locked_time))
        can_fire, _, _, state = struct.unpack("<BBIB", frames[0][1])
        self.assertEqual(can_fire, 0)
        self.assertEqual(state, virtual_h723.LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED)

    def test_locked_unconfirmed_can_grant_first_request(self):
        simulator = virtual_h723.VirtualH723(allow_fire_permit=True, stage_period=1.0)
        locked_time = simulator.start_time + 2.1
        parser = virtual_h723.StreamParser()
        frames = parser.feed(simulator.shoot_status_frame(locked_time))
        can_fire, _, _, state = struct.unpack("<BBIB", frames[0][1])
        self.assertEqual(can_fire, 1)
        self.assertEqual(state, virtual_h723.LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED)

    def test_bad_sc_and_ac_are_rejected(self):
        frame = bytearray(virtual_h723.encode_frame(0x23, bytes(25)))
        parser = virtual_h723.StreamParser()
        frame[-2] ^= 1
        self.assertEqual(parser.feed(bytes(frame)), [])
        frame = bytearray(virtual_h723.encode_frame(0x23, bytes(25)))
        frame[-1] ^= 1
        self.assertEqual(parser.feed(bytes(frame)), [])
        self.assertEqual(parser.checksum_errors, 2)

    def test_one_thousand_feedback_frames_for_100hz_run(self):
        simulator = virtual_h723.VirtualH723()
        parser = virtual_h723.StreamParser()
        stream = bytearray()
        now = simulator.start_time
        for _ in range(1000):
            now += 0.01
            simulator.update(now)
            stream.extend(simulator.gimbal_frame())
        decoded = []
        for offset in range(0, len(stream), 37):
            decoded.extend(parser.feed(stream[offset:offset + 37]))
        self.assertEqual(len(decoded), 1000)
        self.assertTrue(all(frame_id == virtual_h723.ID_GIMBAL_FEEDBACK
                            for frame_id, _ in decoded))

    def test_provisional_chassis_feedback_layouts(self):
        simulator = virtual_h723.VirtualH723()
        simulator.chassis.linear_x = 1.25
        simulator.chassis.angular_z = -0.5
        parser = virtual_h723.StreamParser()
        frames = parser.feed(
            simulator.chassis_command_feedback_frame() +
            simulator.odometry_frame_provisional() + simulator.chassis_imu_frame())
        self.assertEqual(
            [(frame_id, len(payload)) for frame_id, payload in frames],
            [(0x10, 12), (0x11, 24), (0x13, 36)])
        gyro_z = struct.unpack("<9i", frames[2][1])[5]
        self.assertEqual(gyro_z, -5000)  # rad/s*10000, no degree conversion

    def test_100hz_gimbal_with_interleaved_chassis_protocols(self):
        simulator = virtual_h723.VirtualH723()
        parser = virtual_h723.StreamParser()
        stream = bytearray()
        now = simulator.start_time
        for index in range(500):
            now += 0.01
            simulator.update(now)
            stream.extend(simulator.gimbal_frame())
            if index % 2 == 0:
                stream.extend(simulator.odometry_frame_provisional())
                stream.extend(simulator.chassis_imu_frame())
        decoded = []
        for offset in range(0, len(stream), 29):
            decoded.extend(parser.feed(stream[offset:offset + 29]))
        counts = {0x23: 0, 0x11: 0, 0x13: 0}
        for frame_id, _ in decoded:
            counts[frame_id] += 1
        self.assertEqual(counts, {0x23: 500, 0x11: 250, 0x13: 250})


if __name__ == "__main__":
    unittest.main()
