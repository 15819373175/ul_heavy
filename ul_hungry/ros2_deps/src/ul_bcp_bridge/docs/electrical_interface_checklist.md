# H723 electrical/firmware follow-up checklist

No file under `Engineering_Robot_H723_` was changed by this integration. The following work
must be agreed and implemented by the electrical/firmware side before entity live-fire use.

1. Confirm the common frame is exactly `FF 05 ID LEN Payload SC AC` and that SC/AC include
   bytes from `FF` through the final payload byte.
2. Implement `0x22` RX with a 17-byte payload, little-endian signed int32 fields and
   degree*1000 units. Treat mode=2 as a request, not one projectile per received frame.
3. Add an MCU-side request edge/rate policy, referee constraints, thermal/ammunition checks,
   launcher interlocks and a command watchdog. The MCU remains the final authority.
4. Implement `0x23` TX with a 25-byte payload at the agreed rate (target 100 Hz): mode,
   continuous yaw, pitch, eight untouched reserved bytes, yaw velocity, yaw acceleration.
   Do not wrap continuous yaw to +/-360 degrees.
5. Freeze the entity `0x24` contract. The host currently implements only the provisional
   seven-byte candidate: `can_fire:u8`, `reject_reason:u8`, `bullet_speed_mmps:u32`,
   `launcher_state:u8`.
6. Freeze `reject_reason` numeric values and document whether `can_fire` already incorporates
   every MCU/referee/launcher interlock.
7. Freeze launcher-state values: 0 not installed, 1 installed/unlocked, 2 locked and first
   valid shot unconfirmed, 3 valid first shot confirmed, 255 unknown/fault.
8. When state=2 and all other safety conditions pass, `can_fire` must permit the first request;
   otherwise the system deadlocks before it can ever reach state=3.
9. Report `bullet_speed_mmps=0` when no official measurement exists. The host uses an explicit
   planning fallback but will not treat that fallback as measured or as fire permission.
10. Preserve existing `0x12`, `0x20` and `0x21` field contracts. UL uses only `0x12`; UC arm
    integration will be added later through the same single-owner bridge.
11. Define MCU watchdog behavior for stale `0x12` and `0x22`; safe outputs must be zero chassis
    command, no gimbal control and no fire request.
12. Perform virtual-H723 and non-projectile bench acceptance before connecting the launcher.
13. Confirm whether entity firmware actually produces 0x10, 0x11 and 0x13. The current host
    treats 0x10 only as MCU velocity-command information; it must not be relabeled as measured
    velocity. Freeze the provisional 0x11 24-byte six-int32 layout before navigation use.
14. Confirm 0x13 axes and signs. Euler is currently interpreted as degree*10000, gyroscope as
    rad/s*10000 (no second degree conversion), and acceleration as m/s^2*10000.
15. Remove or explicitly arbitrate the MCU-side addition of remote-control velocity and host
    0x12. The upper-computer mux cannot prevent an internal MCU source from being added later.
16. Add an MCU USB/0x12 disconnect watchdog. Continuous host zero commands are defense in
    depth, not a substitute for an MCU-side timeout.

Out of scope for this first version: MCU timestamp, quaternion feedback and clock alignment.
