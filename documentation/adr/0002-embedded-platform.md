# ADR-0002: Embedded computing and flight-control hardware

Status: accepted (2026-12-22)

## Context

Each module must stabilise itself at 400 Hz+, take part in a distributed swarm protocol,
estimate relative pose to neighbours for docking (camera fiducials and/or UWB), read dock
force sensors and run formation planning when elected coordinator.

## Decision

Two processors per module, split by real-time class:

1. **Flight controller: Holybro Pixhawk 6C Mini (STM32H743) running PX4.** Rate/attitude
   control, motor mixing, ESC output (DShot), IMU/baro, failsafe. Docked operation uses PX4
   offboard mode: position/attitude setpoints when free-flying, direct actuator setpoints
   (`ActuatorMotors` via uXRCE-DDS or MAVLink `SET_ACTUATOR_CONTROL_TARGET`) when the platform
   wrench allocator runs. A custom hexarotor airframe with per-rotor failure handling is configured.
2. **Companion computer: Raspberry Pi Compute Module 5 (4 GB, quad Cortex-A76)** on a minimal
   carrier, running `hexa-node` (Rust, aarch64 Linux). Swarm agent, docking controller,
   formation planner, sensor fusion for dock alignment, telemetry.

Peripherals: 2.4/5 GHz Wi-Fi in 802.11s mesh (or ESP32-based ESP-NOW bridge as a fallback
radio), Qorvo DW3000 UWB modules for inter-module ranging, one global-shutter camera
(e.g. Raspberry Pi Global Shutter) looking at AprilTags on neighbouring dock faces,
Hall-effect latch sensors and a 3-axis load cell per receptacle (HX711-class ADC or ADS131).

## Alternatives

| Option | Verdict |
|---|---|
| NVIDIA Jetson Orin Nano | 10–20× NN throughput; worth it once docking uses learned perception. 2–3× power and mass. Kept as upgrade path: `hexa-node` is plain aarch64 Linux. |
| Raspberry Pi Zero 2 W | Too little headroom for vision + planner at 50 Hz. |
| Everything on the FC (custom PX4 module) | Couples swarm logic to the RTOS build; harder SIL. Rejected. |
| ArduPilot instead of PX4 | Equally viable; PX4 chosen for uXRCE-DDS and actuator-level offboard. |

## Consequences

`hexa-hal` defines the interface both processors meet at. `hexa-hal-px4` implements it over
MAVLink. The simulation implements it with modelled sensors and a PX4-like attitude loop,
so the swarm/docking code is identical in SIL and on the module.

**Update 2026-12-23: `hexa-hal-px4` exists.** It speaks MAVLink v2 with its own small codec
(no MAVLink crate), flies PX4 in offboard mode with SET_POSITION_TARGET_LOCAL_NED (position,
velocity and acceleration feed-forward, yaw), writes the `FlightProfile` as PARAM_SET and reads
attitude, local position, IMU, battery and ESC telemetry. Its codec is checked against byte
vectors packed by pymavlink, its offboard handshake and failsafe against a fake PX4 written
for the tests (*simulated*). It has not run against PX4 SITL, HIL or the Pixhawk; that is the
next step. The docked lateral path (ADR-0009) is implemented as SET_ATTITUDE_TARGET with a
level attitude and `thrust_body`, off by default and *assumed, untested on PX4*. Direct
actuator setpoints (`SET_ACTUATOR_CONTROL_TARGET`) are not implemented. See
`software/crates/hexa-hal-px4/README.md`.
