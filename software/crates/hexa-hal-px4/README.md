# hexa-hal-px4

`ModuleHal` for the HX-500 companion computer (Raspberry Pi CM5) talking MAVLink v2 to PX4 on
the Pixhawk 6C Mini (ADR-0002). Nothing in this crate has run against PX4: not SITL, not HIL,
not the flight controller.

## What is implemented

| Part | File | Evidence |
|---|---|---|
| ENU↔NED, FLU↔FRD for vectors, attitudes, yaw (ENU yaw 0 = NED +90°) | `src/frames.rs` | unit tests (geometry) |
| MAVLink v2 framing, X.25 CRC with CRC_EXTRA, sequence counter, payload trimming and zero extension | `src/mavlink/` | golden vectors from pymavlink 2.4.50 |
| Streaming parser: any chunking, resync on garbage, bad CRC rejected, unknown ids skipped, signatures skipped (not verified) | `src/mavlink/codec.rs` | `tests/codec_stream.rs` |
| Messages: HEARTBEAT 0, ATTITUDE_QUATERNION 31, LOCAL_POSITION_NED 32, HIGHRES_IMU 105, BATTERY_STATUS 147, ESC_STATUS 291, SET_POSITION_TARGET_LOCAL_NED 84, SET_ATTITUDE_TARGET 82 (+`thrust_body`), COMMAND_LONG 76, PARAM_SET 23 | `src/mavlink/{telemetry,commands}.rs` | golden vectors |
| `Px4Link`: telemetry in HAL types, offboard handshake (pre-stream → DO_SET_MODE → ARM, retried until the heartbeat confirms), 20 Hz keep-alive, 1 Hz companion heartbeat, land, disarm, failsafe | `src/link/` | unit tests, fake PX4 (*simulated*) |
| `Px4Hal<ByteLink, DockSensors, SwarmRadio, Clock, RelativeSensing>` and in-memory fakes | `src/hal/` | `tests/loopback.rs`, incl. `hexa_node::ModuleSoftware` arming and climbing through it |
| UDP adapter for PX4 SITL (127.0.0.1:14540) | `src/bin/px4_sitl_link.rs` | compiles; **never run** (PX4 not installed) |

The main loop calls `Px4Hal::service()` every cycle before `ModuleSoftware::step`.

## Mapping and what is assumed

- **Failsafe.** `NavState.valid` is false until attitude and position have arrived, when either is
  older than 0.3 s, or when PX4's heartbeat is older than 2 s (*assumed* thresholds).
  `hexa-drone` acts on it (`controller/nav_loss.rs`): no new decision and no latch command, last
  flight command repeated, module reported unhealthy, and a free-flying module lands at
  0.3 m/s after 2 s (*assumed* thresholds). If PX4's heartbeat is gone too, nothing reaches
  PX4, and PX4's own offboard-loss failsafe acts.
- **Leaving offboard.** Once the link has had the vehicle armed in offboard, any exit it did not
  ask for (RC mode switch, pilot disarm, PX4 failsafe) latches a hand-over. No mode or arm
  request is sent again until the software starts a new command phase (Land or Disarm) or the
  operator calls `Px4Link::reengage`. A pilot's disarm is never undone.
- **MAVLink v1.** The parser reads v2 only. PX4 with `MAV_PROTO_VER = 0` answers in v2 once it
  has seen a v2 frame, and the companion's heartbeat is v2 (*assumed* from PX4 documentation).
- **Lateral path and `thrust_body`.** Upstream MAVLink defines
  `ATTITUDE_TARGET_TYPEMASK_THRUST_BODY_SET` (bit 5, value 32), and PX4 reads `thrust_body` only
  when it is set. The mask therefore sets it (0x27). Taken from memory of upstream; pymavlink
  2.4.50 lacks the enum entry (*assumed*). The normalised thrust is assumed linear in force
  (PX4's `THR_MDL_FAC` thrust curve is not modelled).
- **Disarm** is never forced (no 21196 magic); PX4 refuses it in the air.
- **Land** is MAV_CMD_NAV_LAND at the current position; `descent_rate` is written to
  `MPC_LAND_SPEED` first.
- **FlightProfile** → PARAM_SET: `MC_ROLLRATE_K`, `MC_PITCHRATE_K`, `MC_YAWRATE_K` = base ×
  `inertia_scale`; `MPC_Z_P`, `MPC_Z_VEL_P_ACC` = base × `vertical_gain_scale`. Names and base
  values (1, 1, 1, 1.0, 4.0) are PX4 defaults as remembered, *assumed*. PARAM_VALUE echoes are
  not read, so a lost PARAM_SET goes unnoticed (open).
- **thrust_ff / load** has no PX4 input. It is sent as extra upward acceleration feed-forward,
  `thrust_ff / mass` (*assumed* equivalent).
- **lateral_thrust** (ADR-0009) needs the fully actuated path: with `LateralConfig::enabled`
  (default **off**) the link sends SET_ATTITUDE_TARGET with a level attitude at the target yaw
  and `thrust_body` from a companion-side PD force law, the horizontal part capped at 2.62 N
  (ADR-0009, *calculated*). *Assumed, untested on PX4*: it needs `CA_ROTORn_AX/AY/AZ` set for the
  canted rotors and a PX4 that honours `thrust_body` in offboard. With the flag off, a
  lateral-thrust profile flies on position setpoints and PX4 tilts.
- **PX4 modes** are read from `custom_mode` (main mode byte 2: OFFBOARD 6, AUTO 4 with sub mode
  LAND 6), *assumed* from `px4_custom_mode.h` as remembered.
- **Telemetry time** is the companion arrival time; PX4's `time_boot_ms` is not mapped (no
  TIMESYNC).
- **Battery**: energy = PX4 state of charge × pack energy; unknown fields become NaN.
  Temperature in °C, as `SimHal` reports it.
- **Motors**: ESC i = rotor i (*assumed*, to be checked against the airframe), thrust =
  `thrust_max · (rpm / rpm_at_thrust_max)²` with a placeholder `rpm_at_thrust_max` of 24 000
  (*assumed*); an armed rotor below 300 rpm counts as failed.
- **ESC_STATUS and `thrust_body`** are missing from the common dialect bundled with pymavlink
  2.4.50. Their definitions in `tools/px4_supplement.xml` are typed from the upstream MAVLink
  definition as remembered (*assumed*); pymavlink's mavgen gives ESC_STATUS CRC_EXTRA 10.

## Needs PX4 SITL / HIL to validate

The offboard handshake and its timing on real PX4, the mode decoding, PARAM_SET names and
effect, the thrust-feed-forward mapping, NAV_LAND behaviour, ESC numbering and the rpm model,
and the whole lateral path (SIH or SITL with a canted-rotor airframe first).

## Regenerating the vectors

```bash
.venv/Scripts/python -m pip install pymavlink
.venv/Scripts/python software/crates/hexa-hal-px4/tools/gen_vectors.py
```

This rewrites `tests/golden/vectors.rs`. The message values are mirrored in
`tests/codec_golden.rs`; change both together.
