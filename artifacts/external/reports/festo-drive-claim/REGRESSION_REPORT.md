# Regression check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Robot `festo_esbf_bs_32_400_10p`, task `drive_torque_screen`, condition `synthetic_sample_above_datasheet`, declared class `synthetic_fixture`.

This tool confirmed a physical measurement: `false`.

Exit class: `requirement_violation`.

## Recording

- SHA-256: `88f505b65cddd48e599c106e74c380b2867b150eac15dafe61990bb3119b8fa0`
- Config SHA-256: `b0733ca4d77d522f182f01dd2c068e3210dc4cee3f78378b624c1794f9d5e956`
- Evidence SHA-256: `5dfedf32963eb806b5188dad9294d596700d6f65475f8b29ed3edfc877d70a8b`
- Profile `ros2`, library `realityos-ros2-native/v1`
- Duration ns: `0`
- Chunks: 1, compression `zstd`, chunk filter used: true
- Bytes read from chunks or linear scan: 322, file bytes: 1316
- Max chunk request: 322 bytes, max uncompressed chunk selected for read: 714 bytes
- Wall time: 4 ms, messages decoded: 1

## Channels

| Topic | Schema | Messages | Support |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 1 | decodable |
| `/wrench` | `geometry_msgs/WrenchStamped` | 1 | decodable |

## recording_integrity

Inputs:

- channel summary
- configured clock
- mcap recorder sequence
- decoded std_msgs/String payloads

Assumptions:

- Applicability of a gap or sequence finding requires the configured clock or the recorder sequence. A topic name is not used as a sensor-health signal.

Applicability: `applicable`. timestamps use the configured log_time clock

Threshold source: no gap or stale bound was configured.

No findings.

Observations:

- `/joint_states` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":null,"header_absent":0,"header_minus_log_ns":0,"header_offset_drift_ns":null,"late_median_header_minus_log_ns":null,"log_time_ns":1000000000,"max_abs_delta_ns":0,"max_header_minus_log_ns":0,"median_header_minus_log_ns":0.0,"min_header_minus_log_ns":0,"samples":1}
- `/joint_states` `message_count`: 1
- `/joint_states` `samples`: 1
- `/joint_states` `stream_coverage`: {"clock":"log_time","first_ns":1000000000,"last_ns":1000000000,"samples":1}
- `recording` `proven_sensor_drop`: "unavailable"

Limitations:

- A missing or jumped MCAP sequence is the recorder's sequence. It is not proof that a sensor dropped a sample before the recorder.
- These decoded message types do not carry a sensor sequence, so a proven sensor drop is unavailable.
- Message counts for image and cloud topics come from the MCAP summary. Their payloads were not loaded.
- header_minus_log_ns is the header stamp minus the MCAP log time at the largest absolute difference on that topic. median_header_minus_log_ns is the middle of the samples that have a header, so a large median is an offset across the topic and not one extreme sample. It is not a proven sensor drop. The difference becomes an anomaly only when clock.compare_header_and_log is true and integrity.stale_ns is set.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## actuator_motion

Inputs:

- configured joint identities
- joint state position, velocity, and effort fields

Assumptions:

- Limits apply only where the config names the joint, the unit, and the numeric bound.

Applicability: `applicable`. configured joints are checked where samples and units exist

Threshold source: joints[].position_min, position_max, velocity_abs_max, effort_abs_max, tracking.position_residual_max, numeric.accel_abs_max, numeric.jerk_abs_max.

| Kind | Requirement | Severity | Subject | Time | Summary |
|---|---|---|---|---|---|
| `requirement_violation` | `festo_8022568_max_drive_torque` | fail | `/joint_states/drive` | 1000000000 | 1 sample(s) are at or beyond the absolute torque limit 2 from https://ftp.festo.com/public/PNEUMATIC/SOFTWARE_SERVICE/DataSheet/EN_GB/8022568.pdf@datasheet-text-extracted-2026-11-28; import-hash-checked; original-file-checked |

Observations:

- `/joint_states/drive` `derivative`: {"reason":"insufficient samples","series":"recorded"}
- `/joint_states/drive` `position_range`: {"max":0.0,"min":0.0,"unit":"rad"}
- `tracking` `command_observation`: "not configured"

Limitations:

- Effort or torque saturation is unavailable unless effort_semantics is torque or force and effort_abs_max is set, or an applicable ed.local-limit-claim/v1 matches the joint identity. The topic name is not used. A claim that is not applicable withholds an operator effort bound.
- Acceleration and jerk are backward differences on the configured clock. Intervals at or below zero, and intervals above integrity.max_gap_ns when that bound is set, are skipped. min_positive_dt_ns is the shortest interval used anywhere in the estimate. peak_dt_ns is the interval at the reported maximum, and peak_time_ns is that sample's time on the configured clock. The two intervals can differ. Neither value is a measured joint jerk. A command topic is labeled series command and is not observed joint motion.
- A tracking residual above a configured bound is a requirement violation of that bound. It is not an independently confirmed mechanical failure. The observation records the command-clock time of the largest residual.
- The JointState velocity array is reported as velocity_field_abs_max when it is present and aligned with the joint names. That recorded field is not a confirmed joint-speed measurement. The envelope is applied only when velocity_abs_max is set and velocity_unit is not unspecified.
- An effort-limit finding that coincides with a tracking violation is a suspected cause only.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## contact_grasp

Inputs:

- shadow hold profile when configured
- wrench samples whose measurement role is configured

Assumptions:

- Per-finger force direction is used only for the frozen shadow-hold finger sample. A wrist wrench without a qualified contact model does not receive that screen.

Applicability: `unavailable`. no shadow-hold profile and no wrench measurement were configured

Threshold source: shadow_hold requirements, or wrenches[].force_abs_max and torque_abs_max.

No findings.

Limitations:

- The frozen 21006 screen is the existing post-close rule. It is not a new physical model and it does not confirm a measurement.
- A topic name is not a force direction.
- Frame resolution uses recorded transforms. A missing or non-unit rotation leaves the direction inconclusive.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## command_sequence

Inputs:

- joint trajectory time_from_start
- optional command id topic
- CommandLedger duplicate command id rule

Assumptions:

- CommandLedger::check reports replayed command_id only when the same non-empty command id is presented again. Repeated joint targets without an id are not that condition and are not described as replay attacks.

Applicability: `unavailable`. no trajectory, command id topic, or command relationship was configured

Threshold source: trajectory time_from_start monotonicity; CommandLedger duplicate id rule when command ids are present.

No findings.

Limitations:

- Repeated legitimate joint commands are not replay attacks. The ledger rule is applied only to configured command ids.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## end_effector_pose

Inputs:

- geometry_msgs/PoseArray position and quaternion fields
- configured pose component bounds

Assumptions:

- A pose array index is not a link name. Position components are meters only when units.pose_position is m. A quaternion norm error is dimensionless and is a requirement only when that bound is configured with unit 1.

Applicability: `unavailable`. no pose array topic was configured

Threshold source: no pose bound was configured.

No findings.

Limitations:

- The message does not name individual poses. Index 0 is the first pose in the array. The topic-level position maximum mixes every index. The per-index observations do not assign those indexes to links.
- No inverse kinematics or link length is applied. A position number is the field in the message.
- A bound whose unit does not match the configured unit is not applied.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## Limits

- Offline check of a recording. It does not command the robot.
- Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.
- This tool did not witness the robot. recording_class is a declaration, not a measurement.
- Force direction, actuator effort semantics, and physical applicability come from the config. A topic name is not that evidence.
- Image, point-cloud, laser, and camera-info payloads are not decoded and are not retained.
- A time gap is not a proven dropped sensor message. These message types do not carry a sensor sequence.
- Repeated joint targets without a command id are not replay attacks.

Exit code 0 means no requirement violation or confirmed failure was found. Exit class `checks_incomplete` means at least one check is inconclusive, so that code is not a completed check. Exit 3 means a requirement violation or confirmed failure is present. Exit 4 is a tool error. Exit 5 with `--strict` means a requested check was unavailable or inconclusive. An anomaly does not by itself change the exit class.
