# Regression check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Robot `ur5e_aic_gazebo`, task `insert_grasped_connector`, condition `lerobot_episode_000000_resample`, declared class `external_recording_resampled`.

This tool confirmed a physical measurement: `false`.

Exit class: `completed_no_requirement_violation`.

## Recording

- SHA-256: `5f7efe1157a9268d179703266cbde4fdd0882d869b95e952c7e129d617653cee`
- Config SHA-256: `e7493473e9f92777aa9527ea0c3bbbb3a5fb80355650584e876b388a60da68f3`
- Evidence SHA-256: `e22370f8e9eb65f19a6d864fd500b1d668da4f56c5f1ef558bbe90c56ddcdb16`
- Profile `ros2`, library `realityos-ros2-native/v1`
- Duration ns: `100839241028`
- Chunks: 4, compression `zstd`, chunk filter used: true
- Bytes read from chunks or linear scan: 46770, file bytes: 70224
- Max chunk request: 15402 bytes, max uncompressed chunk selected for read: 65729 bytes
- Wall time: 16 ms, messages decoded: 1372

## Channels

| Topic | Schema | Messages | Support |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 686 | decodable |
| `/wrench` | `geometry_msgs/WrenchStamped` | 686 | decodable |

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

- `/joint_states` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":0.0,"header_absent":0,"header_minus_log_ns":0,"header_offset_drift_ns":0.0,"late_median_header_minus_log_ns":0.0,"log_time_ns":0,"max_abs_delta_ns":0,"max_header_minus_log_ns":0,"median_header_minus_log_ns":0.0,"min_header_minus_log_ns":0,"samples":686}
- `/joint_states` `interval_span_ns`: {"max_interval_ns":215129852,"min_positive_interval_ns":76983928,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `/joint_states` `median_interval_ns`: 166873931.0
- `/joint_states` `message_count`: 686
- `/joint_states` `samples`: 686
- `/joint_states` `stream_coverage`: {"clock":"log_time","first_ns":0,"last_ns":100839241028,"samples":686}
- `/wrench` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":0.0,"header_absent":0,"header_minus_log_ns":0,"header_offset_drift_ns":0.0,"late_median_header_minus_log_ns":0.0,"log_time_ns":0,"max_abs_delta_ns":0,"max_header_minus_log_ns":0,"median_header_minus_log_ns":0.0,"min_header_minus_log_ns":0,"samples":686}
- `/wrench` `interval_span_ns`: {"max_interval_ns":215129852,"min_positive_interval_ns":76983928,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `/wrench` `median_interval_ns`: 166873931.0
- `/wrench` `message_count`: 686
- `/wrench` `samples`: 686
- `/wrench` `stream_coverage`: {"clock":"log_time","first_ns":0,"last_ns":100839241028,"samples":686}
- `recording` `cross_stream_coverage`: {"clock":"log_time","note":"Overlap is the intersection of decoded streams that have at least two samples on the configured clock. A one-sample topic does not empty that intersection. The overlap is not proof that the streams observed one physical event, and a recorder timestamp is not a capture timestamp.","overlap_empty":false,"overlap_end_ns":100839241028,"overlap_ns":100839241028,"overlap_start_ns":0,"single_sample_topics_excluded":true,"streams":[{"first_ns":0,"in_overlap":true,"last_ns":100839241028,"samples":686,"topic":"/joint_states"},{"first_ns":0,"in_overlap":true,"last_ns":100839241028,"samples":686,"topic":"/wrench"}]}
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

No findings.

Observations:

- `/joint_states/joint_0` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_0` `effort_semantics`: "unavailable"
- `/joint_states/joint_0` `position_range`: {"max":-0.15672965347766876,"min":-0.7196817994117737,"unit":"unspecified"}
- `/joint_states/joint_1` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_1` `effort_semantics`: "unavailable"
- `/joint_states/joint_1` `position_range`: {"max":-1.3535130023956299,"min":-1.8750957250595093,"unit":"unspecified"}
- `/joint_states/joint_2` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_2` `effort_semantics`: "unavailable"
- `/joint_states/joint_2` `position_range`: {"max":-1.474373698234558,"min":-1.7707445621490479,"unit":"unspecified"}
- `/joint_states/joint_3` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_3` `effort_semantics`: "unavailable"
- `/joint_states/joint_3` `position_range`: {"max":-0.8883858919143677,"min":-1.667711615562439,"unit":"unspecified"}
- `/joint_states/joint_4` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_4` `effort_semantics`: "unavailable"
- `/joint_states/joint_4` `position_range`: {"max":1.5885860919952393,"min":1.4023263454437256,"unit":"unspecified"}
- `/joint_states/joint_5` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `/joint_states/joint_5` `effort_semantics`: "unavailable"
- `/joint_states/joint_5` `position_range`: {"max":3.593832015991211,"min":1.4137625694274902,"unit":"unspecified"}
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

Applicability: `applicable`. configured wrench roles are applied; unmatched roles stay inconclusive

Threshold source: shadow_hold requirements, or wrenches[].force_abs_max and torque_abs_max.

No findings.

Observations:

- `/wrench` `wrench_component_abs_max`: {"force":21.11959457397461,"force_unit":"unspecified","torque":4.864021301269531,"torque_unit":"unspecified"}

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

## dataset_use

Inputs:

- dataset_use.intended_use
- dataset_use.required_topics
- dataset_use.required_evidence
- decoded channels and samples

Assumptions:

- Suitability is relative to the named use. It is not a universal quality score. An all-zero field is not a sensor fault without applicable semantics. A header-log difference is not proven latency. Recorder time on an unread camera payload is not a capture timestamp.

Applicability: `applicable`. suitable_with_limitations for review_simulated_insertion_wrench

Threshold source: dataset_use in the config; no numeric quality score is computed.

No findings.

Observations:

- `dataset_use` `suitability`: {"intended_use":"review_simulated_insertion_wrench","not_a_universal_score":true,"reasons":["wrench samples were decoded and their unit is unspecified, so no force or torque limit was applied","The episode task text is an instruction, not a measured success or failure. No force limit is applied because the unit is unspecified."],"verdict":"suitable_with_limitations"}

Limitations:

- The source recording is not deleted or modified.
- This is not an industrial functional-safety conclusion.
- Unusual or imperfect episodes stay in the report when they are useful for evaluation.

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
