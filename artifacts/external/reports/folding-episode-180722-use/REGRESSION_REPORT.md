# Regression check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Robot `dual_arx_r5a`, task `fold_tshirt_on_table`, condition `teleop_livingroom_sample`, declared class `external_recording`.

This tool confirmed a physical measurement: `false`.

Exit class: `strict_inconclusive`.

Strict mode withheld completion because at least one check is unavailable or inconclusive. This is not a completed check and not a requirement violation.

## Recording

- SHA-256: `4c7499a04a54ae139ff54ae577788f268a04c784d99cd64ebf81311c090cbd45`
- Config SHA-256: `19fc876aa4b01e3d43b9b3c3c0af3006b199fb748f2b9e8b96dc19a79d06d267`
- Evidence SHA-256: `5417ca505cc184e07161a00ffc0370208847ef7099469fd3e7e0e2e4fe5bfe6e`
- Profile `ros2`, library `mcap-ros2-support 0.5.7; mcap 1.4.0`
- Duration ns: `62878810568`
- Chunks: 207, compression `zstd`, chunk filter used: true
- Bytes read from chunks or linear scan: 148842195, file bytes: 149379258
- Max chunk request: 809968 bytes, max uncompressed chunk selected for read: 1115933 bytes
- Wall time: 446 ms, messages decoded: 25133

## Channels

| Topic | Schema | Messages | Support |
|---|---|---|---|
| `/camera_high/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 944 | bulk_skipped |
| `/camera_left_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 943 | bulk_skipped |
| `/camera_low/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 943 | bulk_skipped |
| `/camera_right_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 943 | bulk_skipped |
| `io_teleop/joint_cmd` | `sensor_msgs/JointState` | 6269 | decodable |
| `io_teleop/joint_states` | `sensor_msgs/JointState` | 6289 | decodable |
| `io_teleop/robot_info` | `std_msgs/msg/String` | 1 | decodable |
| `io_teleop/target_ee_poses` | `geometry_msgs/PoseArray` | 6287 | decodable |
| `io_teleop/target_gripper_status` | `sensor_msgs/JointState` | 6287 | decodable |

## recording_integrity

Inputs:

- channel summary
- configured clock
- mcap recorder sequence
- decoded std_msgs/String payloads

Assumptions:

- Applicability of a gap or sequence finding requires the configured clock or the recorder sequence. A topic name is not used as a sensor-health signal.

Applicability: `applicable`. timestamps use the configured log_time clock

Threshold source: integrity.max_gap_ns and integrity.stale_ns in the config.

No findings.

Observations:

- `/camera_high/color/image_raw/compressed` `message_count`: 944
- `/camera_left_wrist/color/image_raw/compressed` `message_count`: 943
- `/camera_low/color/image_raw/compressed` `message_count`: 943
- `/camera_right_wrist/color/image_raw/compressed` `message_count`: 943
- `io_teleop/joint_cmd` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-535931.5,"header_absent":0,"header_minus_log_ns":-9882432,"header_offset_drift_ns":146.5,"late_median_header_minus_log_ns":-535785.0,"log_time_ns":1762510141918199348,"max_abs_delta_ns":9882432,"max_header_minus_log_ns":-237997,"median_header_minus_log_ns":-535786.0,"min_header_minus_log_ns":-9882432,"samples":6269}
- `io_teleop/joint_cmd` `interval_span_ns`: {"max_interval_ns":26385916,"min_positive_interval_ns":1091696,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/joint_cmd` `median_interval_ns`: 10005222.0
- `io_teleop/joint_cmd` `message_count`: 6269
- `io_teleop/joint_cmd` `samples`: 6269
- `io_teleop/joint_cmd` `stream_coverage`: {"clock":"log_time","first_ns":1762510086469658391,"last_ns":1762510149338584485,"samples":6269}
- `io_teleop/joint_states` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-2000123862.5,"header_absent":0,"header_minus_log_ns":-2007562267,"header_offset_drift_ns":10420.5,"late_median_header_minus_log_ns":-2000113442.0,"log_time_ns":1762510095593237744,"max_abs_delta_ns":2007562267,"max_header_minus_log_ns":-1998038508,"median_header_minus_log_ns":-2000118717.0,"min_header_minus_log_ns":-2007562267,"samples":6289}
- `io_teleop/joint_states` `interval_span_ns`: {"max_interval_ns":17474431,"min_positive_interval_ns":2447640,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/joint_states` `median_interval_ns`: 9998514.0
- `io_teleop/joint_states` `message_count`: 6289
- `io_teleop/joint_states` `samples`: 6289
- `io_teleop/joint_states` `stream_coverage`: {"clock":"log_time","first_ns":1762510086469524809,"last_ns":1762510149347590177,"samples":6289}
- `io_teleop/robot_info` `message_count`: 1
- `io_teleop/robot_info` `samples`: 1
- `io_teleop/robot_info` `stream_coverage`: {"clock":"log_time","first_ns":1762510086468779609,"last_ns":1762510086468779609,"samples":1}
- `io_teleop/robot_info` `string_field`: {"configured_as_command_id":false,"count":1,"first_text":"DualArxR5a","first_truncated":false,"interpreted_as_units":false,"log_time_ns":1762510086468779609}
- `io_teleop/target_ee_poses` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-421454.0,"header_absent":0,"header_minus_log_ns":-8454448,"header_offset_drift_ns":4375.0,"late_median_header_minus_log_ns":-417079.0,"log_time_ns":1762510147574740731,"max_abs_delta_ns":8454448,"max_header_minus_log_ns":-243831,"median_header_minus_log_ns":-419704.0,"min_header_minus_log_ns":-8454448,"samples":6287}
- `io_teleop/target_ee_poses` `interval_span_ns`: {"max_interval_ns":21162224,"min_positive_interval_ns":1435860,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/target_ee_poses` `median_interval_ns`: 10007848.0
- `io_teleop/target_ee_poses` `message_count`: 6287
- `io_teleop/target_ee_poses` `samples`: 6287
- `io_teleop/target_ee_poses` `stream_coverage`: {"clock":"log_time","first_ns":1762510086469392394,"last_ns":1762510149336195178,"samples":6287}
- `io_teleop/target_gripper_status` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-316455.0,"header_absent":0,"header_minus_log_ns":-7017423,"header_offset_drift_ns":15458.0,"late_median_header_minus_log_ns":-300997.0,"log_time_ns":1762510116053143650,"max_abs_delta_ns":7017423,"max_header_minus_log_ns":-146707,"median_header_minus_log_ns":-308580.0,"min_header_minus_log_ns":-7017423,"samples":6287}
- `io_teleop/target_gripper_status` `interval_span_ns`: {"max_interval_ns":21007059,"min_positive_interval_ns":1644691,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/target_gripper_status` `median_interval_ns`: 10005222.5
- `io_teleop/target_gripper_status` `message_count`: 6287
- `io_teleop/target_gripper_status` `samples`: 6287
- `io_teleop/target_gripper_status` `stream_coverage`: {"clock":"log_time","first_ns":1762510086469605308,"last_ns":1762510149336397009,"samples":6287}
- `recording` `cross_stream_coverage`: {"clock":"log_time","note":"Overlap is the intersection of decoded streams that have at least two samples on the configured clock. A one-sample topic does not empty that intersection. The overlap is not proof that the streams observed one physical event, and a recorder timestamp is not a capture timestamp.","overlap_empty":false,"overlap_end_ns":1762510149336195178,"overlap_ns":62866536787,"overlap_start_ns":1762510086469658391,"single_sample_topics_excluded":true,"streams":[{"first_ns":1762510086469658391,"in_overlap":true,"last_ns":1762510149338584485,"samples":6269,"topic":"io_teleop/joint_cmd"},{"first_ns":1762510086469524809,"in_overlap":true,"last_ns":1762510149347590177,"samples":6289,"topic":"io_teleop/joint_states"},{"first_ns":1762510086468779609,"in_overlap":false,"last_ns":1762510086468779609,"samples":1,"topic":"io_teleop/robot_info"},{"first_ns":1762510086469392394,"in_overlap":true,"last_ns":1762510149336195178,"samples":6287,"topic":"io_teleop/target_ee_poses"},{"first_ns":1762510086469605308,"in_overlap":true,"last_ns":1762510149336397009,"samples":6287,"topic":"io_teleop/target_gripper_status"}]}
- `recording` `proven_sensor_drop`: "unavailable"

Limitations:

- A missing or jumped MCAP sequence is the recorder's sequence. It is not proof that a sensor dropped a sample before the recorder.
- These decoded message types do not carry a sensor sequence, so a proven sensor drop is unavailable.
- Message counts for image and cloud topics come from the MCAP summary. Their payloads were not loaded.
- A std_msgs/String payload is recorded text. It is not read as a unit, a frame, a joint name, or a command id. A command-id topic still uses the separate CommandLedger rule.
- header_minus_log_ns is the header stamp minus the MCAP log time at the largest absolute difference on that topic. median_header_minus_log_ns is the middle of the samples that have a header, so a large median is an offset across the topic and not one extreme sample. It is not a proven sensor drop. The difference becomes an anomaly only when clock.compare_header_and_log is true and integrity.stale_ns is set.
- Compressed image and camera-info payloads were not decoded. A recorder timestamp on those channels is not a capture timestamp, so vision-action alignment was not verified.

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

- `io_teleop/joint_cmd/left_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1292361,"peak_time_ns":1762510088008666093,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":887.5839605206844}
- `io_teleop/joint_cmd/left_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":742319.5167881837}
- `io_teleop/joint_cmd/left_joint1` `position_range`: {"max":0.40379227187279665,"min":-0.9550528379637986,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":9557.074893812782}
- `io_teleop/joint_cmd/left_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":8786563.508555217}
- `io_teleop/joint_cmd/left_joint2` `position_range`: {"max":1.951195232162539,"min":0.00003075635842304221,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2288.777824996142}
- `io_teleop/joint_cmd/left_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":2104325.6872748705}
- `io_teleop/joint_cmd/left_joint3` `position_range`: {"max":1.0961314695259579,"min":6.399649313909399e-7,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1292361,"peak_time_ns":1762510088008666093,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2592.8778068392457}
- `io_teleop/joint_cmd/left_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":2187897.537294954}
- `io_teleop/joint_cmd/left_joint4` `position_range`: {"max":1.1292796686885314,"min":-0.9497428688955563,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2949301,"peak_time_ns":1762510119849053144,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1998.7647796451738}
- `io_teleop/joint_cmd/left_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1292361,"peak_time_ns":1762510088008666093,"series":"command","unit":"rad/s^3","value":1231065.5514131412}
- `io_teleop/joint_cmd/left_joint5` `position_range`: {"max":1.1104678025108259,"min":-0.7980022983364468,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":4003.2548136664577}
- `io_teleop/joint_cmd/left_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":3679701.58331683}
- `io_teleop/joint_cmd/left_joint6` `position_range`: {"max":1.7350279656477654,"min":-0.5218396232260439,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"command"}
- `io_teleop/joint_cmd/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_cmd/left_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2413.6922178167542}
- `io_teleop/joint_cmd/right_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":2219282.7911882047}
- `io_teleop/joint_cmd/right_joint1` `position_range`: {"max":0.7178879868512635,"min":-0.526854253591662,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1377235,"peak_time_ns":1762510138229480250,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":3290.86624869798}
- `io_teleop/joint_cmd/right_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1377235,"peak_time_ns":1762510138229480250,"series":"command","unit":"rad/s^3","value":2403950.0028587277}
- `io_teleop/joint_cmd/right_joint2` `position_range`: {"max":2.603549420551808,"min":6.979252290239542e-6,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":3258.6490285785535}
- `io_teleop/joint_cmd/right_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1377235,"peak_time_ns":1762510138229480250,"series":"command","unit":"rad/s^3","value":1664640.7518539217}
- `io_teleop/joint_cmd/right_joint3` `position_range`: {"max":2.028882224007255,"min":3.11875959563682e-6,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":5973.831034664277}
- `io_teleop/joint_cmd/right_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":1091696,"peak_time_ns":1762510141919291044,"series":"command","unit":"rad/s^3","value":3758139.475002356}
- `io_teleop/joint_cmd/right_joint4` `position_range`: {"max":1.1865289075162841,"min":-1.0043021633193514,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":3268.623052727472}
- `io_teleop/joint_cmd/right_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","unit":"rad/s^3","value":1539560.4595994272}
- `io_teleop/joint_cmd/right_joint5` `position_range`: {"max":0.38430851295397317,"min":-0.8663044525261624,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":3554.3042284021813}
- `io_teleop/joint_cmd/right_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1091696,"peak_dt_ns":2150434,"peak_time_ns":1762510147478742628,"series":"command","unit":"rad/s^3","value":1665467.4223457673}
- `io_teleop/joint_cmd/right_joint6` `position_range`: {"max":0.09641529653851738,"min":-1.7587507492128263,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"command"}
- `io_teleop/joint_cmd/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_cmd/right_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469658391,"samples":6269,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":4518450,"peak_time_ns":1762510105895677623,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":274.91972614768054}
- `io_teleop/joint_states/left_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":93383.59700742167}
- `io_teleop/joint_states/left_joint1` `position_range`: {"max":0.4022655487060547,"min":-0.9534978866577148,"unit":"rad"}
- `io_teleop/joint_states/left_joint1` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510106149183315,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.09352554368666467}
- `io_teleop/joint_states/left_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":392.20775833764736}
- `io_teleop/joint_states/left_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":163434.42171553717}
- `io_teleop/joint_states/left_joint2` `position_range`: {"max":1.9262609481811523,"min":0.01010894775390625,"unit":"rad"}
- `io_teleop/joint_states/left_joint2` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510110518810246,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.15449309031186198}
- `io_teleop/joint_states/left_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5898601,"peak_time_ns":1762510119865710042,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":393.0953884175686}
- `io_teleop/joint_states/left_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":86862.97951506011}
- `io_teleop/joint_states/left_joint3` `position_range`: {"max":1.0679407119750977,"min":0.00705718994140625,"unit":"rad"}
- `io_teleop/joint_states/left_joint3` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510118858686614,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.12181883852913383}
- `io_teleop/joint_states/left_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5898601,"peak_time_ns":1762510119865710042,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":529.8886229626393}
- `io_teleop/joint_states/left_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":207733.6061178541}
- `io_teleop/joint_states/left_joint4` `position_range`: {"max":1.2129011154174805,"min":-0.9058132171630859,"unit":"rad"}
- `io_teleop/joint_states/left_joint4` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510118868773211,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.23723170625152634}
- `io_teleop/joint_states/left_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5898601,"peak_time_ns":1762510119865710042,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":686.9136667658348}
- `io_teleop/joint_states/left_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5898601,"peak_time_ns":1762510119865710042,"series":"observation","unit":"rad/s^3","value":142454.59541839993}
- `io_teleop/joint_states/left_joint5` `position_range`: {"max":1.099222183227539,"min":-0.787938117980957,"unit":"rad"}
- `io_teleop/joint_states/left_joint5` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510119819717927,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.19981758574915198}
- `io_teleop/joint_states/left_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5898601,"peak_time_ns":1762510119865710042,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":710.5876051342298}
- `io_teleop/joint_states/left_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":226138.5324018896}
- `io_teleop/joint_states/left_joint6` `position_range`: {"max":1.7214088439941406,"min":-0.5098419189453125,"unit":"rad"}
- `io_teleop/joint_states/left_joint6` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510119738847239,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.3995595257542617}
- `io_teleop/joint_states/left_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"observation"}
- `io_teleop/joint_states/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/left_joint7` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510103731664136,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.800000011920929}
- `io_teleop/joint_states/left_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":3579002,"peak_time_ns":1762510101076025636,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":428.72531390326105}
- `io_teleop/joint_states/right_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":3579002,"peak_time_ns":1762510101076025636,"series":"observation","unit":"rad/s^3","value":121001.58495154743}
- `io_teleop/joint_states/right_joint1` `position_range`: {"max":0.7154569625854492,"min":-0.522430419921875,"unit":"rad"}
- `io_teleop/joint_states/right_joint1` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510091989219833,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.07613329032937105}
- `io_teleop/joint_states/right_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":3579002,"peak_time_ns":1762510101076025636,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":578.7791737694025}
- `io_teleop/joint_states/right_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":181140.52507236716}
- `io_teleop/joint_states/right_joint2` `position_range`: {"max":2.4752044677734375,"min":0.00209808349609375,"unit":"rad"}
- `io_teleop/joint_states/right_joint2` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510092210754546,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.22054684999614493}
- `io_teleop/joint_states/right_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":611.2299842450135}
- `io_teleop/joint_states/right_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":257133.50417631964}
- `io_teleop/joint_states/right_joint3` `position_range`: {"max":2.0777063369750977,"min":0.01392364501953125,"unit":"rad"}
- `io_teleop/joint_states/right_joint3` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510147649117824,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.22659655621808095}
- `io_teleop/joint_states/right_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":694.143694248118}
- `io_teleop/joint_states/right_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":292926.23288821283}
- `io_teleop/joint_states/right_joint4` `position_range`: {"max":1.168269157409668,"min":-1.0271224975585938,"unit":"rad"}
- `io_teleop/joint_states/right_joint4` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510147790091013,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.33068761936916813}
- `io_teleop/joint_states/right_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":583.231016767442}
- `io_teleop/joint_states/right_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":2447640,"peak_time_ns":1762510095595685384,"series":"observation","unit":"rad/s^3","value":246841.9668617366}
- `io_teleop/joint_states/right_joint5` `position_range`: {"max":0.3809032440185547,"min":-0.8466854095458984,"unit":"rad"}
- `io_teleop/joint_states/right_joint5` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510147458770391,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.1917726873438691}
- `io_teleop/joint_states/right_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5132984,"peak_time_ns":1762510110995752587,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":437.25448486001613}
- `io_teleop/joint_states/right_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":2447640,"peak_dt_ns":5132984,"peak_time_ns":1762510110995752587,"series":"observation","unit":"rad/s^3","value":88378.23626356017}
- `io_teleop/joint_states/right_joint6` `position_range`: {"max":0.08373355865478516,"min":-1.7488746643066406,"unit":"rad"}
- `io_teleop/joint_states/right_joint6` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510092239860515,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.5181667234627241}
- `io_teleop/joint_states/right_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"observation"}
- `io_teleop/joint_states/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/right_joint7` `tracking_abs_max`: {"matched":6269,"peak_time_ns":1762510091220889386,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.32156863808631897}
- `io_teleop/joint_states/right_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469524809,"samples":6289,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/target_gripper_status/left_gripper` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `io_teleop/target_gripper_status/left_gripper` `effort_semantics`: "unavailable"
- `io_teleop/target_gripper_status/left_gripper` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/target_gripper_status/left_gripper` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469605308,"samples":6287,"series":"recorded","unit":"unspecified","value":0.0}
- `io_teleop/target_gripper_status/right_gripper` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `io_teleop/target_gripper_status/right_gripper` `effort_semantics`: "unavailable"
- `io_teleop/target_gripper_status/right_gripper` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/target_gripper_status/right_gripper` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762510086469605308,"samples":6287,"series":"recorded","unit":"unspecified","value":0.0}
- `tracking` `header_offset_vs_alignment`: {"align_window_ns":20000000,"clock":"log_time","command_median_header_minus_log_ns":-535786.0,"command_minus_observation_ns":1999582931.0,"header_alignment":"not used","observation_median_header_minus_log_ns":-2000118717.0}

Limitations:

- Effort or torque saturation is unavailable unless effort_semantics is torque or force and effort_abs_max is set, or an applicable ed.local-limit-claim/v1 matches the joint identity. The topic name is not used. A claim that is not applicable withholds an operator effort bound.
- Acceleration and jerk are backward differences on the configured clock. Intervals at or below zero, and intervals above integrity.max_gap_ns when that bound is set, are skipped. min_positive_dt_ns is the shortest interval used anywhere in the estimate. peak_dt_ns is the interval at the reported maximum, and peak_time_ns is that sample's time on the configured clock. The two intervals can differ. Neither value is a measured joint jerk. A command topic is labeled series command and is not observed joint motion.
- A tracking residual above a configured bound is a requirement violation of that bound. It is not an independently confirmed mechanical failure. The observation records the command-clock time of the largest residual.
- The JointState velocity array is reported as velocity_field_abs_max when it is present and aligned with the joint names. That recorded field is not a confirmed joint-speed measurement. The envelope is applied only when velocity_abs_max is set and velocity_unit is not unspecified.
- An effort-limit finding that coincides with a tracking violation is a suspected cause only.
- Residuals use the configured clock. Header stamps are not a substitute for that alignment when the command and observation header offsets differ by more than the alignment window. That difference is not a requirement violation and not a confirmed cause.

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

Applicability: `unavailable`. no trajectory and no command-id topic were configured. Repeated joint targets are not a command-id sequence. The command-to-observation residual is reported by actuator_motion.

Threshold source: trajectory time_from_start monotonicity; CommandLedger duplicate id rule when command ids are present.

No findings.

Observations:

- `command` `repeated_joint_targets`: "not classified as replayed command_id; no command id is present on the joint samples"

Limitations:

- Repeated legitimate joint commands are not replay attacks. The ledger rule is applied only to configured command ids.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## end_effector_pose

Inputs:

- geometry_msgs/PoseArray position and quaternion fields
- configured pose component bounds

Assumptions:

- A pose array index is not a link name. Position components are meters only when units.pose_position is m. A quaternion norm error is dimensionless and is a requirement only when that bound is configured with unit 1.

Applicability: `applicable`. decoded pose array fields were checked; a component bound applies only when its unit matches

Threshold source: poses[].component, unit, and abs_max; a position bound also requires units.pose_position m.

No findings.

Observations:

- `io_teleop/target_ee_poses` `frame_id`: "absent on every decoded message; no frame was inferred"
- `io_teleop/target_ee_poses` `frame_ids`: []
- `io_teleop/target_ee_poses` `pose_envelope`: "no bound configured; the topic name was not used as a position limit"
- `io_teleop/target_ee_poses` `pose_messages`: 6287
- `io_teleop/target_ee_poses` `poses_per_message`: {"max":2,"min":2}
- `io_teleop/target_ee_poses` `position_abs_max`: {"unit":"unspecified","x":0.575442099571228,"y":0.34065926671028135,"z":0.4622664213180542}
- `io_teleop/target_ee_poses` `quaternion_norm_abs_error_max`: 2.220446049250313e-16
- `io_teleop/target_ee_poses[0]` `position_abs_max`: {"unit":"unspecified","x":0.575442099571228,"y":0.34065926671028135,"z":0.4584161162376404}
- `io_teleop/target_ee_poses[0]` `quaternion_norm_abs_error_max`: 2.220446049250313e-16
- `io_teleop/target_ee_poses[1]` `position_abs_max`: {"unit":"unspecified","x":0.4092243015766144,"y":0.23243322670459748,"z":0.4622664213180542}
- `io_teleop/target_ee_poses[1]` `quaternion_norm_abs_error_max`: 2.220446049250313e-16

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

Applicability: `inconclusive`. insufficient_evidence for review_teleop_joint_positions_before_training; this is not a completed suitability pass and not, by itself, a requirement violation

Threshold source: dataset_use in the config; no numeric quality score is computed.

No findings.

Observations:

- `dataset_use` `suitability`: {"intended_use":"review_teleop_joint_positions_before_training","not_a_universal_score":true,"reasons":["every decoded velocity value is 0 (188386 values, 0 absent). An all-zero field is not classified as a sensor fault. The configured velocity unit is 'unspecified'.","the velocity unit is unspecified, so the field was not treated as a measured joint speed","effort semantics are unavailable, so the effort field was not classified as torque, force, or a sensor fault","camera payloads were not decoded, so capture timestamps are unavailable. Recorder time is not vision-action alignment.","io_teleop/joint_states median header-minus-log is -2000118717 ns. That offset is not a proven sensor latency and not vision-action desynchronization.","no independently documented episode outcome was read from the recording. A task string is not a success or failure label.","Suitability is only for this named review. Zero velocity or effort is not a sensor-fault finding. Camera capture time was not read. No outcome label is in the bag."],"verdict":"insufficient_evidence"}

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
