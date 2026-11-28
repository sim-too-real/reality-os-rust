# Regression check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Robot `dual_arx_r5a`, task `fold_tshirt_on_table`, condition `teleop_livingroom_sample`, declared class `external_recording`.

This tool confirmed a physical measurement: `false`.

Exit class: `completed_no_requirement_violation`.

## Recording

- SHA-256: `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`
- Config SHA-256: `4a2e1c75f692f41c060d4a09491d810b11929789ca5879d516369fa34bde60ec`
- Evidence SHA-256: `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37`
- Profile `ros2`, library `mcap-ros2-support 0.5.7; mcap 1.4.0`
- Duration ns: `62255376807`
- Chunks: 205, compression `zstd`, chunk filter used: true
- Bytes read from chunks or linear scan: 151778565, file bytes: 152310520
- Max chunk request: 822392 bytes, max uncompressed chunk selected for read: 1120937 bytes
- Wall time: 3887 ms, messages decoded: 24892

## Channels

| Topic | Schema | Messages | Support |
|---|---|---|---|
| `/camera_high/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_left_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_low/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_right_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `io_teleop/joint_cmd` | `sensor_msgs/JointState` | 6216 | decodable |
| `io_teleop/joint_states` | `sensor_msgs/JointState` | 6225 | decodable |
| `io_teleop/robot_info` | `std_msgs/msg/String` | 1 | decodable |
| `io_teleop/target_ee_poses` | `geometry_msgs/PoseArray` | 6225 | decodable |
| `io_teleop/target_gripper_status` | `sensor_msgs/JointState` | 6225 | decodable |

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

- `/camera_high/color/image_raw/compressed` `message_count`: 934
- `/camera_left_wrist/color/image_raw/compressed` `message_count`: 934
- `/camera_low/color/image_raw/compressed` `message_count`: 934
- `/camera_right_wrist/color/image_raw/compressed` `message_count`: 934
- `io_teleop/joint_cmd` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-542931.5,"header_absent":0,"header_minus_log_ns":-7883371,"header_offset_drift_ns":14583.0,"late_median_header_minus_log_ns":-528348.5,"log_time_ns":1762481414497839753,"max_abs_delta_ns":7883371,"max_header_minus_log_ns":-265997,"median_header_minus_log_ns":-537244.0,"min_header_minus_log_ns":-7883371,"samples":6216}
- `io_teleop/joint_cmd` `interval_span_ns`: {"max_interval_ns":26852286,"min_positive_interval_ns":1454525,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/joint_cmd` `median_interval_ns`: 10014848.0
- `io_teleop/joint_cmd` `message_count`: 6216
- `io_teleop/joint_cmd` `samples`: 6216
- `io_teleop/joint_cmd` `stream_coverage`: {"clock":"log_time","first_ns":1762481390047526133,"last_ns":1762481452302131199,"samples":6216}
- `io_teleop/joint_states` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-724123241.0,"header_absent":0,"header_minus_log_ns":-732910148,"header_offset_drift_ns":-317.0,"late_median_header_minus_log_ns":-724123558.0,"log_time_ns":1762481436973563662,"max_abs_delta_ns":732910148,"max_header_minus_log_ns":-721191617,"median_header_minus_log_ns":-724123536.0,"min_header_minus_log_ns":-732910148,"samples":6225}
- `io_teleop/joint_states` `interval_span_ns`: {"max_interval_ns":20564897,"min_positive_interval_ns":1017322,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/joint_states` `median_interval_ns`: 10002306.0
- `io_teleop/joint_states` `message_count`: 6225
- `io_teleop/joint_states` `samples`: 6225
- `io_teleop/joint_states` `stream_coverage`: {"clock":"log_time","first_ns":1762481390047410635,"last_ns":1762481452294682990,"samples":6225}
- `io_teleop/robot_info` `message_count`: 1
- `io_teleop/robot_info` `samples`: 1
- `io_teleop/robot_info` `stream_coverage`: {"clock":"log_time","first_ns":1762481390046754392,"last_ns":1762481390046754392,"samples":1}
- `io_teleop/robot_info` `string_field`: {"configured_as_command_id":false,"count":1,"first_text":"DualArxR5a","first_truncated":false,"interpreted_as_units":false,"log_time_ns":1762481390046754392}
- `io_teleop/target_ee_poses` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-449015.5,"header_absent":0,"header_minus_log_ns":-9353938,"header_offset_drift_ns":2186.5,"late_median_header_minus_log_ns":-446829.0,"log_time_ns":1762481411573177608,"max_abs_delta_ns":9353938,"max_header_minus_log_ns":-259288,"median_header_minus_log_ns":-447703.0,"min_header_minus_log_ns":-9353938,"samples":6225}
- `io_teleop/target_ee_poses` `interval_span_ns`: {"max_interval_ns":18901832,"min_positive_interval_ns":1108321,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/target_ee_poses` `median_interval_ns`: 10011201.5
- `io_teleop/target_ee_poses` `message_count`: 6225
- `io_teleop/target_ee_poses` `samples`: 6225
- `io_teleop/target_ee_poses` `stream_coverage`: {"clock":"log_time","first_ns":1762481390047299511,"last_ns":1762481452294320452,"samples":6225}
- `io_teleop/target_gripper_status` `header_vs_log`: {"bound_applied":false,"drift_note":"Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.","early_median_header_minus_log_ns":-328122.0,"header_absent":0,"header_minus_log_ns":-9157065,"header_offset_drift_ns":2334.0,"late_median_header_minus_log_ns":-325788.0,"log_time_ns":1762481411573301857,"max_abs_delta_ns":9157065,"max_header_minus_log_ns":-140582,"median_header_minus_log_ns":-327247.0,"min_header_minus_log_ns":-9157065,"samples":6225}
- `io_teleop/target_gripper_status` `interval_span_ns`: {"max_interval_ns":19828156,"min_positive_interval_ns":1476983,"note":"These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification."}
- `io_teleop/target_gripper_status` `median_interval_ns`: 10006972.5
- `io_teleop/target_gripper_status` `message_count`: 6225
- `io_teleop/target_gripper_status` `samples`: 6225
- `io_teleop/target_gripper_status` `stream_coverage`: {"clock":"log_time","first_ns":1762481390047477717,"last_ns":1762481452294537158,"samples":6225}
- `recording` `cross_stream_coverage`: {"clock":"log_time","note":"Overlap is the intersection of decoded streams that have at least two samples on the configured clock. A one-sample topic does not empty that intersection. The overlap is not proof that the streams observed one physical event, and a recorder timestamp is not a capture timestamp.","overlap_empty":false,"overlap_end_ns":1762481452294320452,"overlap_ns":62246794319,"overlap_start_ns":1762481390047526133,"single_sample_topics_excluded":true,"streams":[{"first_ns":1762481390047526133,"in_overlap":true,"last_ns":1762481452302131199,"samples":6216,"topic":"io_teleop/joint_cmd"},{"first_ns":1762481390047410635,"in_overlap":true,"last_ns":1762481452294682990,"samples":6225,"topic":"io_teleop/joint_states"},{"first_ns":1762481390046754392,"in_overlap":false,"last_ns":1762481390046754392,"samples":1,"topic":"io_teleop/robot_info"},{"first_ns":1762481390047299511,"in_overlap":true,"last_ns":1762481452294320452,"samples":6225,"topic":"io_teleop/target_ee_poses"},{"first_ns":1762481390047477717,"in_overlap":true,"last_ns":1762481452294537158,"samples":6225,"topic":"io_teleop/target_gripper_status"}]}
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
- `io_teleop/joint_cmd/left_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":3719875,"peak_time_ns":1762481413730110132,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":640.0931010637953}
- `io_teleop/joint_cmd/left_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":180340.08989836794}
- `io_teleop/joint_cmd/left_joint1` `position_range`: {"max":0.6963334252178981,"min":-0.8285860261792122,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2052727,"peak_time_ns":1762481407731323248,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1650.9683879710753}
- `io_teleop/joint_cmd/left_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2052727,"peak_time_ns":1762481407731323248,"series":"command","unit":"rad/s^3","value":810239.1958650235}
- `io_teleop/joint_cmd/left_joint2` `position_range`: {"max":1.9722350155320063,"min":0.01663147534252149,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2631971,"peak_time_ns":1762481414730283553,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1228.0841736716184}
- `io_teleop/joint_cmd/left_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2631971,"peak_time_ns":1762481414730283553,"series":"command","unit":"rad/s^3","value":481232.7903235597}
- `io_teleop/joint_cmd/left_joint3` `position_range`: {"max":1.7868592051705483,"min":8.59872035371935e-7,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1752.5244628148912}
- `io_teleop/joint_cmd/left_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":989339.6357915588}
- `io_teleop/joint_cmd/left_joint4` `position_range`: {"max":1.2999956357190228,"min":-1.048221690474782,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":983.1041069329373}
- `io_teleop/joint_cmd/left_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":554842.8212970952}
- `io_teleop/joint_cmd/left_joint5` `position_range`: {"max":0.7729925492814305,"min":-0.4923321158271091,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2052727,"peak_time_ns":1762481407731323248,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2106.6134506665567}
- `io_teleop/joint_cmd/left_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2052727,"peak_time_ns":1762481407731323248,"series":"command","unit":"rad/s^3","value":1033214.1934945054}
- `io_teleop/joint_cmd/left_joint6` `position_range`: {"max":1.8854175442553,"min":-0.7617904265871364,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/left_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"command"}
- `io_teleop/joint_cmd/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_cmd/left_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1022.5680211230517}
- `io_teleop/joint_cmd/right_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":577602.2731430287}
- `io_teleop/joint_cmd/right_joint1` `position_range`: {"max":0.7252535217041152,"min":-0.30680470450394387,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1529191,"peak_time_ns":1762481405470146420,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1859.043465022448}
- `io_teleop/joint_cmd/right_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1529191,"peak_time_ns":1762481405470146420,"series":"command","unit":"rad/s^3","value":1224473.3088269476}
- `io_teleop/joint_cmd/right_joint2` `position_range`: {"max":2.1457494110906743,"min":0.004315909411477166,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":2631971,"peak_time_ns":1762481414730283553,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":652.1205590080707}
- `io_teleop/joint_cmd/right_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1454525,"peak_time_ns":1762481412300278512,"series":"command","unit":"rad/s^3","value":344257.8565521791}
- `io_teleop/joint_cmd/right_joint3` `position_range`: {"max":1.5508151132180976,"min":8.613828231902095e-6,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2284.8304463504883}
- `io_teleop/joint_cmd/right_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":1285176.0546720966}
- `io_teleop/joint_cmd/right_joint4` `position_range`: {"max":1.0565930665736274,"min":-0.9038202977625389,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":626.4320547480462}
- `io_teleop/joint_cmd/right_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":353054.39498352853}
- `io_teleop/joint_cmd/right_joint5` `position_range`: {"max":0.50176270805103,"min":-0.41521079666472066,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1158.1562085020585}
- `io_teleop/joint_cmd/right_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1454525,"peak_dt_ns":1786439,"peak_time_ns":1762481447730893377,"series":"command","unit":"rad/s^3","value":654769.9642554086}
- `io_teleop/joint_cmd/right_joint6` `position_range`: {"max":0.2064571003753271,"min":-1.6170523750171235,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_cmd/right_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"command"}
- `io_teleop/joint_cmd/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_cmd/right_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047526133,"samples":6216,"series":"command","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1274277,"peak_time_ns":1762481411574713216,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":218.93751195534145}
- `io_teleop/joint_states/left_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1274277,"peak_time_ns":1762481411574713216,"series":"observation","unit":"rad/s^3","value":172565.7814566017}
- `io_teleop/joint_states/left_joint1` `position_range`: {"max":0.6929502487182617,"min":-0.8272294998168945,"unit":"rad"}
- `io_teleop/joint_states/left_joint1` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481413630417528,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13238709053552467}
- `io_teleop/joint_states/left_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1274277,"peak_time_ns":1762481411574713216,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1516.5733896798272}
- `io_teleop/joint_states/left_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1274277,"peak_time_ns":1762481411574713216,"series":"observation","unit":"rad/s^3","value":1196165.4682729798}
- `io_teleop/joint_states/left_joint2` `position_range`: {"max":1.9735641479492188,"min":0.01163482666015625,"unit":"rad"}
- `io_teleop/joint_states/left_joint2` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481451110315943,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.3270991379192374}
- `io_teleop/joint_states/left_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":2895635,"peak_time_ns":1762481402864868321,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":582.308623510077}
- `io_teleop/joint_states/left_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":2895635,"peak_time_ns":1762481402864868321,"series":"observation","unit":"rad/s^3","value":204608.92632443842}
- `io_teleop/joint_states/left_joint3` `position_range`: {"max":1.7919816970825195,"min":0.00514984130859375,"unit":"rad"}
- `io_teleop/joint_states/left_joint3` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481391100745842,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13306908029482656}
- `io_teleop/joint_states/left_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":2895635,"peak_time_ns":1762481402864868321,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":611.623866797135}
- `io_teleop/joint_states/left_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":2895635,"peak_time_ns":1762481402864868321,"series":"observation","unit":"rad/s^3","value":214473.5659404753}
- `io_teleop/joint_states/left_joint4` `position_range`: {"max":1.3506145477294922,"min":-1.0286483764648438,"unit":"rad"}
- `io_teleop/joint_states/left_joint4` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481451390399174,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.27348471690602477}
- `io_teleop/joint_states/left_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":2895635,"peak_time_ns":1762481402864868321,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":679.3926785819199}
- `io_teleop/joint_states/left_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":636987.2081769321}
- `io_teleop/joint_states/left_joint5` `position_range`: {"max":0.7619972229003906,"min":-0.4877166748046875,"unit":"rad"}
- `io_teleop/joint_states/left_joint5` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481416250787002,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.1872830608150729}
- `io_teleop/joint_states/left_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":7333294,"peak_time_ns":1762481414524681831,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":586.3345656843117}
- `io_teleop/joint_states/left_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":366144.54309308867}
- `io_teleop/joint_states/left_joint6` `position_range`: {"max":1.8778133392333984,"min":-0.7490272521972656,"unit":"rad"}
- `io_teleop/joint_states/left_joint6` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481391100745842,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.41085460880148084}
- `io_teleop/joint_states/left_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/left_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"observation"}
- `io_teleop/joint_states/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/left_joint7` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481399120337425,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13333334028720856}
- `io_teleop/joint_states/left_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint1` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":3254964,"peak_time_ns":1762481451874737225,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":137.6289862084492}
- `io_teleop/joint_states/right_joint1` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":3254964,"peak_time_ns":1762481451874737225,"series":"observation","unit":"rad/s^3","value":42488.114168427244}
- `io_teleop/joint_states/right_joint1` `position_range`: {"max":0.7230873107910156,"min":-0.3042268753051758,"unit":"rad"}
- `io_teleop/joint_states/right_joint1` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481404491071057,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.06507622440482597}
- `io_teleop/joint_states/right_joint1` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint2` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":7411.055589674249}
- `io_teleop/joint_states/right_joint2` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":7297439.184580645}
- `io_teleop/joint_states/right_joint2` `position_range`: {"max":2.0899133682250977,"min":0.01239776611328125,"unit":"rad"}
- `io_teleop/joint_states/right_joint2` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481416150355323,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.18664042157877003}
- `io_teleop/joint_states/right_joint2` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint3` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":348.00990597056136}
- `io_teleop/joint_states/right_joint3` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":342870.2517871407}
- `io_teleop/joint_states/right_joint3` `position_range`: {"max":1.544785499572754,"min":0.01354217529296875,"unit":"rad"}
- `io_teleop/joint_states/right_joint3` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481395680864232,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.08409318261800025}
- `io_teleop/joint_states/right_joint3` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint4` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2845.818656044107}
- `io_teleop/joint_states/right_joint4` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":2803207.8070692904}
- `io_teleop/joint_states/right_joint4` `position_range`: {"max":1.0446710586547852,"min":-0.9027614593505859,"unit":"rad"}
- `io_teleop/joint_states/right_joint4` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481419974756543,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.12307159730793932}
- `io_teleop/joint_states/right_joint4` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint5` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1289.140610082886}
- `io_teleop/joint_states/right_joint5` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":1017322,"peak_time_ns":1762481436974580984,"series":"observation","unit":"rad/s^3","value":1268517.464222774}
- `io_teleop/joint_states/right_joint5` `position_range`: {"max":0.4896240234375,"min":-0.4083700180053711,"unit":"rad"}
- `io_teleop/joint_states/right_joint5` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481419030938914,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.11236511460684079}
- `io_teleop/joint_states/right_joint5` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint6` `estimated_accel_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":12050074,"peak_time_ns":1762481395197038633,"series":"observation","skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":228.56639698827425}
- `io_teleop/joint_states/right_joint6` `estimated_jerk_abs_max`: {"min_positive_dt_ns":1017322,"peak_dt_ns":9927057,"peak_time_ns":1762481395206965690,"series":"observation","unit":"rad/s^3","value":42004.61739393918}
- `io_teleop/joint_states/right_joint6` `position_range`: {"max":0.17376232147216797,"min":-1.6016254425048828,"unit":"rad"}
- `io_teleop/joint_states/right_joint6` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481395360996359,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.29799658119452643}
- `io_teleop/joint_states/right_joint6` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/joint_states/right_joint7` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"observation"}
- `io_teleop/joint_states/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/right_joint7` `tracking_abs_max`: {"matched":6216,"peak_time_ns":1762481417910261245,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.31372547149658203}
- `io_teleop/joint_states/right_joint7` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047410635,"samples":6225,"series":"observation","unit":"unspecified","value":0.0}
- `io_teleop/target_gripper_status/left_gripper` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `io_teleop/target_gripper_status/left_gripper` `effort_semantics`: "unavailable"
- `io_teleop/target_gripper_status/left_gripper` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/target_gripper_status/left_gripper` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047477717,"samples":6225,"series":"recorded","unit":"unspecified","value":0.0}
- `io_teleop/target_gripper_status/right_gripper` `derivative`: {"reason":"not estimated; position unit is not rad, m, deg, or mm","series":"recorded"}
- `io_teleop/target_gripper_status/right_gripper` `effort_semantics`: "unavailable"
- `io_teleop/target_gripper_status/right_gripper` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/target_gripper_status/right_gripper` `velocity_field_abs_max`: {"confirmed_measurement":false,"envelope":"not applied","peak_time_ns":1762481390047477717,"samples":6225,"series":"recorded","unit":"unspecified","value":0.0}
- `tracking` `header_offset_vs_alignment`: {"align_window_ns":20000000,"clock":"log_time","command_median_header_minus_log_ns":-537244.0,"command_minus_observation_ns":723586292.0,"header_alignment":"not used","observation_median_header_minus_log_ns":-724123536.0}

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
- `io_teleop/target_ee_poses` `pose_messages`: 6225
- `io_teleop/target_ee_poses` `poses_per_message`: {"max":2,"min":2}
- `io_teleop/target_ee_poses` `position_abs_max`: {"unit":"unspecified","x":0.553167200088501,"y":0.32360386848449707,"z":0.5402558207511902}
- `io_teleop/target_ee_poses` `quaternion_norm_abs_error_max`: 2.220446049250313e-16
- `io_teleop/target_ee_poses[0]` `position_abs_max`: {"unit":"unspecified","x":0.553167200088501,"y":0.32360386848449707,"z":0.5402558207511902}
- `io_teleop/target_ee_poses[0]` `quaternion_norm_abs_error_max`: 2.220446049250313e-16
- `io_teleop/target_ee_poses[1]` `position_abs_max`: {"unit":"unspecified","x":0.4738258957862854,"y":0.26752946972846986,"z":0.5258601069450378}
- `io_teleop/target_ee_poses[1]` `quaternion_norm_abs_error_max`: 2.220446049250313e-16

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
