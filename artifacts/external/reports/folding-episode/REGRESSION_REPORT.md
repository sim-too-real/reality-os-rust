# Regression check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Robot `dual_arx_r5a`, task `fold_tshirt_on_table`, condition `teleop_livingroom_sample`, declared class `external_recording`.

This tool confirmed a physical measurement: `false`.

Exit class: `completed_no_requirement_violation`.

## Recording

- SHA-256: `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`
- Config SHA-256: `b2eb47f80c0aa97c52d15e6baa61e1d5e4a3fa907d1ec09ba4c630d88e9ffb94`
- Evidence SHA-256: `1464d38f6943bab0e92455559704536d02895eaf0b0e045388986fd9047bbbef`
- Profile `ros2`, library `mcap-ros2-support 0.5.7; mcap 1.4.0`
- Duration ns: `62255376807`
- Chunks: 205, compression `zstd`, chunk filter used: true
- Bytes read from chunks or linear scan: 151778565, file bytes: 152310520
- Max chunk request: 822392 bytes, max uncompressed chunk selected for read: 1120937 bytes
- Wall time: 912 ms, messages decoded: 18666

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
| `io_teleop/target_ee_poses` | `geometry_msgs/PoseArray` | 6225 | unsupported |
| `io_teleop/target_gripper_status` | `sensor_msgs/JointState` | 6225 | decodable |

## recording_integrity

Applicability: `applicable`. timestamps use the configured log_time clock

Threshold source: integrity.max_gap_ns and integrity.stale_ns in the config.

No findings.

Observations:

- `/camera_high/color/image_raw/compressed` `message_count`: 934
- `/camera_left_wrist/color/image_raw/compressed` `message_count`: 934
- `/camera_low/color/image_raw/compressed` `message_count`: 934
- `/camera_right_wrist/color/image_raw/compressed` `message_count`: 934
- `io_teleop/joint_cmd` `median_interval_ns`: 10014848.0
- `io_teleop/joint_cmd` `message_count`: 6216
- `io_teleop/joint_cmd` `samples`: 6216
- `io_teleop/joint_states` `median_interval_ns`: 10002306.0
- `io_teleop/joint_states` `message_count`: 6225
- `io_teleop/joint_states` `samples`: 6225
- `io_teleop/robot_info` `message_count`: 1
- `io_teleop/target_ee_poses` `message_count`: 6225
- `io_teleop/target_ee_poses` `unsupported_schema`: {"fields":[],"notes":["schema geometry_msgs/PoseArray is not a decoded message"],"schema":"geometry_msgs/PoseArray"}
- `io_teleop/target_gripper_status` `median_interval_ns`: 10006972.5
- `io_teleop/target_gripper_status` `message_count`: 6225
- `io_teleop/target_gripper_status` `samples`: 6225
- `recording` `proven_sensor_drop`: "unavailable"

Limitations:

- A missing or jumped MCAP sequence is the recorder's sequence. It is not proof that a sensor dropped a sample before the recorder.
- These decoded message types do not carry a sensor sequence, so a proven sensor drop is unavailable.
- Message counts for image and cloud topics come from the MCAP summary. Their payloads were not loaded.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## actuator_motion

Applicability: `applicable`. configured joints are checked where samples and units exist

Threshold source: joints[].position_min, position_max, velocity_abs_max, effort_abs_max, tracking.position_residual_max, numeric.accel_abs_max, numeric.jerk_abs_max.

No findings.

Observations:

- `io_teleop/joint_cmd/left_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint1` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":640.0931010637953}
- `io_teleop/joint_cmd/left_joint1` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":180340.08989836794}
- `io_teleop/joint_cmd/left_joint1` `position_range`: {"max":0.6963334252178981,"min":-0.8285860261792122,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint2` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1650.9683879710753}
- `io_teleop/joint_cmd/left_joint2` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":810239.1958650235}
- `io_teleop/joint_cmd/left_joint2` `position_range`: {"max":1.9722350155320063,"min":0.01663147534252149,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint3` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1228.0841736716184}
- `io_teleop/joint_cmd/left_joint3` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":481232.7903235597}
- `io_teleop/joint_cmd/left_joint3` `position_range`: {"max":1.7868592051705483,"min":8.59872035371935e-7,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint4` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1752.5244628148912}
- `io_teleop/joint_cmd/left_joint4` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":989339.6357915588}
- `io_teleop/joint_cmd/left_joint4` `position_range`: {"max":1.2999956357190228,"min":-1.048221690474782,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint5` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":983.1041069329373}
- `io_teleop/joint_cmd/left_joint5` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":554842.8212970952}
- `io_teleop/joint_cmd/left_joint5` `position_range`: {"max":0.7729925492814305,"min":-0.4923321158271091,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint6` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2106.6134506665567}
- `io_teleop/joint_cmd/left_joint6` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":1033214.1934945054}
- `io_teleop/joint_cmd/left_joint6` `position_range`: {"max":1.8854175442553,"min":-0.7617904265871364,"unit":"rad"}
- `io_teleop/joint_cmd/left_joint7` `derivative`: "not estimated; position unit is not rad, m, deg, or mm"
- `io_teleop/joint_cmd/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_cmd/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint1` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1022.5680211230517}
- `io_teleop/joint_cmd/right_joint1` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":577602.2731430287}
- `io_teleop/joint_cmd/right_joint1` `position_range`: {"max":0.7252535217041152,"min":-0.30680470450394387,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint2` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1859.043465022448}
- `io_teleop/joint_cmd/right_joint2` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":1224473.3088269476}
- `io_teleop/joint_cmd/right_joint2` `position_range`: {"max":2.1457494110906743,"min":0.004315909411477166,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint3` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":652.1205590080707}
- `io_teleop/joint_cmd/right_joint3` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":344257.8565521791}
- `io_teleop/joint_cmd/right_joint3` `position_range`: {"max":1.5508151132180976,"min":8.613828231902095e-6,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint4` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2284.8304463504883}
- `io_teleop/joint_cmd/right_joint4` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":1285176.0546720966}
- `io_teleop/joint_cmd/right_joint4` `position_range`: {"max":1.0565930665736274,"min":-0.9038202977625389,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint5` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":626.4320547480462}
- `io_teleop/joint_cmd/right_joint5` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":353054.39498352853}
- `io_teleop/joint_cmd/right_joint5` `position_range`: {"max":0.50176270805103,"min":-0.41521079666472066,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint6` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1158.1562085020585}
- `io_teleop/joint_cmd/right_joint6` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":654769.9642554086}
- `io_teleop/joint_cmd/right_joint6` `position_range`: {"max":0.2064571003753271,"min":-1.6170523750171235,"unit":"rad"}
- `io_teleop/joint_cmd/right_joint7` `derivative`: "not estimated; position unit is not rad, m, deg, or mm"
- `io_teleop/joint_cmd/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_cmd/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/left_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint1` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":218.93751195534145}
- `io_teleop/joint_states/left_joint1` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":172565.7814566017}
- `io_teleop/joint_states/left_joint1` `position_range`: {"max":0.6929502487182617,"min":-0.8272294998168945,"unit":"rad"}
- `io_teleop/joint_states/left_joint1` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13238709053552467}
- `io_teleop/joint_states/left_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint2` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1516.5733896798272}
- `io_teleop/joint_states/left_joint2` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":1196165.4682729798}
- `io_teleop/joint_states/left_joint2` `position_range`: {"max":1.9735641479492188,"min":0.01163482666015625,"unit":"rad"}
- `io_teleop/joint_states/left_joint2` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.3270991379192374}
- `io_teleop/joint_states/left_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint3` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":582.308623510077}
- `io_teleop/joint_states/left_joint3` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":204608.92632443842}
- `io_teleop/joint_states/left_joint3` `position_range`: {"max":1.7919816970825195,"min":0.00514984130859375,"unit":"rad"}
- `io_teleop/joint_states/left_joint3` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13306908029482656}
- `io_teleop/joint_states/left_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint4` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":611.623866797135}
- `io_teleop/joint_states/left_joint4` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":214473.5659404753}
- `io_teleop/joint_states/left_joint4` `position_range`: {"max":1.3506145477294922,"min":-1.0286483764648438,"unit":"rad"}
- `io_teleop/joint_states/left_joint4` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.27348471690602477}
- `io_teleop/joint_states/left_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint5` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":679.3926785819199}
- `io_teleop/joint_states/left_joint5` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":636987.2081769321}
- `io_teleop/joint_states/left_joint5` `position_range`: {"max":0.7619972229003906,"min":-0.4877166748046875,"unit":"rad"}
- `io_teleop/joint_states/left_joint5` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.1872830608150729}
- `io_teleop/joint_states/left_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint6` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":586.3345656843117}
- `io_teleop/joint_states/left_joint6` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":366144.54309308867}
- `io_teleop/joint_states/left_joint6` `position_range`: {"max":1.8778133392333984,"min":-0.7490272521972656,"unit":"rad"}
- `io_teleop/joint_states/left_joint6` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.41085460880148084}
- `io_teleop/joint_states/left_joint7` `derivative`: "not estimated; position unit is not rad, m, deg, or mm"
- `io_teleop/joint_states/left_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/left_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/left_joint7` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.13333334028720856}
- `io_teleop/joint_states/right_joint1` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint1` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":137.6289862084492}
- `io_teleop/joint_states/right_joint1` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":42488.114168427244}
- `io_teleop/joint_states/right_joint1` `position_range`: {"max":0.7230873107910156,"min":-0.3042268753051758,"unit":"rad"}
- `io_teleop/joint_states/right_joint1` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.06507622440482597}
- `io_teleop/joint_states/right_joint2` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint2` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":7411.055589674249}
- `io_teleop/joint_states/right_joint2` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":7297439.184580645}
- `io_teleop/joint_states/right_joint2` `position_range`: {"max":2.0899133682250977,"min":0.01239776611328125,"unit":"rad"}
- `io_teleop/joint_states/right_joint2` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.18664042157877003}
- `io_teleop/joint_states/right_joint3` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint3` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":348.00990597056136}
- `io_teleop/joint_states/right_joint3` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":342870.2517871407}
- `io_teleop/joint_states/right_joint3` `position_range`: {"max":1.544785499572754,"min":0.01354217529296875,"unit":"rad"}
- `io_teleop/joint_states/right_joint3` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.08409318261800025}
- `io_teleop/joint_states/right_joint4` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint4` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":2845.818656044107}
- `io_teleop/joint_states/right_joint4` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":2803207.8070692904}
- `io_teleop/joint_states/right_joint4` `position_range`: {"max":1.0446710586547852,"min":-0.9027614593505859,"unit":"rad"}
- `io_teleop/joint_states/right_joint4` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.12307159730793932}
- `io_teleop/joint_states/right_joint5` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint5` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":1289.140610082886}
- `io_teleop/joint_states/right_joint5` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":1268517.464222774}
- `io_teleop/joint_states/right_joint5` `position_range`: {"max":0.4896240234375,"min":-0.4083700180053711,"unit":"rad"}
- `io_teleop/joint_states/right_joint5` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.11236511460684079}
- `io_teleop/joint_states/right_joint6` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint6` `estimated_accel_abs_max`: {"skipped_gap":0,"skipped_nonpositive":0,"unit":"rad/s^2","value":228.56639698827425}
- `io_teleop/joint_states/right_joint6` `estimated_jerk_abs_max`: {"unit":"rad/s^3","value":42004.61739393918}
- `io_teleop/joint_states/right_joint6` `position_range`: {"max":0.17376232147216797,"min":-1.6016254425048828,"unit":"rad"}
- `io_teleop/joint_states/right_joint6` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.29799658119452643}
- `io_teleop/joint_states/right_joint7` `derivative`: "not estimated; position unit is not rad, m, deg, or mm"
- `io_teleop/joint_states/right_joint7` `effort_semantics`: "unavailable"
- `io_teleop/joint_states/right_joint7` `position_range`: {"max":1.0,"min":0.0,"unit":"open_closed"}
- `io_teleop/joint_states/right_joint7` `tracking_abs_max`: {"matched":6216,"source":"FoldingTShirt_DualArxR5a_Samples README: joint_cmd and joint_states use the same 14 names, order, and units. Arm joints are radians. joint7 is the gripper open/closed value 0 or 1.","value":0.31372547149658203}
- `io_teleop/target_gripper_status` `unconfigured_joint`: "left_gripper"
- `io_teleop/target_gripper_status` `unconfigured_joint`: "right_gripper"

Limitations:

- Effort or torque saturation is unavailable unless effort_semantics is torque or force and effort_abs_max is set, or an applicable ed.local-limit-claim/v1 matches the joint identity. The topic name is not used. A claim that is not applicable withholds an operator effort bound.
- Acceleration and jerk are backward differences on the configured clock. Intervals at or below zero, and intervals above integrity.max_gap_ns when that bound is set, are skipped.
- A tracking residual above a configured bound is a requirement violation of that bound. It is not an independently confirmed mechanical failure.
- An effort-limit finding that coincides with a tracking violation is a suspected cause only.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## contact_grasp

Applicability: `unavailable`. no shadow-hold profile and no wrench measurement were configured

Threshold source: shadow_hold requirements, or wrenches[].force_abs_max and torque_abs_max.

No findings.

Limitations:

- The frozen 21006 screen is the existing post-close rule. It is not a new physical model and it does not confirm a measurement.
- A topic name is not a force direction.
- Frame resolution uses recorded transforms. A missing or non-unit rotation leaves the direction inconclusive.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## command_sequence

Applicability: `applicable`. configured command records were checked for sequence and command-id consistency

Threshold source: trajectory time_from_start monotonicity; CommandLedger duplicate id rule when command ids are present.

No findings.

Observations:

- `command` `repeated_joint_targets`: "not classified as replayed command_id; no command id is present on the joint samples"

Limitations:

- Repeated legitimate joint commands are not replay attacks. The ledger rule is applied only to configured command ids.

Reproduction: `realityos-shadow check RECORDING --config CONFIG`

## Limits

- Offline check of a recording. It does not command the robot.
- Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.
- This tool did not witness the robot. recording_class is a declaration, not a measurement.
- Force direction, actuator effort semantics, and physical applicability come from the config. A topic name is not that evidence.
- Image, point-cloud, laser, and camera-info payloads are not decoded and are not retained.
- A time gap is not a proven dropped sensor message. These message types do not carry a sensor sequence.
- Repeated joint targets without a command id are not replay attacks.

Exit 0 means the check finished with no requirement violation. Exit 3 means a requirement violation is present. Exit 4 is a tool error. Exit 5 with `--strict` means a requested check was unavailable or inconclusive. An anomaly does not by itself change the exit class.
