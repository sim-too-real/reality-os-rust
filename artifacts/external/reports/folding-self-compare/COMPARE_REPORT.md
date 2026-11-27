# Regression comparison

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Task `fold_tshirt_on_table`, condition `teleop_livingroom_sample`, alignment `normalized_time`.

Exit class: `completed_no_requirement_violation`.

Baseline SHA-256 `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`. Candidate SHA-256 `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`. Evidence SHA-256 `6f98abf4b411d92e2ed59d3009bbb3673975646be52224eab74ae2fe05530c90`.

This comparison uses one config for both recordings. It does not prove the recordings are the same task; that identity is the config's task and condition.

No comparison findings.

- `io_teleop/joint_states/left_joint1` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint2` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint3` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint4` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint5` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint6` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/left_joint7` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint1` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint2` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint3` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint4` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint5` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint6` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_states/right_joint7` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/joint_cmd/left_joint1` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint2` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint3` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint4` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint5` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint6` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/left_joint7` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint1` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint2` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint3` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint4` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint5` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint6` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/joint_cmd/right_joint7` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6216,"value":0.0}
- `io_teleop/target_gripper_status/left_gripper` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}
- `io_teleop/target_gripper_status/right_gripper` `max_abs_position_delta`: {"alignment":"normalized_time","matched":6225,"value":0.0}

## Limitations

- Both recordings are checked with the same config. The task and condition identities are that config, not a property inferred from the file names.
- A requirement violation that is present in both recordings is not reported as a new regression.
- Position deltas use the configured alignment. They are not a fleet-scale performance result.
- Normalized time subtracts each recording's first sample time on the configured clock. It does not synchronize external clocks.
