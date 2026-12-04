# realityos-shadow regression workflow

Local recorded-data check. This is not a safety controller, not an admission of a machine, and not a physical measurement.

## Install

From the repository root, with Rust 1.80 or newer:

```
cargo build --release -p realityos-verify --bin realityos-shadow
```

The binary is `target/release/realityos-shadow.exe` on Windows and `target/release/realityos-shadow` elsewhere.

The legacy grasp commands remain:

```
realityos-shadow check --mcap FILE --requirements FILE --out DIR
realityos-shadow pack-frozen --root DIR --trial ID --out DIR
realityos-shadow pack-synthetic --kind vertical_hold|horizontal_pinch --out DIR
realityos-shadow bench --mcap FILE --requirements FILE --iterations N
```

## Inspect a native recording

```
realityos-shadow inspect RECORDING --out DIR
```

`DIR/INSPECTION.json` lists channels, schema names, encodings, message counts, timestamps, duration, compression, and whether each channel is decoded, skipped as a bulk sensor, or unsupported. Camera, cloud, and scan payloads are not decoded and are not retained. An empty topic set does not decompress chunks when a summary is present.

## Check

```
realityos-shadow check RECORDING --config CONFIG --out DIR
realityos-shadow check RECORDING --config CONFIG --out DIR --strict
```

`CONFIG` is `realityos.regression_config/v1`. The operator sets units, joint identities and types, frames, gravity, the clock domain, command-to-observation relationships, robot and component identities, and operating limits. A topic name is not a force direction, an effort unit, or proof that a check applies.

`DIR/REGRESSION_REPORT.json` is `realityos.regression_report/v2`. `DIR/REGRESSION_REPORT.md` is the same report for a person.

The report keeps byte identity separate from its semantic fingerprint:

- `recording_sha256` hashes the exact input recording bytes. Reconstructed MCAP files can have different byte hashes because summary schema and channel records may be emitted in different orders.
- `config_sha256` hashes the parsed regression configuration serialized by the tool.
- `evidence_sha256` hashes the canonical semantic report projection: schema, classification, physical-measurement flag, robot/task/condition and recording class, config hash, exit class, the complete inspection (including channel details and header-clock summaries), decoded signal fingerprints, checks, and limits. Channel/header collections and other set-like inspection arrays are sorted before hashing.
- `evidence_sha256` excludes the raw `recording_sha256`, per-run timing, and itself. The raw file hash stays visible beside it. The fingerprint describes reported content; it is not independent proof of truth or authenticity.

`realityos.regression_compare/v2` uses a semantic comparison fingerprint over both nested semantic report fingerprints, the comparison configuration and alignment, findings, observations, limitations, and comparison identity. Exact baseline and candidate file hashes remain separate fields. Neither fingerprint is a hash of the emitted JSON file; hash that file separately when byte identity is needed.

Exit status:

| code | meaning |
| --- | --- |
| 0 | no requirement violation or independently confirmed failure. Stored class `checks_incomplete` means a check is inconclusive, so this code is not a completed check. |
| 2 | usage |
| 3 | a requirement violation or an independently confirmed failure is present |
| 4 | the tool could not read the inputs or finish |
| 5 | `--strict`, and a requested check is unavailable or inconclusive |

With `--strict`, stored class `strict_inconclusive` matches exit 5 and is not a completed check.

Exit code 0 with stored class `checks_incomplete` means no requirement violation was found and at least one check is inconclusive. A check that is unavailable because it was not configured does not select that class. That class is not a completed check.

An anomaly does not select exit 3. Exit 3 is not a confirmed physical failure. `tool_confirmed_physical_measurement` is false.

## Compare

```
realityos-shadow compare BASELINE CANDIDATE --config CONFIG --out DIR
```

Both recordings are checked with the same config. The comparison aligns them by the configured task, condition, and requirement identities. Position differences are reported when the alignment window can pair samples. If no candidate sample falls inside that window, the delta is not computed. That absence is not a zero difference and not a pass. A position-delta violation is timestamped at the candidate sample with the largest absolute difference. An equal difference keeps the earlier candidate time. Normalized alignment still reports that recording time. A difference is not a failure unless a configured requirement says so.

## What the operator must configure

- Clock domain: `log_time`, `publish_time`, or `header_stamp`. The value `header` is rejected. Header time is not assumed to share the recorder clock. When `clock.compare_header_and_log` is set, `integrity.stale_ns` applies to joint, wrench, twist, trajectory, pose, and transform samples. A sample with no header is counted as absent and is not called a clock difference. A joint trajectory is ordered only by `time_from_start`. When every point lacks that field, `command_sequence` is inconclusive and `--strict` selects exit 5. A configured trajectory topic with no decoded message is also inconclusive.
- Units. Joint effort has no unit in `sensor_msgs/JointState`. Force and torque bounds are applied only when the config says the unit is `n` or `nm` and the effort semantics are `force` or `torque`. An `ed.local-limit-claim/v1` may supply that bound when it names the joint identity and has `local_engineering_use`. A claim that is not applicable withholds an operator effort bound. Possession of a document is not that permission. A present `velocity` array is reported as `velocity_field_abs_max`. That recorded field is not a confirmed joint-speed measurement. A velocity bound is applied only when `velocity_abs_max` is set and `velocity_unit` is not `unspecified`.
- Joint names, identities, types, and any numeric limits, each with a requirement id when a limit is set. A configured joint-state or twist topic with no decoded samples makes `actuator_motion` inconclusive, and `--strict` selects exit 5. A joint is checked on every configured joint-state topic where that name appears. It is a requirement violation to be missing from a topic only when `joints[].topics` lists that topic. A name that appears on none of the configured joint-state topics is one missing-joint violation. Names present in a message but absent from the config are reported as unconfigured and are not given an envelope.
- Which topic is a command and which is the observation, and the relationship. `same_joint_names_position` is the relationship this build compares. That residual is an actuator-motion result. `command_sequence` stays unavailable when no trajectory and no command-id topic are configured. Repeated joint targets are not a command-id sequence. When `tracking.require_match` is set, a command with no observation inside the alignment window is a requirement violation at the first missed command time. When no command sample has an observation inside that window, the residual is not computed. That absence is not a zero residual.
- Wrench measurement role. `per_finger_contact` is the frozen finger screen only when a qualified model is configured. A wrist wrench without that model stays inconclusive. A configured gravity direction uses the wrench sample with the largest absolute force component and the latest transform at or before that sample. A later transform is not applied backward. A repeated publication of the same parent and child is one edge. A transform with no usable time on the configured clock leaves the gravity component uncomputed. An older transform that does have a time is not reported as that component.
- Twist speed. A `twists[]` entry applies only when its component is `linear` or `angular`, its unit is `m/s` or `rad/s`, and `units.twist_linear` or `units.twist_angular` states that same unit. A topic named `cmd_vel` without that entry is not a speed limit.
- End-effector poses. `topics.pose_array` selects `geometry_msgs/PoseArray`. A `poses[]` bound applies to `x`, `y`, `z`, or `position_norm` only when its unit and `units.pose_position` are both `m`. `quaternion_norm_error` applies only with unit `1`. Each array index has its own position observation. The index is not a link name. An empty header `frame_id` is reported as absent, and no frame is inferred. A topic name alone is not a position limit.
- Acceleration and jerk. These are backward differences. `min_positive_dt_ns` is the shortest interval used anywhere in the estimate. `peak_dt_ns` is the interval at the reported maximum, and `peak_time_ns` is that sample's time on the configured clock. An equal magnitude keeps the earlier time. A position, twist, velocity, tracking, pose, or wrench peak uses that same rule. Those intervals can differ. Neither number is a measured joint jerk. If no interval produces an acceleration estimate, the value is not reported as zero. A configured acceleration or jerk bound that was not evaluated leaves the check inconclusive. The `series` field is `command`, `observation`, or `recorded`. A command series is not observed joint motion. A configured acceleration or jerk bound, when exceeded, names that series, the peak interval, and the shortest interval used in the estimate. It stays a backward-difference requirement. It is not an independently confirmed joint measurement. A configured `numeric.accel_abs_max` or `numeric.jerk_abs_max` bound, when exceeded, is a timestamped requirement violation of the estimate.
- Gap and tracking windows. A gap on the configured clock is an anomaly. It is not a proven dropped sensor message. A publish time or header stamp that decreases in log-time order is also an anomaly. Sorting that clock first would hide the decrease. A log-time clock is already in that order. An MCAP recorder sequence that starts at 0 is still checked in log-time order: a step larger than 1, a repeated value, or a decrease is an anomaly at that sample's time on the configured clock. Sorting by the configured clock, or by the sequence value, is not that order. A topic whose every sequence is 0 has no recorder sequence. None of these is a proven sensor drop. Transform timestamps are included in that gap check. Each decoded topic with a header reports `header_vs_log`: the header stamp minus log time at the largest absolute difference, and the median of the samples that have a header. A large median is an offset across the topic. That number is an anomaly only when `clock.compare_header_and_log` is true and `integrity.stale_ns` is set. It is not a proven sensor drop. A decoded `std_msgs/String` is included when the clock is `log_time` or `publish_time`. Its text is reported as `string_field` and is not read as a unit, a frame, a joint name, or a command id. A configured command-id topic is ordered on that same clock, and a repeated id is timestamped at the second presentation. On `header_stamp`, a string has no header, so those ids are not ordered and that topic's gap and sequence series are not computed. An expected topic is decoded when its schema is one of the decoded message types. Image, cloud, scan, and camera-info payloads stay unloaded when they are only listed as expected topics. A tracking residual above `tracking.position_residual_max` is a requirement violation carrying `tracking.requirement_id` and the time of the largest residual. Residuals use the configured clock. If the command and observation median header offsets differ by more than `tracking.align_window_ns`, a `log_time` or `publish_time` clock does not treat header stamps as that alignment. A `header_stamp` clock does not compute residuals in that case. The motion check is inconclusive, and the difference is not a requirement violation. A `publish_time` clock does not compute residuals when the command and observation publish offsets from log time differ by more than that window. That check is inconclusive as well. A positioned sample with no usable time on the configured clock also leaves the residual uncomputed. The samples that do have a time are not reported as the tracking result. The position envelope and the derivative for that joint are left uncomputed as well. A gap or recorder-sequence result is also left uncomputed for a topic when one of its samples has no usable time on the configured clock. The timed samples are not reported as a complete series. A position comparison is also left uncomputed for a topic when either recording has a sample with no usable time on the configured clock. The remaining samples are not reported as a zero delta. A check that is inconclusive on either recording is not a complete regression result. A missing finding on that check is not a pass. A check that was not configured is not compared, and that absence is not a regression result. A finding that was computed is still a regression finding when the other recording's check is applicable. An empty requirement id stays empty; the topic name is not used as one. If that same joint is also at its configured effort limit, the report adds a `suspected_cause` at the tracking peak time. That finding is not an independently confirmed cause, and a different joint whose name merely ends with the same characters is not included.
- Comparison. `compare.max_position_delta` becomes a requirement violation only when `task_id`, `condition_id`, and `compare.requirement_id` are all set. Otherwise the numeric deltas stay observations. When a check is withheld, an empty finding list is not a pass. The stored exit class is `comparison_incomplete` when a withheld check is inconclusive and no comparison finding is a requirement violation or a confirmed failure. A check that was not configured stays an observation. Its limitation says it was not compared, and that absence is not a regression result. Exit code 0 still means no requirement violation. `--strict` still selects exit 5.

A non-finite position, velocity, effort, pose, twist, or wrench component is not a measured value. The envelope, residual, and comparison are not computed from the other samples. A missing unit, frame, or identity is not invented. A bound that needs that field is not applied, and the check stays available. The check is unavailable when its input was not configured, and inconclusive when that input cannot be finished.

## Batch

```
realityos-shadow batch DATASET --config CONFIG --out DIR
realityos-shadow batch DATASET --config CONFIG --out DIR --strict
```

`DATASET` is a directory. Every `*.mcap` file in that directory, and not in subdirectories, is checked in its own process. `DIR/BATCH_SUMMARY.json` and `DIR/BATCH_SUMMARY.md` list file size, exit class, decoded messages, child wall time, sampled working set, and the dataset-use verdict when one was requested. The median and maximum are this run. They are not a guaranteed episodes-per-minute rate. A sampled working set is not an allocator peak. `max_read_chunk_uncompressed_bytes` is the largest decompressed chunk selected for reading, not the memory retained for observations.

`--strict` exits 5 when a requested check is unavailable or inconclusive. A workflow that ignores that status treats an unfinished check as success. Do not do that.

## Dataset use

`dataset_use.intended_use` asks for one named use. The verdict is `suitable`, `suitable_with_limitations`, `requires_investigation`, `incompatible`, or `insufficient_evidence`. There is no universal quality score. `incompatible` is a requirement violation for that use. `requires_investigation` and `insufficient_evidence` leave the check inconclusive, so `--strict` exits 5. An empty `intended_use` does not add the check.

Recognized evidence tokens are `joint_position`, `joint_velocity`, `joint_effort`, `wrench`, `camera_capture_timestamp`, `outcome_label`, and `header_log_relationship`. An all-zero velocity or effort field is not a sensor-fault finding. Camera payloads are not decoded, so a request for capture timestamps stays insufficient and is not called vision-action alignment. A task string is not an outcome label.

An effort claim is applied only when the import hash matches `evidence_sha256`, the component identity matches the joint, and the rights are `local_engineering_use`. The `applicable` flag is not trusted. When `original_evidence_path` is set, that file is hashed and must match `original_evidence_sha256`.

## Resampled rows

```
realityos-shadow adapt-state-rows ROWS.json --out FILE.mcap
```

`ROWS.json` is `realityos.resampled_state_rows/v1`. This writes joint state and wrench messages from columns that were already extracted. It does not assign units, and the result is not the original bag.

## Size benchmark

```
realityos-shadow bench-scale --out DIR
```

This writes three synthetic recordings, 1,000, 10,000, and 100,000 joint samples, plus one compressed image chunk that is skipped. Each size runs in its own process. `DIR/SCALE_BENCH.json` records decoded samples, bytes read, chunk counts, wall time, and that process's working set and private bytes after the size returns. The memory fields are sampled while the file and the decoded samples are still held. They are not an allocator peak and not a fleet measurement. `wall_ms` uses a 1 ms timer. A value of 0 is that timer's floor, not a measured sub-millisecond decode.

## Checks

`recording_integrity`, `actuator_motion`, `contact_grasp`, `command_sequence`, and `end_effector_pose`.

Each check carries inputs, assumptions, applicability, the threshold source, timestamped findings, the requirement id, severity, reproduction, and known limitations. The human report table includes the requirement id. Finding kinds are `anomaly`, `requirement_violation`, `suspected_cause`, `independently_confirmed_failure`, and `recorded_observation`.

The frozen 21006 grasp screen runs only when `shadow_hold` requirements are present in the config and the bag is that profile. A screen refusal is a requirement violation of `shadow_hold_v1`. It is not an independently confirmed failure.

## Independent fingerprint

`examples/shadow-hold/reference_joint_positions.py` uses `mcap-ros2-support` and prints the same joint-position digest the Rust report stores under `fingerprints`. `examples/shadow-hold/reference_pose_array.py` prints the pose-array digest: samples ordered by log time then sequence, then topic, a zero byte, the header `frame_id`, a zero byte, then each pose as little-endian `x y z qx qy qz qw`. Install those packages in a separate environment. Do not treat a matching digest as a statement that the robot succeeded.

## Bounds

Decoding reads one chunk at a time, up to 64 MiB compressed or uncompressed. Chunks whose indexes do not contain a requested topic are skipped. A chunk without a message index cannot be skipped. Unchunked recordings cannot skip records, but unrequested payloads are not retained. This is not a claim about fleet-scale or sub-millisecond processing.
