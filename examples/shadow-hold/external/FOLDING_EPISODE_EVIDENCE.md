# External recording evidence — DualArx R5a folding episode

Offline interoperability and measured observations. This is not a failure-detection accuracy result. The dataset card does not supply outcome labels for this episode, so false positives, false negatives, and detection usefulness were not computed. No threshold in `folding_dual_arx_r5a.config.json` was changed after the run.

Classification on every report: `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`. `tool_confirmed_physical_measurement` is false.

## Source

| Item | Value |
| --- | --- |
| Dataset | [io-intelligence/FoldingTShirt_DualArxR5a_Samples](https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples) |
| License | Apache-2.0, as stated on the dataset card |
| Episode | `livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap` |
| Local path | `artifacts/external/cache/livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap` (not committed) |
| File bytes | 152310520 |
| File SHA-256 | `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381` |
| Recorder | rosbag2, library string `mcap-ros2-support 0.5.7; mcap 1.4.0` |
| Log-time span | start `1762481390046754392`, end `1762481452302131199`, duration `62255376807` ns |
| Messages in the summary | 28628 |
| Compression | zstd, 205 chunks, every chunk has a message index, max uncompressed chunk 1120937 bytes, max compressed chunk 822392 bytes |

Two other candidate datasets were not downloaded. `danielkha/VLA_pick_and_place` has no usable license statement on the card and is about 60 GB. `GeorgiaTech/Lidar-Tactile` is CC-BY-NC-4.0 and gated.

## What was configured before the run

`examples/shadow-hold/external/folding_dual_arx_r5a.config.json`.

- Clock: recorder `log_time`. Header stamps are decoded and are not treated as the same clock.
- Arm joint position unit: rad, from the dataset card. No arm position limit was invented from a datasheet.
- `left_joint7` and `right_joint7`: gripper open/closed encoding, closed interval [0, 1], requirement `dataset_card_gripper_encoding`.
- Effort semantics: `unavailable`. The JointState effort field is not treated as torque.
- Command relationship: `io_teleop/joint_cmd` to `io_teleop/joint_states`, `same_joint_names_position`, from the dataset README. `tracking.position_residual_max` is unset, so residuals are observations. `require_match` is false.
- `integrity.max_gap_ns`: 100000000. A gap is an anomaly, not a proven sensor drop and not a requirement violation.
- PoseArray is expected and stays unsupported. Camera topics are expected and are bulk-skipped.

File SHA-256 of that config: `d718764b01d028ead387d15e479060484ea4bba30ac35fee7fcb94122b47d957`.

The report's `config_sha256` is the hash of the parsed config after defaults, not the file bytes: `b2eb47f80c0aa97c52d15e6baa61e1d5e4a3fa907d1ec09ba4c630d88e9ffb94`. The parsed form includes empty `effort_claim` fields. The file bytes were not edited to fit the recording.

## Command

```
target\release\realityos-shadow.exe check artifacts\external\cache\livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap --config examples\shadow-hold\external\folding_dual_arx_r5a.config.json --out artifacts\external\reports\folding-episode
```

The memory-sampled run of the binary that includes the joint-topic scope and the effort-claim gate printed `exit_code=0 exit_class=completed_no_requirement_violation violations=0 anomalies=0`. An earlier direct invocation, before that gate, also returned process exit 0.

## Supported and unsupported topics

| Topic | Schema | Messages | Support |
| --- | --- | --- | --- |
| `/camera_high/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_low/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_left_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `/camera_right_wrist/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 934 | bulk_skipped |
| `io_teleop/joint_cmd` | `sensor_msgs/JointState` | 6216 | decoded |
| `io_teleop/joint_states` | `sensor_msgs/JointState` | 6225 | decoded |
| `io_teleop/target_gripper_status` | `sensor_msgs/JointState` | 6225 | decoded |
| `io_teleop/robot_info` | `std_msgs/msg/String` | 1 | decoded |
| `io_teleop/target_ee_poses` | `geometry_msgs/PoseArray` | 6225 | unsupported |

Messages decoded: 18666. That is 6216 + 6225 + 6225. Camera payloads were not retained. `chunks_skipped` is 0 because the joint topics share chunks with the cameras, so those chunks were decompressed. `chunk_filter_used` is true. `bytes_read` 151778565 of 152310520 file bytes. Max chunk request 822392 bytes. Max uncompressed chunk selected for read 1120937 bytes.

## Independent parser

Python `mcap` 1.6.0 and `mcap-ros2-support` 0.6.0, environment `artifacts/external/pyref` (not committed), computed joint-position fingerprints before the Rust decode was corrected. Rust `fingerprints` in `REGRESSION_REPORT.json` match:

| Topic | Messages | SHA-256 of joint positions |
| --- | --- | --- |
| `io_teleop/joint_states` | 6225 | `24c1f72cecc153d17136a9f316cd64450957c896608fecbb88eab72fa519be0c` |
| `io_teleop/joint_cmd` | 6216 | `0a026789f912680a5f65a34b4450221bc13da7fb4d7042376d87ca816a92636f` |
| `io_teleop/target_gripper_status` | 6225 | `000f8448f43df294c9472d80826cc6b5b963d652b6f016d2d31d0a5c3e1da057` |

The first Rust check of this file decoded 0 messages: 18666 CDR errors, `trailing bytes after message`. Alignment counted the 4-byte XCDR1 encapsulation toward the alignment origin. ROS 2 aligns after the encapsulation. `read_xcdr1` now uses that origin and falls back to the previous origin so the committed grasp bags still decode. After that correction the fingerprints match. The zero-decode report is not a physical result.

## Checks

| Check | Applicability | Findings |
| --- | --- | --- |
| `recording_integrity` | applicable on `log_time` | none |
| `actuator_motion` | applicable where a configured joint name is present | none |
| `contact_grasp` | unavailable | none |
| `command_sequence` | applicable | none |

This table is the first valid check. Later sections are the current description: `command_sequence` is unavailable because no trajectory and no command-id topic were configured, pose and string text were decoded, and the current release check is `artifacts/external/reports/folding-episode-header-offset/`.

Evidence SHA-256 of the memory-sampled report: `1464d38f6943bab0e92455559704536d02895eaf0b0e045388986fd9047bbbef`. Wall time is not part of that hash.

### Observations, not violations

- No configured clock gap above 100 ms was reported. Median log-time interval is about 10.0 ms on `joint_states` (`10002306` ns), `joint_cmd` (`10014848` ns), and `target_gripper_status` (`10006972.5` ns).
- A proven dropped sensor message is unavailable. These message types do not carry a sensor sequence. An MCAP sequence jump would be the recorder sequence, not proof of a sensor drop. None was reported.
- `left_joint7` and `right_joint7` position range on both `joint_cmd` and `joint_states` is 0.0 to 1.0 in the configured open/closed unit. The pre-registered envelope was not exceeded. Derivatives were not estimated for that unit.
- `target_gripper_status` contains `left_gripper` and `right_gripper`. Those names are not in the config, so they are `unconfigured_joint` observations. No envelope was applied. The topic name was not used to decide that they are the same joints as `left_joint7` and `right_joint7`.
- Effort semantics stayed `unavailable` on every configured joint. No torque saturation result exists.
- Command-versus-observed position residuals were computed for 6216 matched samples per joint inside the 20 ms window. `position_residual_max` was not set, so these are observations. The largest arm residual in the report is `io_teleop/joint_states/left_joint6` at 0.41085460880148084 rad. `right_joint7` residual max is 0.31372547149658203 in the open/closed unit. Neither is a requirement violation.
- Backward-difference acceleration and jerk are observations. No `accel_abs_max` or `jerk_abs_max` was configured. The first report described the largest command jerk as about 1e6 rad/s^3 and associated it with the median 10 ms interval. That association was the median gap, not the interval that produced the peak. The later run below records `min_positive_dt_ns` on each estimate.
- Contact and grasp: unavailable. No wrench topic and no shadow-hold profile were configured. The frozen 21006 finger screen was not applied to this recording.
- Command sequence: repeated joint targets are present as ordinary teleop commands. No command id was configured. They were not classified as replayed command ids.

## Later run with the derivative interval

The pre-registered config file was not changed. `realityos-shadow check` of the same MCAP, release binary after `min_positive_dt_ns` was added to the derivative observations, wrote `artifacts/external/reports/folding-episode-dt/`.

Exit 0. `completed_no_requirement_violation`. Violations 0. Anomalies 0. Messages decoded 18666. Wall time inside the check 418 ms. The three joint-position fingerprints are unchanged. Evidence SHA-256 `1567d4a3f658ad0560d2c149a2f1d59c88ed874edae623312ea2d078942a5ef8`. Parsed config SHA-256 `6334b2e565c34ab60107aba65e861a94607b54dd8028c30b16aea4ec56ca718c`. That config hash differs from the first report because later config fields serialize with their defaults. The config file bytes were not edited.

The largest estimated jerk in this report is `io_teleop/joint_states/right_joint2` at 7297439.184580645 rad/s^3. `min_positive_dt_ns` for that estimate is 1017322, about 1.02 ms, not the median 10 ms interval. That field is the shortest interval in the series. It is not, by itself, the interval at the maximum. No jerk bound was configured, so this remains an observation. It is not a measured joint jerk and not a requirement violation.

## Peak interval separated from the shortest interval

The same MCAP and the same config file were checked again after the estimate gained `peak_dt_ns`. Output: `artifacts/external/reports/folding-episode-peak-dt/`.

Exit 0. `completed_no_requirement_violation`. Violations 0. Anomalies 0. Messages decoded 18666. Wall time inside the check 388 ms. Evidence SHA-256 `9a09d69f929979931282b3e4baabe0085b8dbd1acd53592dba0cacf5bebe782d`. Parsed config SHA-256 is unchanged from the previous run, `6334b2e565c34ab60107aba65e861a94607b54dd8028c30b16aea4ec56ca718c`.

For `io_teleop/joint_states/right_joint2` the two intervals are the same: `peak_dt_ns` 1017322 and `min_positive_dt_ns` 1017322. The value is still 7297439.184580645 rad/s^3. For `io_teleop/joint_cmd/right_joint4` they differ: the peak is 1285176.0546720966 rad/s^3 at `peak_dt_ns` 1786439, while the shortest interval in that series is 1454525 ns. Both remain observations.

## PoseArray decoded, with no position bound

The first check listed `io_teleop/target_ee_poses` as unsupported. The config now names that topic under `topics.pose_array` and sets `units.pose_position` to `unspecified`. There is no `poses[]` bound. That is a topic mapping, not a threshold.

`realityos-shadow check` of the same MCAP wrote `artifacts/external/reports/folding-episode-pose/`.

Exit 0. `completed_no_requirement_violation`. Violations 0. Anomalies 0. Messages decoded 24891, which is the earlier 18666 joint messages plus 6225 pose messages. Wall time inside the check 360 ms. Evidence SHA-256 `4d5b60f162515ea9ab5eba8467debf8f9b8c6bbcc9a1915914c46f403adc9f11`. Parsed config SHA-256 `0ea8d1e0205c0c33f76380b206a2f06d555aaeabf19dbf6cc753e8870123db6e`. The three joint-position fingerprints are unchanged.

`io_teleop/target_ee_poses` is `geometry_msgs/PoseArray`, support `decodable`, 6225 messages, 2 poses in every message. The header `frame_id` is empty on the decoded samples, so no frame was assigned. `end_effector_pose` is applicable and has no findings. The observation is `no bound configured; the topic name was not used as a position limit`. The largest absolute position fields are x 0.553167200088501, y 0.32360386848449707, z 0.5402558207511902, with unit `unspecified`. They are not reported as meters. The largest quaternion norm error is 2.220446049250313e-16. No quaternion bound was configured, so that is an observation, not a failure. Array index is not a link name.

Independent `mcap` 1.6.0 / `mcap-ros2-support` 0.6.0 pose fingerprint, using the same byte layout as `pose_array_fingerprint`, is `df49b456e4f5e0a2dc71e414e62ed2a80d636846b405a32770e207a6e719a490` for 6225 messages. The Rust report fingerprint is the same value.

On this run the largest estimated jerk is still `io_teleop/joint_states/right_joint2` at 7297439.184580645 rad/s^3. `peak_dt_ns` is 1017322 and `peak_time_ns` is 1762481436974580984. That is 46927826592 ns, about 46.93 s, after the recording start 1762481390046754392. It remains an observation.

A later check writes `artifacts/external/reports/folding-episode-pose-index/`. Exit 0. Violations 0. Messages decoded 24891. Wall time 422 ms. Evidence SHA-256 `6a82d4d0c721f383d06d64ffd31894d90ff18a1b84fc69f0ce8babc76f57b2eb`. The pose fingerprint is unchanged. The header frame id is reported as absent, and no frame was inferred. The topic-level maximum matches index 0: x 0.553167200088501, y 0.32360386848449707, z 0.5402558207511902. Index 1 is smaller on every axis: x 0.4738258957862854, y 0.26752946972846986, z 0.5258601069450378. The unit remains `unspecified`. The indexes are not named as arms.

## Residual time and the velocity field

The same config and MCAP were checked again after tracking observations gained `peak_time_ns` and a present velocity field is reported even when its unit is unspecified. Output: `artifacts/external/reports/folding-episode-tracking-time/`.

Exit 0. Violations 0. Messages decoded 24891. Wall time 476 ms. Evidence SHA-256 `2284b4a3d4deabfadf10ced91a775b37b3080ee93860ae2c308130db3e1ce151`.

The largest command-to-observed residual is still `io_teleop/joint_states/left_joint6` at 0.41085460880148084 rad. `peak_time_ns` is 1762481391100745842, which is 1.05399145 s after the recording start. No residual bound was configured, so this stays an observation.

`joint_cmd` and `joint_states` both carry a velocity value for all 14 configured names, 6216 and 6225 samples. Every absolute value is 0. The configured velocity unit is `unspecified`, and the envelope was not applied. A field of zeros is not treated as a measured joint speed. The backward-difference estimates remain the only rate numbers in the report.

An independent `mcap-ros2` scan of the same file, not a Rust recheck, read every `effort` value on both topics: 87150 values on `joint_states` and 87024 on `joint_cmd`. Every value is 0. The Rust check still reports effort semantics as unavailable and does not turn those zeros into a torque. No effort bound was added.

Same-file compare of this episode against itself, after pose deltas were included, wrote `artifacts/external/reports/folding-self-compare-pose/`. Exit 0. Comparison findings 0. Evidence SHA-256 `137812c0b50227353d1aac84700ca22bbc484addc645838001a8abdc08fd2554`. Each of the six pose components, index 0 and index 1, x y and z, has maximum absolute delta 0.0 on 6225 matched samples. That is the file compared with itself, not a second recording.

## Gripper names from the dataset card

The dataset README names `target_gripper_status` as `left_gripper` and `right_gripper`, both 0 or 1, and says `joint7` is taken from that topic. The config now lists those two names only on `io_teleop/target_gripper_status`, with the same open/closed interval [0, 1] and requirement `dataset_card_gripper_encoding`. They are not inferred from the topic string.

`realityos-shadow check` wrote `artifacts/external/reports/folding-episode-gripper/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24891. Wall time 389 ms. Evidence SHA-256 `d72f89b9f6fc751ba75749ac66468a0f13ba469df93429d01f1a2ffa8a00ac00`. Parsed config SHA-256 `3ba5665dbaf41df7cbe480ca167d6610a1155bd8be3e994a265055d4ee05f3c8`. The pose fingerprint is unchanged.

Both gripper names have position range 0.0 to 1.0 over 6225 samples. Derivatives were not estimated because the unit is `open_closed`. The velocity field is 0 on every sample and its unit is unspecified, so no velocity envelope was applied. Effort semantics stay unavailable.

## Current source, including recorder sequences that start at zero

A debug build of the current source checked the same episode again and wrote `artifacts/external/reports/folding-episode-sequence/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24891. Evidence SHA-256 `e5f2541ae701e7589af556dede71df656d7f6e67484fd8c3047bdc2b3dc8876c`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`.

`recording_integrity`, `actuator_motion`, `command_sequence`, and `end_effector_pose` were applicable. `contact_grasp` stayed unavailable. No recorder-sequence jump, repeat, or decrease was reported. Debug wall time was 4114 ms. That number is not a release timing and is not comparable to the earlier release checks.

## Command series and observation series

The same episode was checked again after derivative observations gained a `series` field. Output: `artifacts/external/reports/folding-episode-series/`. Exit 0. Violations 0. Anomalies 0. Evidence SHA-256 `ad481ba2fe6f04d8fcae25e85c6b317a846f0e4086f23fb980fe23180feecc29`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`, unchanged from the previous debug check.

`io_teleop/joint_cmd/right_joint2` estimated jerk is series `command`, value 1224473.3088269476 rad/s^3. `io_teleop/joint_states/right_joint2` estimated jerk is series `observation`, value 7297439.184580645 rad/s^3. The command number is not observed joint motion. Debug wall time was 7023 ms and is not a release timing.

The same config and file were checked with the release binary. Output: `artifacts/external/reports/folding-episode-release/`. The tool printed exit 0, 0 violations, 0 anomalies, 24891 messages decoded, wall time 400 ms. Evidence SHA-256 `ad481ba2fe6f04d8fcae25e85c6b317a846f0e4086f23fb980fe23180feecc29`, the same hash as the debug series check, because the evidence hash does not include wall time. Seven working-set samples at 50 ms peaked at 30932992 bytes working set and 32133120 bytes private. That sample is not an allocator peak and it is not a fleet measurement. That binary still described `command_sequence` as applicable.

## Command sequence is not a residual check

A command-to-observation relationship is not a trajectory or a command id. The current source marks `command_sequence` unavailable when neither is configured, and the residual stays under `actuator_motion`. `repeated_joint_targets_are_not_replayed_command_ids` and `a_trajectory_without_time_from_start_is_not_a_passed_order_check` passed.

The release binary of that source checked the same file and wrote `artifacts/external/reports/folding-episode-command-scope/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24891. Wall time 425 ms. Evidence SHA-256 `6202b104038fcc9e8ef6aa81a787863386ec58f4d2b7a35f256da4f1bf1451dc`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. `command_sequence` applicability is `unavailable`: no trajectory and no command-id topic were configured. Memory was not sampled on this run. The 400 ms sample above is the previous binary. That report still named the JointState velocity array `measured_velocity_abs_max`.

## Recorded velocity is not a speed measurement

The current source reports a present, name-aligned velocity array as `velocity_field_abs_max` with `confirmed_measurement` false. `a_tracking_peak_is_timed_and_an_unspecified_velocity_is_not_an_envelope` passed.

The release binary wrote `artifacts/external/reports/folding-episode-velocity-field/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24891. Wall time 451 ms. Evidence SHA-256 `77e717d71fdf7a866b2db4a11b9035dfcae39e520a66688a31b3a5ceeec8ceb9`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. Every configured joint's velocity field is 0.0 with unit `unspecified`, so no velocity envelope was applied. Twenty-two working-set samples at 50 ms peaked at 35192832 bytes working set and 35385344 bytes private. That sample is not an allocator peak and it is not a fleet measurement. `command_sequence` stays unavailable.

## Recorded string text

`io_teleop/robot_info` was listed as an expected topic, so its message count came from the summary, and the payload was not decoded. Expected topics are now passed to the reader. Image, cloud, scan, and camera-info channels stay `bulk_skipped`. `a_recorded_string_is_not_a_unit_or_a_joint_name` passed.

The independent parser read the one string as `DualArxR5a`. The release check wrote `artifacts/external/reports/folding-episode-string/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24892. Bytes read from chunks stayed 151778565. Wall time 552 ms. Evidence SHA-256 `82a6b5113c11a3a537e54978199e2dc458e4617d2fb32ff891091e8271051c29`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. The report's `string_field` is count 1, text `DualArxR5a`, `interpreted_as_units` false. That text was not used as a unit, a frame, a joint name, or a command id. The four camera topics remain `bulk_skipped`. Twenty working-set samples at 50 ms peaked at 33914880 bytes working set and 33566720 bytes private. That sample is not an allocator peak and it is not a fleet measurement.

## Header stamp versus log time

The config leaves `compare_header_and_log` false and sets no `stale_ns`, so a header difference is not a requirement and not an anomaly. An independent `mcap-ros2-support` scan and the Rust check agree on the largest header-minus-log difference for each decoded topic. Every sample had a header. Every header `frame_id` in that scan was empty.

| Topic | Samples | Header minus log, ns | At log time, ns |
| --- | ---: | ---: | ---: |
| `io_teleop/joint_states` | 6225 | -732910148 | 1762481436973563662 |
| `io_teleop/target_ee_poses` | 6225 | -9353938 | 1762481411573177608 |
| `io_teleop/target_gripper_status` | 6225 | -9157065 | 1762481411573301857 |
| `io_teleop/joint_cmd` | 6216 | -7883371 | 1762481414497839753 |

The joint-state difference is 732910148 ns, about 0.733 s. The other three stay under 10 ms. None of these is a proven sensor drop. `a_header_log_difference_without_a_bound_is_not_a_violation` passed, and `a_stale_transform_header_is_not_a_joint_only_check` still passed.

The maximum is not one late sample. An independent scan put the median absolute `joint_states` difference at 724123536 ns, and all 6225 samples were above 100 ms. The current check reports the signed median and the signed range. `io_teleop/joint_states` median is -724123536 ns. The least-lag sample is still -721191617 ns, and the largest lag remains -732910148 ns. Every joint-state header in this episode is about 0.72 s behind log time. `io_teleop/joint_cmd` median is -537244 ns, with the range -7883371 ns to -265997 ns.

Those two medians differ by 723586292 ns. The tracking alignment window is 20000000 ns on `log_time`. Header stamps are not used as that alignment. `a_header_offset_larger_than_the_alignment_window_is_not_a_tracking_match` passed. The difference is not a requirement violation and not a confirmed cause.

The release check wrote `artifacts/external/reports/folding-episode-header-offset/`. Exit 0. Violations 0. Anomalies 0. Wall time 455 ms. Evidence SHA-256 `f8a2ae294f787c0c65110dc29029b2d7013b15f4542c855e9429d43ffb0c1105`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. Twenty working-set samples at 50 ms peaked at 30658560 bytes working set and 30269440 bytes private. That sample is not an allocator peak and it is not a fleet measurement.

The release check wrote `artifacts/external/reports/folding-episode-header-median/`. Exit 0. Violations 0. Anomalies 0. Wall time 473 ms. Evidence SHA-256 `f34d7fb02cf1597ba9db03c007884a1e8685c68cc64586c5262ccad35e267b71`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. `bound_applied` is false. Twenty-two working-set samples at 50 ms peaked at 38170624 bytes working set and 39272448 bytes private. That sample is not an allocator peak and it is not a fleet measurement.

`realityos-shadow inspect` on the same file wrote `artifacts/external/reports/folding-episode-inspect/INSPECTION.json` and exited 0. The inspection note is `no requested decodable topic; chunk payloads were not read`. The four camera topics are `bulk_skipped`.

The release check wrote `artifacts/external/reports/folding-episode-header/`. Exit 0. Violations 0. Anomalies 0. Messages decoded 24892. Wall time 444 ms. Evidence SHA-256 `caa4678026fb383845f4a5313a202fb5cbcba0f655bd071d51c4224b512d6569`. Parsed config SHA-256 `4cc332e34b92a61bcacc594ca20c278794ff0982aa87809dee953ed84622bb79`. `bound_applied` is false. Eighteen working-set samples at 50 ms peaked at 46137344 bytes working set and 46297088 bytes private. That sample is not an allocator peak and it is not a fleet measurement.

## Time and memory

This table is the first valid check. The current release check's wall time and sample are in the header-offset section above: 455 ms, peak working set 30658560 bytes, peak private bytes 30269440, 20 samples.

Memory-sampled check, 50 ms `WorkingSet64` / `PrivateMemorySize64` samples, 14 samples:

| Quantity | Value |
| --- | --- |
| Tool wall time inside the check | 912 ms |
| Sampled peak working set | 43257856 bytes |
| Sampled peak private bytes | 43458560 bytes |
| Samples at 50 ms | 14 |

The sample is not an allocator peak. The process also hashed the 152 MB file. This is one recording on one machine. It is not a fleet measurement and it is not a sub-millisecond claim.

Chunk filter could not skip camera chunks in this file because the selected joint channels share those chunks. Bounded memory still means one chunk at a time, and this file's largest uncompressed chunk is about 1.1 MB. The retained product is the decoded joint and string samples, not the camera payloads.

## Same-file comparison

```
realityos-shadow compare <episode> <episode> --config examples\shadow-hold\external\folding_dual_arx_r5a.config.json --out artifacts\external\reports\folding-self-compare
```

Process exit 0. `comparison_findings=0`. Normalized-time max absolute position delta is 0.0 on every name present on the configured joint topics: 14 names on `joint_states` (6225 matches), 14 names on `joint_cmd` (6216 matches), and `left_gripper` / `right_gripper` on `target_gripper_status` (6225 matches). Evidence SHA-256 `6f98abf4b411d92e2ed59d3009bbb3673975646be52224eab74ae2fe05530c90`.

This is the same file compared with itself. It checks that the comparison path is deterministic on this recording. It is not a before/after engineering change.

The current release binary compared the same file again and wrote `artifacts/external/reports/folding-self-compare-current/`. Exit 0. Comparison findings 0. Evidence SHA-256 `2f64a419f47ce6241d3ed4fa36fd2b84bcb5b3189eeee922bcce1c02c4397807`. Position deltas are 0.0 for the 14 names on `joint_states` (6225 matches), the 14 names on `joint_cmd` (6216 matches), both gripper names (6225 matches), and both pose indexes on x, y, and z (6225 matches). Pose units stay `unspecified`. `compare.requirement_id` is empty, so those zeros stay observations. There is still no second recording.

## Synthetic scale bench

`realityos-shadow bench-scale` writes three zstd bags, each with one 64 KiB compressed-image message plus N one-joint `JointState` messages, then decodes only `/joint_states` from the bytes just written (`read_bytes`, the whole synthetic bag is in memory). The image chunk is skipped (`chunks_skipped` 1). Files are under `artifacts/external/bench/` and are gitignored.

First run, release binary, decode wall time only:

| Joint messages | File bytes | Bytes read | Decode wall | Chunks read | Chunks skipped |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1000 | 36076 | 18504 | 1 ms | 2 | 1 |
| 10000 | 347860 | 184118 | 12 ms | 16 | 1 |
| 100000 | 3408192 | 1782595 | 112 ms | 157 | 1 |

A second run decoded the same counts and file sizes in 1 ms, 14 ms, and 127 ms. The 1 ms row is the millisecond timer, not evidence of sub-millisecond processing. File SHA-256 differed between runs, so these synthetic bags are not byte-stable; the decoded counts and file sizes were. One process that built and decoded all three, sampled every 50 ms, reached working set 96178176 bytes and private bytes 230383616. That peak belongs to the combined process, not to the 1000-message file, and it is not a fleet measurement.

The current release binary wrote `artifacts/external/bench-current/SCALE_BENCH.json`. File sizes, bytes read, chunk counts, and decoded joint counts match the table. Decode wall times were 0 ms, 5 ms, and 54 ms. The 0 ms row is the timer floor, not sub-millisecond processing. The synthetic file hashes differ from the earlier runs. The image chunk was still skipped. Memory was not sampled on this bench run.

A later release binary wrote `artifacts/external/bench-memory-process/SCALE_BENCH.json`. Each size ran in its own process. Bytes read stayed 18504, 184118, and 1782595, and the image chunk was skipped. Walls were 1 ms, 5 ms, and 55 ms. Working sets were 6610944, 16470016, and 106582016 bytes. Private bytes were 2068480, 14336000, and 117514240. Each figure is the process after that size was decoded, while the file and the decoded samples were still held. It is not an allocator peak and not a fleet measurement. The 1 ms row is the timer floor.

## Frozen grasp bag

After the CDR alignment change, the committed simulated bag still checks:

```
realityos-shadow check --mcap examples\shadow-hold\sim-21006\trace.mcap --requirements examples\shadow-hold\sim-21006\requirements.json --out artifacts\external\reports\legacy-21006
```

Process exit 0 for that legacy command. Stdout: `recording_class=simulated_recording decision=refuse_lift scalar_accepts=true known_discrepancy=true`. That remains a simulated-recording screen result, not a measurement of the folding robot.

## What this run does not say

- It does not say the fold succeeded or failed.
- It does not say a regression was introduced. There is no second engineering revision of this episode.
- It does not certify the robot, the controller, or this tool.
- It does not turn the tracking residuals or the numerical jerk estimates into confirmed mechanical faults.
