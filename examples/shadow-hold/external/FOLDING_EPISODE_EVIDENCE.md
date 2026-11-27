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

Evidence SHA-256 of the memory-sampled report: `1464d38f6943bab0e92455559704536d02895eaf0b0e045388986fd9047bbbef`. Wall time is not part of that hash.

### Observations, not violations

- No configured clock gap above 100 ms was reported. Median log-time interval is about 10.0 ms on `joint_states` (`10002306` ns), `joint_cmd` (`10014848` ns), and `target_gripper_status` (`10006972.5` ns).
- A proven dropped sensor message is unavailable. These message types do not carry a sensor sequence. An MCAP sequence jump would be the recorder sequence, not proof of a sensor drop. None was reported.
- `left_joint7` and `right_joint7` position range on both `joint_cmd` and `joint_states` is 0.0 to 1.0 in the configured open/closed unit. The pre-registered envelope was not exceeded. Derivatives were not estimated for that unit.
- `target_gripper_status` contains `left_gripper` and `right_gripper`. Those names are not in the config, so they are `unconfigured_joint` observations. No envelope was applied. The topic name was not used to decide that they are the same joints as `left_joint7` and `right_joint7`.
- Effort semantics stayed `unavailable` on every configured joint. No torque saturation result exists.
- Command-versus-observed position residuals were computed for 6216 matched samples per joint inside the 20 ms window. `position_residual_max` was not set, so these are observations. The largest arm residual in the report is `io_teleop/joint_states/left_joint6` at 0.41085460880148084 rad. `right_joint7` residual max is 0.31372547149658203 in the open/closed unit. Neither is a requirement violation.
- Backward-difference acceleration and jerk of the command stream are observations. No `accel_abs_max` or `jerk_abs_max` was configured. The largest command jerk observation in the report is on the order of 1e6 rad/s^3. That is a numerical difference of teleop commands at about 10 ms. It is not a measured joint jerk and it is not a limit violation.
- Contact and grasp: unavailable. No wrench topic and no shadow-hold profile were configured. The frozen 21006 finger screen was not applied to this recording.
- Command sequence: repeated joint targets are present as ordinary teleop commands. No command id was configured. They were not classified as replayed command ids.

## Time and memory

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

## Synthetic scale bench

`realityos-shadow bench-scale` writes three zstd bags, each with one 64 KiB compressed-image message plus N one-joint `JointState` messages, then decodes only `/joint_states` from the bytes just written (`read_bytes`, the whole synthetic bag is in memory). The image chunk is skipped (`chunks_skipped` 1). Files are under `artifacts/external/bench/` and are gitignored.

First run, release binary, decode wall time only:

| Joint messages | File bytes | Bytes read | Decode wall | Chunks read | Chunks skipped |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1000 | 36076 | 18504 | 1 ms | 2 | 1 |
| 10000 | 347860 | 184118 | 12 ms | 16 | 1 |
| 100000 | 3408192 | 1782595 | 112 ms | 157 | 1 |

A second run decoded the same counts and file sizes in 1 ms, 14 ms, and 127 ms. The 1 ms row is the millisecond timer, not evidence of sub-millisecond processing. File SHA-256 differed between runs, so these synthetic bags are not byte-stable; the decoded counts and file sizes were. One process that built and decoded all three, sampled every 50 ms, reached working set 96178176 bytes and private bytes 230383616. That peak belongs to the combined process, not to the 1000-message file, and it is not a fleet measurement.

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
