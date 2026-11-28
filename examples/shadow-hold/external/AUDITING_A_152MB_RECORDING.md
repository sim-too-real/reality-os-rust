# Auditing a 152 MB ROS 2 Manipulation Recording in Rust: Four Data-Quality Risks Worth Checking Before Robot Training

This note is a reproducible engineering record. It has not been submitted to a journal or posted as a blog. It does not say the dataset author was careless, and it does not say these observations caused a failed training run.

The check is an offline reading of a file. It did not command a robot, certify a safety function, or confirm a physical measurement.

## What the recording contains

| Item | Value |
| --- | --- |
| Dataset | [io-intelligence/FoldingTShirt_DualArxR5a_Samples](https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples), Apache-2.0 as stated on the dataset card |
| File | `livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap` |
| Bytes | 152310520 |
| SHA-256 | `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381` |

The bag is rosbag2, `mcap-ros2-support 0.5.7; mcap 1.4.0`, zstd, about 62.3 s. The summary has joint commands, joint states, gripper status, a one-message robot-info string `DualArxR5a`, a two-pose `PoseArray`, and four compressed camera topics. The current check decoded 24892 non-camera messages. The cameras stayed `bulk_skipped`. Their payloads were not read, so their recorder times are not capture timestamps.

Config: `examples/shadow-hold/external/folding_dual_arx_r5a.config.json`.

```
realityos-shadow check artifacts\external\cache\livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap --config examples\shadow-hold\external\folding_dual_arx_r5a.config.json --out artifacts\external\reports\folding-episode-current
```

Current release result: exit 0, `completed_no_requirement_violation`, 0 violations, 0 anomalies, wall 443 ms. Evidence SHA-256 `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37`. No threshold in that config was set from these numbers after the run. The recording produced no configured requirement violations. The joint-command and joint-state streams, together with the other streams that have at least two samples, overlap for 62246794319 ns on log time. The one-sample `robot_info` string is not part of that intersection.

## The decoder defect was ours

The first Rust read of this file decoded 0 messages and reported trailing bytes. XCDR1 alignment had counted the 4-byte encapsulation toward the alignment origin. ROS 2 aligns after that encapsulation. After the reader was corrected, and a fallback kept the older grasp bags readable, the joint-position fingerprints matched an independent Python parse with `mcap` 1.6.0 and `mcap-ros2-support` 0.6.0:

| Topic | Messages | SHA-256 of positions |
| --- | ---: | --- |
| `io_teleop/joint_states` | 6225 | `24c1f72cecc153d17136a9f316cd64450957c896608fecbb88eab72fa519be0c` |
| `io_teleop/joint_cmd` | 6216 | `0a026789f912680a5f65a34b4450221bc13da7fb4d7042376d87ca816a92636f` |
| `io_teleop/target_gripper_status` | 6225 | `000f8448f43df294c9472d80826cc6b5b963d652b6f016d2d31d0a5c3e1da057` |
| `io_teleop/target_ee_poses` | 6225 | `df49b456e4f5e0a2dc71e414e62ed2a80d636846b405a32770e207a6e719a490` |

The current report still has those four digests. The zero-decode result was a parser bug, not a property of the robot.

## Four risks worth checking

### 1. Header time and log time are not the same clock

On this file every `joint_states` header is behind log time. The median header-minus-log is -724123536 ns, about 724 ms. The early-half and late-half medians differ by -317 ns, so the offset barely moves inside the episode. `joint_cmd` stays under 10 ms. The config does not treat that difference as a stale-message anomaly, and the check did not subtract it from the timestamps.

A header-minus-log difference is not, by itself, controller latency, a dropped sensor sample, or vision-action desynchronization. The cameras were not decoded, so capture time was not available.

A second episode from the same dataset, `livingroom_T-shirt_folding_DualArxR5a_251107_180722_0.mcap`, 149379258 bytes, SHA-256 `4c7499a04a54ae139ff54ae577788f268a04c784d99cd64ebf81311c090cbd45`, has a different stable offset. Its `joint_states` median is -2000118717 ns, about 2.000 s, and the half-to-half drift is 10420.5 ns. The command median is -535786 ns. The two medians differ by about 2.000 s, which is wider than the 20 ms log-time alignment window. Residuals on that file were still computed on log time, because header stamps are not the configured clock. Evidence SHA-256 `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`. Exit 0, 0 violations. Its multi-sample streams overlap for 62866536787 ns. The offset is repeatable inside an episode and different across episodes. That is a clock-relationship question, not a measured delay.

### 2. Command and observation positions are not the same sample

On the 152 MB file the largest command-to-observation arm residual is `left_joint6` at 0.41085460880148084 rad, about 1.05 s after the recording start. No residual limit was configured, so this stays an observation. On the second episode the largest arm residual is `right_joint6` at 0.5181667234627241 rad. Again no violation, because no limit was set.

Comparing the two episodes on normalized time, the largest joint-position difference is `left_joint4` at 2.230868339538574 rad over 6228 matched samples. Comparison findings: 0. Evidence SHA-256 `1daaac67c24ad6664c69e5796b876282c4d2e6253862c250f6ecdab655699a86`. `compare.requirement_id` is empty, so those differences are not a software regression. Two executions of a fold are not an engineering-version change.

### 3. A short interval inflates a numerical derivative

Backward-difference jerk on `joint_states/right_joint2` in the 152 MB file reaches 7297439.184580645 rad/s^3. The interval at that peak is 1017322 ns, about 1.02 ms, not the median 10 ms period. The same recipe on the second episode's command series reaches 8786563.508555217 rad/s^3 on `joint_cmd/left_joint2` at 1091696 ns. That number is a command series, not observed joint motion. The largest observation-series jerk on that file is 292926.23288821283 rad/s^3 on `right_joint4` at 2447640 ns. No jerk limit was configured. None of these figures is a measured joint jerk.

### 4. Velocity and effort are present and zero

Every decoded velocity value on the configured joints is 0.0, and the configured velocity unit is `unspecified`, so no speed envelope was applied. A field of zeros is not classified as a sensor fault. Effort semantics are `unavailable`. The effort values are also zero; they are not reported as torque and not reported as a failed sensor. Pose positions are decoded, the header frame id is empty, and `units.pose_position` is `unspecified`, so the numbers are not called meters.

## Time and memory on this machine

Release `realityos-shadow` 0.1.0, Windows, one process per file, original config, no `--strict`:

| File bytes | Decoded messages | Child wall | One working-set sample | Largest uncompressed chunk read |
| ---: | ---: | ---: | ---: | ---: |
| 152310520 | 24892 | 469 ms | 29827072 bytes | 1120937 bytes |
| 149379258 | 25133 | 422 ms | 31240192 bytes | 1115933 bytes |

Median child wall 445 ms, maximum 469 ms, sum 891 ms. The parent elapsed 972 ms, which includes process start and one PowerShell memory sample per file. The working-set sample is not an allocator peak. The chunk size is not the memory retained for observations. Two files do not establish an episodes-per-minute rate.

The wall-time and working-set table above was produced by an earlier local Windows executable, 3497984 bytes, SHA-256 `ec394d9ca49ff6698372738086d83c873530d4f03cb954b234079f0e352af318`. That table is not a measurement of the v0.1.0 release binaries.

The v0.1.0 release binaries, built from commit `aec49bb17b58175fa5482ebe3aa3a54c833673ce`, reproduced the same evidence hashes:

| Platform | Uncompressed bytes | SHA-256 | 152 MB file | Second episode |
| --- | ---: | --- | --- | --- |
| Windows x86-64 | 3527168 | `259c140c9ee2090b0542beab8886ead705920907efce2150fcaa8f01a0620b0e` | 590 ms, evidence `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37` | 518 ms, evidence `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3` |
| Linux x86-64 glibc | 4960744 | `9ddbd8a738d7fffe7ec19d7c7406d2924540492dabd831a2a417a1978b3426ca` | 477 ms, same evidence | 379 ms, same evidence |
| Linux x86-64 musl | 4531104 | `d33a9ecce38c592be215030361ad6ab938039ca1d339b5745f153b215197a6f3` | 637 ms, same evidence | 570 ms, same evidence |

The glibc binary is the GitHub Actions run 46162916169 artifact. Its zip was 2039791 bytes; that zip size is not the executable size. The musl times are from copies on the Linux filesystem. An earlier musl binary, 4506336 bytes, SHA-256 `27c5804d8633dda603ab033be87a35c5f31cb15b82cc1dc3824c0bfcb6051549`, had reported 423 ms and 406 ms for the same evidence hashes. A read of those files through the WSL 9p mount of `C:\` took 3887 ms and 3911 ms. Those longer times include the mount. Wall time is not part of the evidence hash. Two files do not establish an episodes-per-minute rate.

The same v0.1.0 reader left the camera payloads `bulk_skipped` and still read their header stamps. On the 152 MB episode the four compressed-camera median header-minus-log values are between −726.9 ms and −726.2 ms, with frame id `meow`. On the second episode they are between −2003.6 ms and −2003.0 ms, again frame id `meow`. Those headers are not identified as capture timestamps. The two DualArx files contain no IMU topic and no magnetic-field topic.

## What this tool cannot conclude

- It cannot conclude that a controller, mechanism, camera, or torque sensor failed.
- It cannot conclude that a training run would be worse if this episode were included.
- It cannot verify vision-action alignment from recorder timestamps.
- It cannot turn an all-zero field into a sensor diagnosis without semantics.
- It is not an industrial functional-safety result.

A separate training-review config asks for velocity, effort, camera capture time, the header relationship, and an outcome label. On the second episode that check is `insufficient_evidence`. With `--strict` the process exits 5 and reports 0 requirement violations. Exit 5 is an unfinished check, not a success and not a detected failure.

## A second recording family, with IMU and magnetic-field headers

`artifacts/external/sensexperience/episode_00350.mcap` and `episode_00352.mcap` were inspected with the same three v0.1.0 release binaries. Image, IMU, and magnetic-field payloads stayed undecoded. Header stamps were read. On both files the head IMU, the magnetometer, and the compressed cameras have minimum, median, and maximum header-minus-log of 0 ns, and no header was unreadable.

| Episode | IMU headers | Magnetic-field headers | Frame id |
| --- | ---: | ---: | --- |
| `episode_00350.mcap` | 7728 | 7728 | `Head_IMU` |
| `episode_00352.mcap` | 7679 | 7679 | `Head_IMU` |

The six header-clock rows on each file matched across Windows, glibc, and musl. A zero header-minus-log value means the stored header and the recorder timestamp are the same number. It does not show an independent sensor capture time, and it does not show that the camera, IMU, and magnetometer were synchronized. It is a different clock relationship from the DualArx episodes above.

## Another recording, with force columns and no stated unit

`shu4dev/aic-cable-insertion_sample` is Apache-2.0. The raw ROS 2 bags are described as about 10–16 GB each and were not downloaded. Episode 0 of the LeRobot parquet subset is 144731 bytes, SHA-256 `4eed153598bbafe42dde4f6561b6eaa37cc8a43d16bdb8f21b4c2fd06f7475aa`, 686 rows at 20 Hz. `info.json` names joint positions and a wrist wrench and does not state their units. A small adapter wrote those columns into a zstd MCAP, SHA-256 `5f7efe1157a9268d179703266cbde4fdd0882d869b95e952c7e129d617653cee`. That file is not the original bag, and its timestamps are the dataset's row times, not a capture clock.

The check reports a largest absolute wrench component of 21.11959457397461 and 4.864021301269531, both `unspecified`. Suitability for `review_simulated_insertion_wrench` is `suitable_with_limitations`. No documented physical failure was supplied with the episode, and none was declared. Evidence SHA-256 `e22370f8e9eb65f19a6d864fd500b1d668da4f56c5f1ef558bbe90c56ddcdb16`. The current binary checked that adapted file in 16 ms.

## Drafts, not posted

These notes have not been posted. The public download is https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0. Copy for Show HN, ROS Discourse, LinkedIn, X, and r/robotics is in `examples/shadow-hold/external/LAUNCH_POSTS.md`. The camera-header and joint-header medians from the v0.1.0 Windows binary are in `examples/shadow-hold/external/PART2_CAMERA_JOINT_HEADERS.md`. The two DualArx files together are 301,689,778 bytes. The 445 ms median and the working-set samples near 30 MB are from an earlier Windows executable, not from the v0.1.0 release binaries.

### ROS Discourse

What We Found Auditing 301 MB of Robot Teleoperation Data in Rust.

Two Apache-2.0 DualArx folding episodes, 152,310,520 and 149,379,258 bytes, were checked offline with `realityos-shadow` 0.1.0. The reader decoded 24,892 and 25,133 non-camera messages. Camera payloads stayed unread. Median `joint_states` header-minus-log time was −724,123,536 ns on the first episode and −2,000,118,717 ns on the second. The largest arm residuals were 0.41085460880148084 rad and 0.5181667234627241 rad, with no residual limit configured, so those residuals are observations. Windows, Linux glibc, and Linux musl produced the same evidence hashes. This is not a claim that a joint failed, that training would be worse, or that the camera and the arm were synchronized.

### Show HN

What We Found Auditing 301 MB of Robot Teleoperation Data in Rust.

An offline Rust checker read two DualArx MCAP episodes, 301,689,778 bytes combined, without decoding the camera images. It decoded 50,025 non-camera messages. The joint-state headers sit about 724 ms behind log time in one episode and about 2.000 s behind in the other. The same evidence hashes came back on Windows, glibc, and musl. Header time is not a capture timestamp, and a residual without a configured limit is not a detected failure.

### LinkedIn

What We Found Auditing 301 MB of Robot Teleoperation Data in Rust.

Before using a teleoperation episode for training review, the recording itself can be checked. On two public DualArx episodes, an offline reader found stable header-to-log offsets of about 724 ms and about 2.000 s, left the camera payloads unread, and produced the same evidence hash on three platforms. Those are properties of the file and the config. They are not a measured training loss and not a confirmed mechanical fault.

### X

What We Found Auditing 301 MB of Robot Teleoperation Data in Rust.

Two DualArx episodes, 50,025 decoded non-camera messages. Joint-state headers lag log time by about 724 ms in one file and about 2.000 s in the other. Same evidence hash on Windows, glibc, and musl. Camera bytes were not decoded. This is not a claim that the robot or the training run failed.
