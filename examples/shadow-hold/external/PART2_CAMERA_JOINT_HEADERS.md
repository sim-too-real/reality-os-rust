# Camera headers and joint headers on the two DualArx episodes

This note is a second reading of the same two Apache-2.0 files. It has not been posted. The published Windows binary `realityos-shadow` 0.1.0, 3527168 bytes, SHA-256 `259c140c9ee2090b0542beab8886ead705920907efce2150fcaa8f01a0620b0e`, ran `check` with `examples/shadow-hold/external/folding_dual_arx_r5a.config.json`. Image payloads stayed unread. Header stamps were read.

The evidence hash covers the recording hash, the config hash, the checks, and the joint fingerprints. It does not cover `inspection.header_clocks` and it does not cover wall time. Those evidence hashes matched the v0.1.0 record: `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37` and `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`. This run's check wall time was 1009 ms and 813 ms. Exit class on both files was `completed_no_requirement_violation`, with 0 violations and 0 anomalies. `tool_confirmed_physical_measurement` is false.

A separate `inspect` of each file wrote the same four camera rows that the check stored under `inspection.header_clocks`.

Camera median here is the lower middle of the sorted header-minus-log values, index `(n-1)/2`. Joint median is the middle value, or the mean of the two middle values when the count is even. The camera-minus-joint column is the difference of those two reported medians. It is not a paired-frame latency, and neither header is identified as a capture timestamp.

## Episode `251107_100905`, 152310520 bytes

| Topic | Headers | Unreadable | Frame | Median header-minus-log ns |
| --- | ---: | ---: | --- | ---: |
| `/camera_high/color/image_raw/compressed` | 934 | 0 | `meow` | -726900274 |
| `/camera_left_wrist/color/image_raw/compressed` | 934 | 0 | `meow` | -726179431 |
| `/camera_low/color/image_raw/compressed` | 934 | 0 | `meow` | -726909052 |
| `/camera_right_wrist/color/image_raw/compressed` | 934 | 0 | `meow` | -726277328 |
| `io_teleop/joint_states` | 6225 | 0 | | -724123536 |
| `io_teleop/joint_cmd` | 6216 | 0 | | -537244 |

Camera median minus `joint_states` median: -2776738 ns, -2055895 ns, -2785516 ns, and -2153792 ns. That is about 2.06 ms to 2.79 ms. `joint_cmd` median minus `joint_states` median is 723586292 ns, about 724 ms. The half-to-half drift of `joint_states` is -317 ns. The command drift is 14583 ns.

## Episode `251107_180722`, 149379258 bytes

| Topic | Headers | Unreadable | Frame | Median header-minus-log ns |
| --- | ---: | ---: | --- | ---: |
| `/camera_high/color/image_raw/compressed` | 944 | 0 | `meow` | -2003263103 |
| `/camera_left_wrist/color/image_raw/compressed` | 943 | 0 | `meow` | -2003461497 |
| `/camera_low/color/image_raw/compressed` | 943 | 0 | `meow` | -2003599419 |
| `/camera_right_wrist/color/image_raw/compressed` | 943 | 0 | `meow` | -2003018677 |
| `io_teleop/joint_states` | 6289 | 0 | | -2000118717 |
| `io_teleop/joint_cmd` | 6269 | 0 | | -535786 |

Camera median minus `joint_states` median: -3144386 ns, -3342780 ns, -3480702 ns, and -2899960 ns. That is about 2.90 ms to 3.48 ms. `joint_cmd` median minus `joint_states` median is 1999582931 ns, about 2.000 s. The half-to-half drift of `joint_states` is 10420.5 ns. The command drift is 146.5 ns.

## What the two clocks say

On both episodes the four camera headers and the `joint_states` headers sit on the same side of log time, and they agree with each other to a few milliseconds. The episode-to-episode change, about 724 ms on the first file and about 2.000 s on the second, shows up in both. `joint_cmd` does not carry that offset. Its median stays under 1 ms from log time on both files.

That is not a measurement that the camera and the arm were synchronized. The tool still cannot verify vision-action alignment from recorder timestamps. A header stamp is not a capture time. No IMU topic and no magnetic-field topic is present in either file. `compare_header_and_log` is false in the config, so none of these differences is a requirement violation.
