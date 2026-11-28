# Launch posts for realityos-shadow 0.1.0

None of these has been posted. There is no Show HN submission, ROS Discourse topic, LinkedIn post, X post, or Reddit post from this repository.

Release: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

Case study: https://github.com/sim-too-real/reality-os-rust/blob/main/examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md

The 445 ms median and the ~30 MB working-set samples come from an earlier Windows executable (3497984 bytes, SHA-256 `ec394d9ca49ff6698372738086d83c873530d4f03cb954b234079f0e352af318`). They are not measurements of the v0.1.0 binaries. The v0.1.0 wall times are in the release notes.

Part 2, also unposted: `examples/shadow-hold/external/PART2_CAMERA_JOINT_HEADERS.md`. On the published Windows binary, the four camera-header medians sit 2.06 ms to 2.79 ms from the `joint_states` median on the first episode and 2.90 ms to 3.48 ms on the second. The 724 ms and 2.000 s offsets are shared by the cameras and `joint_states`. `joint_cmd` does not carry them. That is not a capture-time sync result.

## Show HN

Title: What We Found Auditing 301 MB of Robot Teleoperation Data in Rust

URL: https://github.com/sim-too-real/reality-os-rust/blob/main/examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md

Text:

An offline Rust binary read two Apache-2.0 DualArx folding episodes, 152,310,520 and 149,379,258 bytes, without a ROS 2 install and without decoding the camera images. It decoded 24,892 and 25,133 non-camera messages. Windows, Linux glibc, and Linux musl produced the same evidence hashes.

The median joint-state header-minus-log time is −724,123,536 ns on the first episode and −2,000,118,717 ns on the second. The offset is stable inside an episode and different across episodes. The compressed-camera headers, still without reading image bytes, sit in the same neighborhood (about −727 ms and about −2.003 s, frame id `meow`). Those headers are not identified as capture timestamps, and the tool does not claim the camera and the arm were synchronized.

Configured velocity values are 0.0 with unit `unspecified`. Effort values are 0 with semantics `unavailable`. That is not a sensor-fault finding. The largest arm residuals are observations because no residual limit was configured.

v0.1.0 glibc wall time on these two files was 477 ms and 379 ms. An earlier Windows build, not the release binary, sampled a working set near 30 MB and a median wall of 445 ms.

Download: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

The binary does not command a robot or certify a safety function. Exit 5 with `--strict` is an unfinished check.

## ROS Discourse

Title: What We Found Auditing 301 MB of Robot Teleoperation Data in Rust

Category: the ROS 2 or Quality Assurance area the forum currently uses for tooling. Do not post it as a safety announcement.

Two Apache-2.0 DualArx folding episodes, 152,310,520 and 149,379,258 bytes, were checked offline with `realityos-shadow` 0.1.0. The reader decoded 24,892 and 25,133 non-camera messages. Camera payloads stayed unread. Median `joint_states` header-minus-log time was −724,123,536 ns on the first episode and −2,000,118,717 ns on the second. The four compressed-camera median header-minus-log values are between −726.9 ms and −726.2 ms on the first episode and between −2003.6 ms and −2003.0 ms on the second, frame id `meow`. Those headers are not identified as capture timestamps.

The largest arm residuals were 0.41085460880148084 rad and 0.5181667234627241 rad, with no residual limit configured, so those residuals are observations. Configured velocity values are 0.0 with unit `unspecified`, and effort is `unavailable` and zero. Windows, Linux glibc, and Linux musl produced the same evidence hashes. v0.1.0 glibc wall time was 477 ms and 379 ms. This is not a claim that a joint failed, that training would be worse, or that the camera and the arm were synchronized.

Binaries and checksums: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

Writeup: https://github.com/sim-too-real/reality-os-rust/blob/main/examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md

A composite GitHub Action downloads the glibc or Windows binary and fails the job on exit 5: `sim-too-real/reality-os-rust/.github/actions/realityos-shadow@realityos-shadow-action-v0.1.0`

## LinkedIn

What We Found Auditing 301 MB of Robot Teleoperation Data in Rust.

Before using a teleoperation episode for training review, the recording itself can be checked. On two public DualArx episodes, an offline reader found stable header-to-log offsets of about 724 ms and about 2.000 s, left the camera payloads unread, and produced the same evidence hash on Windows, glibc, and musl. Camera header stamps, also unread as images, sit near those same offsets. Those are properties of the file and the config. They are not a measured training loss, not a confirmed mechanical fault, and not a claim that vision and action were synchronized.

The v0.1.0 binaries are public: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

## X

Two DualArx episodes, 50,025 non-camera messages, camera bytes unread. Joint-state headers sit −724 ms and −2.000 s from log time. Same evidence hash on Windows, glibc, and musl. Not a claim the robot failed.

https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

## r/robotics

Title: Offline check of two public DualArx folding MCAPs (header clock, zero effort, no ROS 2 install)

I ran an offline Rust reader on two Apache-2.0 DualArx folding episodes, about 152 MB and 149 MB. It does not need a ROS 2 install, and it does not decode the camera images.

What it measured: joint-state headers lag recorder log time by about 724 ms in one episode and about 2.000 s in the other. The compressed-camera headers, still without image decode, are near −727 ms and near −2.003 s. Configured velocity is an all-zero field with no unit, and effort is unavailable and zero. The same evidence hash came back on Windows, glibc, and musl.

What it does not say: that a joint failed, that a training run would be worse, or that the camera and the arm were synchronized. A header stamp is not a capture time unless a clock model says so. This one does not.

v0.1.0 download: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

Writeup: https://github.com/sim-too-real/reality-os-rust/blob/main/examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md
