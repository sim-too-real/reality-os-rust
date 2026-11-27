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

`DIR/REGRESSION_REPORT.json` is `realityos.regression_report/v1`. `DIR/REGRESSION_REPORT.md` is the same report for a person. The evidence hash covers the recording hash, the config hash, the checks, and the joint fingerprints. It does not cover wall time.

Exit status:

| code | meaning |
| --- | --- |
| 0 | completed, and no finding is a requirement violation or an independently confirmed failure |
| 2 | usage |
| 3 | a requirement violation or an independently confirmed failure is present |
| 4 | the tool could not read the inputs or finish |
| 5 | `--strict`, and a requested check is unavailable or inconclusive |

An anomaly does not select exit 3. Exit 3 is not a confirmed physical failure. `tool_confirmed_physical_measurement` is false.

## Compare

```
realityos-shadow compare BASELINE CANDIDATE --config CONFIG --out DIR
```

Both recordings are checked with the same config. The comparison aligns them by the configured task, condition, and requirement identities. Position differences are reported when the alignment window can pair samples. A difference is not a failure unless a configured requirement says so.

## What the operator must configure

- Clock domain: `log_time` or `header`. Header time is not assumed to share the recorder clock.
- Units. Joint effort has no unit in `sensor_msgs/JointState`. Force and torque bounds are applied only when the config says the unit is `n` or `nm` and the effort semantics are `force` or `torque`. An `ed.local-limit-claim/v1` may supply that bound when it names the joint identity and has `local_engineering_use`. A claim that is not applicable withholds an operator effort bound. Possession of a document is not that permission.
- Joint names, identities, types, and any numeric limits, each with a requirement id when a limit is set. A joint is checked on every configured joint-state topic where that name appears. It is a requirement violation to be missing from a topic only when `joints[].topics` lists that topic. A name that appears on none of the configured joint-state topics is one missing-joint violation. Names present in a message but absent from the config are reported as unconfigured and are not given an envelope.
- Which topic is a command and which is the observation, and the relationship. `same_joint_names_position` is the relationship this build compares.
- Wrench measurement role. `per_finger_contact` is the frozen finger screen only when a qualified model is configured. A wrist wrench without that model stays inconclusive.
- Twist speed. A `twists[]` entry applies only when its component is `linear` or `angular`, its unit is `m/s` or `rad/s`, and `units.twist_linear` or `units.twist_angular` states that same unit. A topic named `cmd_vel` without that entry is not a speed limit.
- Gap and tracking windows. A gap on the configured clock is an anomaly. It is not a proven dropped sensor message.

A missing or incompatible field stays unavailable or inconclusive. The tool does not invent the field.

## Checks

`recording_integrity`, `actuator_motion`, `contact_grasp`, and `command_sequence`.

Each check carries inputs, assumptions, applicability, the threshold source, timestamped findings, severity, reproduction, and known limitations. Finding kinds are `anomaly`, `requirement_violation`, `suspected_cause`, `independently_confirmed_failure`, and `recorded_observation`.

The frozen 21006 grasp screen runs only when `shadow_hold` requirements are present in the config and the bag is that profile. A screen refusal is a requirement violation of `shadow_hold_v1`. It is not an independently confirmed failure.

## Independent fingerprint

`examples/shadow-hold/reference_joint_positions.py` uses `mcap-ros2-support` and prints the same joint-position digest the Rust report stores under `fingerprints`. Install those packages in a separate environment. Do not treat a matching digest as a statement that the robot succeeded.

## Bounds

Decoding reads one chunk at a time, up to 64 MiB compressed or uncompressed. Chunks whose indexes do not contain a requested topic are skipped. A chunk without a message index cannot be skipped. Unchunked recordings cannot skip records, but unrequested payloads are not retained. This is not a claim about fleet-scale or sub-millisecond processing.
