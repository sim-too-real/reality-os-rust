# Shadow hold check

Offline replay of one recorded grasp. A ROS 2 MCAP file goes in. An evidence report comes out. The check compares a scalar friction estimate with the direction of the measured contact wrench and the actuator effort.

This is a shadow assessment of recorded data. Hardware writes stay off. The report's admission status stays `NOT_ADMITTED`. It is an engineering regression aid, and it is not a certified safety controller.

## Install

Rust 1.80 or newer. From the `reality-os-rust` repository root:

```text
cargo build --release -p realityos-verify --bin realityos-shadow
```

The release binary is `target/release/realityos-shadow`. No ROS 2 install is required to read the sample bags. Python 3.10 is used only for the independent reference predictor and the scalar baseline timer.

## Recording contract

Profile `ros2`. Message encoding `cdr`. Schema encoding `ros2msg`.

| Topic | Message |
|---|---|
| `/grasp/post_close/<finger>/normal_force` | `std_msgs/msg/Float64` |
| `/grasp/post_close/<finger>/actuator_effort` | `std_msgs/msg/Float64`, one message per effort component |
| `/grasp/post_close/<finger>/contact_wrench` | `geometry_msgs/msg/WrenchStamped` |

`<finger>` is one ASCII token such as `finger_l`. The wrench `frame_id` equals that token. An MCAP attachment named `provenance.json` declares `recording_class`:

| Class | Meaning in this tool |
|---|---|
| `simulated_recording` | Taken from a frozen simulator episode |
| `synthetic_fixture` | Numbers constructed to exercise the checker |
| `physical_recording` | A declaration stored in the bag |

`tool_confirmed_physical_measurement` is false on every report. The tool reports the declared class and does not certify a physical recording.

`requirements.json` carries object weight, the friction lower bound, and the frozen screening thresholds: actuator cap 1.95 N, utilization 0.98, vertical force share 0.15. A requirements file that sets hardware authorization, metal, shop release, or viewport admission is rejected.

## Samples

| Directory | Class | Scalar estimate | Shadow decision | Known 21006 discrepancy |
|---|---|---|---|---|
| `sim-21006` | simulated recording of frozen trial `21006:21` | accepts | `refuse_lift` | detected |
| `sim-21010` | simulated recording of frozen trial `21010:25` | refuses | `refuse_lift` | not this trial |
| `synthetic-vertical-hold` | synthetic fixture | accepts | `conditionally_allow_scalar_and_direction` | not detected |
| `synthetic-horizontal-pinch` | synthetic fixture | accepts | `refuse_lift` | not detected |

There is no physical recording in this set.

Regenerate a frozen sample from the existing wrench-trace files:

```text
cargo run --release -p realityos-verify --bin realityos-shadow -- pack-frozen --root . --trial v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21 --out examples/shadow-hold/sim-21006
```

Check a bag:

```text
cargo run --release -p realityos-verify --bin realityos-shadow -- check --mcap examples/shadow-hold/sim-21006/trace.mcap --requirements examples/shadow-hold/sim-21006/requirements.json --out examples/shadow-hold/sim-21006
```

The command writes `EVIDENCE_REPORT.json` and `EVIDENCE_REPORT.md`. Exit 0 means the check finished. A `refuse_lift` decision is a finished diagnosis.

## What the check decides

Refuse the lift screen when either condition holds:

1. `mu_lower * sum(normal force)` is below object weight.
2. Actuator utilization is at least 0.98 and the vertical share of contact-force magnitude is below 0.15.

On frozen trial `21006:21` the scalar estimate accepts (ratio about 1.20) and the recorded first lift does not support the object weight. The direction screen refuses, reason `saturated_horizontal_pinch_negligible_vertical_share`. That pair is the known discrepancy. Trial `21010:25` is refused by both checks.

The independent Python reference remains:

```text
py -3.10 -B docs/superpowers/evidence/grasp-lift-moment-aware-predictor-20261106/predict_hold_from_post_close.py
py -3.10 -B docs/superpowers/evidence/grasp-lift-moment-aware-predictor-20261106/verify_predictor.py
```

`cargo test -p realityos-verify --lib shadow_hold` checks the Rust report against `PREDICTOR_RESULT.json` within `1e-12` on every reported numeric field.

## Screen rule limits

The thresholds are the frozen screening rule from the grasp-lift wrench trace. They are not a measured friction model, a lift authorization, or a runtime gate change. The first-lift observation is copied from the frozen episode into the bag provenance. This command does not resimulate the lift.
