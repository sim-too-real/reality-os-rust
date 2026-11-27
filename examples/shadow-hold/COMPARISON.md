# Comparison — scalar manual check versus shadow hold

Sample: frozen simulated trial `v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21`, packed as `sim-21006/trace.mcap`.

Measured on this Windows machine on 2026-11-27. Rustc 1.95 release binary. Python 3.10. One thousand calls each. The clock includes reading the input on every call.

| Path | Per call | Decision on 21006 |
|---|---|---|
| Rust `realityos-shadow bench`, ROS 2 MCAP decode plus direction screen | 35.6 µs | `refuse_lift`; known discrepancy detected |
| Python `scalar_baseline.py`, JSON normal-force sum | 238 µs | `accept_lift` |

The Rust path does the CDR/MCAP decode and the direction screen and is about 6.7 times faster per call on this sample. The Python path is the manual workflow: multiply the friction lower bound by the sum of normal force and compare with object weight. That manual result accepts the grasp. The recorded first lift in the frozen episode does not support the object weight (`action_failed`, vertical support false).

Commands:

```text
target\release\realityos-shadow.exe bench --mcap examples\shadow-hold\sim-21006\trace.mcap --requirements examples\shadow-hold\sim-21006\requirements.json --iterations 1000
py -3.10 -B examples\shadow-hold\scalar_baseline.py examples\shadow-hold\sim-21006 1000
```

Raw totals: Rust 35,611,800 ns; Python 238,067,400 ns.

## Correctness

| Trial | Recording class | Scalar | Shadow | Recorded first lift supports weight | Known discrepancy |
|---|---|---|---|---|---|
| `21006:21` | simulated | accept | refuse | false | detected |
| `21010:25` | simulated | refuse | refuse | false | not this trial |
| `synthetic:vertical_hold` | synthetic | accept | conditional allow | not recorded | not detected |
| `synthetic:horizontal_pinch` | synthetic | accept | refuse | not recorded | not detected |

Numeric parity with the existing Python predictor, `predict_hold_from_post_close.py`, is checked in `shadow_hold::tests::frozen_21006_and_21010_match_python_predictor`. Absolute tolerance is `1e-12`. The Python file is still the reference implementation.

## Effort and limits

On this sample the manual check is a sum of two normal forces, one multiply, and one comparison. It misses the saturated horizontal pinch. The shadow check is one command over the MCAP and writes the disagreement into `EVIDENCE_REPORT.md`.

The timing is one machine and one small bag. It is not a fleet benchmark. The rule does not authorize a robot command. No physical recording was timed, because this repository sample set does not contain one.
