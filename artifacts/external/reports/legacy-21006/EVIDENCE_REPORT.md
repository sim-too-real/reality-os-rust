# Shadow hold evidence report

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED`

Trial `v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21` is a declared `simulated_recording` recording. This tool confirmed a physical measurement: `false`.

## Decisions

| Check | Decision |
|---|---|
| Manual scalar friction proxy | `accept_lift` (accepts: true) |
| Post-close direction screen | `refuse_lift` |
| Disagreement | true |
| Known 21006 false-accept discrepancy | true |

Recorded observation: outcome `action_failed`; first lift supports weight: `false`.

## Diagnosis

- A scalar friction check would accept this grasp. The post-close wrench direction does not.
- Actuator utilization 1.000000 is at the 0.98 saturation screen and the vertical force share 0.000103 is below 0.15.
- The bag's recorded observation says the first lift did not support object weight. That observation is carried in provenance; this check did not resimulate the lift.

Check duration: 1031400 ns, including MCAP decode.

## Limits

- Offline shadow assessment of a recorded post-close sample. It does not command the robot.
- Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.
- recording_class is a declaration stored with the bag. This tool never confirms a physical measurement.
- Simulated, synthetic, and physical declarations stay distinct. A synthetic fixture is not trial 21006.
- Thresholds are the frozen screening rule (actuator cap 1.95 N, utilization 0.98, vertical fraction 0.15), not a measured friction model.

Authority: `NOT_ADMITTED`; hardware authorized: false; metal: false; shop release: false.
