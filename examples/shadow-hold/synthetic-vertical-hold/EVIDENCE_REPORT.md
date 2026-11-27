# Shadow hold evidence report

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED`

Trial `synthetic:vertical_hold` is a declared `synthetic_fixture` recording. This tool confirmed a physical measurement: `false`.

## Decisions

| Check | Decision |
|---|---|
| Manual scalar friction proxy | `accept_lift` (accepts: true) |
| Post-close direction screen | `conditionally_allow_scalar_and_direction` |
| Disagreement | false |
| Known 21006 false-accept discrepancy | false |

Recorded observation: outcome `not recorded`; first lift supports weight: `not recorded`.

## Diagnosis

- Post-close scalar proxy and vertical-share screen both pass. This is not a lift authorization.

Check duration: 946000 ns, including MCAP decode.

## Limits

- Offline shadow assessment of a recorded post-close sample. It does not command the robot.
- Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.
- recording_class is a declaration stored with the bag. This tool never confirms a physical measurement.
- Simulated, synthetic, and physical declarations stay distinct. A synthetic fixture is not trial 21006.
- Thresholds are the frozen screening rule (actuator cap 1.95 N, utilization 0.98, vertical fraction 0.15), not a measured friction model.

Authority: `NOT_ADMITTED`; hardware authorized: false; metal: false; shop release: false.
