# SIMTOOREAL checkpoint — 2026-11-28

Continuation. Nothing in this file was committed. No outreach was sent. No customer replied. No payment was received. The external recording check is not a safety certification and not a claim of failure-detection accuracy.

Reference HEADs at the start of the mission, each even with `origin/main` then:

| Repository | Reference HEAD |
| --- | --- |
| reality-os-rust | `ec3723f2ac3c0363f682a5bc6e2e61d4fb6b4c29` |
| first-principles | `0fe216d8b3ba16443a6809803e1e9e9dc8dddd06` |
| engineering-data | `4e3e1e014dfa617889f744d923ec9a9c6cd88b2e` |
| society_worldview | `9941e8410a38bff4e8b9a4ecf00567a826af718a` |

## Reality OS

Native ROS 2 MCAP is read by the existing `mcap` 0.24 reader with zstd and lz4, one chunk at a time, camera payloads not retained. XCDR1 alignment is after the 4-byte encapsulation, with a fallback to the previous origin so `examples/shadow-hold/sim-21006/trace.mcap` still returns `refuse_lift`, `scalar_accepts=true`, `known_discrepancy=true`.

Commands: `realityos-shadow inspect`, `check RECORDING --config`, `compare BASELINE CANDIDATE --config`. Usage: `examples/shadow-hold/USAGE.md`. Exits: 0 completed without a requirement violation, 2 usage, 3 requirement violation or independently confirmed failure, 4 tool error, 5 `--strict` when a requested check is unavailable or inconclusive.

External episode, Apache-2.0, not committed:

`artifacts/external/cache/livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap`

SHA-256 `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`, 152310520 bytes. Check on the current release binary: exit 0, 18666 joint messages decoded, 0 violations, 0 anomalies. Evidence SHA-256 `1464d38f6943bab0e92455559704536d02895eaf0b0e045388986fd9047bbbef`. Wall time inside the check 912 ms. Sampled peak working set 43257856 bytes, sampled peak private 43458560 bytes, 14 samples at 50 ms. Not an allocator peak and not a fleet measurement. Report: `examples/shadow-hold/external/FOLDING_EPISODE_EVIDENCE.md`.

Joint-position fingerprints match `mcap` 1.6.0 / `mcap-ros2-support` 0.6.0:

- `io_teleop/joint_states` `24c1f72cecc153d17136a9f316cd64450957c896608fecbb88eab72fa519be0c` (6225)
- `io_teleop/joint_cmd` `0a026789f912680a5f65a34b4450221bc13da7fb4d7042376d87ca816a92636f` (6216)
- `io_teleop/target_gripper_status` `000f8448f43df294c9472d80826cc6b5b963d652b6f016d2d31d0a5c3e1da057` (6225)

`target_ee_poses` (`geometry_msgs/PoseArray`) is unsupported. Cameras were bulk-skipped. Chunks were not skipped because joints share them with cameras. Contact/grasp is unavailable. Effort semantics are unavailable. Gripper names `left_gripper` and `right_gripper` are unconfigured. Tracking residuals are observations because no residual limit was set. The largest arm residual in the report is `left_joint6` at about 0.411 rad. Same-file compare exited 0 with position deltas 0 on `joint_states`, `joint_cmd`, and `target_gripper_status`. Evidence SHA-256 `6f98abf4b411d92e2ed59d3009bbb3673975646be52224eab74ae2fe05530c90`. A synthetic unit test covers a later-topic shift above `compare.max_position_delta` as requirement `synthetic_position_delta`. Docker Desktop is installed and stopped; starting `com.docker.service` was refused, so the PostGIS lineage test is still unrun.

`bench-scale` release decode of synthetic one-joint bags, `read_bytes`, image chunk skipped: 1000 messages in 1 ms (36076 bytes), 10000 in 12 ms (347860 bytes), 100000 in 112 ms (3408192 bytes). A second run was 1, 14, and 127 ms at the same file sizes. The 1 ms row is the timer resolution. File hashes were not stable across runs. One process that built all three reached a sampled working set of 96178176 bytes and private bytes of 230383616. That peak is not the 1000-message file.

`danielkha/VLA_pick_and_place` was not downloaded (license not usable, about 60 GB). `GeorgiaTech/Lidar-Tactile` was not downloaded (CC-BY-NC-4.0, gated).

## Engineering data

`ed_core::judge_local_limit_import` accepts one local numeric limit only when the component identity matches the decision subject, the quantity is effort in `nm` or `n`, rights are `local_engineering_use`, and the record has no conflicts. Unknown rights and a DualArx subject against a fixture identity stay inapplicable. The permitted `fixture/j1` judgment evidence SHA-256 is `530269a3bac94a9d29b148d6b711982dae51fe5b55cd53703c2ad5ce99b52808`. Reality OS loads that JSON from `crates/verify/src/regression/fixture_j1_effort_claim.json` in `a_permitted_effort_claim_changes_an_unavailable_check`: the same effort sample is not a torque violation until that claim is attached, and a claim for `dual_arx_r5a/left_joint1` does not apply to `fixture/j1`. The folding episode has no such claim, so its effort check stays unavailable. A twist speed bound applies only when `twists[]` names `linear` or `angular` and both the limit and `units.twist_linear` or `units.twist_angular` state `m/s` or `rad/s`. A topic name alone is not a speed limit. The untracked NASA CR-97844 OCR scratch was not resumed.

## Society Worldview

`migrations/014_restore_idempotent_source_fact_links.sql` restores re-link of an already-linked fact after a run leaves `parsed`, and keeps the asset-observation source check from 013. `013` was not edited. `benchmark_scope_limit_detail` uses the GFS4G10 sentence for that scope and the R77 sentence for `r77_linear_throw_benchmark`. `cargo test -p graph --test component_unavailability`: 9 passed. `DATABASE_URL` is unset and `localhost:5433` timed out, so `finalized_fact_relink_is_idempotent_and_asset_observations_keep_their_source` was not executed.

## Commercial

`examples/shadow-hold/PILOT.md` is the three-stage offer. Prices are hypotheses. `examples/shadow-hold/DISCOVERY.md` is 20 organizations, one source-backed question each, and an unsent note. No message was sent.

## First Principles

Official candidate remains `cand-5c1581717450`, `blocked_physical_readiness`, load not authorized. Remaining slots and findings: `docs/milestones/pinned-linkage-remaining-requirements-20261128.md`. No Python production path was moved to Rust. The independent Python predictor for the frozen grasp screen stays the numerical reference.

## Blocked

- Society lineage test needs PostGIS at `postgres://worldview:worldview@localhost:5433/worldview` or `DATABASE_URL`.
- No second external recording of the same fold, so compare-as-regression was only the file against itself.
- No outcome labels, so no false-positive or false-negative rate.
- No hardware, no purchase, no admission write.
- Working trees are dirty and uncommitted.
