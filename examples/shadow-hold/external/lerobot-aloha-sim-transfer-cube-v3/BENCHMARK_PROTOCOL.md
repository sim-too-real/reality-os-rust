# Bounded held-out LeRobot v3 benchmark protocol

## Purpose and fixed scope

Evaluate the existing RealityOS LeRobot v3 checker on one second, pinned public robotics dataset. Freeze this protocol before reading its numeric Parquet rows or running the checker. The benchmark evaluates recording integrity and reproducibility only; it does not establish physical failure, task quality, training utility, safety, or conformity.

- Dataset: `lerobot/aloha_sim_transfer_cube_scripted`, Apache-2.0, pinned revision `c5467ba9059e4c65f27775ced212076980a173fb`.
- Source metadata identifies LeRobot `v3.0`, ALOHA, 50 episodes, 20,000 frames, and 50 Hz.
- `observation.state` and `action` are float32 vectors of length 14 with named motors. The pinned feature metadata and dataset card do not declare physical units. No unit or limit will be inferred from names.
- Retrieve only `meta/info.json`, `meta/episodes/chunk-000/file-000.parquet`, and `data/chunk-000/file-000.parquet`; combined payload cap is 5,000,000 bytes. Do not fetch/open video, task Parquet, statistics, or other corpus files. The video modality is identified from metadata and must remain unread.
- Numeric checks cover all episodes. The timestamp column is interpreted as LeRobot episode-relative seconds, not camera or ROS capture time. Camera alignment is not claimed.
- `next.done` is retained as a per-episode annotation. Its values are not treated as task success/failure or data usability.
- The local files are transformed representations of the public dataset. The source metadata does not identify an original robot recording session or capture device.

## Frozen checks and expected outcomes

The config is in `requirements.json`. The clean source is expected to have internally consistent episode metadata and row boundaries, required `observation.state` and `action` features, finite numeric values, strictly increasing per-episode timestamps, and an intact `next.done` annotation. If any expectation is contradicted, preserve the failure rather than editing the protocol to fit the data.

Run these controlled cases after the protocol commit:

1. **clean** — no injected change; expected no failed check and strict exit 0. Run twice in independent CLI processes; semantic and evidence fingerprints must match.
2. **duplicate_timestamp** — in episode 0, set the second row timestamp equal to the first; expected `timestamp_order` failure in both Rust and Python.
3. **nonfinite_action** — set the first action component in episode 0 to NaN; expected numeric-validity failure for `action` in both implementations.
4. **missing_action** — drop the `action` column from the data shard; expected required-feature failure in both implementations.
5. **baseline_change** — from the clean source, add exactly 0.25 to the first `action` component while keeping it finite; expected no data-integrity finding, but `baseline_comparison.status=changed` against the clean benchmark report and strict exit 3. This is a controlled change signal, not evidence of physical failure.

Use the existing Rust CLI and an independent PyArrow reference implementation. Count true positives, false positives, false negatives, abstentions, case-level Rust/Python agreement, report reproducibility, total input bytes, per-process runtime, and sampled peak RSS. The three injected data defects form the defect-detection denominator; baseline change is reported separately. A reasonable independent baseline is the PyArrow implementation. RealityOS Shadow v0.1.0 has no LeRobot v3 command, so its inability to process this format is recorded as a support gap and not presented as an apples-to-apples speed comparison.

## Frozen non-checks and limitations

- No actuator limit, command-observation discrepancy, physical unit, camera synchronization, or physical-failure check is configured because the source does not establish the needed units or capture-time semantics.
- A clean result means only that these configured checks passed on these source rows. Three controlled defects do not estimate naturally occurring defect prevalence or arbitrary fault-detection performance.
- The benchmark baseline is the pinned clean source report, not a customer-approved operational baseline.
- Timing and RSS use one measured process per case with 10 ms RSS sampling; they are descriptive observations, not general performance claims.
- Source and report hashes identify bytes/semantics and do not prove truth, authenticity, custody, or approval.
- Do not redistribute fetched dataset payloads in this repository. Record upstream attribution and license.