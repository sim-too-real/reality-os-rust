# LeRobot v3 recording regression checks

The `realityos-shadow check-lerobot` command reads LeRobot `v3.0` metadata and numeric Parquet columns directly. It finds episode boundaries through `meta/episodes` records, so one Parquet shard can contain many episodes. The checker streams projected numeric columns from referenced data shards and never opens MP4 files. Episode metadata is scanned for the full dataset; set `episodes` in the config to restrict numeric checks to selected episode indices.

## Run a check

Start with [lerobot-v3-requirements.example.json](lerobot-v3-requirements.example.json). Add only feature units and numeric limits supported by the dataset metadata or your approved engineering requirements. The checker does not infer radians, meters, actuator identity, or a physical limit from a feature name.

```powershell
cargo run --release -p realityos-verify --bin realityos-shadow -- check-lerobot C:\data\robot-dataset --config examples\shadow-hold\lerobot-v3-requirements.example.json --strict --out artifacts\robot-dataset-check
```

The command writes `LEROBOT_REPORT.json` and `LEROBOT_REPORT.md`. Exit code 3 means a configured requirement or data-integrity check failed; 5 means `--strict` withheld completion because a requested check was inconclusive; 4 means the tool could not read or run the check. Without `--strict`, an inconclusive check does not by itself fail CI.

The report records the declared version, feature definitions, episode tasks and boundaries, selected source-file hashes, configured units, signal summaries, check results, and a semantic fingerprint. Set `outcome_label_features` to boolean or string labels such as `next.success` to preserve per-episode class counts as annotations. False or unsuccessful labels are not defects. The semantic fingerprint covers the requirement-config hash, selected signal rows, outcome-label rows, episode metadata, summaries, and check results. It excludes wall time, filesystem root paths, and camera files. The evidence hash covers the report fields except wall time and the evidence-hash field itself. These hashes identify report content; they do not establish truth, authenticity, or who approved a baseline.

LeRobot timestamps are checked within each episode as seconds from that episode's start. In the LeRobot writer, timestamp is generated from frame index divided by FPS. It is not treated as a ROS header clock or a camera capture timestamp. The report never claims camera alignment.

## Compare with an approved report

Create and review a baseline report, then pass it to a candidate check:

```powershell
realityos-shadow check-lerobot C:\data\approved --config requirements.json --strict --out approved-report
realityos-shadow check-lerobot C:\data\candidate --config requirements.json --baseline approved-report\LEROBOT_REPORT.json --strict --out candidate-report
```

The comparison requires the same LeRobot version, requirement-config hash, and selected episode set. It compares the selected numeric row content exactly. Any difference is reported as a baseline deviation and returns 3 for CI review; it is not classified as proof of physical failure. An incompatible baseline is inconclusive, and strict mode returns 5. The baseline report's internal hash is checked for consistency, but this does not authenticate its author or approval chain.

## Current limits

- Supported data version: LeRobot `v3.0`; MCAP commands and behavior remain separate and unchanged.
- Numeric checking covers configured numeric features, timestamp order, row boundaries, and explicit configured value limits.
- Image, video, audio, and other unsupported modalities are not decoded. Boolean and string values are decoded only when explicitly configured as outcome labels; declared unsupported visual modalities are listed in the report.
- Missing or conflicting units do not get guessed. A configured physical limit needs an explicit matching unit declaration.
- Task labels are preserved as metadata. Failed task outcomes and all-zero channels are not classified as dataset faults.
- The input report is recording QA evidence, not proof of data authenticity, arbitrary physical-failure detection, training improvement, functional safety, machinery conformity, or CE certification.

## Bounded public-data evaluation

The first bounded v3 evaluation uses the public MIT-licensed `lerobot/pusht` dataset at revision `7628202a2180972f291ba1bc6723834921e72c19`. It checks 206 episodes and 25,650 frames from three pinned non-video files totaling about 0.78 MB. Its frozen checks detected 3/3 controlled defects and matched an independent PyArrow reference on all three; it had 0/1 observed clean-source false positives. Details and reproduction are in `examples/shadow-hold/external/lerobot-pusht-v3/README.md`.

A second held-out evaluation uses the Apache-2.0 `lerobot/aloha_sim_transfer_cube_scripted` dataset at revision `c5467ba9059e4c65f27775ced212076980a173fb` ([pinned dataset revision](https://huggingface.co/datasets/lerobot/aloha_sim_transfer_cube_scripted/tree/c5467ba9059e4c65f27775ced212076980a173fb)). It checks 50 episodes and 20,000 frames from exactly three pinned metadata/numeric files totaling 2,705,243 bytes; the video payload was not downloaded or opened. The frozen duplicate-timestamp, NaN-action, and missing-action defects were detected 3/3 with 0 false negatives, 0 abstentions, 0/1 observed clean-source false positives, and 3/3 Rust/PyArrow target agreement. Semantic and evidence fingerprints were byte-identical across two independent clean processes. The controlled action-value change produced `baseline_comparison.status=changed` with no separate data-integrity finding.

The ALOHA dataset names 14 motors but declares no physical units, so no actuator-limit or command-observation discrepancy check was run. `next.done` was preserved as an annotation and was not treated as task success, failure, or recording quality. Camera alignment is not claimed. These are two simulated datasets with controlled mutations, not natural-defect prevalence estimates. The v0.1.0 release tag has no native LeRobot v3 CLI, so its parser performance cannot be compared on these inputs. The benchmark is recording-evidence tooling, not physical validation or regulatory coverage. Reproduction, pinned file hashes, measured runtime/RSS, and per-case reports are in `examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/benchmark-20261205-run03/`.