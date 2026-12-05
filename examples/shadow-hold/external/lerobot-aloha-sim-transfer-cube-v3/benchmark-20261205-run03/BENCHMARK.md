# ALOHA simulated transfer-cube LeRobot v3 benchmark

- Revision c5467ba9059e4c65f27775ced212076980a173fb; Apache-2.0; 2,705,243 metadata/numeric bytes; video downloaded/opened: 0
- Clean source: 50 episodes / 20,000 frames; next.done retained as annotation
- Controlled defects: 3/3 detected; false negatives 0; abstentions 0; clean false positives 0
- Rust/PyArrow target agreement: 3/3
- Independent process fingerprints equal: semantic=True, evidence=True

| Case | Python target | Rust target | Rust exit | Rust wall ms | RSS MiB sampled |
|---|---:|---:|---:|---:|---:|
| clean | None | None | 0 | 1506.7 | 14.4 |
| clean_repeat | None | None | 0 | 1510.2 | 14.4 |
| duplicate_timestamp | True | True | 3 | 1651.6 | 18.3 |
| nonfinite_action | True | True | 3 | 1684.7 | 18.3 |
| missing_action | True | True | 3 | 1142.2 | 16.9 |
| baseline_change | None | None | 3 | 1670.2 | 18.3 |

## Limits

The source names 14 motors but declares no physical units. No actuator limits or command-observation discrepancy were evaluated. Camera alignment is not claimed. next.done remains an annotation and is not interpreted as task success, failure, or data usability. One simulated dataset and three injected defects do not estimate natural defect prevalence or arbitrary fault detection. RealityOS Shadow v0.1.0 has no native LeRobot v3 reader, so its runtime is not comparable. Hashes identify content but do not prove authenticity, truth, or approval.

## Reproduction

cargo build --offline --jobs 1 -p realityos-verify --bin realityos-shadow
python -B examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/run_benchmark.py --shadow-binary target/debug/realityos-shadow.exe --config examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/requirements.json --out-dir examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/benchmark-20261205-run03
The runner verifies pinned hashes, limits input to 5 MB, downloads no video, and refuses to overwrite output.
