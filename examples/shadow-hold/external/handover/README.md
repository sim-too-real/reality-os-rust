# External handover sample: resampled recording check

This is a bounded examination of two training trials from the [Handover Failure Detection dataset v1](https://zenodo.org/records/10708763), by Thoduka et al. The dataset is licensed CC BY 4.0. The [authors' paper](https://arxiv.org/html/2402.18319) specifies force in N and torque in N·m, and distinguishes Toyota HSR's wrist sensor from Kinova Gen3's wrench derived from joint torques. The adapter is not the authors' code.

| Separate dataset label | Source robot and task | Frame-aligned rows | Decoded MCAP messages | Strict result |
| --- | --- | ---: | ---: | --- |
| trial0000: drop | Kinova Gen3, human to robot; derived wrench | 313 | 626 | inconclusive, exit 5; 0 violations, 0 anomalies |
| trial0002: no approach | Toyota HSR, robot to human; wrist sensor | 584 | 1168 | inconclusive, exit 5; 0 violations, 0 anomalies |

The Toyota resampled wrench array contains 533 all-zero rows of 584. This observation does not establish a sensor fault. In the Kinova sample, the independent NumPy inspection and the tool both found component absolute maxima of approximately 11.3693 N and 2.68446 N·m. These are component maxima over a recorded, resampled trial, not limits or independent physical validation.

The observed run used `realityos-shadow 0.1.0`, locally built from Reality OS HEAD `bff32abd863cae81c6b877b7a652f86f94a44964`; its executable SHA-256 was `8e5aaad335cde98bad601a8bb7c362f9169a3438460f038f33acb29a54ca8a79`. Both reports classify the work as an offline recorded-data check, not admission or a physical measurement. Their disposition is `strict_inconclusive` and dataset-use verdict is `insufficient_evidence`.

| Trial | Reconstructed MCAP SHA-256 | Config SHA-256 | Report evidence SHA-256 |
| --- | --- | --- | --- |
| trial0000 | `72c300056a1c8eb8c5f430215ae74fb6f6727825b50cdc4348f20fd684bbf70a` | `e18ff33c21de518b53189ba2c20216a53fe35bf743ad36e6938c27bae43ce2a5` | `ff746ea73e8cb8ca0793aad95c2bae5286e4a7370400f5243a9873afa667c953` |
| trial0002 | `663df6062f40a53619ff0827d4698f6f739336a50e2d752c61ea5d8963c64e41` | `252295f33ee7e5edc524db4156959160588b574a005fda9fca3b0ab5f1aad1be` | `49fa10f76e15646e553a2ca861939c82b47692c27a1937d7a11a1da54b034570` |

These hashes identify the historical v0.1.0 run. Same-build byte reproducibility of reconstructed MCAP files remains unestablished: the 35,125-byte `trial0000` files matched through byte 34,030 and then differed in summary schema/channel ordering. This project does not patch the `mcap 0.24.0` writer or claim byte-identical output. Regression reports now use `realityos.regression_report/v2`: `evidence_sha256` is a canonical semantic fingerprint that includes the full inspection, including header-clock summaries, while `recording_sha256` continues to identify the exact MCAP bytes. See `../../USAGE.md` for the exact fingerprint scope. Seven focused tests cover changes to headers, checks, config, identity, and summary ordering. Two independent CLI processes also produced the same v2 fingerprint on a bundled six-channel synthetic recording; that smoke check had an empty topic configuration and stored `checks_incomplete`, so it is not a completed engineering check. The original Handover run has not been reprocessed under v2.

Strict suitability is inconclusive because the outcome labels are separate files, and the MCAP does not contain them. No outcome classifier or true/false positive evaluation was run. Human interaction boundaries were annotated using video and force/torque by one annotator; they are not independent force ground truth. The robot itself used a force threshold during the handover. A task failure is not proof of a mechanical failure.

The input arrays were resampled by the dataset authors to video-frame timestamps. The script converts those relative seconds to integer nanoseconds and supplies both streams at the same supplied time. This is not the original ROS bag, not independent evidence of synchronization, and carries no original frame identity. The adapter omits original velocity, effort, video, and labels, and does not assign joint position units. No contact model, physical safety claim, or limit is applied. The generated MCAP files are not committed.

## Reproduction on Windows

From the repository root, with Python, NumPy and Rust installed:

```powershell
cargo build -p realityos-verify --bin realityos-shadow
$probe = Join-Path $env:TEMP 'codex-handover-dataset-probe'
New-Item -ItemType Directory -Force -Path $probe | Out-Null
Invoke-WebRequest 'https://zenodo.org/records/10708763/files/sample_training_set.tar.gz?download=1' -OutFile (Join-Path $probe 'sample_training_set.tar.gz')
Invoke-WebRequest 'https://zenodo.org/records/10708763/files/training_labels.tar.gz?download=1' -OutFile (Join-Path $probe 'training_labels.tar.gz')
Invoke-WebRequest 'https://zenodo.org/records/10708763/files/class_names.json?download=1' -OutFile (Join-Path $probe 'class_names.json')
python examples/shadow-hold/external/handover/inspect_sample.py --sample (Join-Path $probe 'sample_training_set.tar.gz') --labels (Join-Path $probe 'training_labels.tar.gz') --classes (Join-Path $probe 'class_names.json') --binary target/debug/realityos-shadow.exe --out (Join-Path $probe 'reproduced')
```

The script verifies SHA-256 before reading: sample `4203bc5685002ba959cc6356a5d0b3231a161d6259e6335727b766e30afeee93`; training labels `4cfbdd9ee4b7b1b22fe38dc456b60a1be4d4b62e6deeae33b98ac8c75a26019b`; class names `a529dd91b4605fad26745f591f05b68a4511d91560c4c0b75d526ab5c4f8a656`. The sample and label archives also matched the MD5 checksums published on the dataset page. Individual JSON reports are written under the external output directory; strict exit 5 is expected and is not a completed check.
