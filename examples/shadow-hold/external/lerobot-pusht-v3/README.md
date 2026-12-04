# Bounded LeRobot v3 recording regression benchmark

## Dataset and scope

This evaluation uses the public `lerobot/pusht` dataset pinned to revision
`7628202a2180972f291ba1bc6723834921e72c19` (dataset page reports MIT). It reads
only `meta/info.json`, the episode metadata Parquet shard, and one numeric data
Parquet shard: 783,238 source bytes total. The source contains 206 episodes and
25,650 frames. No video file was downloaded or opened. LeRobot v3 permits many
episodes in shared Parquet shards, so the checker follows each episode's
declared row interval rather than treating a file as one episode.

SHA-256 values for the three pinned source files are recorded in
[`benchmark-20261205-verified/BENCHMARK.json`](benchmark-20261205-verified/BENCHMARK.json).
The observed feature set includes `observation.state`, `action`, episode
relative `timestamp`, and boolean `next.success`. The public metadata declares
no units for the state or action values; this evaluation therefore applies no
physical limits. All 25,650 `next.success` values were false and were retained
as task annotations. They were not treated as recording faults.

## Frozen checks and results

The checker configuration and check set were fixed before mutation runs. It
checks dataset version and episode metadata, global row boundaries, required
state/action signals, finite numeric values, strict within-episode timestamp
ordering, outcome-label integrity, and exact comparison with the clean report
selected as the baseline. Three controlled copies each contain one injected
defect:

| Case | Rust finding | Rust result | Python reference |
| --- | --- | ---: | ---: |
| Clean source | None | Pass | None |
| Duplicate timestamp | `timestamp_order` | Detected | Detected |
| NaN in action | `numeric_validity:action` | Detected | Detected |
| Remove action column | `numeric_validity:action` | Detected | Detected |

Rust detected 3/3 injected cases (0 false negatives, 0 abstentions), agreed
with the independent PyArrow reference on all three, and produced no finding on
the one clean source case (0/1 observed clean false positives). The mutants
also differ from the approved baseline, which is separately reported as a
baseline change. This small sample measures only these controlled defects; it
does not estimate performance on naturally occurring recording problems.

In one end-to-end process run per case, including startup and report writing,
Rust took 0.55–0.62 s and sampled 17–25 MiB peak RSS. The independent Python
PyArrow reference took 1.16–1.29 s and sampled 101–109 MiB. These are single-run
measurements on one small dataset, not a general performance claim. Peak RSS
was sampled every 10 ms and can miss brief maxima. The current v0.1.0 release
does not provide a LeRobot v3 checker, so it cannot supply an apples-to-apples
numeric baseline for this dataset format.

The clean run checked all 206 episode records and 25,650 signal rows. It read
zero video files. Camera alignment is not claimed: the selected numeric data
does not establish camera capture-time correspondence. The report retains the
dataset version, feature definitions, episode metadata, units and missing
fields, source-file hashes, and separate semantic and evidence fingerprints.
The evidence fingerprint covers the report's evidence fields (including the
source identities and checks) while excluding run timing and the fingerprint
itself. These hashes identify bytes or semantics; they do not prove truth,
authenticity, or custody.

## Reproduction

From the repository root, build the CLI and run the bounded public benchmark.
If `--dataset-root` is omitted, the script downloads and verifies only the
three pinned non-video files. The output directory must not already exist.

```powershell
cargo build --offline --jobs 1 -p realityos-verify --bin realityos-shadow
python -B tools/benchmark_lerobot_v3_public.py `
  --shadow-binary target/debug/realityos-shadow.exe `
  --config examples/shadow-hold/external/lerobot-pusht-v3/requirements.json `
  --out-dir examples/shadow-hold/external/lerobot-pusht-v3/benchmark-rerun
```

The captured result for this run, including per-case JSON/Markdown reports,
timing, sampled memory, source hashes, fingerprints, and injected defects, is
in [`benchmark-20261205-verified/`](benchmark-20261205-verified/).

## Limits

- This is one simulated public robotics dataset plus three labeled mutations;
  there are no naturally occurring defect labels in this evaluation.
- The checker does not infer that all-zero channels are faulty, or that an
  unsuccessful task label makes a recording unusable.
- No physical failure, arbitrary sensor fault, camera alignment, or training
  improvement is detected or claimed.
- The source has no declared physical units for the checked action/state
  signals, so configured actuator-limit checks are not evaluated here.
- The v3 checker does not decode unsupported video modalities. It supports the
  declared v3 metadata and configured numeric Parquet signals in this scope;
  other versions and feature semantics remain explicit unsupported or
  inconclusive cases.
