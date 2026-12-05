# MCAP reconstruction and regression fingerprints

## Finding

With `mcap` 0.24.0, independently reconstructed MCAP files can contain the same messages and have different bytes. Its writer gathers schemas and channels in hash maps, then emits the summary by iterating those maps. The map iteration order can differ between processes. The bounded integration fixture verifies that the data section before the summary is byte-identical and that the serialized summary region differs.

The writer dependency is unchanged. This release therefore does not promise byte-identical MCAP reconstruction. `recording_sha256` remains the SHA-256 of the exact source file supplied to the command.

## Fingerprint meaning

`evidence_sha256` is a canonical semantic fingerprint of a report. It is intended to stay stable when equivalent recordings have different source bytes because their reconstructed MCAP summary order changed. It is not an authenticity proof, a signature, proof that a report was generated from a particular source, or proof of physical truth.

For a `Report`, `fingerprint_scope` lists the fields included in `evidence_sha256`:

- Report schema, classification, physical-measurement flag, robot, task, condition, recording class, config hash, and exit class.
- Inspection profile, library, summary presence, start/end/duration, message and chunk counts, compressed and uncompressed chunk maxima, channels, header-clock observations, compression, and notes.
- Signal fingerprints, all check results, limits, and the `fingerprint_scope` value itself.

Object keys are canonicalized. Inspection channels, header-clock summaries, compression, notes, check results and their findings/observations, and limits are put in a stable order before hashing. The exact recording hash, per-invocation `timing`, and the `evidence_sha256` value itself are excluded.

For a `CompareReport`, `fingerprint_scope` lists the comparison schema, classification, physical-measurement flag, task, condition, alignment, config hash, exit class, the baseline and candidate semantic report fingerprints, findings, observations, limitations, and the scope value itself. The exact baseline and candidate file hashes and the comparison `evidence_sha256` itself are excluded from that digest. Each exact source hash is still present in its dedicated JSON field.

Header-clock observations are included in the new report fingerprint. They describe header stamps relative to recorder log time; they do not establish a verified capture clock or camera alignment. The historical `realityos-shadow` v0.1.0 evidence hash did not cover all camera-header observations. This change applies to reports produced by the updated CLI and does not revise the historical release artifact.

## Reproduce

From the repository root, run:

```powershell
cargo test --offline -p realityos-verify --test regression_fingerprint_process reconstructed_mcap_bytes_and_semantic_report_fingerprints_have_separate_scopes -- --exact --nocapture
cargo test --offline -p realityos-verify --lib semantic_fingerprint -- --nocapture
```

The process-level fixture starts separate writer processes. It checks that same-input reconstructions have different source bytes only in the summary region, that their exact `recording_sha256` values differ, and that their semantic report fingerprints match. A changed camera-header timestamp must change the header observation and semantic fingerprint. The fixture is controlled test data; it is not a public-dataset defect benchmark.
