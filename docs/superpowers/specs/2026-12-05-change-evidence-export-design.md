# Bounded software change evidence export

## Intent

Package an existing Reality OS baseline/current regression pair into a small, offline evidence export for engineering review. The export should make software and machine-configuration identities, requirement configuration, executed checks, changed declared limits, missing evidence, and verification scope easy to inspect.

## Existing capabilities

The `realityos-shadow` CLI already emits MCAP regression reports and LeRobot v3 reports, compares reports to approved baselines, records report/config/source hashes, exposes fingerprint scope, and keeps timing separate from semantic fingerprints. This export consumes those outputs; it does not rerun checks or promote report findings into a machine safety verdict.

## Approaches

1. **Documentation-only manifest.** Lowest implementation effort, but it cannot verify artifact hashes or that supplied requirement configs match the reports.
2. **Offline CLI export over existing reports.** Validates report and config identities, hashes optional machine/software artifacts, summarizes executed checks, compares declared limit configuration, and emits explicit gaps. This is the selected approach because it reuses the current report formats and remains reviewable locally.
3. **Regulatory applicability classifier or hosted compliance workflow.** Excluded: the available evidence cannot decide substantial modification, conformity, or the completeness of a manufacturer's technical documentation.

## Selected design

Add `realityos-shadow export-change-evidence MANIFEST.json [--out DIR]`. The input manifest identifies the previous and current software versions, optional executable files, machine-configuration identifiers/files, requirement-configuration files, existing regression reports, and an explicit verification-scope statement. Relative input paths resolve from the manifest directory. A report is accepted only when it uses a supported MCAP regression or LeRobot v3 schema and its embedded normalized config hash matches the supplied config file.

The JSON and Markdown outputs include exact artifact SHA-256 values, report fingerprints and fingerprint scopes, executed check summaries, available source identities, and differences in declared limit-bearing configuration fields. Absent files or identities are reported as missing evidence; absent limit declarations are reported as unavailable, not unchanged. EU provision applicability is always `unassessed` unless the caller supplies review notes; the tool never decides whether Article 18 applies.

The export records that it is unsigned. SHA-256 values identify the bytes presented to the tool; they do not establish origin, authenticity, physical truth, safety, or conformity. No signing, key management, machine control, or safety-rated function is added.

## Acceptance

- Existing `check`, `compare`, and `check-lerobot` behavior remains unchanged.
- The exporter validates report schemas and normalized requirement-config hashes before bundling.
- It records available previous/current identities, hashes, check summaries, changed declared limits, gaps, scope, and unresolved applicability.
- It refuses malformed manifests, unsupported report schemas, and report/config hash mismatches.
- An example built from existing simulated PushT reports is labeled as dataset-check evidence, not as an industrial machinery record or conformity example.
