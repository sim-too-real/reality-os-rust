# Software Change Evidence

- Export schema: `realityos.change_evidence_export/v1`
- Machine: `NOT PROVIDED`
- Signature: `NOT_PROVIDED`

## Verification scope

Dataset-check evidence only: compare the pre-fix and current LeRobot v3 reports for the same bounded simulated PushT missing-action input. Build identities and machine configuration are unavailable; this is not a machinery software-change record, physical validation, safety-function verification, or conformity assessment.

## Previous state

- Software: `NOT PROVIDED` version `NOT PROVIDED`
- Software artifact SHA-256: `NOT PROVIDED`
- Machine configuration: `NOT PROVIDED`
- Regression report: `LEROBOT_REPORT.json` SHA-256 `1553418910a25a622460b10f23b48747f68d4f0bd74c2002f244f486c9ad37ba`
- Report schema: `realityos.lerobot_regression_report/v1`; report config SHA-256 `c1cfd2185bfc4e2cb3656fbd672880efc3199d8d84cee05e2b0fdb44cd1a5f27`
- Report evidence SHA-256: `8e5ac381dc64fcd50c1cdaf69b64f486c94ca52f0ba5a3207ffe000ecdb2812a`; semantic fingerprint: `c478af16a68c83a8af7c67f93563a15fd5e1a238202729fe03698ebadb025fb6`
- Fingerprint scope: `dataset_version`, `selected numeric feature names and their declared schema`, `episode identities, task metadata, lengths, and global row boundaries`, `per-episode row counts, signal summaries, and check outcomes`, `per-episode projected numeric row-value fingerprints are included`, `camera files, source filesystem paths, wall time, and process memory are excluded`
- Executed report checks:
  - `approved_baseline_comparison` status `fail` findings NOT REPORTED affected 1
  - `episode_metadata_integrity` status `pass` findings NOT REPORTED affected 0
  - `outcome_label_feature:next.success` status `pass` findings NOT REPORTED affected 0
  - `required_feature:action` status `pass` findings NOT REPORTED affected 0
  - `required_feature:observation.state` status `pass` findings NOT REPORTED affected 0

## Current state

- Software: `NOT PROVIDED` version `NOT PROVIDED`
- Software artifact SHA-256: `NOT PROVIDED`
- Machine configuration: `NOT PROVIDED`
- Regression report: `LEROBOT_REPORT.json` SHA-256 `461018f287cfaee4e57d2781c5c43fd9fb00250171d6ad50af43c731ebb3541d`
- Report schema: `realityos.lerobot_regression_report/v1`; report config SHA-256 `c1cfd2185bfc4e2cb3656fbd672880efc3199d8d84cee05e2b0fdb44cd1a5f27`
- Report evidence SHA-256: `3aa5673d5776fde02997bc7eb697ebdac9cf8e8414d0a54fea15f161d0999997`; semantic fingerprint: `69718821fd42322fe9e0fed6f3e201b6f85a8a874c4758fb2f90f3f2248623f4`
- Fingerprint scope: `dataset_version`, `selected numeric feature names and their declared schema`, `episode identities, task metadata, lengths, and global row boundaries`, `per-episode row counts, signal summaries, and check outcomes`, `per-episode projected numeric row-value fingerprints are included`, `camera files, source filesystem paths, wall time, and process memory are excluded`
- Executed report checks:
  - `approved_baseline_comparison` status `fail` findings NOT REPORTED affected 1
  - `episode_metadata_integrity` status `pass` findings NOT REPORTED affected 0
  - `outcome_label_feature:next.success` status `pass` findings NOT REPORTED affected 0
  - `required_feature:action` status `fail` findings NOT REPORTED affected 1
  - `required_feature:observation.state` status `pass` findings NOT REPORTED affected 0

## Declared limit comparison

Status: `NOT_ASSESSED`

Unassessed sources: `requirements`, `machine_configuration`

No comparable declared limit fields were identified as changed. `NOT_ASSESSED` means evidence was unavailable.

## Regulatory applicability

- EU 2023/1230 Article 18: `UNASSESSED`
- EU 2023/1230 Annex III: `UNASSESSED`
- EU 2023/1230 Annex IV: `UNASSESSED`

## Missing evidence

- machine_id is not supplied
- previous.machine_configuration_file is not supplied
- previous.software_artifact is not supplied
- previous.software_id is not supplied
- previous.software_version is not supplied
- previous.machine_configuration_id is not supplied
- current.machine_configuration_file is not supplied
- current.software_artifact is not supplied
- current.software_id is not supplied
- current.software_version is not supplied
- current.machine_configuration_id is not supplied

## Limitations

- SHA-256 values identify bytes presented to the exporter; they do not establish origin, authenticity, physical truth, safety, or conformity.
- This unsigned export packages existing reports and does not independently rerun their checks.
- Regulatory applicability is unassessed; this export is not a conformity assessment, legal opinion, safety-rated control system, or certification.
