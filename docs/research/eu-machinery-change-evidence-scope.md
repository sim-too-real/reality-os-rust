# EU machinery software change evidence: bounded scope

**Reviewed:** 5 December 2026
**Legal text checked:** Regulation (EU) 2023/1230, EUR-Lex consolidated text `02023R1230-20260727`
**Application date in that text:** 20 January 2027

This note scopes an engineering evidence export. It is not a legal opinion or a conformity assessment. The consolidated EUR-Lex text is a documentation tool; the authentic Official Journal acts remain authoritative. [Current consolidated Regulation (EU) 2023/1230](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

## Provisions relevant to an evidence export

### Article 18 and substantial modification

Article 3(16) defines a substantial modification as a post-market or post-service physical or digital modification that was not foreseen or planned by the manufacturer, affects safety by creating a new hazard or increasing an existing risk, and requires either specified additional guarding/protective devices that necessitate modifying the existing safety control system, or additional measures for stability or mechanical strength. Under Article 18, the person carrying out such a substantial modification is treated as the manufacturer for the affected machinery or related product and assumes the applicable manufacturer obligations. [Article 3(16) and Article 18](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

Article 18(2) excludes a non-professional user who substantially modifies their own machinery or related product for their own use from being treated as a manufacturer under Article 18(1). The test does not make every software update, parameter change, dataset, or regression failure a substantial modification. Applying it requires the actual machine, its safety risks, the manufacturer's planned changes, and the modification's consequences. The exporter records before/after identities and test evidence; it does not decide Article 18 applicability.

### Annex III: corruption protection and control systems

Annex III, section 1.1.9 addresses hazardous consequences from connected devices; protection of signal/data components that provide access to safety-critical software; identification and protection of software/data critical to essential health and safety requirements; identification of software needed for safe operation; and evidence of relevant interventions or software/configuration modifications. Section 1.2.1 covers safety and reliability of control systems, including faults and logic errors, risk-assessed safety-function limits, and conditions intended to prevent hazardous situations. [Annex III, sections 1.1.9 and 1.2.1](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

Section 1.2.1(f)'s five-year clause is narrow: it concerns an enabled trace log of intervention-related data and versions of safety software uploaded after placing on the market or putting into service, for five years after upload, solely to demonstrate conformity with Annex III following a reasoned request from a competent national authority. It is not a general five-year retention rule for all robot recordings or datasets. The same section separately gives a one-year period for specified safety-related decision-process data for fully or partially self-evolving machinery, under its stated conditions and purpose. [Annex III, section 1.2.1(f) and self-evolving-system clause](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

### Annex IV technical documentation

Annex IV, Part A describes technical documentation for machinery and related products, including a product/use description, risk-assessment documentation, design drawings, calculation and test results, production conformity measures, and other relevant material. It also addresses safety-related software source code or programming logic upon a reasoned authority request when necessary to check Annex III compliance, and relevant sensor-fed, remotely driven, or autonomous system/data/development/testing/validation descriptions. The annex defines documentation expected from the manufacturer; this export cannot replace that technical file or establish that it is complete. [Annex IV, Part A](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

The consolidated text says the Regulation generally applies from 20 January 2027. It also records a separate manufacturer obligation to keep technical documentation available for at least ten years. That is distinct from the limited five-year trace-log clause and is not a general robot-dataset retention rule. [Article 10 and Article 54](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng)

## Export behavior and authority limits

`realityos-shadow export-change-evidence` consumes existing MCAP regression v2 or LeRobot v3 reports and typed requirement configs. It records supplied software and machine-configuration identities, raw artifact SHA-256 values, normalized requirement-config hashes, report check summaries, available report fingerprint scope, declared limit-related configuration differences, and missing inputs.

The manifest records previous and current software/configuration identities plus a report, optional requirement config, optional executable, and optional machine-configuration file for each side. Relative artifact paths resolve from the manifest directory. The CLI writes `CHANGE_EVIDENCE.json` and `CHANGE_EVIDENCE.md` with `--out DIR`; see [manifest.example.json](../../examples/shadow-hold/external/change-evidence/manifest.example.json). Limit status is `CHANGED` when a comparable source has a declared difference, `UNCHANGED` only when all compared supported sources match, `PARTIALLY_ASSESSED` when some sources are comparable but others are unavailable, and `NOT_ASSESSED` when no limit-bearing source can be compared.

The export does not rerun a regression check, inspect or qualify a safety function, assess a machine risk assessment, decide whether Article 18 applies, or claim Annex III/IV coverage. EU applicability is always `UNASSESSED` in generated output. Signatures are not provided. Hashes identify the bytes read by the tool; they do not prove origin, authenticity, integrity before ingestion, physical truth, safety, or conformity. Independent key custody and signature verification are not implemented.

Before making regulatory coverage claims, obtain review from a competent machinery-safety or conformity-assessment professional. The tool is evidence-support software only, not CE certification, a notified-body service, legal advice, a safety-rated control system, or a substitute for the manufacturer's technical documentation.

## Bounded example status

The committed PushT example at [pusht-dataset-check-output](../../examples/shadow-hold/external/change-evidence/pusht-dataset-check-output/CHANGE_EVIDENCE.md) compares actual simulated-dataset check reports and is explicitly labeled as dataset-check evidence. Its pre-fix report's producing source identity was not captured, so the output does not attribute report differences to a known software build. It is not an industrial machinery change record. No machine-specific software binary, machine configuration, safety-function evidence, or competent applicability assessment is present in this repository, so a real machinery change example remains unfilled in [manifest.example.json](../../examples/shadow-hold/external/change-evidence/manifest.example.json).
