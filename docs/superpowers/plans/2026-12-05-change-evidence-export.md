# Bounded software change evidence export Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an offline `realityos-shadow export-change-evidence` command that packages existing MCAP or LeRobot reports with software/config identities, exact hashes, executed check summaries, limit-related config changes, missing evidence, and explicitly unresolved applicability.

**Architecture:** A focused `change_evidence` library module loads a versioned manifest, validates supported report schemas and normalized config hashes, summarizes existing reports, hashes optional artifacts, and produces JSON/Markdown. The CLI only routes the command and writes those outputs; it does not rerun checks or make regulatory decisions.

**Tech Stack:** Rust, `serde`/`serde_json`, existing `sha2` helper, `realityos-shadow` CLI, Cargo integration tests.

**Spec:** [2026-12-05-change-evidence-export-design.md](../specs/2026-12-05-change-evidence-export-design.md)

## Global Constraints

- Preserve all existing `realityos-shadow` CLI behavior.
- Keep the export offline and add no dependencies.
- Support only the existing MCAP regression v2 and LeRobot v3 report schemas.
- Resolve manifest paths relative to the manifest file and omit local absolute paths from the export.
- Treat missing identities/configuration as missing evidence; do not infer unchanged limits.
- Mark Article 18, Annex III, and Annex IV applicability `UNASSESSED`.
- State that hashes do not establish authenticity or physical truth; export is unsigned and not a conformity assessment.

## Review Focus

- A requirements file whose normalized hash differs from the report must be rejected.
- An unsupported or malformed report must be rejected without a partial export.
- Missing optional software binaries or machine configuration files must appear in `missing_evidence`.
- If either side has no recognized limit-bearing config fields, limit comparison must be `NOT_ASSESSED`, not `UNCHANGED`.
- Relative paths must resolve from the manifest directory even when the CLI runs from another working directory.

---

### Task 1: Build and validate the evidence export model

**Files:**
- Create: `crates/verify/src/change_evidence.rs`
- Modify: `crates/verify/src/lib.rs`

**Interfaces:**
- `pub fn build_change_evidence(manifest_path: &Path) -> Result<ChangeEvidenceExport, String>`
- `pub fn render_markdown(export: &ChangeEvidenceExport) -> String`
- Manifest schema: `realityos.change_evidence_input/v1`
- Output schema: `realityos.change_evidence_export/v1`

- [x] **Step 1: Write failing unit tests** for a valid LeRobot report/config pair, a normalized config-hash mismatch, unsupported report schema, exact limit-related config changes, missing optional binary/config evidence, and missing limit fields.
- [x] **Step 2: Run the focused unit test** and confirm each failure is caused by the missing builder or expected validation behavior.
- [x] **Step 3: Implement manifest loading and artifact hashing** with paths resolved from the manifest parent; support regression v2 and LeRobot v3 reports only.
- [x] **Step 4: Implement config-hash verification and check summaries** using the existing typed config structures and report fields.
- [x] **Step 5: Implement limit-related config diffing and explicit gaps**; absent declarations remain `NOT_ASSESSED`, regulatory applicability remains `UNASSESSED`, signature status remains `NOT_PROVIDED`.
- [x] **Step 6: Run focused unit tests and `cargo fmt -p realityos-verify -- --check`.**

### Task 2: Expose the offline CLI and exercise the public boundary

**Files:**
- Modify: `crates/verify/src/bin/realityos-shadow.rs`
- Create: `crates/verify/tests/change_evidence_cli.rs`
- Modify: `crates/verify/src/change_evidence.rs`

**Interfaces:**
- Command: `realityos-shadow export-change-evidence MANIFEST.json [--out DIR]`
- Output files: `CHANGE_EVIDENCE.json` and `CHANGE_EVIDENCE.md`

- [x] **Step 1: Write a failing CLI integration test** that creates real LeRobot reports from the tiny fixture, supplies a matching manifest, runs the command from an unrelated working directory, and checks the exported report hashes, config identity, limit diff, unresolved status, and output files.
- [x] **Step 2: Run the integration test and verify it fails** because the command is not implemented.
- [x] **Step 3: Add the CLI route, help text, and JSON/Markdown writer.** Existing commands remain untouched.
- [x] **Step 4: Run the integration test and focused unit tests; verify malformed input exits as a tool error and emits no success export.**

### Task 3: Record regulatory scope and a bounded example

**Files:**
- Create: `docs/research/eu-machinery-change-evidence-scope.md`
- Create: `examples/shadow-hold/external/change-evidence/manifest.example.json`

- [x] **Step 1: Document the current EUR-Lex consolidated text** and distinguish Article 18 substantial modification, Annex III software/corruption and control-system requirements, the limited five-year safety-software/intervention trace-log clause, and Annex IV technical documentation.
- [x] **Step 2: Add a placeholder manifest and a generated bounded PushT dataset-check example** with explicit unassessed identities/applicability and no invented machine or supplier facts.
- [x] **Step 3: Run the focused unit and CLI integration tests; run `cargo fmt -p realityos-verify -- --check` and `git diff --check`.** Workspace-wide `cargo fmt --all -- --check` was also attempted and reports pre-existing formatting differences outside this feature.
- [ ] **Step 4: Commit only the new module, CLI route, tests, design/plan, regulatory note, and manifest example; push `main` and verify it matches `origin/main`.**
