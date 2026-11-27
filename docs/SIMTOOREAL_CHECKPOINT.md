# SIMTOOREAL checkpoint — 2026-11-27

Continuation file for the commercial and physical validation sprint. Heads below matched `origin/main` at the start of the session. Local dirty work in First Principles was left untouched.

| Repository | Head | Remote |
|---|---|---|
| reality-os-rust | `f809fdf36566b23940b88499f924774cb383cb65` | `origin/main` even |
| first-principles | `a9921c97e13cd4b7467a254c4470ed92b3889b78` | `origin/main` even; uncommitted invention files preserved |
| engineering-data | `363a80e279f1ef4f025b91579a077a0a877e4503` | `origin/main` even; prior untracked OCR scratch preserved |
| society_worldview | `9941e8410a38bff4e8b9a4ecf00567a826af718a` | `origin/main` even; no edits |

## What exists now

Offline shadow check, binary `realityos-shadow` in `realityos-verify`.

Recorded ROS 2 MCAP → `requirements.json` → scalar friction screen and post-close direction screen → `EVIDENCE_REPORT.md`.

Documented in `examples/shadow-hold/README.md`. Samples:

- `sim-21006` — simulated recording. Scalar accepts. Direction refuses. Known discrepancy detected. Recorded outcome `action_failed`; first lift does not support weight.
- `sim-21010` — simulated recording. Both screens refuse. Not the known discrepancy.
- `synthetic-vertical-hold` and `synthetic-horizontal-pinch` — synthetic fixtures, kept distinct from trial 21006.
- No physical recording is in the sample set. `tool_confirmed_physical_measurement` is false.

Independent check: Rust fields match `docs/superpowers/evidence/grasp-lift-moment-aware-predictor-20261106/PREDICTOR_RESULT.json` within `1e-12`. The Python predictor and `verify_predictor.py` were re-run: `catches_false_accept True`, independent status `PASS`, 0 failed checks. `RESULT.md` was restored after that script rewrote it.

Performance on this machine, release Rust versus CPython 3.10, 1000 calls, trial 21006: Rust MCAP check 35.6 µs and detects the discrepancy; Python scalar baseline 238 µs and accepts. See `examples/shadow-hold/COMPARISON.md`.

Pilot draft and 30 unsent discovery drafts: `examples/shadow-hold/PILOT.md`, `examples/shadow-hold/DISCOVERY.md`. No outreach was sent. No customer agreement exists.

Rust path: the authoritative check and the CDR/MCAP codec are Rust. `predict_hold_from_post_close.py` remains the reference. No bulk migration.

## Pinned linkage — still blocked

`py -3.10 -B scripts/check_pinned_linkage_readiness.py --run artifacts/pinned-linkage-blocked` exited 2 on 2026-11-27.

Status `blocked_physical_readiness`. Candidate `cand-5c1581717450`. `authorized_to_apply_load` false. `measured_episode` false. Metal, shop release, and viewport admission false. No measurement was added. No substitute simulation was run for this milestone.

Missing before any protocol freeze: stock, pin, manufacturing, as-built metrology, input force establishment, output force instrument, calibration artifacts, fixture definition, human safety review. Measurement itself is a later slot and is also missing.

Open findings from the same run: retainer installation method unresolved (`clip_neg`, `clip_pos`, pin bores smaller than the shaft, no installation procedure in the model); retainer groove tolerances unresolved (nominal ring thickness and groove width coincide); axial restraint still requires fixture review (reported axial allowance is software geometry, not a measured clearance).

## Section evidence

NASA-CR-97844 Table 2 reviewed token `1/8 x 1 x 4` now has a tested rectangular coupon section in `packs/materials/nasa-cr-97844-table-3` (`table2_section`). `machine_link_applicable` is false. The PDF text layer token `118 x 1 x 4` is rejected. The larger-throw link disposition remains `blocked_missing_sourced_link_section`. Table 3 density still does not state product form.

`cargo test --manifest-path packs/materials/nasa-cr-97844-table-3/Cargo.toml --offline --test table2_section --test table3`: the new section test passed, and seven existing Table 3 tests passed. `bundle_is_hash_pinned` failed because the untracked local file `sources/ntrs-19690002806/19690002806.pdf` is present. That test requires the official PDF to stay unvendored. The file was already in the tree and was not deleted. The pack `Cargo.lock` refresh created by this cargo was reverted.

## Security checked and left unchanged

`crates/hil/src/lib.rs` binds the HIL socket at mode `0o660` and reads a JSON line from any peer that can connect. There is no peer-credential or token check. The non-production path also accepts `shutdown`. That is a same-user local IPC authentication gap. The shadow check does not open that socket, so it was not modified.

Society Worldview: a search for a hardcoded-component or migration defect did not reproduce one. The existing component-unavailability path and the Al 6061-T6 density identity golden were left as they are. No distributor integration was added.

## Founder actions

1. Decide whether to send any draft in `DISCOVERY.md`. None is authorized by this session.
2. If a pilot is offered, use `PILOT.md` and do not describe the report as a safety certification.
3. For the pinned linkage, one competent mechanical/test reviewer returns one candidate-bound packet for `cand-5c1581717450`: real pin and retainer identity, installation method, groove and ring tolerances, axial restraint, fixture definition, signed load envelope, stock and shop identity, instrument identities with calibration artifacts, and independently established input force. Original bytes come back for kernel intake. This checkpoint authorizes no purchase, manufacture, or load.
4. A sourced linkage section still has to come from the actual link CAD or a catalog blank. The CR-97844 strip section must not be pasted in as that blank.
5. A physical robot recording, if one is used commercially, has to be supplied by the customer or the lab. This tree does not contain one.

## Unresolved on purpose

Revenue is zero. Hardware measurement count for the pinned linkage is zero. No certification. No customer adoption. Admission authorities and anti-runaway flags were not edited. First Principles uncommitted files were not reverted and not extended.
