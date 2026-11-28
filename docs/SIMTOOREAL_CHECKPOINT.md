# SIMTOOREAL checkpoint — 2026-11-28 continuation

No outreach was sent. No customer replied. No payment was received. The external checks are not a safety certification and not a claim of failure-detection accuracy.

Repository HEADs at the start of this sprint, each matching the requested reference:

| Repository | HEAD |
| --- | --- |
| reality-os-rust | `775746440b6f778de3b1a0c149f8347f2ba71899` |
| first-principles | `d4a08931f4d6b6c2e6b5f36c93edfb2c86192db2` |
| engineering-data | `9c18655a16c227b7f71295f7a39c0cde1580d9fd` |
| society_worldview | `01bea719179e05fefe3bd0a6ceb126ded8ad118b` |

Uncommitted evidence was left in place: Reality OS `artifacts/external` reports, and the Engineering Data NASA CR-97844 OCR scratch. That scratch was not resumed.

## Recordings actually processed

- DualArx `251107_100905_0.mcap`, 152310520 bytes, SHA-256 `e3aba3dccf0b15e257cfcafeabaa25865e5d0904177527328f574f4f6286c381`. Current check: exit 0, 0 violations, wall 443 ms, evidence `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37`. Joint-state header median -724123536 ns, half-to-half drift -317 ns. Multi-sample streams overlap 62246794319 ns. Fingerprints still match the independent Python parse. Narrative: `examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md`. Earlier same-file history remains in `examples/shadow-hold/external/FOLDING_EPISODE_EVIDENCE.md`.
- DualArx `251107_180722_0.mcap`, 149379258 bytes, SHA-256 `4c7499a04a54ae139ff54ae577788f268a04c784d99cd64ebf81311c090cbd45`. Exit 0, 0 violations, 25133 messages, wall 436 ms, evidence `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`. Joint-state header median -2000118717 ns, drift 10420.5 ns. Multi-sample streams overlap 62866536787 ns. Largest arm residual `right_joint6` 0.5181667234627241 rad, no residual limit. Largest observation jerk 292926.23288821283 rad/s^3 at 2447640 ns. A command-series jerk of 8786563.508555217 rad/s^3 is not observed joint motion.
- Cross-episode compare: exit 0, comparison findings 0, evidence `1daaac67c24ad6664c69e5796b876282c4d2e6253862c250f6ecdab655699a86`. Largest normalized-time position delta 2.230868339538574 rad on `left_joint4`. That is task variation. `compare.requirement_id` is empty.
- AIC cable episode 0, Apache-2.0 parquet resample, not the 10 GB original bag. Adapted MCAP SHA-256 `5f7efe1157a9268d179703266cbde4fdd0882d869b95e952c7e129d617653cee`. Wrench component maxima 21.11959457397461 and 4.864021301269531, unit unspecified. Suitability `suitable_with_limitations`. No documented physical failure was identified. Evidence `e22370f8e9eb65f19a6d864fd500b1d668da4f56c5f1ef558bbe90c56ddcdb16`. The current binary checked it in 16 ms.
- Training-use config on the second DualArx episode with `--strict`: exit 5, `strict_inconclusive`, 0 violations, verdict `insufficient_evidence`.

Batch of the two DualArx files: child walls 469 ms and 422 ms, median 445 ms, max 469 ms, sum 891 ms, parent 972 ms. One working-set sample each: 29827072 and 31240192 bytes. Largest uncompressed chunks read: 1120937 and 1115933 bytes. Not an allocator peak and not an episodes-per-minute guarantee. A one-sample topic is excluded from the overlap so it does not make the joint streams look uncovered.

## Product

`realityos-shadow` 0.1.0 adds `batch`, `adapt-state-rows`, `version`, `dataset_use`, and cross-stream coverage. Windows release binary 3497984 bytes, SHA-256 `ec394d9ca49ff6698372738086d83c873530d4f03cb954b234079f0e352af318`, built with rustc 1.95.0. A copy of that hash ran `version` and `inspect` on `examples/shadow-hold/sim-21006/trace.mcap` from `%TEMP%`, both exit 0. The default WSL distro cannot mount `C:\`. The `docker-desktop` distro, Alpine musl, built `x86_64-unknown-linux-musl` with rustc 1.95.0. That binary is `artifacts/external/realityos-shadow-linux`, 4506336 bytes, SHA-256 `27c5804d8633dda603ab033be87a35c5f31cb15b82cc1dc3824c0bfcb6051549`. `version` and `inspect` of the synthetic bag exited 0 there. Copies of both episodes on that Linux filesystem, under `/tmp`, exited 0 with 0 violations in 423 ms and 406 ms. Evidence hashes `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37` and `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3` match Windows. The same files read through the WSL 9p mount took 3887 ms and 3911 ms. Those longer times include the mount. The current Windows binary rechecked the cable resample (exit 0, wall 16 ms), the strict training-use config (exit 5, 0 violations, wall 446 ms), and the Festo sample (exit 0 without the claim, exit 3 with it). `file` reports static-pie. `ldd` names `ld-musl`. The Windows Docker daemon is not running. Distribution notes: `examples/shadow-hold/DISTRIBUTION.md`. Founder packet, unsent: `examples/shadow-hold/OUTREACH.md`.

## Engineering evidence

Festo ESBF-BS-32-400-10P part 8022568, public PDF SHA-256 `623a39059e0e27a58dd0e8fb606516657ccc111cbbe6d6ecc91c6df263acf27b`, prints Max. drive torque 2 Nm. A synthetic 3 Nm sample is not a violation until that claim is attached. With the claim, `applicable` was false in the file and the checker still applied the limit after recomputing the import hash and hashing the PDF: exit 3, one torque violation, `original-file-checked`. The same claim does not apply to a different joint identity. The DualArx effort check stays unavailable.

## First Principles

`screw_chart_motoring_demand` interpolates a torque-speed chart, returns `OUT_OF_CURVE` outside it, and computes reflected mass `I (2π/lead)²` plus break-even efficiency. The ideal screw contact executor publishes the lead-law force when the chart covers the sample and withholds it when the chart does not. `invention::contact_force::tests` passed both cases. The inside-chart efficiency matches the Python reference at 0.057478690743 and reflected mass 39.478417604357. No catalog part number was copied into that function. `cargo test -p machine --lib invention::contact_force::tests`: 2 passed.

## Still blocked

- Pinned linkage `cand-5c1581717450` remains `blocked_physical_readiness`. The readiness script was not run again. Retainer installation, groove tolerance, and axial-restraint review are still open in `docs/milestones/pinned-linkage-remaining-requirements-20261128.md`. Load is not authorized.
- Society migration 014 was not executed. `DATABASE_URL` is unset. TCP 5433 is closed. TCP 5432 is open and was not given a password. PostGIS was not confirmed.

## Next executable action

The founder can decide whether to send one question from `examples/shadow-hold/OUTREACH.md`. A glibc Linux build has not been measured. The musl binary above is the Linux result from this machine.
