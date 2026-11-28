# realityos-shadow action

Downloads the published `realityos-shadow` binary and runs it. The action does not clone this repository and does not build Rust.

`v0.1.0` assets are Windows x86_64 and Linux x86_64 glibc, built from commit `aec49bb17b58175fa5482ebe3aa3a54c833673ce`. The action checks the download against `SHA256SUMS.txt` from that release. Exit 5 is an unfinished `--strict` check, and it fails the step.

The binary reads a recording. It does not command a robot or certify a safety function.

```yaml
- uses: sim-too-real/reality-os-rust/.github/actions/realityos-shadow@realityos-shadow-action-v0.1.0
  with:
    command: check
    recording: recording.mcap
    config: shadow.config.json
    strict: "true"
```

`version` and `inspect` do not take a config. `compare` also needs `candidate`.
