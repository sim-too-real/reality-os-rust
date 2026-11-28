# realityos-shadow 0.1.0

Offline reader for ROS 2 MCAP recordings. No ROS 2 install is required. This binary does not command a robot, admit a machine, or certify a safety function.

The attached binaries were built from commit `aec49bb17b58175fa5482ebe3aa3a54c833673ce` with rustc 1.95.0. This tag points at that commit. Later commits on `main` are not inside these binaries.

| File | Bytes | SHA-256 |
| --- | ---: | --- |
| `realityos-shadow-0.1.0-windows-x86_64.exe` | 3527168 | `259c140c9ee2090b0542beab8886ead705920907efce2150fcaa8f01a0620b0e` |
| `realityos-shadow-0.1.0-linux-x86_64-glibc` | 4960744 | `9ddbd8a738d7fffe7ec19d7c7406d2924540492dabd831a2a417a1978b3426ca` |
| `realityos-shadow-0.1.0-linux-x86_64-musl` | 4531104 | `d33a9ecce38c592be215030361ad6ab938039ca1d339b5745f153b215197a6f3` |

The glibc file is the uncompressed executable from GitHub Actions run [46162916169](https://github.com/sim-too-real/reality-os-rust/actions/runs/46162916169). That run's uploaded zip was 2039791 bytes. The zip size is not the executable size. On Ubuntu 24.04 the glibc binary links `libc.so.6` and `libgcc_s.so.1`. The musl file is a separate `x86_64-unknown-linux-musl` build of the same commit.

Windows, glibc, and musl reproduced the same DualArx evidence hashes:

- `livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap`, 152310520 bytes: `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37`
- `livingroom_T-shirt_folding_DualArxR5a_251107_180722_0.mcap`, 149379258 bytes: `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`

Wall time on those v0.1.0 binaries, one process per file: Windows 590 ms and 518 ms, glibc 477 ms and 379 ms, musl 637 ms and 570 ms. An earlier Windows executable, 3497984 bytes, SHA-256 `ec394d9ca49ff6698372738086d83c873530d4f03cb954b234079f0e352af318`, recorded a median wall of 445 ms and working-set samples of 29827072 and 31240192 bytes. That sample is not a measurement of the files attached here.

On the first episode the median `joint_states` header-minus-log time is −724123536 ns. On the second it is −2000118717 ns. Camera payloads were not decoded. The four compressed-camera median header-minus-log values on the first episode are between −726.9 ms and −726.2 ms, frame id `meow`; on the second episode they are between −2003.6 ms and −2003.0 ms. Those headers are not identified as capture timestamps. A header-minus-log difference is not, by itself, vision-action delay.

Configured joint velocity values are 0.0 and the velocity unit is `unspecified`. Effort semantics are `unavailable` and those values are also zero. That is not a sensor-fault finding. No residual limit was configured, so the arm residuals are observations.

Exit codes: 0 means no requirement violation or confirmed failure. Stored class `checks_incomplete` means a check is inconclusive, so exit 0 is not a completed check. Exit 3 means a requirement violation or confirmed failure is present. Exit 5 with `--strict` means a requested check is unfinished. A job that treats exit 5 as success is wrong.

License is MIT (`LICENSE`). Recordings keep their own licenses.

```
realityos-shadow version
realityos-shadow inspect RECORDING.mcap --out OUT
realityos-shadow check RECORDING.mcap --config CONFIG.json --out OUT
```

The case-study record is `examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md`.
