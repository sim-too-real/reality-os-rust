# realityos-shadow distribution

Version 0.1.0 is the workspace version. The command `realityos-shadow version` prints it.

This binary is built from `reality-os-rust`. The repository is not copied into a second tree for branding.

## Measured Windows artifact

Built on this machine with `cargo build --release -p realityos-verify --bin realityos-shadow`. The compiler was rustc 1.95.0. The checksum was read again from `target/release/realityos-shadow.exe` after that build and still matches the table.

Built from commit `aec49bb17b58175fa5482ebe3aa3a54c833673ce` after that checkout. An earlier executable, 3497984 bytes, SHA-256 `ec394d9ca49ff6698372738086d83c873530d4f03cb954b234079f0e352af318`, predates the header-stamp change and is not this artifact.

| Item | Value |
| --- | --- |
| File | `target/release/realityos-shadow.exe` |
| Bytes | 3527168 |
| SHA-256 | `259c140c9ee2090b0542beab8886ead705920907efce2150fcaa8f01a0620b0e` |

A copy of that file was extracted from the local v0.1.0 Windows archive outside this repository. `version` printed `realityos-shadow 0.1.0` and exited 0. `inspect` of `examples/shadow-hold/sim-21006/trace.mcap` exited 0. The same binary's DualArx evidence hashes are in `examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md`.

## Published release

GitHub Release `v0.1.0` is public: https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0

The tag points at `aec49bb17b58175fa5482ebe3aa3a54c833673ce`. The loose assets are the Windows, Linux glibc, and Linux musl binaries in the tables above, plus `SHA256SUMS.txt`, `LICENSE`, and `INSTALL.txt`. Uploaded sizes were 3527168, 4960744, and 4531104 bytes. A download of those three executables matched those sizes and hashes. The downloaded Windows executable printed `realityos-shadow 0.1.0` and exited 0. `public_release` is true for that binary release. It is not a customer evaluation, a sent message, or a payment. The release notes in the tag body are the same text as `examples/shadow-hold/external/RELEASE_v0.1.0.md`.

The same release also has the three platform archives and `ARCHIVE_SHA256SUMS.txt`. A second download matched these hashes:

| Archive | Bytes | SHA-256 |
| --- | ---: | --- |
| `realityos-shadow-0.1.0-windows-x86_64.zip` | 1378503 | `59576bbbdbc9c3e44abe05581a0067e699f186f4622e373b3a5a0b68d67a566e` |
| `realityos-shadow-0.1.0-linux-x86_64-glibc.tar.gz` | 2040228 | `8030c36b5a0474f65507815b792d3b17a1bc6d341ca89706e037caec181f26cd` |
| `realityos-shadow-0.1.0-linux-x86_64-musl.tar.gz` | 1926951 | `eef9ef076f2d7091ab8de61a1344de912b0059e2a5170e609f2ffbabb32a041f` |

Each archive contains the executable, MIT license, third-party notices, install notes, a quick start, an example config, and the synthetic demo. `RELEASE_STATUS.txt` inside the Windows zip still says `public_release: false`. That line was written when the zip was packed, before the tag existed. The GitHub Release is the public release. The zip was not rebuilt after the tag, so its checksum stays the one above.

A clean extract of the downloaded Windows zip, outside this repository, took 138 ms. On that copy, `version` took 1735 ms and exited 0, `inspect` of `example/sim-21006.mcap` took 87 ms and exited 0, the observe check took 107 ms and exited 0, the effort check took 95 ms and exited 3, and compare took 117 ms and exited 3. The evidence hashes were `6c85bdde956e037c431421492405015c481db91d3ca76a6afc40ec869cd8648b`, `0d1e47d56880915677d090e0743f3f76b62b6058ccb3294c57d5df59eeef3eac`, and `9d0bce8168c55e46c6c6c794ea26c09ef443d4407c4eadb703041cb3f244417c`. `version` was the first process start for that copy. An earlier extract of the same zip, when the executable was already warm, recorded `version` at 281 ms and first useful output at 318 ms. Both runs are under five minutes. Neither includes download time.

The downloaded glibc archive was extracted inside Ubuntu 24.04. `ldd` showed `libgcc_s.so.1`, `libc.so.6`, and `/lib64/ld-linux-x86-64.so.2`. `version` printed `realityos-shadow 0.1.0` and exited 0. The observe check exited 0, and the effort and compare checks exited 3. The three evidence hashes matched the Windows run above. The tool's own timer reported `wall_ms=0` on these one-sample files, which is that timer's 1 ms floor.

The downloaded musl archive was extracted in the same Ubuntu 24.04 container. The executable was 4531104 bytes, SHA-256 `d33a9ecce38c592be215030361ad6ab938039ca1d339b5745f153b215197a6f3`. `version` printed `realityos-shadow 0.1.0` and exited 0. The observe check exited 0, and the effort and compare checks exited 3. The three evidence hashes matched the Windows and glibc runs.

The executable includes the Rust standard library and the crates it was linked with. It is not a claim of zero dependencies, and it is not a 5 MB binary.

`cargo tree -p realityos-verify --edges normal --depth 1` lists the direct dependencies: the in-repo Reality OS crates, plus `hex` 0.4.3, `rand` 0.8.8, `rayon` 1.12.0, `serde` 1.0.229, `serde_json` 1.0.151, `serde_yaml` 0.9.34, `sha2` 0.10.9, and `thiserror` 2.0.20. `realityos-ros2` depends on `mcap` 0.24.0 with its `zstd` and `lz4` features. Those compression crates are transitive. The repository license is MIT. Third-party crates keep the licenses in their own crates.

The default WSL distro, `docker-desktop-data`, cannot mount `C:\`. The `docker-desktop` distro can. Rust 1.95.0 is installed there for `x86_64-unknown-linux-musl`. The v0.1.0 musl rebuild used `CARGO_TARGET_DIR=/tmp/shadow-linux-aec49bb` so it did not write the Windows `target` directory.

The musl binary for this commit was rebuilt with `CARGO_TARGET_DIR=/tmp/shadow-linux-aec49bb`. An earlier file, `artifacts/external/realityos-shadow-linux`, 4506336 bytes, SHA-256 `27c5804d8633dda603ab033be87a35c5f31cb15b82cc1dc3824c0bfcb6051549`, is not that rebuild.

| Item | Value |
| --- | --- |
| Commit | `aec49bb17b58175fa5482ebe3aa3a54c833673ce` |
| Bytes | 4531104 |
| SHA-256 | `d33a9ecce38c592be215030361ad6ab938039ca1d339b5745f153b215197a6f3` |
| Host | rustc 1.95.0, `x86_64-unknown-linux-musl` |

`version` and `inspect` of the synthetic bag exited 0 on that distro and again on Ubuntu 24.04. The glibc executable is separate. It was built by GitHub Actions run 46162916169 on ubuntu-latest with rustc 1.95.0. Uncompressed size 4960744 bytes, SHA-256 `9ddbd8a738d7fffe7ec19d7c7406d2924540492dabd831a2a417a1978b3426ca`. On Ubuntu 24.04 it links `libc.so.6` and `libgcc_s.so.1`. The uploaded Actions zip is 2039791 bytes and is not the executable size. Windows, glibc, and musl produced the same DualArx evidence hashes.

Later Actions uploads of the same artifact name are rebuilds, and they are not the v0.1.0 glibc file. Run 46174520323 on `f28babe` produced 4960744 bytes, SHA-256 `0a3c99faacbfda2aafc5d52b6e9043c137d6a67cad84246bde32b99ff07015d5`. Run 46178037793 on `6575d31` produced 4960824 bytes, SHA-256 `e7e590ce97636ccda334ea3c70f5c720a6a20e82fee0438bb398961c69ccc1bf`, and its artifact zip is 2039928 bytes. Run 46181549865 on `fe54b6f` changed no Rust sources and still produced 4960824 bytes, SHA-256 `b33279221b956886e5816f4d2ca7f447ff0927217e4c8a7f1b33b6912555e4c9`, artifact zip 2039933 bytes. The v0.1.0 archive stays the file from run 46162916169.

## Local package

`examples/shadow-hold/package-shadow-release.ps1` copies the Windows release binary, the musl binary when it is already in `artifacts/external`, `LICENSE`, `INSTALL.txt`, and `SHA256SUMS.txt` into `dist/realityos-shadow-0.1.0`. `RELEASE_STATUS.txt` in that directory says `public_release: false`. The script does not upload the directory.

## Install

Windows, from a clone of this repository, Rust 1.80 or newer:

```
cargo build --release -p realityos-verify --bin realityos-shadow
target\release\realityos-shadow.exe version
```

Linux musl for this commit used the `docker-desktop` WSL distro, rustc 1.95.0, and `CARGO_TARGET_DIR=/tmp/shadow-linux-aec49bb`. The glibc binary above came from Actions, not from a local glibc compile. The same command on a glibc system is:

```
cargo build --release -p realityos-verify --bin realityos-shadow
./target/release/realityos-shadow version
```

That glibc command was not run here.

## Example config and sample

- Config: `examples/shadow-hold/external/folding_dual_arx_r5a.config.json`
- Committed synthetic bag: `examples/shadow-hold/sim-21006/trace.mcap`
- The 152 MB DualArx episode is Apache-2.0 on Hugging Face and is not committed. Its SHA-256 is in `examples/shadow-hold/external/AUDITING_A_152MB_RECORDING.md`.

## CI

`.github/workflows/shadow-data-check.yml` runs `cargo test -p realityos-verify --lib regression::`. Exit 5 from `realityos-shadow --strict` is an unfinished check. A job that ignores that status treats an incomplete check as success.

## License

The repository license is MIT. Recordings keep their own licenses. The Festo PDF used for one local limit is Festo's document; hashing it for a local check does not relicense it for other customers.

## Limits

The tool reads recordings. It does not command a robot, admit a machine, or certify a safety function. Image payloads are not decoded. A header-log difference is not sensor latency unless a clock model is configured, and this build does not invent that model.
