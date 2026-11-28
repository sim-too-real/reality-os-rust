#!/bin/sh
set -eu
. "$HOME/.cargo/env"
cd /mnt/host/c/projects/reality-os-rust
rustc -V
export CARGO_TARGET_DIR=/tmp/shadow-linux
cargo build --release -p realityos-verify --bin realityos-shadow
bin="$CARGO_TARGET_DIR/release/realityos-shadow"
ls -l "$bin"
sha256sum "$bin"
"$bin" version
"$bin" inspect /mnt/host/c/projects/reality-os-rust/examples/shadow-hold/sim-21006/trace.mcap --out /tmp/shadow-linux-inspect
echo INSPECT_EXIT:$?
