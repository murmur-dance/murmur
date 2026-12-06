#!/usr/bin/env bash
# Builds what the identity check and the site need (#57), from the repository root:
#   <out>/murmur-sim-<sha>.wasm      the published build (cdylib, wasm32-unknown-unknown, release, --locked)
#   <out>/probe.wasm                 the same with --features probe (the blind-check twin; never published)
#   <out>/trace                      the native driver (bin/trace.rs)
#   <out>/murmur-sim-<sha>.wasm.sha256, <out>/ABI.md, <out>/BUILD.txt
# Paths are remapped so the .wasm does not depend on where the checkout or the cargo home is.
# Usage: crates/wasm/check/build.sh <out>
set -euo pipefail
out=${1:?usage: build.sh <out>}
root=$(git rev-parse --show-toplevel)
cd "$root"
sha=$(git rev-parse HEAD)
tree=$([ -z "$(git status --porcelain)" ] && echo clean || echo dirty)
t=${CARGO_TARGET_DIR:-$root/target}
# CARGO_ENCODED_RUSTFLAGS (0x1f-separated), not RUSTFLAGS: a checkout path with a space would split RUSTFLAGS.
unset RUSTFLAGS
export CARGO_ENCODED_RUSTFLAGS="--remap-path-prefix=$root=/murmur"$'\x1f'"--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo"
w=(--locked --release -p murmur-wasm --lib --target wasm32-unknown-unknown)
cargo build "${w[@]}" --target-dir "$t/wasm"
cargo build "${w[@]}" --features probe --target-dir "$t/wasm-probe"
cargo build --locked --release -p murmur-wasm --bin trace --target-dir "$t/wasm-native"
mkdir -p "$out"
cp "$t/wasm/wasm32-unknown-unknown/release/murmur_wasm.wasm" "$out/murmur-sim-$sha.wasm"
cp "$t/wasm-probe/wasm32-unknown-unknown/release/murmur_wasm.wasm" "$out/probe.wasm"
cp "$t/wasm-native/release/trace" "$out/trace"
cp crates/wasm/README.md "$out/ABI.md"
(cd "$out" && { command -v sha256sum >/dev/null && sha256sum "murmur-sim-$sha.wasm" || shasum -a 256 "murmur-sim-$sha.wasm"; } > "murmur-sim-$sha.wasm.sha256")
{
  echo "commit $sha (tree $tree)"
  echo "$(rustc -V) | $(cargo -V)"
  echo "rustflags $(printf %s "$CARGO_ENCODED_RUSTFLAGS" | tr '\037' ' ')"
  echo "size $(wc -c < "$out/murmur-sim-$sha.wasm") bytes"
  cat "$out/murmur-sim-$sha.wasm.sha256"
} > "$out/BUILD.txt"
cat "$out/BUILD.txt"
