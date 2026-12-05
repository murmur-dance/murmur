#!/usr/bin/env bash
# The identity check (#57), from the repository root, on what build.sh put in <out>. Tolerance, stated before it was
# first measured (docs/sessions/22.md): none. Every f32 of the state row, before the first step and after every step,
# must be bit-equal between the native and the wasm build, for the same calls.
#   (a) Each case: native == wasm, else FAIL.
#   (b) Blind check, knobs: native with the rate gain changed for the last step only (key 22, roll/pitch rate P, 25 -> 26)
#       against wasm without. Must differ, else FAIL: the check could not see a one-step change.
#   (c) Blind check, code: the probe build (one bit of one motor push flipped in the row after step 10,000) against
#       native. Must differ, and only in that one line, else FAIL.
# Usage: crates/wasm/check/identity.sh <out>
set -euo pipefail
out=${1:?usage: identity.sh <out>}
root=$(git rev-parse --show-toplevel)
wasm=$(ls "$out"/murmur-sim-*.wasm)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fail=0
node --version
native() { "$out/trace" "$@"; }
web() { node "$root/crates/wasm/check/trace.mjs" "$1" "${@:2}"; }

cases=(
  "1 7 20000"
  "1 7 20000 4=1"
  "1 7 20000 13=2 11=1"
  "2 42 8000"
  "2 42 8000 1=17 3=0.05"
  "2 42 8000 1=3 4=1"
)
for c in "${cases[@]}"; do
  # shellcheck disable=SC2086
  native $c > "$tmp/n"
  # shellcheck disable=SC2086
  web "$wasm" $c > "$tmp/w"
  rows=$(($(wc -l < "$tmp/n") - 2))
  if cmp -s "$tmp/n" "$tmp/w"; then
    echo "(a) case '$c': $rows rows, bit-equal: PASS"
  else
    echo "(a) case '$c': DIFFERS: FAIL. First differing lines:"
    diff "$tmp/n" "$tmp/w" | head -6 | cut -c1-160 || true
    fail=1
  fi
done

native 1 7 20000 @19999:22=26 > "$tmp/n"
web "$wasm" 1 7 20000 > "$tmp/w"
d=$(diff "$tmp/n" "$tmp/w" | grep "^< [0-9]" | cut -d" " -f2 | tr "\n" " " || true)
if [ "$d" = "20000 " ]; then
  echo "(b) one-step gain change on the native side: differs in row 20000 only: PASS"
else
  echo "(b) one-step gain change on the native side: differing rows '$d', want '20000 ': FAIL (the check is blind)"
  fail=1
fi

native 1 7 20000 > "$tmp/n"
web "$out/probe.wasm" 1 7 20000 > "$tmp/w"
d=$(diff "$tmp/n" "$tmp/w" | grep "^<" | cut -d" " -f2 | tr "\n" " " || true)
if [ "$d" = "10000 " ]; then
  echo "(c) probe build: differs in row 10000 only: PASS"
else
  echo "(c) probe build: differing rows '$d', want '10000 ': FAIL"
  fail=1
fi

imports=$(node -e "const m=new WebAssembly.Module(require('fs').readFileSync(process.argv[1]));console.log(WebAssembly.Module.imports(m).length+' imports, '+WebAssembly.Module.exports(m).map(x=>x.name).join(' '))" "$wasm")
echo "wasm: $imports"
if [ "$fail" -ne 0 ]; then
  echo "identity check: FAIL"
  exit 1
fi
echo "identity check: PASS"
