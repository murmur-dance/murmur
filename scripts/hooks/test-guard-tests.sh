#!/usr/bin/env bash
# Direct-invocation test of guard-tests.sh in both directions, against a throwaway repo so the result
# does not depend on the checkout's refs. Exit 0 only if every case gets the expected exit code.
# This does NOT show the hook is wired into a live Claude Code session; probe that live (CLAUDE.md rule 7).
set -u
hook="$(cd "$(dirname "$0")" && pwd)/guard-tests.sh"
scratch="$(mktemp -d "${TMPDIR:-/tmp}/guard-test.XXXXXX")"
trap 'rm -rf "$scratch"' EXIT
repo="$scratch/repo"
mkdir -p "$repo/crates/x/tests" "$repo/crates/x/src"
git -C "$repo" init -q -b main
echo '#[test] fn t() {}' > "$repo/crates/x/tests/acc.rs"
echo '' > "$repo/crates/x/src/lib.rs"
git -C "$repo" add -A
git -C "$repo" -c user.name=t -c user.email=t@t -c commit.gpgsign=false commit -q -m init
# a PATH that has everything the hook needs except python3
nopy="$scratch/nopy"; mkdir -p "$nopy"
for b in bash cat dirname git tr env; do ln -s "$(command -v "$b")" "$nopy/$b"; done

fail=0
check() { # expected_rc label json [PATH]
  local want="$1" label="$2" json="$3" p="${4:-$PATH}" got
  printf '%s' "$json" | PATH="$p" "$hook" >/dev/null 2>"$scratch/err"; got=$?
  if [ "$got" -eq "$want" ]; then echo "ok   rc=$got $label"; else
    echo "FAIL rc=$got want=$want $label :: $(head -1 "$scratch/err")"; fail=1; fi
}
fp() { printf '{"tool_name":"Edit","tool_input":{"file_path":"%s"}}' "$1"; }

check 2 "inherited test refused"              "$(fp "$repo/crates/x/tests/acc.rs")"
check 2 "inherited test, case-variant dir"    "$(fp "$repo/crates/x/TESTS/acc.rs")"
check 2 "inherited test, case-variant file"   "$(fp "$repo/crates/x/tests/ACC.rs")"
check 2 "inherited test via ../ path"         "$(fp "$repo/crates/x/../x/tests/acc.rs")"
check 0 "new test file allowed"               "$(fp "$repo/crates/x/tests/new.rs")"
check 0 "new test in new dir allowed"         "$(fp "$repo/crates/y/tests/new.rs")"
check 0 "non-test file allowed"               "$(fp "$repo/crates/x/src/lib.rs")"
check 2 "malformed JSON refused"              "not json"
check 2 "missing file_path refused"           '{"tool_input":{}}'
check 2 "no python3 refused"                  "$(fp "$repo/crates/x/tests/acc.rs")" "$nopy"
check 2 "test file outside any repo refused"  "$(fp "$scratch/elsewhere/tests/a.rs")"
git -C "$repo" branch -q -m main other   # no trusted ref resolves now
check 2 "no trusted ref resolves, refused"    "$(fp "$repo/crates/x/tests/new.rs")"
exit "$fail"
