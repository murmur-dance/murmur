#!/usr/bin/env bash
# PreToolUse guard: refuse edits to acceptance tests that already exist on a trusted ref.
# Question asked: "was this file inherited from main?" (not "does it exist" or "is it tracked").
# Union of refs, fail-closed: refuse if the path exists on ANY of main, origin/main, origin/HEAD's
# target, or the branch upstream; refuse if NONE of those refs resolve; refuse if not in a repo.
# Residual hole (stated): a test added to the true remote since the last `git fetch` is invisible.
# Freshness is the session's job: fetch once at session start and state the time in the report.
# Guarded: crates/*/tests/*.rs. NOT guarded: inline #[cfg(test)] modules under src/ (see CLAUDE.md rule 4).
set -u
input="$(cat)"
path="$(printf '%s' "$input" | python3 -I -c 'import sys,json
try:
    d=json.load(sys.stdin); print(d.get("tool_input",{}).get("file_path",""))
except Exception:
    print("")')"
[ -z "$path" ] && exit 0
case "$path" in
  */tests/*.rs|tests/*.rs) ;;
  *) exit 0 ;;
esac
# nearest existing ancestor directory (the file may not exist yet)
dir="$(dirname "$path")"
while [ ! -d "$dir" ] && [ "$dir" != "/" ]; do dir="$(dirname "$dir")"; done
root="$(git -C "$dir" rev-parse --show-toplevel 2>/dev/null)" || {
  echo "guard-tests: $path is a test file outside any git repo; refusing (fail closed)." >&2; exit 2; }
real_root="$(cd "$root" && pwd -P)"
# repo-relative path, correct even when the file's directory does not exist on this branch
rel="$(python3 -I -c 'import os,sys
p=os.path.abspath(sys.argv[1]); root=sys.argv[2]
a=p
while not os.path.isdir(a) and a!="/": a=os.path.dirname(a)
full=os.path.join(os.path.realpath(a), os.path.relpath(p,a))
print(os.path.relpath(os.path.normpath(full), root))' "$path" "$real_root")"
refs="main origin/main"
sym="$(git -C "$root" symbolic-ref -q refs/remotes/origin/HEAD 2>/dev/null)" && refs="$refs ${sym#refs/remotes/}"
up="$(git -C "$root" rev-parse --abbrev-ref '@{upstream}' 2>/dev/null)" && refs="$refs $up"
resolved=0
for r in $refs; do
  git -C "$root" rev-parse --verify -q "$r^{commit}" >/dev/null 2>&1 || continue
  resolved=$((resolved+1))
  if git -C "$root" cat-file -e "$r:$rel" 2>/dev/null; then
    echo "guard-tests: $rel exists on $r (inherited). Acceptance tests are not edited to make a change pass." >&2
    echo "If the test is wrong, say so in the report and ask Scott; if you need a new test, add a NEW file." >&2
    exit 2
  fi
done
if [ "$resolved" -eq 0 ]; then
  echo "guard-tests: none of [$refs] resolve in $root; refusing (fail closed)." >&2; exit 2
fi
exit 0
