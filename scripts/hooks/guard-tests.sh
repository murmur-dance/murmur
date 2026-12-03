#!/usr/bin/env bash
# PreToolUse guard: refuse edits to acceptance tests that already exist on a trusted ref.
# Question asked: "was this file inherited from main?" (not "does it exist" or "is it tracked").
# Union of refs, fail-closed: refuse if the path exists on ANY of main, origin/main, origin/HEAD's
# target, or the branch upstream; refuse if NONE of those refs resolve; refuse if not in a repo.
# Fail-closed on missing inputs: no python3, unparseable hook JSON, or no tool_input.file_path.
# Paths compare case-insensitively: macOS APFS is case-insensitive, so crates/sim/TESTS/Acceptance.rs
# opens the inherited crates/sim/tests/acceptance.rs (session 01 found both holes by direct invocation).
# Residual holes (stated): a test added to the true remote since the last `git fetch` is invisible;
# edits made through Bash (sed -i, redirection, mv) never reach this hook; it only runs when Claude Code
# was started in the repo root (that is where .claude/settings.json is read, once, at session start).
# Freshness is the session's job: fetch once at session start and state the time in the report.
# Guarded: crates/*/tests/*.rs. NOT guarded: inline #[cfg(test)] modules under src/ (see CLAUDE.md rule 4).
# Tested in both directions by scripts/hooks/test-guard-tests.sh (run in CI).
set -u -o pipefail
deny() { echo "guard-tests: $*" >&2; exit 2; }
command -v python3 >/dev/null 2>&1 || deny "python3 not found, cannot read the tool input; refusing (fail closed)."
input="$(cat)"
path="$(printf '%s' "$input" | python3 -I -c 'import sys,json
p=json.load(sys.stdin)["tool_input"]["file_path"]
assert isinstance(p,str) and p
print(p)' 2>/dev/null)" || deny "no tool_input.file_path in the hook input; refusing (fail closed)."
lc="$(printf '%s' "$path" | tr '[:upper:]' '[:lower:]')"
case "$lc" in
  */tests/*.rs|tests/*.rs) ;;
  *) exit 0 ;;
esac
# nearest existing ancestor directory (the file may not exist yet)
dir="$(dirname "$path")"
while [ ! -d "$dir" ] && [ "$dir" != "/" ]; do dir="$(dirname "$dir")"; done
root="$(git -C "$dir" rev-parse --show-toplevel 2>/dev/null)" ||
  deny "$path is a test file outside any git repo; refusing (fail closed)."
real_root="$(cd "$root" && pwd -P)" || deny "cannot resolve repo root $root; refusing (fail closed)."
# repo-relative path, correct even when the file's directory does not exist on this branch
rel="$(python3 -I -c 'import os,sys
p=os.path.abspath(sys.argv[1]); root=sys.argv[2]
a=p
while not os.path.isdir(a) and a!="/": a=os.path.dirname(a)
full=os.path.join(os.path.realpath(a), os.path.relpath(p,a))
print(os.path.relpath(os.path.normpath(full), root))' "$path" "$real_root")" && [ -n "$rel" ] ||
  deny "cannot compute the repo-relative path of $path; refusing (fail closed)."
refs="main origin/main"
sym="$(git -C "$root" symbolic-ref -q refs/remotes/origin/HEAD 2>/dev/null)" && refs="$refs ${sym#refs/remotes/}"
up="$(git -C "$root" rev-parse --abbrev-ref '@{upstream}' 2>/dev/null)" && refs="$refs $up"
resolved=0
for r in $refs; do
  git -C "$root" rev-parse --verify -q "$r^{commit}" >/dev/null 2>&1 || continue
  resolved=$((resolved+1))
  hit="$(git -C "$root" ls-tree -r -z --name-only "$r" | python3 -I -c 'import sys
want=sys.argv[1].casefold()
names=sys.stdin.buffer.read().decode("utf-8","surrogateescape").split("\0")
print(next((n for n in names if n.casefold()==want),""))' "$rel")" ||
    deny "cannot list $r in $root; refusing (fail closed)."
  if [ -n "$hit" ]; then
    echo "guard-tests: $hit exists on $r (inherited). Acceptance tests are not edited to make a change pass." >&2
    echo "If the test is wrong, say so in the report and ask Scott; if you need a new test, add a NEW file." >&2
    exit 2
  fi
done
[ "$resolved" -gt 0 ] || deny "none of [$refs] resolve in $root; refusing (fail closed)."
exit 0
