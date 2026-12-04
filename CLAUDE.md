# CLAUDE.md: standing practices for murmur (murmur.dance)

Owner: Scott Friedman. License: Apache-2.0, "Copyright 2026 Scott Friedman" (never MIT). Public repo, warts included:
failures, misses and wrong turns go in `BUILDLOG.md` and the blog, not around them.

## Read first, every session
1. Tail of `BUILDLOG.md` (state, open items), `docs/EXPERIMENTS.md` (pass lines + status), then this file.
2. `git fetch`, and state the fetch time in the session report (the test guard reads local refs).

## Rules
1. **Scott decides** scope, version numbers, releases, names, what the project is for, and when anything is DONE.
   Report state and outcomes; never declare work or a milestone finished. Anything else that depends on his intent
   comes to him as "decided unless you object", with the decision recorded in `BUILDLOG.md`.
2. **Solve, don't stall.** If tooling or an instrument we own blocks the path, fix it and continue. Do not ask Scott to
   decide things he lacks domain context for (control theory, DSP, prop aerodynamics): decide from the project's state
   and record it. Do not dress a shortfall as a virtue.
3. **A number or identifier not obtained from a command in this session is a guess wearing a citation.** SHAs, issue and
   PR numbers, counts, run IDs, versions, file sizes: run the command, quote it. Counts are not table row counts.
4. **Pass lines are pre-registered.** They live in `docs/EXPERIMENTS.md` and in `crates/*/tests/*.rs`, written BEFORE the
   measurement. Never loosen a pass line or edit an inherited acceptance test to make a result pass; the hook enforces
   this for `crates/*/tests/*.rs`. Inline `#[cfg(test)]` unit tests are NOT hook-guarded: treat them the same by
   discipline and say so when you touch one. A changed pass line is its own commit with the reason and the data.
5. **Every result states its domain.** Label each measurement `ideal-state sim`, `estimated-state sim`, `bench`, or
   `flight`. A sim number never stands in for a hardware number. Say what a check does NOT cover next to what it does.
6. **Provenance on every measurement:** commit SHA, clean/dirty tree, seed, parameter set, binary or toolchain version,
   printed in the same output as the number. Provenance buys detection, not prevention: check it.
7. **Probe both directions, and make the probe capable of observing the outcome.** A guard or test that can only pass
   proves nothing. Say how a failure would register before you run the probe. Fail-closed on missing inputs.
8. **A green check proves what it checks.** CI green is bound to the head SHA you are claiming (`gh pr view --json
   headRefOid` vs the run's `headSha`), every job and step, none skipped; after a merge, re-run on the merge commit.
9. **Forecast before non-trivial units:** write the predicted failures, including at least one about the author
   (you), then score the forecast afterward in the same place. Misses are findings. Keep it to a few lines.
10. **Commit in small increments before probing or experimenting.** No `git checkout --`, `reset --hard`, or `clean`
    over uncommitted work. Scratch lives in `/tmp` or a scratch dir, never in the tree.
11. **Placeholders are labelled.** Any simulator or airframe parameter not measured on hardware is marked PLACEHOLDER
    in code and in the report until a measurement replaces it. Fixtures a real verifier would accept are a defect.
12. **Hardware safety.** Never write code or commands that arm motors or fly hardware unless Scott is present and has
    asked; throw/arming/failsafe logic is exercised in the simulator first. No test depends on a human being near a prop.
13. **Ceremony drift is a failure mode.** Reports are short (one page). A new rule needs a second instance or a measured
    consequence, not one anecdote. No meta-programs, ledgers or apparatus that do not serve an experiment.
14. **Tooling:** Rust (stable, `no_std` core, f32), Python only via `uv`. AWS instances via `truffle`/`spawn`. Never put
    AWS account numbers, keys or credentials in the repo, issues or PRs. Unattended pushes depend on his 1Password SSH
    agent; if a push is refused, stop and say so.
15. **Issues:** file findings you do not fix, unmilestoned by default (a milestone is a prediction; Scott sets them).
    Check what a PR body will close (`closingIssuesReferences`) before opening it.

## Layout
`crates/core` no_std flight logic (same code in sim and firmware) · `crates/sim` simulator + acceptance tests ·
`docs/EXPERIMENTS.md` experiments and pass lines · `docs/sessions/NN.md` one-page session reports · `BUILDLOG.md`
dated log · `scripts/hooks/guard-tests.sh` the test guard.

## Blog posts
murmur.dance (repo murmur-dance/murmur.dance), not this repo, owns the blog.
1. Read https://github.com/murmur-dance/murmur.dance/blob/main/editorial/AUTHOR_BRIEF.md. It sets the voice
   (first person, signed by Scott, warts included), the ten required sections and the 2,000-word prose cap.
2. In a throwaway clone of murmur.dance (never a shared working tree), branch `blog-<short-slug>`, copy
   `editorial/_template.md` to `content/blog/<YYYY-MM-DD>-<short-slug>.md`, and run `scripts/check-posts.sh`.
3. Open a PR against murmur-dance/murmur.dance titled `blog: <title>`. Do not merge it or apply `ready-to-publish`:
   Scott approves with that label, and `publish.yml` publishes at most one post every two days.

## Session end checklist
Tests + clippy + `cargo build -p murmur-core --target thumbv7em-none-eabihf` green; `BUILDLOG.md` entry; one-page
`docs/sessions/NN.md` (state, numbers with provenance, forecast scored, what is NOT shown, next); open or extend
the arc's post PR in murmur.dance (editorial/PROMPTS.md §2) when an arc reaches a result; tree clean.
