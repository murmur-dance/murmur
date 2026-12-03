# Claude Code kickoff prompt, session 01

Paste everything below the line into Claude Code, run from the repo root.

---

You are working on murmur (murmur.dance): an indoor micro-drone ecosystem built from COTS parts and 3D-printed frames,
with a from-scratch flight controller. Read CLAUDE.md now and follow it; those are my standing project practices. Then
read the tail of BUILDLOG.md and docs/EXPERIMENTS.md. Scott decides when anything is done; report state, don't declare it.

Context: the repo is a scaffold. `crates/core` is no_std flight logic (position/attitude/rate controllers, mixer,
failsafe); `crates/sim` is a rigid-body simulator running the same core code, with acceptance tests and a hand-throw
Monte Carlo (`cargo run --release -p murmur-sim --bin throw`). Everything so far is ideal-state simulation with
PLACEHOLDER airframe numbers. No hardware exists yet. Requirements: show flight, autonomous swarm, reactive dance with a
human, hand-thrown launch that recovers into formation, lit up, stackable, quiet. Nothing in this session touches hardware.

Session 01 has three parts, in order.

**A. Set up the repo and the guard.**
1. If this directory is not a git repo, `git init -b main`, commit the scaffold in logical increments. The remote is
   `git@github.com:murmur-dance/murmur.git`. If that repo exists and is empty, push main. If it does not exist or the
   push is refused, STOP this part and tell me; do not create orgs or repos.
2. Confirm CI is green bound to the head SHA (rule 8): every job and step, none skipped. Quote the run ID and SHA from
   commands. The CI includes a bare-metal `thumbv7em-none-eabihf` build of murmur-core; if CI cannot run it, fix CI.
3. The PreToolUse hook (scripts/hooks/guard-tests.sh, wired in .claude/settings.json) snapshots at session start. Probe
   it LIVE in both directions per rule 7. Note that the Edit tool validates old_string before the hook fires, so use an
   old_string that exists in the file and a marker replacement, so a refusal and an allowed edit are each observable
   (git status / grep). Probes: an inherited test file (expect refusal), a new test file (expect allowed), a non-test
   file (expect allowed). Report the three results. If the live hook disagrees with the direct-invocation tests, fix the
   hook and say what was wrong.

**B. The slice: attitude estimation, and what it does to throw recovery.**
Open question: the throw Monte Carlo fed the controller true state. During free fall an accelerometer reads about
zero, so it gives no gravity reference, and attitude must come from gyro integration alone until thrust returns. How
much does that cost?
1. Add to `crates/core` (no_std, f32) an attitude estimator (a Mahony or complementary filter is fine; choose and record
   why) that uses gyro + accelerometer and ignores the accelerometer when its magnitude is far from 1 g.
2. In `crates/sim`, add an IMU model: gyro bias and noise, accelerometer noise and the specific-force physics
   (free fall reads ~0, thrust reads thrust/mass). All parameters PLACEHOLDER until measured on a real IMU.
3. BEFORE running anything, write the registration into docs/EXPERIMENTS.md as new rows (E9-sim-est): the question, the
   metric (throw success rate and median/p95 altitude lost per arm delay, same 300-throw protocol and seeds as E9-sim),
   gyro-bias conditions (e.g. 0.01, 0.05, 0.2 rad/s), your predicted direction and rough size, and a pass line. Commit
   that registration first. The domain label is "estimated-attitude, ideal-position sim".
4. Run it, with provenance in the output. Report against the registration, including where you were wrong. Do not
   adjust the pass line after seeing data. If the result says the plan needs a change (for example a minimum
   gyro-bias spec, a different arm timing, or a different throw-detection approach), say so and recommend it as
   decided-unless-I-object.
5. Keep the existing acceptance tests passing and untouched; add new tests in new files.

**C. Close the session.**
Follow the session end checklist in CLAUDE.md: BUILDLOG.md entry, a one-page docs/sessions/01.md from the template with
the forecast scored (at least one predicted failure about you), a draft blog post (blog/03-*.md) if there was a finding,
tree clean, and a short summary to me: what changed, the numbers with their domain labels, what is NOT shown, anything
you filed, anything you decided that I may want to overrule. Stop after C; do not start the next slice.

Forecast now, before starting: a few lines on what you expect to go wrong, including at least one failure about
yourself rather than the system.
