# Build log

Newest at the bottom. Failures stay in.

## 2026-12-03: scaffold, first sim, first wart

- Workspace: `murmur-core` (`no_std`, f32, `libm`) and `murmur-sim`. Controllers: position PID ->
  quaternion attitude P -> rate PI (inertia-scaled) -> X-quad mixer with attitude priority on
  saturation. Failsafe is a pure function (kill / land / continue).
- Tests: 9 unit tests in core (rotation round trip, axes-to-quaternion, mixer inverts allocation,
  saturation stays in range, failsafe cases); 3 acceptance tests in sim.
- First sim run (ideal state, no estimator): hover from the ground to 1 m.
  Takeoff overshoot **18.6%** (z peak 1.186 m), took 6.7 s to settle within 2 cm.
  Cause: the position integrator wound up while the drone sat on the ground waiting to leave it.
- Fix: integrate only when position error norm < 0.3 m. After: overshoot **3.1%** (z peak 1.031 m),
  settle 3.7 s. 1 m x-step plus a 1 s, 0.03 N gust: peak x 1.154 m, 1.6 cm RMS in the last 5 s
  (was 1.288 m peak, 2.3 cm RMS before the fix).
- Not yet true: anything about real flight. Estimator, sensor delay, ESC behavior and the
  placeholder airframe numbers (see `docs/EXPERIMENTS.md`) are all unmodeled or guessed.
- Next: sensor models (gyro/accel bias, flow, ToF with latency) and an EKF in `murmur-core`, tested in
  sim against truth; in parallel, weigh and print the first frame and put one motor on a scale.

## 2026-12-03 (later): throw recovery in sim, and a panic the Monte Carlo found

- New requirements from Scott: show flights, autonomous swarm, reactive dance with a human, hand-thrown
  launches that recover into formation, stackable and compact, as quiet as possible (own props).
- Added `run_from` (arbitrary initial state, motors off until an arm delay, tilt-kill suspended for 2 s
  after arming) and `bin/throw.rs`: 300 random throws per arm delay, release at 2.0 m, spin up to
  8 rad/s, speed up to 3 m/s, ideal state feedback, gyro noise 0.05 rad/s.
- First run **panicked** in the mixer: `clamp(min, max)` with min a rounding hair above max when the
  differential span equals max thrust. Fixed by ordering the bounds first; added a regression test.
  Found only because the Monte Carlo drove the mixer to its limits; the hover tests never did.
- Results (success = no ground contact and < 10 cm RMS over the last 2 s):

  | arm delay | success | median altitude lost | p95 | crashes |
  |---|---|---|---|---|
  | 50 ms | 99.7% | 0.57 m | 1.08 m | 1 |
  | 100 ms | 99.3% | 0.67 m | 1.26 m | 2 |
  | 150 ms | 97.7% | 0.83 m | 1.64 m | 7 |
  | 200 ms | 94.3% | 1.05 m | 2.00 m | 17 |
  | 300 ms | 67.0% | 1.65 m | 2.00 m | 99 |

- Reading: the budget is time. Every 50 ms of detect-and-spin-up delay costs roughly 0.15-0.25 m of
  median altitude. Design target: throw detect + motor arm + spin-up under 150 ms, release height
  at least 1.7 m for p95 margin. Failsafe finding: the normal "flipped over -> kill" rule must be
  suspended in a throw window, so the failsafe needs a throw mode (now modeled in the sim).
- Not yet true: ideal state means no estimator lag and no Lighthouse dropouts during the tumble;
  motors spin up as a first-order 20 ms lag, not measured; no ESC latency; arm delay is an input, not
  a throw detector. All of those are open.

## 2026-12-03 (session 01): repo, guard fixes, attitude estimator, and a failed pass line

- Repo: `git init`, scaffold in 6 signed commits, `murmur-dance/murmur` created public (Scott's call; KICKOFF said
  stop if absent) and pushed. Version 0.1.0 (Scott's call). First CI run failed for real: `cargo run -p murmur-sim`
  was ambiguous once `bin/throw.rs` existed (README command broken too); fixed with `default-run`.
- Guard: direct invocation found 5 fail-open inputs (no python3, malformed JSON, missing `file_path`, two case
  variants that open the inherited file on case-insensitive APFS). Fixed, plus `scripts/hooks/test-guard-tests.sh`
  (12 cases, both directions, in CI; fails 5/12 on the old hook). The live probe did not happen: this session was
  launched in the parent directory, so the hook was never loaded and an edit to the inherited acceptance test went
  through (reverted). Open as #3.
- Estimator: Mahony on the quaternion (Kp 2, Ki 1, accel gate 0.15 g). Chosen over an Euler complementary filter
  (singular when a throw tumbles through inverted / 90 deg pitch) and over an EKF (no noise data to tune one; the
  position EKF comes later). IMU model in sim: specific force, gyro bias + noise, accel noise, all PLACEHOLDER.
  The true-attitude path is byte-identical to before (E1-sim CSVs and E9-sim output sha256-compared).
- E9-sim-est (estimated-attitude, ideal-position sim), registered first (c4eb79f), run at a6b6388: **FAIL**.
  150 ms arm delay: 93.3 / 93.3 / 92.3% at gyro bias 0 / 0.01 / 0.05 rad/s against >= 95%. Crashes and
  altitude lost unchanged; the extra failures are drones that never settle. At 0.2 rad/s: 41-47% at <= 200 ms.
- Why (unregistered diagnostic, 6bda172): an oracle gate restores E9-sim exactly at b <= 0.05, so the loss is
  the accelerometer gate passing thrust as gravity while the drone is still tilted (18-22% of the first second
  after arming). The 0.2 rad/s cliff is yaw: z bias alone reproduces it, roll/pitch bias alone costs nothing extra.
- Half of my ten registered predictions missed, all optimistic: <= 1 point lost at small bias (1.7-5.0), <= 2 at
  0.05 (up to 5.4) and a PASS there, 5-20 points lost at 0.2 (40-55), peak estimate error < 0.1 rad (0.16-0.23).
- Decided unless Scott objects: (1) the estimator needs a throw-mode accelerometer policy, not just a magnitude
  gate; next slice registers it as E9-sim-est2 on the same protocol and pass line (#1). (2) Gyro bias spec at
  throw time |b| <= 0.05 rad/s, by stationary calibration before pick-up; flights beyond a few seconds need a
  heading source, so E2 must deliver yaw, not only position (#2). (3) The 150 ms arm target stands: estimation did
  not change altitude lost. (4) Session work goes on a branch with a PR; Scott merges.
- Live guard probe (#3), run afterwards by a second session launched in the repo root (HEAD 7f21148, fetch
  22:02:58Z): Edit of the inherited acceptance test REFUSED (`guard-tests: ... exists on main (inherited)`); Write of
  a new tests/*.rs ALLOWED; Edit of README ALLOWED; Edit via the case variant `crates/sim/TESTS/acceptance.rs`
  REFUSED. Allowed edits reverted, tree clean (checked from this session). Not probed live: MultiEdit, Write over an
  existing inherited test, missing refs (direct-invocation test covers the last).
- Not yet true: position is still ideal; the estimator starts at true attitude at release (no in-hand convergence,
  no throw-motion phase); no vibration, accel bias or sensor latency; every IMU and airframe number is a guess.

## 2026-12-03 (session 02): throw-mode accelerometer policy, E9-sim-est2 passes in sim

- Launched in the repo root, so the guard hook was live (live probe for #3 done just before, from this session).
- Toolchain wart: Homebrew rustc 1.100.1 sits ahead of rustup in PATH and has no thumbv7em target, so the bare-metal
  build failed (E0463, no `core`). The code was fine. I put `~/.cargo/bin` first (rustup stable 1.99.1, the version
  session 01 used). `throw_est` output was identical under both compilers.
- E9-sim-est2 registered before any code (e75d117): same protocol, seeds, conditions and pass line as E9-sim-est.
  Policy: from release to arm + 2.0 s, use the accelerometer only when the magnitude gate passes and it is within
  0.10 rad of the *estimated* up; magnitude gate alone after. Both numbers inherited (oracle threshold, tilt-kill
  window). No truth inputs.
- Code (33bb4b4): `ThrowAccelPolicy` in core (`Mahony::update` untouched), `Attitude::EstimatedThrowPolicy` in sim,
  `bin/throw_est2`. Two controls (truth = E9-sim, gate = E9-sim-est) void the run before any policy row prints.
  Probes: a magnitude-only mutant fails 2 of the new tests, a reject-all mutant fails 1; wrong expected counts give
  exit 2 with no policy rows; E1-sim CSVs, the main table and `throw_est` output are byte-identical to before.
- Result, run once: **PASS.** b = 0 / 0.01 / 0.05 all give 99.7 / 99.3 / 97.7% at 50 / 100 / 150 ms, the E9-sim numbers,
  with 0 unsettled. Bad admissions in the first second after arming dropped from 18-22% of steps to 0.15-1.14%. The
  onboard policy reaches the session-01 oracle bound.
- b = 0.2 got worse: 39.0 / 38.3 / 38.3% at 50-150 ms vs 46.7 / 44.0 / 42.3% with the gate (15-30 throws broken).
  Not diagnosed; consistent with lockout (gyro-only estimate past 0.1 rad in ~0.5 s). Comment on #2.
- Prediction: the pass line and 5 more hit. Miss: bad admissions < 1% (one cell 1.14%). Not predicted: b = 0.2 worse.
- Wart: I probed the mutants with `git stash` inside a scratch worktree, and stashes are shared across worktrees, so a
  mutant diff sat in the main repo's stash list. I checked its content and dropped it. Also, `cargo test` stops at
  the first failing test binary, so I only saw the sim half of one mutant with `--no-fail-fast`.
- PR #9 (base session-01-attitude-estimation). `closingIssuesReferences` [] but checked after opening, not before.
- Filed #8: the pass depends on a correct estimate at release, which the sim hands over (no in-hand phase).
- Not yet true: in-hand/throw-motion phase and throw detection unmodeled; position ideal; no vibration or accel bias;
  every IMU and airframe number is a guess. Nothing here has touched hardware.

## 2026-12-03: blog moved to murmur.dance

- The five drafts in `blog/` (posts 00-04) are open PRs in murmur-dance/murmur.dance (#8-#12, unmerged; Scott merges,
  which publishes). `blog/` removed here; README points at the site. Historical entries above still say `blog/`.
- CLAUDE.md still names `blog/` (rule text, layout, session-end checklist). The pointer block from murmur.dance
  `editorial/PROMPTS.md` §1 was requested by the website session; CLAUDE.md is Scott's file, so the change is
  proposed in the PR, not applied.

## 2026-12-03 (session 03): release-estimate tolerance (#8), E9-sim-est3 passes, tolerance 0.20 rad

- Same session as 02, launched in the repo root, now on main (67c46a5 after #6 and #9 merged). Work relayed from Scott by
  murmur-dance-be.
- E9-sim-est3 registered before code (8c60476). The estimate starts off by a pure world-frame tilt error e0 = 0-0.5 rad,
  with policy and gate paired, b <= 0.05. Pass line: the E9-sim-est2 line holds with the policy at every e0 <= 0.10 rad.
- Code (265a1d6): `Attitude::EstimatedFrom`, `tilt_error`, `estimate_start`, `bin/throw_est3` (three controls, void before
  any e0 > 0 row). Tests in a new file (3). Mutants: body-frame error, error ignored and policy ignored each fail one test.
  A wrong control count gives exit 2 with no e0 > 0 rows. `throw_est` and `throw_est2` still print their registered results.
- Result, run once: **PASS.** Tolerance **0.20 rad** (96.3% at 150 ms). 0.30 gives 69.0-73.3%, 0.50 gives 0%. The gate holds
  at no e0; the policy is at or above it everywhere up to 0.30.
- I predicted 0.30. My physics said lockout costs time, not success, below 0.39 rad, and that the gate cleans up after the
  window. Wrong: at 0.30 the tilt error at 8 s is larger than it started (p95 0.43 rad).
- Diagnostic (not registered, d53c9b8, 20 s runs): beyond 0.2 rad a share of throws diverge (gate at 0.30: crashes 13 by
  8 s, 62 by 20 s; tilt error p95 2.75 rad). Consistent with the accelerometer only saying "up" once the position loop
  has stopped the acceleration, and the position loop saturating. Filed #12.
- Filed #13: the 0.2 rad release spec, and how to learn what a real throw produces (hand model or IMU logs, Scott's call).
- Not yet true: no in-hand phase or throw detector; release heading error not varied; position ideal; every IMU and airframe
  number is a guess. Nothing here has touched hardware.

## 2026-12-03 (session 04): stationary gyro-bias calibration (#15), E9-sim-cal passes, yaw blind spot measured

- Same session as 02 and 03, repo root, off main (67c46a5). Work relayed from Scott by murmur-dance-be.
- E9-sim-cal registered before code (3399961). 1.0 s window mean, with a stillness check: gyro std <= 0.10 rad/s,
  accelerometer turn between half-windows <= 0.01 rad, |a| within 0.05 g. All PLACEHOLDER pending #5.
- Code (2c5f825): `murmur_core::gyrocal` (no_std), `calibrate` / `CalMotion` / `calibrated_bias` in sim, `bin/gyro_cal`.
  Ten new tests in new files, each killed by a mutant. Wart: my first mutant for the gyro-std check survived because the mutant itself
  was wrong (`if false && a || b || c` still checks b and c). The test was fine. A surviving mutant has to be checked as
  a mutant before it counts against the test.
- Result, run once: **A, B, C PASS.** Max residual 0.0056 rad/s against the 0.05 spec. Tilt and pick-up windows 300/300
  refused. Calibrated b = 0.2 (random direction and z-only) throws equal E9-sim throw for throw. These passes are what the
  white-noise model guarantees; hardware noise decides them (#5).
- Yaw blind spot, as predicted: a window taken while turning at 0.1 rad/s about vertical is accepted with a 0.10 rad/s
  residual. Diagnostic (not registered, e72d4ca): that residual costs the throw line (89.0% at 150 ms); 0.05 rad/s costs
  nothing within 8 s.
- Miss: uncalibrated 0.2 rad/s on z alone is 0.0% at every delay, not the 35-50% I predicted. Session 01's z-only number
  used the z component of a random direction.
- Decided unless Scott objects: calibrate with the drone set down (pad or stack), never in the hand.
- Not yet true: bias instability, 1/f noise, temperature drift and drift between calibration and throw are unmodeled; the
  window and thresholds are guesses; no yaw reference for longer flights (#2). Nothing here has touched hardware.

## 2026-12-03 (session 05): PLACEHOLDER hand wind-up; the gate fails the release spec, a held policy passes

- Scott picked #13 option 1 (relayed by murmur-dance-be). Issue #17. Branch off main 67c46a5, not stacked on #14 or #16.
- Registered before code (d3ab269): (a) the current magnitude gate through the wind-up, and (b) a "held" policy.
  - Held policy: the throw-window innovation gate, applied from the start of the wind-up.
  - Hand model: a push to v0 plus a zero-net-velocity swing and a wobble, ending exactly at the E9-sim release state.
  - Sweep: T_w 0.15-0.5 s, A 0.25-2 g, Ω 0-4 rad/s; b = 0, 0.05. All of it PLACEHOLDER.
  - Pass line (a): release p95 <= 0.2 rad (#13 spec). Pass line (b): the same, plus the throw line end to end.
- Code (f5db95b): `ThrowAccelPolicy::admit_held` in core, which is the throw-window decision without a time limit.
  `hand_path` / `hand_phase` / `Attitude::EstimatedFromState` in sim, and `bin/hand_throw`. New test files only.
- Probes: 9 of 10 mutants killed on the first pass.
  - M8 survived: a flipped gravity sign is invisible to a still Mahony estimate, because the cross product of antiparallel
    vectors is zero. I strengthened my new test (d8b7558); M8 is now killed.
  - M12 survived: the count control can't see a swapped flight noise seed.
- Wart: probe M12's output showed the hand rows before the registered run. Same code, and registration first; recorded.
- Result, run once at d8b7558, clean:
  - **(a) FAIL**: 4 of 48 conditions above 0.20 rad, worst p95 0.253 (T_w 0.5 s, A 1 g). The bias estimate is corrupted up to
    0.131 rad/s p95. End to end, below 95% at 150 ms in 8 of 48 (all at T_w 0.5 s).
  - **(b) PASS**: worst p95 0.032 rad. 99.7 / 99.3 / 97.7% in all 48 conditions, identical to the no-hand control.
- Prediction: the pass and fail calls and 7 more hit. Misses: the T_w 0.5 range, bias corruption (2.3x), and A, my flagged soft
  call. A is first order and non-monotonic: worst at 1 g, best at 2 g, where most of the push is outside the gate.
- Not yet true: real hand motion, an onboard trigger for the held policy, pick-up and carry, vibration, position, hardware.
- Merges (#11, #10, #14, #16):
  - Requested via murmur-dance-be. My permission classifier refused the first; I did not work around it.
  - Scott then asked directly, and all four merged with merge commits (final main 7f4a94a, CI 10/10).
  - Conflicts were appended BUILDLOG / EXPERIMENTS text only, resolved by merging main into each branch in session order.
  - This branch also got three `lib.rs` hunks, all additions, all kept. `hand_throw` output was unchanged at 53d80f0.

## 2026-12-03 (session 06): IMU-only held-mode trigger; tilt holds, the throw line fails on heading

- #19, relayed from Scott by murmur-dance-be. The branch was stacked on #18; Scott then had #18 merged (b469311), so the PR
  targets main.
- Registered before code (76ce3de). Trigger T1, IMU only:
  - Held mode begins when the stillness calibration accepts.
  - At that moment the bias is subtracted and the estimator's bias estimate is reset (attitude kept).
  - Phases: 10 s on the table, then the session-04 pick-up, a 0-30 s hold (tremor or sway), then the session-05 wind-up.
  - Plus late-start, already-off and gyro-only stress rows, and the drift bound 0.1 / |r| (17.9 s and 2.0 s).
  - Triggers needing a new input are noted on #19 for Scott and not built.
- Code (5b8d5b8): `HeldTrigger` in core; `prerelease_path` and `prerelease_phase` in sim; `bin/held_trigger`.
- Probes:
  - My harness first ran no tests at all: zsh does not word-split an unquoted `$T`. Fixed, and it now reports the suite count.
  - 10 of 13 mutants killed. Hold sign, pick-up lift and sway survived. I strengthened my new test (be0e22a); all killed.
  - The binary's void probe was filtered to control lines; the pass-line probe ran after the run.
  - Nothing showed me a result early this time.
- Result, run once at be0e22a, clean: **FAIL.**
  - Release tilt is inside the spec everywhere: worst p95 0.163 rad, tremor holds at most 0.041.
  - But throws succeed only 36-72 of 300 at 150 ms in all 32 conditions.
- Unregistered diagnostic (e503a76): the heading error at release is 0.94-1.68 rad at p50. With heading aligned, 292-299 / 300.
  The pre-release interval integrates unobservable bias into heading, and the #13 spec only covers tilt. Filed #20; commented
  on #2.
- Prediction: the main-grid PASS was a large miss. Heading never entered my reasoning, although I had seen the mechanism
  twice: session 01 found that a z-axis bias collapses throws through yaw drift (#2), and session 04 measured 0.0% recovery
  with an uncalibrated yaw-only bias. Other misses:
  - sway creep (up to 0.163 rad);
  - every late-start value;
  - two of the four T_h = 0 already-off values.
  Hits: the already-off lockout threshold, the gyro-only bound, and calibration 300 / 300.
- Not yet true: a heading source; a measured heading tolerance; real hand motion; a position system and its frame; hardware.
- Wart, caught while checking the blog post against the output: I had quoted 36-75 of 300 (the range over all delays) as the
  150 ms range. At 150 ms it is 36-72 (12.0-24.0%). Corrected in the result section, this entry, the session report, the PR
  body and the issue texts (#19, #20, #2) before review.

## 2026-12-03 (session 07): release heading tolerance (#20); pass line passes, tolerance 0.20 rad, half my prediction

- Relayed by murmur-dance-be. Issue #20 (not closed: it also asks for a heading source and the frame question).
- Branch off main b469311, as asked. PR #21 (session 06) is unmerged, so this branch lacks session 06's docs; expect a docs conflict.
- Registered before code (3a93cc6): E9-sim-heading, E9-sim-est3 with a world-vertical heading error psi0 = 0-1.5 rad.
  - Main grid: no tilt error, policy and gate.
  - Combined grid: tilt 0.20 rad, policy, reported.
  - Pass line: the throw line at every psi0 <= 0.20 rad. Prediction: tolerance 0.50.
- Code (4b42e57):
  - `release_error` in sim, which is R_z(psi) * the session 03 tilt error, and `bin/throw_heading`.
  - New test file `sim/tests/heading_error.rs` (3 tests). Inherited tests were not edited.
- Probes: 6 code mutants against the tests, plus a no-op; all killed, and the no-op passes.
  - 3 void probes (control counts, grid swap) exit 2 with 0 psi0 > 0 rows.
  - M3, a heading sign flip, also failed the flight test on *tilt*: an effective psi of -0.5 left 0.068 rad of tilt error
    after 3 s. My physics section had said tilt doesn't depend on heading. I saw this before the run and did not edit the
    registration.
- Result, run once at 4b42e57, clean, 130 s:
  - Controls reproduced, including E9-sim-est3's e0 = 0.20 rows (constants from a `throw_est3` rerun at 3a93cc6).
  - **PASS**, tolerance **0.20 rad** (lowest cell 289; 244 at 0.30).
  - Combined: **0.10 rad** (288; 279 at 0.20). The gate holds at no psi0.
  - Policy at b = 0: 293 at 0.30, 255 at 0.40, 4 at 0.50.
  - Tilt p95 at 8 s rises from 0.005 to 0.169 rad by psi0 = 0.50.
- Prediction: 3 hits (PASS, gate none, < 50% at 1.0 and 1.5) and 5 misses:
  - tolerance 0.20, not 0.50;
  - combined 0.10, not 0.20;
  - the gate and the combined grid crash;
  - 2 cells have the policy below the gate;
  - mechanism: heading does corrupt tilt.
- Diagnostic, not registered (6dfc582): `Attitude::TruthRotated`, with exact tilt and a fixed heading error, holds through
  0.75 rad and fails at 1.00, as the linear analysis said. Most of the lost margin is in the estimator.
- Spec written in #20: release heading within 0.1 rad together with tilt within 0.2 rad. Choosing a heading source is Scott's call.
- Session 06 close-out, the same session: CI on #21 (03f1666) and site #16 (f52a495) was confirmed from the run logs, because
  the jobs API returned 0 steps.
- Warts:
  - zsh word splitting bit twice more outside the probes, in a check-posts loop and a CI query. Both times the output was
    plainly wrong (an empty file name, a 404).
  - Session 06 wrote that E9-sim-hand's hand phase "was 0.5 s"; it was 0.15-0.5 s. Fixed in EXPERIMENTS (03f1666) and #20.
  - My regrouping proposal on murmur.dance #6 used bare `#N` for murmur items, which linked to murmur.dance items. Site #20, the
    arc-rule PR, showed as "the finding". Fixed by PATCH once the peer asked about other fields.
  - Session 06 scratch scripts used system `python3`; CLAUDE.md says Python only via `uv`. This session uses `uv run`.
- Not yet true: a heading source, a real heading error, a real position frame, an estimator change, hardware.

## 2026-12-03 (session 08): IMU-only release detector (#23); latency and end to end pass, false triggers fail

- Relayed by murmur-dance-be. Issue #23 quotes this log's "arm delay is an input, not a throw detector".
- Base: asked to branch off main. Decided unless Scott objects: stacked on #21 (03f1666), because the hand model, `HeldTrigger`
  and `prerelease_path` exist only there. The PR is retargeted when #21 merges.
- Registered before code (537808e): E9-sim-detect, D1 = |a| < 0.3 g for 100 samples while held, latched.
  - (a) Latency: budget 125 ms (150 - 5 arm - 20 spin-up; that counts the sim's spin-up twice, as margin).
  - (b) Zero false triggers in 8,100 no-release and 14,400 throw sequences.
  - (c) The throw line with heading set to truth by construction.
- Code (ac5953b):
  - core `detect::ReleaseDetector`;
  - sim: `prerelease_detect` (session 06's loop shared, which gives the same estimator), the release ramp, pump fake, carry,
    set-down, `detect_after_release`, and `bin/throw_detect`;
  - new test files `core/tests/release_detector.rs` (4) and `sim/tests/throw_detect.rs` (4).
- Probes: 12 code mutants; 11 killed, and 1 equivalent (removing the latch's early return changes nothing observable, since
  `fired` is never cleared). 3 void probes exit 2 with 0 result rows. One test was strengthened first (a597540).
- Harness wart: the failure parse matched `[a-z_]+`, so test names with digits never counted as failing, and 4 mutants looked
  like survivors. I saw it in the raw output and fixed the regex; all 4 are killed.
- Result, run once at a597540, clean, 7.7 s:
  - Controls reproduced, including two session-06 rows through the refactored path.
  - (a) PASS: 100 ms (T_r 0), 94-95 ms (T_r 20 ms), none missed.
  - (b) FAIL: 30 no-release fires (22 at A 1 g, T_w 0.5 s; 8 from pump-fake brakes at T_w 0.3) and 44 early fires (all at
    A 1 g, T_w 0.5 s). Carry and gentle set-downs never came near (longest run 0).
  - (c) PASS: lowest 285 / 300, exactly the line, where early fires count as failures.
- Prediction: the three pass/fail calls and most ranges hit. Misses: 11 per 300 at A 1, T_w 0.5 (I said about 7); D1-50 at
  2.7x (I said 3-5x); the extras came from brakes, not pushes; the (c) margin was 0-1 throws, not about 10.
- Physics, written before the run and borne out: an accelerometer cannot tell free fall from a hand accelerating the drone
  down at about 1 g. Closing (b) needs a gyro/torque test (inertia, PLACEHOLDER), a longer window (the budget allows 125
  samples, which still leaves the 127 ms swings and the long pushes), or a new input (grip, button). The last is Scott's call,
  noted on #23.
- Not yet true: real hands, IMU lever arm (spin centripetal), vibration, ESC latency, any detector change, hardware. No code here
  arms a motor.
