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
