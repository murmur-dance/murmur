# Experiments

Each experiment produces a number. Pass lines are initial guesses and get revised after first data.
"Sim" results are ideal-state (true position and velocity fed to the controller); they test the
controller and mixer, not the estimator or the hardware.

| # | Question | Metric | Pass line | Status |
|---|---|---|---|---|
| E1-sim | Controller + mixer hover in sim | hover RMS, last 10 s, gyro noise 0.05 rad/s | < 10 cm | PASS: 0.2 mm (ideal state, `tests/acceptance.rs`) |
| E1 | Clean-room FC hovers under optical flow + ToF | hover RMS over 60 s | < 10 cm | not started |
| E2 | Localization accuracy per stack | RMS vs ground truth | fused < 3 cm static, < 5 cm moving | not started |
| E3 | UWB drone-to-drone range error | error vs reference, 0.5-5 m | < 10 cm | not started |
| E4 | Radio scaling | latency, trajectory-update loss vs N=2,4,8,16 | loss < 1% at N=8 | not started |
| E5 | Formation tracking | tracking error, min pairwise distance | no pair < 25 cm | not started |
| E6 | Reflex avoidance | success rate vs approach speed | set after E1 | not started |
| E7 | Endurance | minutes vs AUW and battery | measure | not started |
| E8 | Light as inter-drone channel | detection range, bearing error | measure | not started |
| E9-sim | Hand-throw recovery, ideal state, 300 random throws (spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m) | success rate (no ground contact, <10 cm RMS in last 2 s) by arm delay | >= 95% at arm delay <= 150 ms | PASS in sim: 99.7% / 99.3% / 97.7% at 50 / 100 / 150 ms; 94.3% at 200 ms; 67.0% at 300 ms (`bin/throw.rs`) |
| E9-sim-est b=0 | E9-sim with attitude from the onboard estimator (Mahony, gyro + gated accel) instead of truth; estimated-attitude, ideal-position sim; gyro bias 0 | as E9-sim, plus median/p95 altitude lost, per arm delay | >= 95% at every arm delay <= 150 ms | FAIL: 98.0 / 96.3 / 93.3% at 50 / 100 / 150 ms (`bin/throw_est`, a6b6388); #1 |
| E9-sim-est b=0.01 | same, gyro bias 0.01 rad/s | same | >= 95% at every arm delay <= 150 ms | FAIL: 98.0 / 96.7 / 93.3% |
| E9-sim-est b=0.05 | same, gyro bias 0.05 rad/s | same | >= 95% at every arm delay <= 150 ms | FAIL: 98.0 / 97.0 / 92.3% |
| E9-sim-est b=0.2 | same, gyro bias 0.2 rad/s (stress: an uncalibrated gyro) | same | none (informational: locates the cliff) | 46.7 / 44.0 / 42.3 / 41.0 / 26.7% at 50-300 ms; #2 |
| E9-sim-est2 | E9-sim-est with a throw-mode accelerometer policy (innovation gate in the throw window) instead of the magnitude gate alone; estimated-attitude, ideal-position sim; b = 0, 0.01, 0.05 | as E9-sim-est | >= 95% at every arm delay <= 150 ms, every b <= 0.05 | PASS in sim: 99.7 / 99.3 / 97.7% at 50 / 100 / 150 ms for each of b = 0, 0.01, 0.05 (`bin/throw_est2`, 33bb4b4); #1 |
| E9-sim-est2 b=0.2 | same, b = 0.2 rad/s | same | none (informational) | 39.0 / 38.3 / 38.3 / 37.0 / 25.7% at 50-300 ms, worse than the gate; #2 |
| E9-sim-hand a | Release tilt-estimate error from a PLACEHOLDER hand wind-up, current estimator (magnitude gate before release), swept over 24 hand conditions x b = 0, 0.05; IMU-model sim, PLACEHOLDER hand model | release tilt error p95 per condition | <= 0.20 rad (#13 spec) in every condition | FAIL in sim, PLACEHOLDER hand model: 4 of 48 conditions above 0.20 (all T_w 0.5 s, A 1 g), worst p95 0.253 rad (`bin/hand_throw`, d8b7558); #17 |
| E9-sim-hand b | Same, with a pre-release (held) policy: innovation gate from the start of the wind-up; then the E9-sim-est2 throw end to end; estimated-attitude, ideal-position sim, PLACEHOLDER hand model | release error p95; throw success | release p95 <= 0.20 rad and >= 95% at every arm delay <= 150 ms, in every condition | PASS in sim, PLACEHOLDER hand model: worst release p95 0.032 rad; 99.7 / 99.3 / 97.7% at 50 / 100 / 150 ms in all 48 conditions (d8b7558); #17 |
| E9 | Hand-throw recovery on hardware | success rate, altitude lost (p50/p95), time to hover | set after sim-vs-bench check | not started |
| E10 | Show timing | clock offset between drones; LED sync error (camera-timed); trajectory tracking error | clock < 1 ms; LED < 1 frame at 60 fps | not started |
| E11 | Human-reactive latency | dancer motion -> drone motor command latency, p50/p95 | set after first measurement | not started |
| E12 | Acoustics | dBA at 1 m at hover thrust, 1/3-octave spectrum, blade-pass tone prominence; thrust per watt | >= 6 dB below stock-prop baseline at equal thrust | not started |
| E13 | Stackability | drones per liter, stack pitch (mm), deploy time for N, charge-through-stack works | measure | not started |
| E14 | Autonomous swarm | formation error and collisions, decentralized vs ground-planner, with 20% packet loss | no pair < 25 cm | not started |

## Sim parameters are placeholders

`QuadParams::micro45()`: 45 g, inertia 2.4e-5 / 2.4e-5 / 4.0e-5 kg m^2, motor offset 32 mm,
2.5:1 thrust-to-weight, 20 ms motor lag, yaw torque coefficient 0.01 m. None measured. Replace with
the weighed airframe, bifilar-pendulum inertia and thrust-stand data before trusting any gain.

## E9-sim-est registration (session 01, committed before any E9-sim-est run)

**Question.** E9-sim fed the controller true attitude. In free fall the accelerometer reads about 0, so attitude
comes from gyro integration alone until thrust returns. What does onboard attitude estimation cost throw recovery?

**Domain.** estimated-attitude, ideal-position sim: attitude and body rate come from the estimator and the
IMU model; position and velocity are still true state. Tilt failsafe acts on the estimated tilt.

**Protocol (same as E9-sim).** 300 throws per arm delay (50/100/150/200/300 ms), initial conditions from
`Rng(42)` drawn in the E9-sim order, release at 2.0 m, setpoint z = 1.5 m, 8 s, success = no ground contact
(min z >= 5 cm) and < 10 cm RMS over the last 2 s; altitude lost = 2.0 m - min z. Gyro noise 0.05 rad/s from
`Rng(11)` per throw, the same draws as E9-sim. A true-attitude control column reruns E9-sim in the same binary
and must reproduce it exactly (99.7 / 99.3 / 97.7 / 94.3 / 67.0%), or the run is void.

**Conditions.** Gyro bias magnitude b = 0, 0.01, 0.05, 0.2 rad/s, constant per throw, direction random per throw
from `Rng(7)` (the same 300 directions at every b and every delay, so conditions are paired).

**Estimator (fixed now, not tuned on E9-sim-est data).** Mahony filter, quaternion, 1 kHz. Kp = 2.0 rad/s,
Ki = 1.0 rad/s^2 (linearized tilt/bias error poles critically damped at 1 rad/s). Accelerometer used only when
| |a| - g | <= 0.15 g; bias estimate integrates only then and is clamped to +-0.5 rad/s per axis. Rate loop uses
gyro minus the bias estimate. No yaw reference (no magnetometer), so z-axis bias is not observable. Initialized
to the true attitude at release with zero bias estimate.

**IMU model, all PLACEHOLDER until measured on a real IMU.** Gyro: true body rate + bias + white noise 0.05 rad/s.
Accelerometer: specific force in body frame, R^T (a_world + g z), i.e. ~0 in free fall and thrust/mass along
body z under thrust, + white noise 0.05 m/s^2 per axis from `Rng(13)` per throw. Not modeled: accel bias, scale
and misalignment, motor vibration, sensor filtering and latency, gyro saturation, temperature drift of bias.

**Pass line.** >= 95% success at every arm delay <= 150 ms, for every b <= 0.05 rad/s. b = 0.2 has no pass line.

**Prediction (direction and rough size).** Estimation makes recovery worse, by little where b is realistic.
- b = 0 and 0.01: success within 1 point of E9-sim at each delay; median altitude lost +0.03 m or less.
- b = 0.05: within 2 points; median altitude lost +0.05 m or less. PASS.
- b = 0.2: 5-20 points worse at every delay. The extra failures are mostly not-settled (end RMS), from yaw
  drift (no yaw reference) and the bias transient, not extra crashes: the free-fall gyro-only window is short,
  so b x (arm delay + recovery) stays under ~0.1 rad.
- Peak attitude-estimate error in the first 1 s after arming: p95 < 0.10 rad for b <= 0.05.
- Main error source at b = 0 is the accelerometer gate passing ~1 g readings that are thrust, not gravity, while
  the drone is still tilted during recovery (a multirotor accelerometer reads thrust along body z).

## E9-sim-est result (session 01; registration above unchanged)

Domain: estimated-attitude, ideal-position sim. `cargo run --release -p murmur-sim --bin throw_est`,
sha a6b6388, tree clean, rustc 1.99.1, 300 throws per cell. The truth control column reproduced E9-sim exactly.

| b (rad/s) | 50 ms | 100 ms | 150 ms | 200 ms | 300 ms | crashes (50-300 ms) | p50 altitude lost (50-300 ms) |
|---|---|---|---|---|---|---|---|
| truth (E9-sim) | 99.7% | 99.3% | 97.7% | 94.3% | 67.0% | 1 / 2 / 7 / 17 / 99 | 0.57 / 0.67 / 0.83 / 1.05 / 1.65 m |
| 0 | 98.0% | 96.3% | 93.3% | 89.3% | 63.0% | 1 / 2 / 7 / 17 / 98 | 0.57 / 0.66 / 0.81 / 1.04 / 1.64 m |
| 0.01 | 98.0% | 96.7% | 93.3% | 89.3% | 63.0% | 1 / 2 / 7 / 17 / 98 | 0.57 / 0.66 / 0.81 / 1.04 / 1.64 m |
| 0.05 | 98.0% | 97.0% | 92.3% | 89.3% | 63.0% | 1 / 2 / 7 / 17 / 98 | 0.57 / 0.66 / 0.81 / 1.04 / 1.64 m |
| 0.2 | 46.7% | 44.0% | 42.3% | 41.0% | 26.7% | 1 / 2 / 7 / 17 / 97 | 0.61 / 0.67 / 0.82 / 1.03 / 1.64 m |

**Pass line: FAIL** (150 ms is below 95% at every b <= 0.05). Every extra failure is not-settled, none is a crash.

**Attribution (diagnostic, not registered, `throw_est --diag`, sha 6bda172, clean).** An oracle accelerometer gate
(used only when within 0.1 rad of true up) restores E9-sim exactly at b = 0 and b = 0.05 (99.7 / 99.3 / 97.7%), so the
b <= 0.05 loss is the magnitude gate passing thrust as gravity (18-22% of steps in the first second after arming).
At b = 0.2, z-axis bias alone gives 47.7 / 46.0 / 43.3% and roll/pitch bias alone 98.0 / 96.0 / 93.0%: the cliff is
yaw drift with no yaw reference.

**Prediction scored.** Hit: control reproduced; altitude lost unchanged (<= 0.03 m); extra failures not-settled, not
crashes; yaw drift drives b = 0.2; the gate is the b = 0 error source. Miss: b <= 0.01 lost 1.7-5.0 points, not <= 1;
b = 0.05 lost up to 5.4 points, not <= 2, and FAILED, not PASS; b = 0.2 lost 40-55 points, not 5-20; peak estimate error p95 was 0.16-0.23 rad, not < 0.10.

## E9-sim-est2 registration (session 02, committed before any E9-sim-est2 code or run)

**Question.** E9-sim-est failed because the magnitude gate passes thrust as gravity while the airframe is still
tilted (#1); an oracle gate that knew true "up" restored E9-sim exactly at b <= 0.05. Does a throw-mode
accelerometer policy built only from onboard signals recover the pass line?

**Domain.** estimated-attitude, ideal-position sim, as E9-sim-est.

**Unchanged from E9-sim-est.** Protocol (300 throws per arm delay at 50 / 100 / 150 / 200 / 300 ms, IC `Rng(42)` in
the E9-sim order, release 2.0 m, setpoint z 1.5 m, 8 s, same success and altitude-lost definitions), seeds (gyro
noise 11, accel noise 13, bias direction 7), conditions (b = 0, 0.01, 0.05, 0.2 rad/s, paired), IMU model (all
PLACEHOLDER), estimator (Mahony, Kp 2.0, Ki 1.0, magnitude gate 0.15 g, bias clamp 0.5 rad/s, initialized to the
true attitude at release with zero bias). Only the decision to use an accelerometer sample changes.

**Policy (fixed now; both numbers are inherited, neither is tuned).**
- Throw mode lasts from release until 2.0 s after arming: the window in which the tilt kill is already suspended.
- In throw mode the accelerometer is used only when the magnitude gate passes AND the angle between the measured
  specific force and the *estimated* "up" (both in the body frame) is <= 0.10 rad, the session-01 oracle threshold
  with the estimate standing in for the truth. A multirotor accelerometer reads thrust along body z, so this
  admits it only when the estimator itself believes the airframe is within about 0.1 rad of level.
- After the window: the session-01 magnitude gate alone, unchanged (`Mahony::update` is not modified).
- Inputs: gyro, accelerometer, the estimate, and time since arming. No truth.

Why it should work: from a correct start at release the estimate is gyro-propagated, so its tilt error stays
near |b| x elapsed time (about 0.06 rad at b = 0.05 by 1.2 s), and "the estimate says near level" is then close to
"truly near level", which is what the oracle tested. How it can fail: (a) lockout, if the estimate is more than
0.1 rad off when the drone levels, the gate stays shut and roll/pitch bias integrates until the window ends;
(b) after the window, the magnitude gate again passes tilted-thrust readings for drones still flying back to the
setpoint; (c) admitted readings up to 0.1 rad + estimate error from true "up" still pull the estimate.

**Controls (the run is VOID if either fails).** In the same binary: (1) the truth column reproduces E9-sim ok and
crash counts at all 5 delays; (2) the magnitude-gate column reproduces the E9-sim-est ok and crash counts at all
4 b x 5 delays. `bin/throw_est` stays unchanged and must still print its session-01 numbers.

**Pass line (unchanged).** >= 95% success at every arm delay <= 150 ms, for every b <= 0.05 rad/s. b = 0.2 has none.

**Prediction.**
- b <= 0.05: at 50 / 100 / 150 ms within 1 point of E9-sim (99.7 / 99.3 / 97.7%); 150 ms >= 96.7%. **PASS.**
- 200 / 300 ms within 2 points of E9-sim (94.3 / 67.0%). Crashes and p50 altitude lost unchanged (+-0.03 m).
- Bad admissions (accel used while > 0.1 rad from true up) in [arm, arm + 1 s): < 1% of steps at b <= 0.05 (gate:
  18-22%). Peak estimate error p95 in that second < 0.10 rad at b <= 0.05 (gate: 0.16-0.23).
- b = 0.2: still far below E9-sim, within +-10 points of the E9-sim-est b = 0.2 row: the policy does nothing for
  yaw (#2), and lockout (a) is likelier there.
- Calibration: all five session-01 misses were optimistic. If this misses, expect the same direction, most likely
  at 150 ms through failure mode (b).

## E9-sim-est2 result (session 02; registration above unchanged)

Domain: estimated-attitude, ideal-position sim. `cargo run --release -p murmur-sim --bin throw_est2`, sha 33bb4b4, tree
clean, rustc 1.99.1, 300 throws per cell, run once. Both controls reproduced (truth = E9-sim at 5 delays; gate = E9-sim-est
at 4 b x 5 delays, ok and crash counts). `bin/throw_est` unchanged, output identical below its provenance line at e75d117
(rustc 1.100.1) and 33bb4b4 (rustc 1.99.1).

| b (rad/s) | 50 ms | 100 ms | 150 ms | 200 ms | 300 ms | unsettled (50-300 ms) | vs gate, fixed / broke (50-300 ms) |
|---|---|---|---|---|---|---|---|
| truth (E9-sim) | 99.7% | 99.3% | 97.7% | 94.3% | 67.0% | 0 / 0 / 0 / 0 / 0 | |
| 0 | 99.7% | 99.3% | 97.7% | 94.3% | 67.0% | 0 / 0 / 0 / 0 / 0 | 5/0, 9/0, 13/0, 15/0, 13/1 |
| 0.01 | 99.7% | 99.3% | 97.7% | 94.3% | 67.3% | 0 / 0 / 0 / 0 / 0 | 5/0, 8/0, 13/0, 15/0, 13/0 |
| 0.05 | 99.7% | 99.3% | 97.7% | 94.3% | 67.3% | 0 / 0 / 0 / 0 / 0 | 5/0, 7/0, 16/0, 15/0, 13/0 |
| 0.2 | 39.0% | 38.3% | 38.3% | 37.0% | 25.7% | 182 / 183 / 178 / 171 / 125 | 7/30, 11/28, 14/26, 12/24, 12/15 |

**Pass line: PASS** (every b <= 0.05 at every delay <= 150 ms is >= 95%; lowest 97.7%). At b <= 0.05 every remaining
failure is a crash, the same crashes as E9-sim (1 / 2 / 7 / 17 at 50-200 ms; 98 instead of 99 at 300 ms for b = 0.01,
0.05). Bad admissions in [arm, arm + 1 s): 0.15-1.14% of steps (gate 18-22%). Peak estimate error p95 there: 0.032-0.066 rad
(gate 0.16-0.23). The policy matches the session-01 oracle bound without using truth.

**b = 0.2 got worse.** The policy breaks 15-30 throws the gate recovered and fixes 7-14. Not diagnosed. Consistent with
registered failure mode (a), lockout: at 0.2 rad/s the gyro-only estimate drifts past 0.1 rad in about half a second, so
the gate shuts. This adds weight to the bias spec (|b| <= 0.05 at throw time, #2).

**Prediction scored.** Hit: PASS; b <= 0.05 within 1 point of E9-sim at <= 150 ms (exact); 200 / 300 ms within 2 points
(exact / +0.3); crashes and p50 altitude lost unchanged; peak error p95 < 0.10 rad; b = 0.2 within +-10 points of the
E9-sim-est row (-1.0 to -7.7). Miss: bad admissions < 1% at b <= 0.05; b = 0.05 at 50 ms was 1.14% (14 of 15 cells under 1%).
Not predicted: b = 0.2 is worse, not about the same. Failure mode (b), post-window gate admissions, cost nothing measurable.

## E9-sim-hand registration (session 05, committed before any E9-sim-hand code or run)

**Question (#17, from #13 option 1).** E9-sim-est3 set a spec: the tilt estimate must be within 0.2 rad of the truth at
release. There, release error was an input. Here a PLACEHOLDER hand wind-up produces it, with the estimator running through
the hand phase. (a) What release error does the current estimator give? (b) Does a pre-release policy keep the release error
inside the spec and the throw line end to end?

**Domain.** Release error: IMU-model sim, PLACEHOLDER hand model (prescribed hand motion, estimator only, no flight). End to
end: estimated-attitude, ideal-position sim, PLACEHOLDER hand model.

**Hand model (every parameter PLACEHOLDER; nothing here is measured).**
- Before the wind-up the drone is held still long enough for the estimate to converge. The wind-up starts with the true
  attitude in the estimate and a zero bias estimate (after the session-04 calibration the residual gyro bias is set by b).
  Pick-up and carry are not modeled.
- The wind-up lasts T_w and ends at release. Release is the E9-sim draw (`Rng(42)`, E9-sim order): attitude q0, body rate
  w0, velocity v0 at (0, 0, 2) m. τ = (t + T_w) / T_w runs from 0 to 1.
- World hand acceleration: a(τ) = (π v0 / (2 T_w)) sin(π τ) + A g d sin(2π τ). The first term brings the drone from rest to v0.
  The second is a back-and-forth swing with peak A g along a random unit direction d, adding no net velocity.
- Body rate: ω(τ) = w0 τ + Ω e sin(π τ). That is a spin-up to w0, plus a hand wobble peaking at Ω about a random unit axis e.
  The attitude path is integrated backward from q0, so the wind-up ends exactly at the E9-sim release state.
- d and e are drawn per throw from a new `Rng(43)`, the same 300 at every condition (paired).
- Release timing: release is at τ = 1, where both hand terms are zero. Throw detection after release is not swept: in free
  fall the accelerometer reads about 0 and every policy here rejects it, so the detection delay does not change the estimate.
- Sweep: T_w = 0.15, 0.30, 0.50 s; A = 0.25, 0.5, 1.0, 2.0 g; Ω = 0, 4 rad/s. That is 24 hand conditions, each at residual gyro
  bias b = 0 and 0.05 rad/s (direction `Rng(7)`). E9-sim-est3 showed b = 0.01 within 0.7 points of b = 0.
- IMU in the hand phase: the E9-sim-est model (PLACEHOLDER) with new noise streams, gyro `Rng(31)` and accelerometer
  `Rng(37)`. The flight's streams (11, 13) are untouched.

**Hand-phase policies.**
- (a) current: the magnitude gate (`Mahony::update`). Throw mode starts at release.
- (b) held: from the start of the wind-up, the accelerometer is used only if the magnitude gate passes and it is within 0.10 rad of
  the estimated up. That is the throw-mode innovation gate applied before release (same threshold, inherited, not tuned).
  From release, `ThrowAccelPolicy::default()` as in E9-sim-est2.
- freeze (informational): no accelerometer in the hand phase (gyro only).
The flight continues from the estimator state at release (attitude *and* bias estimate), E9-sim-est2 unchanged.

**Metrics.** Release tilt error: the angle between estimated and true up at release, p50 / p95 / max per condition. Also the
bias-estimate error at release. End to end, for (a) and (b): E9-sim-est2 success at 50 / 100 / 150 ms (300 throws each).

**Controls (VOID before any hand row if either fails).** Truth reproduces E9-sim at 50 / 100 / 150 ms. The new
start-from-estimator-state path, given the untouched estimator at release, reproduces E9-sim-est2 at b = 0 and 0.05 (ok and crash).

**Pass lines.**
- (a): release tilt error p95 <= 0.20 rad in every one of the 48 conditions.
- (b): release tilt error p95 <= 0.20 rad in every condition AND >= 95% throw success at every arm delay <= 150 ms in every
  condition. End to end for (a) and freeze have no line.

**What the physics suggests.** The hand's push is what the 1 g gate cannot see. A horizontal hand acceleration of a reads
g sqrt(1 + (a/g)^2), inside the gate up to about 0.57 g, while pointing atan(a/g) off up. Mahony then integrates the error
at Kp = 2/s. The push that sets the release velocity is one-signed, so the release error grows as
Kp ∫ (a_h / g) dt ≈ 2 v_h / g, about 0.2 rad per 1 m/s of horizontal release speed. That holds only while the push stays inside
the gate, i.e. for gentle, long wind-ups; a short hard push is mostly rejected. The swing term mostly cancels (its net
velocity is zero). The held policy admits a reading only while it is within 0.1 rad of the estimate. A wind-up turns the
specific force by tenths of a radian in tens of milliseconds, far faster than the estimate can follow at Kp = 2/s, so the push is
rejected after the first few milliseconds. The cost is gyro-only drift, at most b x T_w = 0.025 rad.

**Prediction.**
- (a): **FAIL.** Release p95 above 0.20 rad at T_w = 0.50 s (0.2-0.35 rad), 0.10-0.20 at 0.30 s, < 0.10 at 0.15 s. A and Ω are
  second-order. The bias estimate is corrupted by up to about 0.05 rad/s.
- (a) end to end (no line): below 95% at 150 ms only at T_w = 0.50 s.
- (b): **PASS.** Release p95 <= 0.05 rad in every condition, throw success >= 96.3% at 150 ms in every condition (most at 97.7%).
- freeze: release p95 <= 0.03 rad, marginally below (b).
- Calibration: my session-03 physics missed a coupling. The softest call here is that the swing cancels, i.e. that A does
  not matter for (a).

## E9-sim-hand result (session 05; registration above unchanged)

Run once: `cargo run --release --bin hand_throw` at d8b7558 (code f5db95b, plus one strengthened test in d8b7558), tree
clean, rustc 1.99.1 (rustup stable), release, started 2026-12-04T00:11:29Z, 23.5 s wall. Every hand, IMU and airframe
parameter is PLACEHOLDER. Controls reproduced: truth gave ok 299 / 298 / 293 and crash 1 / 2 / 7, which is E9-sim. From-state
with an untouched estimator at b = 0 and 0.05 gave the same counts, which is E9-sim-est2.

**(a), magnitude gate through the wind-up: FAIL.** Release tilt error p95 is above 0.20 rad in 4 of 48 conditions, all at
T_w = 0.50 s, A = 1 g: 0.253 / 0.250 rad (b = 0, Ω = 0 / 4) and 0.249 / 0.245 rad (b = 0.05). Domain: IMU-model sim, PLACEHOLDER
hand model.

| T_w | gate release p95, range over A, Ω, b |
|---|---|
| 0.15 s | 0.045-0.096 rad |
| 0.30 s | 0.097-0.163 rad |
| 0.50 s | 0.149-0.253 rad |

- The largest single-throw error is 0.350 rad (T_w 0.30, A 0.5, b = 0).
- The bias estimate is corrupted too: the p95 of the bias error reaches 0.114 rad/s at b = 0 and 0.131 rad/s at b = 0.05.
- End to end (no line): success is below 95% at 150 ms in 8 of 48 conditions, all at T_w = 0.50 s. The worst is 272 / 300.
- A matters, and not monotonically. At T_w = 0.50 s, b = 0, Ω = 0:

  | A | p95 | fraction of wind-up steps admitted |
  |---|---|---|
  | 0.25 g | 0.175 rad | 0.69 |
  | 0.5 g | 0.178 rad | 0.48 |
  | 1 g | 0.253 rad | 0.29 |
  | 2 g | 0.152 rad | 0.18 |

- Ω barely matters: it moves p95 by at most 0.005 rad.

**(b), held policy through the wind-up: PASS.**
- The release tilt error p95 is at most 0.032 rad (b = 0.05, T_w 0.50, A 0.25). At most 25% of wind-up steps are admitted.
- End to end, all 48 conditions give exactly the no-hand control: ok 299 / 298 / 293 and crash 1 / 2 / 7 at 50 / 100 / 150 ms. Domain:
  estimated-attitude, ideal-position sim, PLACEHOLDER hand model.
- The hand phase does not learn the bias. The p95 bias error is 0.050-0.055 rad/s at b = 0.05, which is |b|, and at most 0.008 at b = 0.
- Freeze (informational): release p95 is at most 0.024 rad (b T_w = 0.025 predicted).

**Prediction scored.**

| Prediction | Observed | Score |
|---|---|---|
| (a) FAIL | FAIL | hit |
| p95 0.2-0.35 at 0.50 s | 0.149-0.253; above 0.2 only at A = 1 g | miss in range |
| p95 0.10-0.20 at 0.30 s | 0.097-0.163 | hit (one edge) |
| p95 < 0.10 at 0.15 s | 0.045-0.096 | hit |
| A and Ω second order | Ω yes; A first order and non-monotonic | miss on A |
| Bias corruption up to about 0.05 rad/s | 0.114 at b = 0 | miss (2.3x) |
| (a) end to end below 95% at 150 ms only at T_w = 0.50 s | 8 conditions, all at 0.50 s | hit |
| (b) PASS | PASS | hit |
| (b) release p95 <= 0.05 | 0.032 | hit |
| (b) >= 96.3% at 150 ms, most at 97.7% | 97.7% in all 48 | hit |
| Freeze <= 0.03 rad and below (b) | 0.024 vs 0.032 | hit |

The A miss is the call I flagged as softest: I assumed the swing cancels. A hypothesis, not tested: the gate admits only the part
of the swing cycle whose magnitude falls inside the band, so it rectifies a zero-mean swing into a one-signed error. At 2 g most
of the wind-up is rejected (0.18 admitted), so less of the push is integrated.

**Probes, before the run, in fresh worktrees.**
- Ten mutants of the new code; nine killed. M8 survived: the hand-phase specific force with the gravity sign flipped. Mahony's
  cross-product correction is zero for an antiparallel reading, so a still estimate never moves. I strengthened my new test so
  the held policy must admit a still reading (d8b7558). M8 and a body/world frame swap are now killed.
- Wrong expected counts in the binary give exit 2 and no hand rows.
- M12 survived: with the flight accelerometer seed in the control set to 37 instead of 13, the counts still match. The count
  control cannot see the noise seed. The bit-identity unit test covers the from-state path instead (it killed a seed-drift mutant).
- A mutant with moved thresholds printed (a) PASS and (b) FAIL (end to end), so both branches of each line are reachable.
- Wart: probe M12 printed the hand rows before the registered run. That mutant changed only the control closure, so the rows
  were the same code. The registration (d3ab269) is older, and nothing changed after it except the strengthened test.

**What this does not show.**
- Real throws: every hand parameter is a guess. That 4 of 48 conditions fail, and where the line is crossed, are properties of
  ranges chosen before any data. They say nothing about how often a real wind-up exceeds 0.2 rad.
- Not modeled: pick-up, carry, hand vibration and release jerk. The estimate is assumed converged at the start of the wind-up.
- How firmware would enter the held policy is not decided.
- The end-to-end counts cannot resolve release errors as small as (b)'s, or a seed swap (M12).
- Position is ideal, nothing has touched hardware, and #13 option 2 (real throw logs) stays open.
