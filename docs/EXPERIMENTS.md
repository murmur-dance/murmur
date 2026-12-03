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
| E9-sim-est3 | E9-sim-est2 with the release attitude estimate off by a pure tilt error e0 = 0-0.5 rad (throw-mode policy and plain gate, paired); estimated-attitude, ideal-position sim | as E9-sim-est, plus tolerance = largest e0 at which the line holds | E9-sim-est2 line (>= 95% at every delay <= 150 ms, every b <= 0.05) holds with the policy at every e0 <= 0.10 rad | PASS in sim (`bin/throw_est3`, 265a1d6). Tolerance 0.20 rad with the policy (150 ms: 96.3% at 0.20, 69.0-73.3% at 0.30, 0% at 0.50); none with the gate; #8 |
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

## E9-sim-est3 registration (session 03, committed before any E9-sim-est3 code or run)

**Question (#8).** E9-sim-est2 passed with the estimator started at the *true* attitude at release, and its policy
trusts the estimate. On hardware the release estimate comes out of the throw motion. How large a tilt error in the
release estimate can the throw-mode policy absorb before the E9-sim-est2 pass line fails, and is it more or less
tolerant than the plain magnitude gate?

**Domain.** estimated-attitude, ideal-position sim, as E9-sim-est and E9-sim-est2.

**Unchanged.** Protocol, seeds (IC 42, gyro noise 11, accel noise 13, bias direction 7), IMU model (PLACEHOLDER),
Mahony gains and gate, `ThrowAccelPolicy::default()` (0.10 rad, 2.0 s). Neither the estimator nor the policy is changed.

**Conditions.** Release tilt error e0 = 0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50 rad. The initial estimate is the true
attitude rotated by e0 about a horizontal *world* axis, q_est = R(axis, e0) * q_true: estimated and true "up" differ by
exactly e0, with no rotation about vertical (no heading error; yaw is #2). Axis direction random per throw from a new
`Rng(17)`, the same 300 axes at every e0, b, delay and estimator (paired). Gyro bias b = 0, 0.01, 0.05 rad/s (b = 0.2 is
already known bad and is left out). Two estimators per cell: the policy and the plain gate. Delays 50-300 ms.

**Controls (the run is VOID if any fails, checked before any e0 > 0 row runs).** In the same binary: truth reproduces
E9-sim; at e0 = 0, through the new initial-error code path, the policy reproduces E9-sim-est2 and the gate reproduces
E9-sim-est (ok and crash counts, b = 0, 0.01, 0.05, 5 delays).

**Pass line.** With the policy, >= 95% success at every arm delay <= 150 ms, for every b <= 0.05, at every e0 <= 0.10 rad.
Why 0.10: it is the policy's own innovation threshold, and a rough hand-throw number lands there too. A 0.5 g horizontal
hand acceleration gives |a| = 1.12 g, inside the 0.15 g gate, pointing 0.46 rad off true up; at Kp = 2 that drags the
estimate about 0.09 rad in 0.1 s. Reported with it: **tolerance**, the largest e0 in the grid at which the line holds
and holds at every smaller e0, for the policy and for the gate.

**What the physics suggests.** After arming, the controller levels the *estimate*, so the airframe ends up truly tilted
by about e0 and accelerates sideways at g tan(e0). The accelerometer then reads thrust along body z and agrees with the
estimate: no information. Only when the position loop has tilted the estimate by about e0 to stop the drift is the
airframe truly level. The accelerometer then disagrees with the estimate by e0, and the policy admits that only if e0 <= 0.10.
Above that it locks out until the window closes at arm + 2 s. Meanwhile the position loop holds a standing offset of
about g tan(e0) / kp_xy (0.37 m at 0.15 rad, 0.76 m at 0.3), outside the 0.3 m integrator zone. After the window the
magnitude gate corrects the error (time constant about 0.5 s) and the drone flies back. Settling is scored at 6-8 s, so
lockout should cost time, not success, while g tan(e0) is below max_accel_xy = 4 m/s^2 (e0 < 0.39 rad). At 0.5 rad
(5.4 m/s^2) the position loop cannot hold against the error during the window, and the drone drifts.

**Prediction.**
- Policy: **PASS** at e0 <= 0.10. Tolerance 0.30 rad: the line holds through 0.30 and fails at 0.50.
- Gate: tolerance "none" (it already fails at e0 = 0). The policy is at or above the gate at every e0 <= 0.30, b <= 0.05,
  delay <= 150 ms.
- Failures added by e0 are unsettled, not crashes. Crashes are within +-2 of e0 = 0 per cell for e0 <= 0.30, and p50
  altitude lost rises by <= 0.05 m.
- At e0 = 0.50 the policy is below 90% at 150 ms.
- Calibration: session 01 missed 5 of 10, all optimistic; session 02 missed 1 of 7. The softest prediction is that 0.30 holds.

## E9-sim-est3 result (session 03; registration above unchanged)

Domain: estimated-attitude, ideal-position sim. `cargo run --release -p murmur-sim --bin throw_est3`, sha 265a1d6, tree
clean, rustc 1.99.1, 300 throws per cell, run once (73 s). All three controls reproduced (truth = E9-sim; at e0 = 0 the
policy = E9-sim-est2 and the gate = E9-sim-est, ok and crash counts, 3 b x 5 delays).

Success at 150 ms arm delay (b = 0.01 is within 0.7 points of b = 0 in every cell):

| e0 (rad) | policy b=0 | policy b=0.05 | gate b=0 | gate b=0.05 | policy tilt err p95 at 8 s (b=0) | gate tilt err p95 at 8 s (b=0) |
|---|---|---|---|---|---|---|
| 0 | 97.7% | 97.7% | 93.3% | 92.3% | 0.005 rad | 0.017 rad |
| 0.05 | 97.7% | 97.7% | 93.7% | 93.3% | 0.004 | 0.015 |
| 0.10 | 97.7% | 97.7% | 93.7% | 92.3% | 0.006 | 0.020 |
| 0.15 | 97.3% | 96.7% | 89.7% | 88.3% | 0.008 | 0.393 |
| 0.20 | 96.3% | 96.3% | 83.3% | 83.3% | 0.009 | 0.456 |
| 0.30 | 73.3% | 69.0% | 63.7% | 62.7% | 0.428 | 0.680 |
| 0.50 | 0.0% | 0.0% | 3.7% | 4.0% | 1.949 | 2.729 |

**Pass line: PASS** (the policy holds the E9-sim-est2 line at e0 = 0, 0.05 and 0.10; lowest cell 97.7%). **Tolerance: 0.20 rad**
with the policy (holds at every e0 <= 0.20, lowest cell 96.3%); fails at 0.30 (50 ms: 82.0-87.0%). The gate holds at no e0.
The policy is at or above the gate in every cell with e0 <= 0.30. At 0.50 the gate is ahead (12.3% vs 0% at 50 ms) and both
diverge: the tilt-estimate error at 8 s reaches p95 1.9-2.7 rad, and crashes at 150 ms rise from 7 to 38-70.

Where the added failures are (policy, b = 0, 150 ms): 0.20 rad, 3 unsettled and 1 extra crash; 0.30 rad, 72 unsettled and 1
extra crash. At 200-300 ms crashes rise by up to 3 (e0 = 0.20) and 9 (0.30, b = 0.05). p50 altitude lost at 150 ms moves at
most +0.03 m for e0 <= 0.30 (0.83 to 0.86 m).

**Prediction scored.** Hit: PASS at e0 <= 0.10; gate tolerance none; policy at or above the gate at every e0 <= 0.30; added
failures are unsettled, not crashes, at delays <= 150 ms; p50 altitude lost <= +0.05 m; at 0.50 the policy is below 90%.
Miss: tolerance was 0.20, not 0.30 (0.30 gives 69.0-73.3% at 150 ms). Miss: crashes stay within +-2 only at delays <= 150 ms
(+3 and +9 at 200-300 ms). Miss on mechanism: the physics section said lockout costs time, not success, while
g tan(e0) < 4 m/s^2, and that the magnitude gate corrects the error after the window. At 0.30 (2.9 m/s^2) the tilt error at 8 s
is p95 0.43 rad, larger than it started. With the gate the error grows past e0 from 0.15 up. The 0.50 collapse (divergence
and crashes, not drift) was not predicted.

**Attribution (diagnostic, not registered, `throw_est3 --diag`, sha d53c9b8, clean).** Same throws, b = 0, 150 ms, run for
20 s instead of 8. The 6-8 s column reproduces the registered cells.

| e0 | estimator | ok at 6-8 s | ok at 18-20 s | crashes by 20 s (by 8 s) | tilt err p95 at 20 s |
|---|---|---|---|---|---|
| 0.20 | policy | 289 | 291 | 8 (8) | 0.000 rad |
| 0.20 | gate | 250 | 265 | 27 (8) | 2.127 |
| 0.30 | policy | 220 | 262 | 20 (8) | 0.939 |
| 0.30 | gate | 191 | 208 | 62 (13) | 2.754 |
| 0.50 | policy | 0 | 0 | 300 (38) | 2.601 |
| 0.50 | gate | 11 | 28 | 238 (67) | 2.978 |

Large release errors are not just slow. Some throws settle later, and a share diverge: the tilt estimate runs off to
2-3 rad and the drone crashes after the 8 s window. This is consistent with the coupling the physics section left out. The
accelerometer only says "up" once the position loop has stopped the drone accelerating. The position loop is limited
(max_accel_xy 4 m/s^2, max_tilt 0.52 rad), and once it saturates the gate's corrections chase body z instead of up. Not
proven: no per-throw trace was inspected.
