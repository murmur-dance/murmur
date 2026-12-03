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
