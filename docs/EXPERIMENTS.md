# Experiments

Each experiment produces a number. Pass lines are initial guesses and get revised after first data.
A sim result that flies names one of three domains, by what the controllers are fed. Registrations also name the models
used (IMU-, Lighthouse-, hand-model sim); alone, such a label means estimators on prescribed motion, with no flight.
- ideal-state sim: the controller flies on the true position, velocity and attitude, and the true rate plus gyro noise
  (`Attitude::Truth`). It tests the controller and the mixer, not the estimators.
- estimated-attitude, ideal-position sim: the attitude and rate come from the `murmur-core` attitude estimator fed by
  the IMU model (the `Attitude::Estimated*` variants); position and velocity are true.
- estimated-state sim: `simulate_pos` and `simulate_out` also run a `murmur-core` position estimator on the IMU and
  Lighthouse models. Closed loop (`feedback`), the position controller flies on the estimate. Open loop, the estimate
  is measured while the controller flies on the true position and the estimated attitude.
None of them tests the hardware: every airframe and sensor parameter is PLACEHOLDER (see "Sim parameters are
placeholders").

| # | Question | Metric | Pass line | Status |
|---|---|---|---|---|
| E1-sim | Controller + mixer hover in sim | hover RMS, last 10 s, gyro noise 0.05 rad/s | < 10 cm | PASS: 0.2 mm (ideal state, `tests/acceptance.rs`) |
| E1-sim-land | The failsafe's Land (#71): with Scott's decision in murmur-core (no tilt Land or Kill in the throw window; Land holds x-y and descends; Land and Kill latch), does each Land trigger in a hover (a knock, a stale setpoint, a low battery, the geofence) end in a soft touchdown in each flight loop, and does any registered throw result move? Ideal-state, estimated-attitude and estimated-state sim | per row: Land latched, touchdown, speed, tilt and x-y offset at first contact, motors off after; the throw fingerprint | P1-P6 in all 12 trigger rows, P7 in the 3 controls; C1-C3 | FAIL in sim: L1 and L2 PASS (8 trigger rows, contact at 0.297-0.310 m/s); L3 (estimated-state, closed loop) reaches the floor softly but never declares touchdown (P2, P6 FAIL in all 4); P7 PASS; C1-C3 held (`bin/hover_land`, c72250b); throw re-runs: 18 of 19 binaries unchanged, one non-line field moves (E9-sim-sens #11 at 0.08 s, fixes per throw 418 -> 417; see "Throw re-runs") |
| E1-sim-land (floor) | E1-sim-land with the floor's reaction in the specific force (#74, session 27; its own registration) | as E1-sim-land | as E1-sim-land (P1-P7 unchanged) | PASS in sim: all 15 rows. L3 (estimated-state, closed loop) now declares touchdown 0.49 s after contact (13.890 / 14.300 / 13.800 / 13.800 s), with no motor command after it; L1 byte-identical, L2 unchanged in print; P7 PASS; every parameter PLACEHOLDER, the floor included (`bin/hover_land`, 85e6b51) |
| E1-sim-land2 | A thrust-based touchdown rule for Land (#77, session 28): does Land end in a touchdown on the floor, never in the air, in L1-L3, with and without the floor's reaction in the accelerometer? Ideal-state, estimated-attitude and estimated-state sim | per row: as E1-sim-land, plus the rule that fired and the time from first contact | P1-P9 on 48 trigger rows (thrust rule alone and both rules, floor on and off), P7 on 12 controls; K0-K3 | FAIL in sim, on P9 alone: L3 (estimated-state, closed loop) with the floor off touches down 4.87-5.29 s after contact (line 2.0 s), by the thrust rule; P2 and P6 now PASS there; every other line holds in all 48 trigger rows, P8 (never in the air) everywhere; K1-K3 held; the regression run's 25 binaries byte-identical; every parameter PLACEHOLDER (`bin/hover_land2`, 79ac131) |
| E1 | Clean-room FC hovers under optical flow + ToF | hover RMS over 60 s | < 10 cm | not started |
| E2 | Localization accuracy per stack | RMS vs ground truth | fused < 3 cm static, < 5 cm moving | not started |
| E2-sim | Lighthouse stack only: IMU + sweep-angle Kalman position estimator, two PLACEHOLDER stations, E1's hover and a 1 m/s circle, controller on the truth (open loop) and on the estimate (closed loop); estimated-state sim | RMS \|p_hat - p\| over [10, 20) s, every one of 20 seeds | E2's: < 3 cm hover, < 5 cm circle; closed-loop hover also E1-sim's < 10 cm | PASS in sim: worst RMS_e 0.95 mm hover, 2.15 mm circle (about 1.4 m/s) open loop; 0.95 / 2.21 mm closed loop, hover track RMS 4.37 mm (`bin/pos_lh`, f09c8b8). One station off fails (42.00 mm hover, #47); a 1 s outage in the circle reaches 1180 mm (#46) |
| E2-sim (floor) | E2-sim with the floor's reaction in the specific force (#74, session 27) | as E2-sim | as E2-sim | PASS in sim, as before: main rows unchanged in print (0.95 / 2.15 mm open, 0.95 / 2.21 mm closed, hover track 4.37 mm). Moved: the IMU-only control C2 (lowest RMS_e 296.4 mm, was 1040.8; its >= 30 mm holds) and stress rows by at most 0.02 mm (`bin/pos_lh`, d6b782d) |
| E2-sim-out | Position through a Lighthouse outage (#46): an 8-state filter that also estimates tilt from the sweeps, both stations off for L s in E2-sim's hover and circle, and a throw whose hand covers the receiver for the last L s before release; controller on the estimate; estimated-state sim | max \|p_hat - p\| through the outage and 1 s after; throw success | L <= 1 s: max \|e\| and the truth's departure < 10 cm, E2's line back within 1 s, every seed; throws >= 95% at 50 / 100 / 150 ms; E2-sim's L1-L4 kept | PASS in sim: worst max \|e\| at L = 1 s 19.31 mm hover, 31.39 mm circle, closed loop (E2 mode: 65.49 mm and 2.90 m); throws 299 / 298 / 293 at every L <= 2 s, the same as E2 mode and E9-sim, so the throw line does not separate the estimators; E2-sim's rows 0.61 mm (`bin/pos_out`, 7f7012b) |
| E2-sim-out (floor) | E2-sim-out with the floor's reaction (#74, session 27) | as E2-sim-out | as E2-sim-out | PASS in sim, every verdict as before: at L = 1 s 19.31 mm hover, 31.39 mm circle, closed loop, unchanged (E2 mode: 65.47 mm and 2.90 m); throws 299 / 298 / 293; E2-sim's rows 0.61 mm. The attribution row A2 (no line) still runs away in the circle, 33571.00 mm against 251518.22 (`bin/pos_out`, d6b782d) |
| E2-sim-bias | Gyro bias in flight (#53): E2-sim-out's filter plus three gyro-bias states fed by the tilt correction, gyro bias 0.005-0.02 rad/s, both stations off for up to 1 s in hover and circle; controller on the estimate; estimated-state sim | max \|p_hat - p\| through the outage and 1 s after, every seed | E2-sim-out's lines at every bias; at 0.01 rad/s and 1 s, under 5 cm (session 19's filter: 52.70 / 62.66 mm); E2-sim and E2-sim-out kept | PASS in sim: worst max \|e\| at L = 1 s and b = 0.01 rad/s 20.79 mm hover, 38.13 mm circle (tilt mode 52.70 / 62.66); 20.75-20.95 / 37.72-39.78 mm for b = 0-0.05, but zero bias costs 1.44 / 6.33 mm against tilt mode; x-y bias estimate off by about 1.2 mrad/s at every b; E2-sim's rows 0.61 mm, throws 299 / 298 / 293 (`bin/pos_bias`, 50db652) |
| E2-sim-bias (floor) | E2-sim-bias with the floor's reaction (#74, session 27) | as E2-sim-bias | as E2-sim-bias | PASS in sim, every verdict as before: at L = 1 s and b = 0.01 rad/s 20.80 mm hover, 38.14 mm circle (tilt mode 52.70 / 62.66); 20.77-20.97 / 37.73-39.79 mm for b = 0-0.05, against tilt mode's 19.31 / 31.39 at zero bias; x-y bias estimate off by about 1.2 mrad/s; throws 299 / 298 / 293 (`bin/pos_bias`, 5453410) |
| E2-sim-bias-lo | Bias mode at small gyro bias (#55): why its x-y bias estimate sits near 1.2 mrad/s at zero bias (IMU noise switched off one source at a time; q_b and start sd as diagnostics), and the gyro bias, 0-0.01 rad/s, above which bias mode beats tilt mode in a 1 s and 2 s outage, hover and circle; estimated-state sim | worst max \|e\| over the outage and 1 s after, per filter and bias; the x-y bias error at 6 / 12 / 20 s | S1: still drone, bias error < 1e-3 rad/s and tilt error < 2e-3 rad after 20 s, every bias-mode parameter set; the two questions by registered reading rules | S1 PASS (V0, V4, V5); bias mode starts to beat tilt mode at 0.0015-0.003 rad/s (H (0.0015, 0.002] at L = 1 and 2; C (0.002, 0.003] at L = 1, (0.0015, 0.002] at L = 2); the floor, by the reading, is "not the IMU's white noise": no gyro noise leaves 0.269 (H) / 0.378 (C) of it, and the diagnostic puts most of the rest on sweep noise; recommendation: neither (`bin/pos_bias_lo`, 10c98a8) |
| E2-sim-bias-lo (floor) | E2-sim-bias-lo with the floor's reaction (#74, session 27) | as E2-sim-bias-lo | as E2-sim-bias-lo | as before: S1 PASS (V0, V4, V5); the crossovers unchanged (H (0.0015, 0.002] at L = 1 and 2; C (0.002, 0.003] at L = 1, (0.0015, 0.002] at L = 2); the floor reading unchanged, "not the IMU's white noise" (no gyro noise leaves 0.267 (H) / 0.377 (C) of it); recommendation: neither (`bin/pos_bias_lo`, f7757e6; K0 repointed) |
| E2-sim-qa | The q_a setting (#58): tilt and bias mode at one q_a (3e-4 to 1e-2) or a q_a that is raised from release until the throw is recovered, against E2 mode's throw departure, with E2-sim's, E2-sim-out's, E2-sim-bias's and E9-sim-pos's lines as regressions; estimated-state sim | per candidate and filter: D p95 over ok throws against E2 mode's; the regression lines | D p95 <= 1.10 x E2 mode's at L = 0 and 1 s and each delay, and every regression line | by the registered reading, one q_a serves both in sim: tilt mode at 1e-2 (D p95 27.34-29.17 mm, E2 mode 25.97-28.06; the 1 s hover outage 45.76 mm against 19.31 at 1e-4), bias mode at 3e-3 (26.03-28.16 mm; 37.77 mm); the q_a that changes after release (S) fails, D p95 31.32-73.28 mm; nothing adopted (`bin/pos_qa`, 63788ed). Bias mode's 3e-3 is held after a still-drone probe: tilt error 2.04-2.18 mrad against 0.49-0.60 at 1e-4 (#65) |
| E2-sim-qa (floor) | E2-sim-qa with the floor's reaction (#74, session 27) | as E2-sim-qa | as E2-sim-qa | by the registered reading, as before: tilt mode at 1e-2 (D p95 27.34-29.17 mm, E2 mode 25.97-28.06; the 1 s hover outage 45.77 mm against 19.31 at 1e-4), bias mode at 3e-3 (26.03-28.16 mm; 37.70 mm); S fails, D p95 31.32-73.28 mm; nothing adopted (`bin/pos_qa`, f7757e6; K0 repointed) |
| REF-bench | Reference platform (Crazyflie 2.1 Brushless, Lighthouse V2) proxy measurements: REF-imu, REF-lh, REF-place, REF-start, REF-throw, and REF-mass (session 33) (#42); bench, the reference platform's parts, not murmur's | per measurement, in the registration | comparisons with the sim's PLACEHOLDERs and breaks; predictions registered | registered (session 17; REF-mass and REF-imu's still-log details, session 33); reader and REF-imu analysis written (`bin/cflog`); no hardware yet |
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
| E9-sim-cal A | Stationary gyro-bias calibration (1.0 s mean, stillness check): residual bias, IMU-model sim | max residual |b_hat - b| over accepted still windows; acceptance | every accepted still window <= 0.05 rad/s, >= 99% accepted, at every b | PASS in sim: 300/300 accepted, max residual 0.0056 rad/s at every b (`bin/gyro_cal`, 2c5f825); #15 |
| E9-sim-cal B | Stillness check under motion during the window (tilt rotation, pick-up; yaw rotation informational), IMU-model sim | rejection rate | >= 99% rejected for tilt and pick-up | PASS in sim: 300/300 rejected each; yaw 300/300 accepted with 0.10 rad/s residual (blind spot); #15 |
| E9-sim-cal C | E9-sim-est2 throws flown after the calibration, b = 0.05, 0.2, 0.2 z-only; estimated-attitude, ideal-position sim | as E9-sim-est | >= 95% at every arm delay <= 150 ms, each b | PASS in sim: 99.7 / 99.3 / 97.7% at each b (= E9-sim); uncalibrated 0.2 z-only 0.0%; #15, #2 |
| E9-sim-hand a | Release tilt-estimate error from a PLACEHOLDER hand wind-up, current estimator (magnitude gate before release), swept over 24 hand conditions x b = 0, 0.05; IMU-model sim, PLACEHOLDER hand model | release tilt error p95 per condition | <= 0.20 rad (#13 spec) in every condition | FAIL in sim, PLACEHOLDER hand model: 4 of 48 conditions above 0.20 (all T_w 0.5 s, A 1 g), worst p95 0.253 rad (`bin/hand_throw`, d8b7558); #17 |
| E9-sim-hand b | Same, with a pre-release (held) policy: innovation gate from the start of the wind-up; then the E9-sim-est2 throw end to end; estimated-attitude, ideal-position sim, PLACEHOLDER hand model | release error p95; throw success | release p95 <= 0.20 rad and >= 95% at every arm delay <= 150 ms, in every condition | PASS in sim, PLACEHOLDER hand model: worst release p95 0.032 rad; 99.7 / 99.3 / 97.7% at 50 / 100 / 150 ms in all 48 conditions (d8b7558); #17 |
| E9-sim-trigger | E9-sim-hand (b) with the held policy entered by an onboard trigger (accepted stillness calibration) instead of by fiat, through table, pick-up, a hold of T_h = 0-30 s and the wind-up; estimated-attitude, ideal-position sim, PLACEHOLDER hand model | release tilt error p95; throw success | release p95 <= 0.20 rad and >= 95% at every arm delay <= 150 ms, in every one of 32 conditions | FAIL in sim, PLACEHOLDER hand model: release tilt passes (worst p95 0.163 rad) but 12.0-24.0% success at 150 ms in all 32; an unregistered diagnostic puts the failure on heading (yaw) error, not tilt (`bin/held_trigger`, be0e22a); #19, #2 |
| E9-sim-heading | E9-sim-est3 with a release *heading*-estimate error psi0 = 0-1.5 rad instead of tilt (tilt error 0; and 0.20 rad, reported), policy and gate, paired; estimated-attitude, ideal-position sim | success rate; tolerance (largest psi0 that holds) | policy, tilt error 0: >= 95% at every arm delay <= 150 ms, every b <= 0.05, at every psi0 <= 0.20 rad | PASS in sim: tolerance 0.20 rad (lowest cell 289; 244 at 0.30); 0.10 rad with tilt error 0.20 (288; 279 at 0.20); the gate holds at no psi0. A heading error corrupts the tilt estimate; a diagnostic with exact tilt holds through 0.75 rad (`bin/throw_heading`, 4b42e57; `bin/throw_heading_diag`, 6dfc582); #20 |
| E9-sim-detect | IMU-only release detector D1 (|a| < 0.3 g for 100 ms while held) in place of the arm-delay timer, over the session 05/06 PLACEHOLDER hand model plus a release ramp; IMU-model sim (a, b) and estimated-attitude, ideal-position sim with heading aligned (c) | (a) latency from contact end; (b) false triggers and near misses; (c) throw success | (a) every release detected, max latency <= 125 ms; (b) zero false triggers in 8,100 no-release and 14,400 throw sequences; (c) >= 95% in all 48 throw conditions | (a) PASS: max latency 100 ms (budget 125), none missed; (b) FAIL: 30 false triggers in 8,100 no-release and 44 early fires in 14,400 throws, all early fires at A 1 g, T_w 0.5 s; (c) PASS: lowest 285 of 300 (`bin/throw_detect`, a597540); #23 |
| E9-sim-detect2 | D2: D1's magnitude run plus a gyro check that the motion is torque-free over the run (detector inertia PLACEHOLDER), same sequences as E9-sim-detect; IMU-model sim (a, b) and estimated-attitude, ideal-position sim with heading aligned (c) | as E9-sim-detect | as E9-sim-detect, with D2 | (a) PASS: D2 latency equals D1's in every throw, max 100 ms, none missed; (b) PASS: 0 false triggers in 8,100 no-release and 0 early fires in 14,400 throws (D1 control: 30 + 44); (c) PASS: lowest 296 of 300. Rests on the PLACEHOLDER hand rotating the drone during its 0 g phase; detector Izz off 10% puts up to 328 of 14,400 latencies past 125 ms (`bin/throw_detect2`, e364015); #23, #25 |
| E9-sim-detect2 (floor) | E9-sim-detect2 with the floor's reaction (#74, session 27) | as E9-sim-detect2 | as E9-sim-detect2 | (a), (b), (c) PASS, with the same numbers. Only the J iso stress line moves: 6,960 missed (was 6,736), latency max 720 ms (was 972); detections that came after the drone reached the floor are gone (`bin/throw_detect2`, d6b782d) |
| E9-sim-detect3 | D3: D2 with any precession rate within +-beta of the detector's accepted (an inertia-ratio band, beta PLACEHOLDER), detector Izz x0.8-x1.2, same sequences as E9-sim-detect2; IMU-model sim | (a) latency; (b) false triggers, at each detector Izz scale | (a) every release detected, max latency <= 125 ms in all 48, at each of Izz x0.8, x0.9, x1.0, x1.1, x1.2; (b) zero false triggers in 8,100 no-release and 14,400 throw sequences at each | (a) PASS at all five: latency 100 / 100 / 100 ms, equal to D2's at the true inertia in every throw, D2's 120 + 328 over-budget throws inside 100 ms; (b) PASS at all five: 0 + 0. Outside the band (Izz x0.7 / x1.3) restarts return (72 / 224 over budget). Rests on the PLACEHOLDER hand changing \|w\| (`bin/throw_detect3`, 06a57d1); #25 |
| E9-sim-detect3 (floor) | E9-sim-detect3 with the floor's reaction (#74, session 27) | as E9-sim-detect3 | as E9-sim-detect3 | (a) and (b) PASS at all five, as before. Outside the line, the same mechanism: D3 J iso misses 936 (was 784), D2 Izz x0.8 / x1.2 1,136 / 1,232 (were 1,040 / 1,144) (`bin/throw_detect3`, 5453410; control D2 J iso repointed to 6,960) |
| E9-sim-lh | Lighthouse yaw fix (PLACEHOLDER two-station model, 4 photodiodes on top, the hand covering some while held) fused into the Mahony estimator, over the session 08 hand range with a level table; IMU- and Lighthouse-model sim (a), estimated-attitude, ideal-position sim (b) | (a) release heading and tilt error p95; (b) throw success, D3-armed and on the timer | (a) heading p95 <= 0.1 rad and tilt p95 <= 0.2 rad in all 48; (b) >= 95% in all 48, D3-armed and at 50 / 100 / 150 ms | run (session 11): (a) PASS, (b) PASS; stress misses at sigma x 4 and rectangle / 3 (both FAIL (a)); #29 |
| E9-sim-pos | Throw recovery that a position estimate can fail (#52): E2-sim-out's throws with the controller on the estimate, scored against the same throw flown on the true position; estimated-state sim | per throw: E9's ok, and max \|p - p_ref\| from arming to 8 s (p_ref: the same throw, controller on the true position) | >= 95% of 300 throws ok and within 5 cm of p_ref at 50 / 100 / 150 ms, tilt mode and bias mode; E9's lines unchanged | PASS in sim: ok_pos 292-298 of 300 for tilt and bias mode; fails a 6-8 cm feedback offset (0 of 300) that E9's line passes; does not separate the filters, as E2-sim's passes too with the lowest D p95 (25.97-28.06 mm against 37.49-40.31 tilt), #58 (`bin/throw_pos`, d47b49a) |
| E9 | Hand-throw recovery on hardware | success rate, altitude lost (p50/p95), time to hover | set after sim-vs-bench check | not started |
| E10 | Show timing | clock offset between drones; LED sync error (camera-timed); trajectory tracking error | clock < 1 ms; LED < 1 frame at 60 fps | not started |
| E11 | Human-reactive latency | dancer motion -> drone motor command latency, p50/p95 | set after first measurement | not started |
| E12 | Acoustics | dBA at 1 m at hover thrust, 1/3-octave spectrum, blade-pass tone prominence; thrust per watt | >= 6 dB below stock-prop baseline at equal thrust | not started |
| E13 | Stackability | drones per liter, stack pitch (mm), deploy time for N, charge-through-stack works | measure | not started |
| E14 | Autonomous swarm | formation error and collisions, decentralized vs ground-planner, with 20% packet loss | no pair < 25 cm | not started |

## Sim parameters are placeholders

`QuadParams::micro45()`: 45 g, inertia 2.4e-5 / 2.4e-5 / 4.0e-5 kg m^2, motor offset 32 mm,
2.5:1 thrust-to-weight, 20 ms motor lag, yaw torque coefficient 0.01 m. None measured: all PLACEHOLDER. Replace with
the weighed airframe, bifilar-pendulum inertia and thrust-stand data before trusting any gain.

The floor (session 27, #74): a rigid point contact at z = 0 that holds z >= 0 and v_z >= 0 in the plant, and from the
floor commit on also holds the accelerometer's vertical specific force at g when the drone rests on it. There is no
impact, friction or torque. PLACEHOLDER.

The thrust touchdown rule (session 28, #77): 0.9 of hover thrust, a 0.05 m band, 0.5 s, from the setpoint at `z_min`.
PLACEHOLDER. The sim-only `accel_no_floor` switch gives the estimator the pre-#74 reading.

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

**Session 30 (#50).** `bin/throw_est`'s truth control now computes E9-sim at the commit it runs on (`sim::refrows::e9`,
`bin/throw`'s loop) instead of comparing with fixed counts. At 082ccaa (clean) it prints what it printed at 053dc51,
every line but the provenance line. No line or threshold changed.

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

**Session 30 (#50).** `bin/throw_est2`'s controls now compute their reference rows at the commit they run on: E9-sim by
`bin/throw`'s loop and E9-sim-est by `bin/throw_est`'s (`sim::refrows::e9`, `est`), never by `refrows::est_gate` or
`est2_policy`, which are copies of this binary's own loop. At 082ccaa (clean) it prints what it printed at 053dc51,
every line but the provenance line. No line or threshold changed.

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

**Session 30 (#50).** `bin/throw_est3`'s controls now compute their reference rows at the commit they run on, by
`bin/throw`'s and `bin/throw_est2`'s loops (`sim::refrows::e9`, `est_gate`, `est2_policy`), never by `refrows::est3`,
its own loop. At 082ccaa (clean) it prints what it printed at 053dc51, every line but the provenance line. No line or
threshold changed.

## E9-sim-cal registration (session 04, committed before any E9-sim-cal code or run)

**Question (#15, from #2).** #2 sets the gyro-bias spec at throw time to |b| <= 0.05 rad/s and says to meet it with a
stationary calibration before pick-up. Session 01 showed the stakes: at b = 0.2 rad/s throw success roughly halves, and
z bias alone does it. Does a short stationary calibration with a stillness check meet the spec, refuse windows that
motion has corrupted, and bring b = 0.2 throws back to the E9-sim-est2 pass line?

**Domain.** Parts A and B: IMU-model sim. The readings come from prescribed motion with no flight dynamics: the drone sits,
or is moved, while the window runs. Part C: estimated-attitude, ideal-position sim, the E9-sim-est2 protocol.

**Calibration (fixed now; every number PLACEHOLDER until a real IMU is measured, #5).**
- Window: 1000 gyro and accelerometer samples at 1 kHz (1.0 s). Bias estimate b_hat = mean gyro reading over the window.
- Stillness check: all three must hold, or the calibration is refused and the drone does not arm.
  1. Per-axis gyro standard deviation over the window <= 0.10 rad/s (twice the PLACEHOLDER white noise).
  2. The angle between the mean accelerometer reading of the first and second halves of the window is <= 0.01 rad.
  3. | |mean accelerometer reading| - g | <= 0.05 g.
- Use: b_hat is subtracted from every later gyro sample, and the Mahony bias integral still runs on top. With the sim's
  constant bias, that flight is exactly a flight with gyro bias b - b_hat. So Part C runs E9-sim-est2 with
  `ImuParams::gyro_bias = b - b_hat`.

**IMU during the window (same model as in flight, PLACEHOLDER).** Gyro = body rate + b + white noise 0.05 rad/s (new
`Rng(19)`). Accelerometer = R^T (a_world + g z) + white noise 0.05 m/s^2 (new `Rng(23)`). The drone starts level. Bias
direction per window from `Rng(7)`, the E9-sim-est directions, so Part C pairs with E9-sim-est2. Not modeled: bias
instability and flicker noise, temperature drift, the time between calibration and throw, Earth rate
(7.3e-5 rad/s, about 700 times below the spec), table vibration.

**Part A, residual.** Still windows, 300 per condition: b = 0, 0.05, 0.2, 0.5 rad/s (random direction) and 0.2 on z only.
Pass line: at every b, >= 99% of windows are accepted, and every accepted window has |b_hat - b| <= 0.05 rad/s (the max over
300, not a percentile).

**Part B, stillness check.** 300 windows per condition at b = 0.2 rad/s (random direction), with motion during the window.
Axes per window come from a new `Rng(29)`.
- tilt: constant world-frame rotation at 0.1 rad/s about a random horizontal axis.
- pick-up: at t = 0.5 s, a 0.3 s half-sine pulse with world rotation peaking at 1.5 rad/s about a random axis and vertical
  acceleration peaking at 3 m/s^2. PLACEHOLDER, not measured hand motion.
- yaw: constant rotation at 0.1 rad/s about vertical.
Pass line: >= 99% of tilt windows and >= 99% of pick-up windows rejected. Yaw has no pass line. A constant rotation about
gravity leaves the accelerometer unchanged and looks like bias to the gyro, so no check built from these two sensors can see it.

**Part C, end to end.** E9-sim-est2 unchanged (300 throws per delay, seeds 42 / 11 / 13 / 7, `ThrowAccelPolicy::default()`).
Before each throw, one still calibration window with that throw's bias draws b_hat; the throw then flies with bias b - b_hat.
A refused calibration counts as a failed throw. Conditions, calibrated: b = 0.05, 0.2 (random direction), 0.2 z-only.
Uncalibrated rows at the same b are run too.
Controls (the run is VOID, before any calibrated row, if either fails): truth reproduces E9-sim, and the uncalibrated policy at
b = 0.05 and 0.2 reproduces the E9-sim-est2 rows (ok and crash, 5 delays). Uncalibrated 0.2 z-only is informational.
Pass line: calibrated, >= 95% success at every arm delay <= 150 ms, for each of b = 0.05, 0.2 and 0.2 z-only.

**What the physics suggests.** The mean of N white-noise samples has a per-axis error of sigma / sqrt(N) = 0.05 / sqrt(1000)
= 0.0016 rad/s. That is 30 times below the spec, so A is a test of the implementation, not of physics, under this model. On
hardware, bias instability and 1/f noise set the floor instead (#5). Tilt rotation turns the accelerometer by
omega T / 2 = 0.05 rad between the half-windows, five times the threshold. A pick-up's rate pulse gives a gyro standard
deviation around 0.3-0.5 rad/s. A constant yaw rate is absorbed into b_hat: a 0.1 rad/s residual, twice the spec.

**Prediction.**
- A: PASS. Residual norm p95 about 0.005 rad/s and max < 0.01 at every b; 100% of still windows accepted.
- B: PASS. Tilt and pick-up 100% rejected. Yaw: about 100% accepted, residual about 0.10 rad/s. So the calibration has to
  happen with the drone set down (pad or stack), never in the hand.
- C: PASS. The calibrated rows are within 0.3 points of the E9-sim-est2 b = 0 row (99.7 / 99.3 / 97.7%) at every delay
  <= 150 ms. Uncalibrated 0.2 z-only: 35-50% at <= 150 ms.
- Calibration: the PASS calls are near-certain under this IMU model. That is a property of the model, not evidence for
  hardware.

## E9-sim-cal result (session 04; registration above unchanged)

`cargo run --release -p murmur-sim --bin gyro_cal`, sha 2c5f825, tree clean, rustc 1.99.1, run once. Calibration and IMU
values are PLACEHOLDER. Part C controls reproduced: truth = E9-sim; uncalibrated policy at b = 0.05 and 0.2 = E9-sim-est2.

**Part A (IMU-model sim): PASS.** 300 still windows per condition, 300 accepted in every condition. The residual |b_hat - b| is
p50 0.0023, p95 0.0044, max 0.0056 rad/s at b = 0, 0.05, 0.2, 0.5 and 0.2 z-only. It is identical across b to 1e-8 because
the noise draws are shared and a constant bias subtracts out exactly. The worst window is 9 times below the 0.05 spec.

**Part B (IMU-model sim): PASS.** Tilt rotation at 0.1 rad/s: 300 of 300 refused (accelerometer turned). Pick-up: 300 of 300
refused (gyro not still). Yaw rotation at 0.1 rad/s (no line): 300 of 300 accepted, residual p50 0.100, max 0.105 rad/s, twice
the spec. That is the blind spot, as predicted.

**Part C (estimated-attitude, ideal-position sim): PASS.**

| condition | 50 ms | 100 ms | 150 ms | 200 ms | 300 ms | flight bias p95 |
|---|---|---|---|---|---|---|
| truth (E9-sim) | 99.7% | 99.3% | 97.7% | 94.3% | 67.0% | |
| uncalibrated b = 0.05 | 99.7% | 99.3% | 97.7% | 94.3% | 67.3% | 0.05 rad/s |
| uncalibrated b = 0.2 | 39.0% | 38.3% | 38.3% | 37.0% | 25.7% | 0.2 |
| uncalibrated b = 0.2 z-only | 0.0% | 0.0% | 0.0% | 0.0% | 0.0% | 0.2 |
| calibrated b = 0.05, 0.2, 0.2 z-only (each) | 99.7% | 99.3% | 97.7% | 94.3% | 67.0% | 0.0044 |

No calibration was refused. Each calibrated row equals E9-sim throw for throw in ok and crash counts at every delay.
Uncalibrated 0.2 z-only fails every throw by not settling; crashes are 1 / 2 / 7 / 18 / 102.

**Prediction scored.** Hit: A PASS, residual p95 about 0.005 and max < 0.01, 100% accepted; B PASS, tilt and pick-up 100%
refused, yaw accepted with about 0.10 rad/s; C PASS within 0.3 points of the E9-sim-est2 b = 0 row (exact). Miss: uncalibrated
0.2 z-only was 0.0%, not 35-50%. Session 01's z-only diagnostic used the z component of a random direction (mean |z| 0.107 rad/s,
RMS 0.121, over the 300 `Rng(7)` directions, from a Python replica of the sim `Rng`); the full 0.2 on z leaves no throw settled within 8 s. The passes are what the white-noise model guarantees
(sigma / sqrt(N)); they test the implementation. Bias instability, 1/f noise and drift between calibration and throw (#5)
decide it on hardware.

**Cost of the yaw blind spot (diagnostic, not registered, `gyro_cal --diag`, sha e72d4ca, clean).** Part C at b = 0.2 (random
direction), with the calibration window rotating about vertical. Estimated-attitude, ideal-position sim.

| yaw rate during calibration | flight bias p95 | 50 ms | 100 ms | 150 ms |
|---|---|---|---|---|
| 0.02 rad/s | 0.023 rad/s | 99.7% | 99.3% | 97.7% |
| 0.05 rad/s | 0.053 rad/s | 99.7% | 99.3% | 97.7% |
| 0.10 rad/s | 0.103 rad/s | 93.7% | 93.0% | 89.0% |

A residual at the 0.05 rad/s spec costs nothing within 8 s; 0.10 rad/s fails the line through unsettled throws (18-26 per
cell). The window has to be taken with the drone set down. The 8 s horizon hides yaw drift that keeps growing (#2).

**Session 18 (#40).** The part C controls now compute their reference rows at the commit they run on (`sim::refrows`,
the E9-sim and E9-sim-est2 loops) instead of comparing with fixed counts. At e3a8663 (clean) `bin/gyro_cal` prints what
it printed at aa609bb, every line but the provenance line. No line or threshold changed.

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

**Session 30 (#50).** `bin/hand_throw`'s controls now compute E9-sim and E9-sim-est2 at the commit they run on
(`sim::refrows::e9`, `est2_policy`) instead of comparing with fixed counts. At 082ccaa (clean) it prints what it printed
at 053dc51, every line but the provenance line. No line or threshold changed.

## E9-sim-trigger registration (session 06, committed before any E9-sim-trigger code or run)

**Question (#19).** In E9-sim-hand (b), the held policy started at the start of the wind-up, by fiat. Can a trigger built only from
the IMU and existing firmware state start it, hold it from the table to release, and keep (b)'s lines? What happens if it
starts late or with the estimate already off? How long can held mode last against gyro drift?

**Domain.** Release error: IMU-model sim, PLACEHOLDER hand model. End to end: estimated-attitude, ideal-position sim,
PLACEHOLDER hand model.

**The trigger (T1, IMU only).** When the session-04 stillness calibration (`GyroCal`, defaults) accepts a window:
1. its bias estimate is subtracted from every later gyro reading;
2. the estimator's own bias estimate is reset to zero (attitude kept), so the bias is not removed twice;
3. held mode begins: `ThrowAccelPolicy::admit_held` decides accelerometer use until release.

From release, `ThrowAccelPolicy::default()` as in E9-sim-est2. Before acceptance, the magnitude gate. No new input.

A refused calibration never enters held mode; session 04 says the drone does not arm then. Release detection is by fiat at the
end of the wind-up, as registered in E9-sim-hand: free-fall readings are rejected either way. One IMU-only alternative is not
registered as its own design: enter held at the first detected motion after calibration. With calibration on the table it enters
at pick-up, no earlier than T1 and from the same state, so its only distinct risk is firing late. The late-start conditions
measure that. Triggers needing a new input (a button, a hand sensor, an app action) are not built; they are noted on #19 for Scott.

**Pre-release truth, per throw (every parameter PLACEHOLDER), at 1 kHz, built backward from the E9-sim release state.**
1. Table, still at attitude q_t for 10 s (the estimator converges with the raw biased gyro). The last 1 s is the calibration
   window.
2. Pick-up, 0.3 s. This is the session-04 pick-up pulse: body rate 1.5 sin(π τ) rad/s about a random axis, and vertical
   acceleration 3 sin(π τ) m/s^2.
3. Hold, T_h s, at the wind-up start attitude. Two motions:
   - tremor: body rate 0.5 sin(2π 8 t) rad/s about a random axis, plus world acceleration 0.05 g sin(2π 8 t) along a random
     direction;
   - sway: tremor plus 0.15 g sin(2π 1 t) along a random horizontal direction.
4. Wind-up: the E9-sim-hand model at T_w = 0.5 s, Ω = 4 rad/s, A = 0.25 or 1 g. Those were (b)'s worst and (a)'s worst
   conditions. Directions come from `Rng(43)` in E9-sim-hand order (paired).

The estimator starts at the true attitude with a zero bias estimate at the start of the table period.

**Gyro bias.**
- "cal": true bias 0.2 rad/s along `Rng(7)`, removed by the calibration, so the residual is whatever the calibration leaves
  (session 04: <= 0.0056 rad/s).
- "spec": the residual after calibration is set to 0.05 rad/s along the same direction, the #2 spec limit.

The flight sees the same residual.

**Noise streams.** One pre-release stream per sensor (gyro `Rng(31)`, accelerometer `Rng(37)`), with the E9-sim-est IMU model.
Axes and directions come from `Rng(53)`, the off-estimate axis from `Rng(59)`. Flight streams (11, 13) are untouched.

**Conditions.**
- Main grid (the pass line), 32 conditions: T_h = 0, 2, 10, 30 s × hold motion tremor or sway × A = 0.25 or 1 g × residual cal
  or spec, with T1 entry. At T_h = 0 the two hold motions are identical, which is a consistency check.
- Late start (no line), 4 conditions. A trigger that fires late: calibration and reset as T1, but held mode begins at a fraction
  f = 0.25 or 0.5 of the way into the wind-up, with the magnitude gate before. A = 0.25 or 1; T_h 2 s, tremor; residual cal.
- Already off (no line), 8 conditions. At T1 entry the estimate is turned by a pure tilt e0 = 0.05, 0.10, 0.15 or 0.20 rad
  (`tilt_error`, axis `Rng(59)`). T_h = 0 or 10 s, tremor, A 0.25, residual cal.
- Gyro-only hold (no line), 6 conditions: as the main grid (tremor, A 0.25), but no accelerometer during the hold.
  T_h = 2, 10 or 30 s × cal or spec. Release error only.

**Metrics.** Release tilt error p50 / p95 / max. Calibration acceptances (expected 300 / 300). Throw success at 50 / 100 / 150 ms
(300 throws, E9-sim-est2 protocol) for every condition except gyro-only.

**Controls (VOID before any trigger row).**
- Truth reproduces E9-sim at 50 / 100 / 150 ms.
- From-state with an untouched estimator reproduces E9-sim-est2 at b = 0 and 0.05.
- The E9-sim-hand (b) path is unchanged: held from the wind-up start at b 0.05, T_w 0.5, A 0.25, Ω 4 gives release
  p50 / p95 / max 0.019 / 0.030 / 0.045 rad, and ok 299 / 298 / 293, crash 1 / 2 / 7 (session-05 output at d8b7558).

**Pass line.** In every one of the 32 main conditions: release tilt error p95 <= 0.20 rad AND >= 95% success at every arm delay
<= 150 ms. These are E9-sim-hand (b)'s lines, with T1 replacing entry by fiat.

**How long held mode can last (computed before the run).**
- Held mode can only drift while it rejects. If no reading is admitted, the tilt error grows at the residual's tilt component,
  at most |r| rad per second.
- Once the estimate is more than 0.1 rad off, held mode also rejects a correct still reading, and it locks out until release.
  Worst-case lockout time 0.1 / |r|: 17.9 s at the session-04 worst residual (0.0056 rad/s), 2.0 s at the 0.05 rad/s spec.
- The 0.2 rad release spec is reached at 0.2 / |r|: 35.7 s and 4.0 s.
- A hold that keeps readings inside 0.1 rad of the estimate keeps correcting, and these limits do not bind. The T_h sweep tests
  that for tremor and sway; the gyro-only rows measure the bound.

**What the physics suggests.**
- At entry, the estimate is converged: 10 s on the table is long enough for the Kp 2 / Ki 1 filter at 0.2 rad/s.
- The pick-up reads up to 1.31 g, outside the gate for most of its 0.3 s, so the gyro carries it: at most 0.015 rad at the spec
  residual.
- Tremor moves the reading at most 0.05 rad and sway at most 0.149 rad. Held mode admits the tremor readings, and the sway
  readings for about 46% of each cycle, both signs equally, so the estimate wobbles by about 0.01-0.02 rad. No drift builds up.
- The wind-up then costs what it cost in (b).
- Late start: the gate error built before entry stays. The push is about 15% done at f = 0.25 and 50% at f = 0.5.
- Already off: below 0.1 rad the hold readings are admitted and pull the estimate back (time constant about 1 s). At e0 >= 0.15
  the tremor reading is at least 0.10 rad from the estimate and is rejected, so it locks out.

**Prediction.**
- Main grid: **PASS.** Release p95 <= 0.05 rad in all 32 conditions; p95 at T_h = 30 s within 0.01 rad of T_h = 2 s for both
  motions and residuals; 299 / 298 / 293 ok in all 32 (>= 97.3% at 150 ms). Calibration accepts 300 / 300 everywhere.
- Late start:

  | f | A = 1 g, p95 | A = 0.25 g, p95 |
  |---|---|---|
  | 0.25 | 0.04-0.09 rad | 0.03-0.06 rad |
  | 0.5 | 0.12-0.18 rad | 0.08-0.12 rad |

  All four >= 95% at 150 ms.
- Already off:

  | e0 | T_h = 0, p95 | T_h = 10 s, p95 |
  |---|---|---|
  | 0.05 | e0 + 0-0.03 rad | <= 0.05 rad (converged) |
  | 0.10 | e0 + 0-0.03 rad | <= 0.05 rad (converged) |
  | 0.15 | e0 + 0-0.03 rad | 0.12-0.18 rad (mostly locked out) |
  | 0.20 | e0 + 0-0.03 rad | 0.20-0.23 rad (locked out, above the spec) |

- Gyro-only hold: p95 about |r| T_h, plus up to 0.03 from the wind-up:

  | T_h | spec residual | cal residual |
  |---|---|---|
  | 2 s | 0.08-0.13 rad | <= 0.03 rad |
  | 10 s | 0.40-0.53 rad | <= 0.06 rad |
  | 30 s | > 1 rad | 0.08-0.17 rad |

- Softest call: that sway does not drag the estimate (no creep), and that e0 = 0.10 converges rather than locks out.

## E9-sim-trigger result (session 06; registration above unchanged)

Run once: `cargo run --release --bin held_trigger` at be0e22a (code 5b8d5b8, plus one test strengthened in be0e22a), tree
clean, rustc 1.99.1 (rustup stable), release, started 2026-12-04T00:57:30Z, 14.0 s wall. Every hand, IMU and airframe
parameter is PLACEHOLDER.

Controls reproduced:
- truth = E9-sim: ok 299 / 298 / 293, crash 1 / 2 / 7;
- from-state = E9-sim-est2 at b = 0 and 0.05;
- the E9-sim-hand (b) row: release 0.019 / 0.030 / 0.045 rad, ok 299 / 298 / 293.

Calibration accepted 300 / 300 in every condition, and the tilt error at entry was 0.000 rad (p95).

**Pass line: FAIL, end to end; the release part passes.**
- Release tilt error p95 is at most 0.163 rad across the 32 main conditions:
  - tremor holds: 0.005-0.041 rad;
  - sway holds (T_h > 0): 0.052-0.163 rad.
- Every one of the 32 conditions is below 95% at every arm delay. Success is 36-72 of 300 at 150 ms (12.0-24.0%), and 36-75 at any delay.
- Domains: release error is IMU-model sim, PLACEHOLDER hand model. End to end is estimated-attitude, ideal-position sim, PLACEHOLDER hand model.

**Diagnostic, not registered** (`bin/held_trigger_diag`, e503a76, clean; written after the run). Six main conditions were
re-flown with the same draws. Its as-run counts equal the registered rows. In each, the yaw part of the estimate error at
release, and the success when the release truth is turned about vertical to the estimate's heading (estimator untouched, so the
remaining error is pure tilt):

| condition | heading error p50 / p95 | success at 150 ms, heading aligned |
|---|---|---|
| cal, T_h 0 | 0.940 / 1.928 rad | 295 / 300 |
| spec, T_h 30 s | 1.675 / 3.055 rad | 292 / 300 |

The other four conditions fall between these. Aligned success is 292-299 at every delay, against 36-75 as run (any delay).

The cause: there is no heading reference. On the table, the bias component along body up (0.2 rad/s total) is unobservable
from gravity and integrates into heading for 10 s before calibration. After calibration, the residual's vertical component keeps
integrating through the hold. Ideal position is given in the true world frame, so a heading error rotates the position loop.
E9-sim-hand (b) never showed this: its hand phase was at most 0.5 s (T_w = 0.15-0.5 s) and started from the true attitude. The #13 release spec (0.2 rad)
is a tilt spec. Heading at release was never given a spec or a measurement, and it is the binding constraint here. The
mechanism itself was not new: E9-sim-est (session 01) found that a z-axis bias collapses throws through yaw drift (#2), and
E9-sim-cal (session 04) measured 0.0% with an uncalibrated yaw-only bias. My prediction did not apply either.

**Stress rows (no line).**

| condition | release tilt p95 | success at 150 ms |
|---|---|---|
| late start f = 0.25, A = 0.25 / 1 g | 0.061 / 0.142 rad | |
| late start f = 0.5, A = 0.25 / 1 g | 0.152 / 0.259 rad (A = 1 above the spec) | |
| already off e0 = 0.05 / 0.10 / 0.15 / 0.20, T_h = 0 | 0.047 / 0.084 / 0.154 / 0.204 rad | |
| already off, same e0, T_h = 10 s | 0.016 / 0.016 / 0.178 / 0.228 rad | |
| gyro-only hold, cal residual, T_h 2 / 10 / 30 s | 0.017 / 0.034 / 0.098 rad | not flown |
| gyro-only hold, spec residual, T_h 2 / 10 / 30 s | 0.134 / 0.528 / 1.516 rad | not flown |

- Already off: entries at 0.10 rad or less converge; 0.15 and 0.20 lock out. The admitted fraction of the hold was 0.17 at 0.15
  and 0.00 at 0.20.
- Throw success in the late and off rows is low as well (53-67 at 150 ms), with the same heading confound.

**Prediction scored.**

| Prediction | Observed | Score |
|---|---|---|
| Main grid PASS | FAIL (end to end) | miss |
| Release p95 <= 0.05 in all 32 | tremor yes; sway up to 0.163 | miss |
| T_h = 30 within 0.01 of T_h = 2 | tremor yes; sway cal 0.053 → 0.099 | miss for sway |
| 299 / 298 / 293 ok in all 32 | 36-75 at any delay | large miss |
| Calibration 300 / 300 | 300 / 300 | hit |
| Late, f = 0.25 | A = 0.25 0.061 (outside 0.03-0.06); A = 1 0.142 (outside 0.04-0.09) | miss |
| Late, f = 0.5 | A = 0.25 0.152 (outside 0.08-0.12); A = 1 0.259 (outside 0.12-0.18) | miss |
| Late, >= 95% at 150 ms | 53-57 | miss |
| Already off, T_h 0, e0 + 0-0.03 | 0.047, 0.084 (below e0), 0.154, 0.204 | 2 hits, 2 misses |
| Already off, T_h 10 | <= 0.05, <= 0.05, 0.12-0.18, 0.20-0.23 all as predicted | hit (4 of 4) |
| Gyro-only hold | all in range except spec T_h 2 s (0.134, above 0.08-0.13) | 5 hits, 1 miss |

The two soft calls: e0 = 0.10 converging was a hit. No sway creep was a miss. The held gate admits sway readings selectively:
those on the side the estimate already leans toward are admitted more, so the estimate is pulled toward the edge of the
0.1 rad cone (a hypothesis, not tested).

**Probes, before the run.**
- Thirteen code mutants against the tests only. The first batch of my harness reported nothing usable: zsh does not word-split
  an unquoted `$T`, so cargo ran no tests. I fixed it and made it report the suite count.
- Ten were killed on the first valid pass. S2 (hold rotation sign), S8 (no pick-up lift) and S9 (no sway) survived. I
  strengthened my new test with a per-step attitude/rate check and the accelerations (be0e22a), and all three are killed now.
- The per-step check first used `quat_angle`, whose f32 `acos` cannot resolve below about 7e-4 rad. It now uses component distance.
- The binary's void probe exits 2 with no trigger rows. It was filtered to control lines, so no result was seen.
- The pass-line branch probe ran after this result. A mutant with the success threshold lowered to 10% prints PASS, so both branches are reachable.

**What this does not show.**
- Real hands: every motion is a guess.
- Whether a real system would have this heading problem. That depends on the position system and its frame, which is not
  modeled. A heading reset at calibration would not fix it unless the position frame is also defined at calibration.
- The heading tolerance at release, which was never measured.
- Position is ideal, and nothing here has touched hardware.

**Session 30 (#50).** `bin/held_trigger`'s controls now compute E9-sim, E9-sim-est2 and the E9-sim-hand (b) row at the
commit they run on (`sim::refrows::e9`, `est2_policy`, `hand`: `bin/hand_throw`'s loop). At 082ccaa (clean) it prints
what it printed at 053dc51, every line but the provenance line. No line or threshold changed.

## E9-sim-heading registration (session 07, committed before any E9-sim-heading code or run)

**Question (#20).** E9-sim-trigger (session 06, PR #21) kept the release *tilt* estimate inside the 0.2 rad spec from #13
and still failed the throw line. An unregistered diagnostic put the failure on heading error at release (p50 0.94-1.68 rad).
How large a heading error in the release estimate can the throws absorb before the E9-sim-est2 pass line fails? This is
E9-sim-est3 (session 03) with heading in place of tilt.

**Domain.** estimated-attitude, ideal-position sim, as E9-sim-est3. Ideal position is in the true world frame.

**Unchanged.** Protocol, seeds (IC 42, gyro noise 11, accel noise 13, bias direction 7, tilt axis 17), IMU model
(PLACEHOLDER), Mahony gains and gate, `ThrowAccelPolicy::default()` (0.10 rad, 2.0 s), the controller. Neither the
estimator, the policy nor the controller is changed. Gyro bias b = 0, 0.01, 0.05 rad/s. Delays 50-300 ms. 300 throws.

**Conditions.** The initial estimate is q_est = R_z(s psi0) * T(axis, e_t) * q_true: T is session 03's world-frame tilt
error (`tilt_error`), R_z a rotation about the *world* vertical, s = +1 or -1 per throw from a new `Rng(61)`, the same 300
signs in every cell (paired). The estimate's "up" is then off by exactly e_t, and its heading by exactly psi0.
- Main grid: e_t = 0 (no tilt error, inside the 0.2 rad spec), psi0 = 0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.75, 1.00,
  1.50 rad. Two estimators per cell, the policy and the plain gate.
- Combined grid (reported, no pass line): e_t = 0.20 rad, the edge of the tilt spec, at the same psi0. Policy only.

**Controls (the run is VOID if any fails, checked before any psi0 > 0 row runs).** In the same binary: truth reproduces
E9-sim. At psi0 = 0, through the new initial-error code path, the policy reproduces E9-sim-est2 and the gate E9-sim-est
(e_t = 0), and the policy reproduces E9-sim-est3's e0 = 0.20 rows (e_t = 0.20). Ok and crash counts, 3 b x 5 delays. The
E9-sim-est3 constants come from `bin/throw_est3` rerun at this session's base (b469311), since session 03 recorded only the
150 ms cells.

**Pass line.** With the policy and e_t = 0, >= 95% success at every arm delay <= 150 ms, for every b <= 0.05, at every
psi0 <= 0.20 rad. Why 0.20: it is the tilt spec, so a heading spec there would make the release requirement one angle;
and 0.17 rad is the worst calibration residual (0.0056 rad/s, E9-sim-cal A) integrated over a 30 s hold, the drift left
if heading were reset at calibration (one option in #20). Reported with it: **tolerance**, the largest psi0 in the grid
at which the line holds and holds at every smaller psi0, for the policy, the gate, and the combined grid, with the cells
either side of it.

**What the physics suggests.** Heading does not enter the tilt estimate: the accelerometer sees only "up", so neither the
policy nor the gate can see or correct psi0, and it stays for the whole flight (plus drift b_z t, at most 0.4 rad in 8 s at
b = 0.05). The attitude loop drives the *estimate* to the commanded attitude, so the true horizontal thrust is the command
rotated by -psi0 about vertical: the position loop has rotated feedback. Linearized (x'' = -R(-psi) (kp x + kd x' + ki
integral x), kp 4, kd 3.2, ki 1, the inner loops as one first-order lag tau), it loses stability at psi_c = 1.22 rad for
tau = 0, 1.05 at 0.05 s, 0.92 at 0.09 s, 0.75 at 0.15 s. Here kq = 15 and a 20 ms motor lag give tau of about 0.09 s, so
psi_c is about 0.9 rad. Below that, the slowest PD pole's decay rate falls from 2.1 /s at psi = 0 to 1.8 (0.2), 1.2 (0.5)
and 0.47 (0.75). Settling from about 1 m to < 10 cm RMS by 6 s needs a decay rate of about 0.5 /s, so 0.75 rad is
marginal. The integrator pole (-0.33 /s) does not move, and acts only within 0.3 m. Saturation (4 m/s^2, 0.52 rad tilt)
is not in the linear model. Altitude and tilt do not depend on heading, so the added failures should be unsettled drift
and spirals, not crashes. Session 06's 12-24% at 150 ms with release heading p50 0.94-1.68 rad fits psi_c near 0.9.

**Prediction.**
- Policy: **PASS** at psi0 <= 0.20. Tolerance 0.50 rad: the line holds through 0.50 and fails at 0.75.
- At psi0 = 1.00 and 1.50 the policy is below 50% at 150 ms.
- Crashes stay within +-2 of psi0 = 0 in every cell at delays <= 150 ms, at every psi0; the added failures are unsettled.
- Gate: tolerance "none" (it fails at psi0 = 0). The policy is at or above the gate in every cell with psi0 <= 0.75.
- Combined grid (e_t = 0.20): tolerance 0.20 rad. It starts with 4 throws of margin at 150 ms (289 of 300).
- Calibration: session 03's tolerance missed by one grid step, optimistic; session 06 missed outright. The softest
  prediction is the combined tolerance, then 0.50 holding.

## E9-sim-heading result (session 07; registration above unchanged)

Domain: estimated-attitude, ideal-position sim. `cargo run --release -p murmur-sim --bin throw_heading`, sha 4b42e57, tree
clean, rustc 1.99.1, 300 throws per cell, run once (130 s). All controls reproduced: truth = E9-sim; at psi0 = 0 the policy =
E9-sim-est2, the gate = E9-sim-est, and the policy with tilt 0.20 = E9-sim-est3's e0 = 0.20 rows (ok and crash, 3 b x 5 delays).

Success at 150 ms arm delay (b = 0.01 is within 3 points of b = 0 at every psi0 <= 0.30):

| psi0 (rad) | policy b=0 | policy b=0.05 | gate b=0 | gate b=0.05 | policy, tilt 0.20, b=0 | policy, tilt 0.20, b=0.05 |
|---|---|---|---|---|---|---|
| 0 | 97.7% | 97.7% | 93.3% | 92.3% | 96.3% | 96.3% |
| 0.1 | 97.7% | 97.7% | 93.3% | 93.0% | 96.0% | 96.0% |
| 0.2 | 97.7% | 96.3% | 91.0% | 87.7% | 95.7% | 93.0% |
| 0.3 | 97.7% | 81.3% | 88.0% | 68.7% | 91.3% | 76.3% |
| 0.4 | 85.0% | 60.3% | 34.7% | 41.7% | 80.0% | 51.7% |
| 0.5 | 1.3% | 38.7% | 2.0% | 14.7% | 6.0% | 36.3% |
| 0.75 | 0.0% | 0.0% | 0.0% | 0.3% | 0.0% | 0.0% |
| 1 | 0.0% | 0.0% | 0.0% | 0.0% | 0.0% | 0.0% |
| 1.5 | 0.0% | 0.0% | 0.0% | 0.0% | 0.0% | 0.0% |

**Pass line: PASS** (the policy, tilt 0, holds the E9-sim-est2 line at psi0 = 0, 0.10 and 0.20; lowest cell 289 of 300).
**Tolerance: 0.20 rad** with the policy (lowest line cell 289 at 0.20; 244 at 0.30, which is b = 0.05 at 150 ms). By bias,
b = 0 and 0.01 hold through 0.30 (lowest 293 and 292) and fail at 0.40 (255 and 225); b = 0.05 binds. The gate holds at no
psi0 (lowest 277 at 0). **Combined (tilt 0.20): tolerance 0.10 rad** (lowest 288 at 0.10, 279 at 0.20).

The cliff is steep: at b = 0 the policy goes from 293 at 0.30 to 255 at 0.40 and 4 at 0.50. At 0.50, b = 0.05 does better
than b = 0 (116 vs 4): with a random sign per throw, the bias drift takes heading back toward zero in some throws.

Where the failures are, at delays <= 150 ms (crash change against psi0 = 0, over b and delay):
- Policy: -1 to +2 through psi0 = 1.00, -4 to +1 at 1.50. The added failures are unsettled.
- Gate: +1 to +4 at 0.50, +18 to +38 at 0.75, +146 to +168 at 1.00, +229 to +273 at 1.50.
- Combined: +2 to +5 at 0.75, +57 to +72 at 1.00, +215 to +225 at 1.50.

The tilt estimate does not stay put. Tilt-estimate error p95 at 8 s, b = 0, 150 ms, by psi0 = 0 ... 1.50: policy 0.005,
0.006, 0.010, 0.021, 0.063, 0.169, 0.979, 1.171, 1.097 rad; gate 0.017, 0.034, 0.316, 0.482, 0.931, 1.214, 1.480, 2.063,
1.995 rad. A heading error that starts with no tilt error ends with one.

**Prediction scored.**
- Hit: PASS at psi0 <= 0.20. Gate tolerance none. Below 50% at 1.00 and 1.50 (0.0%).
- Miss: tolerance 0.20, not 0.50. At 0.50 the lowest cell is 4 of 300.
- Miss: combined tolerance 0.10, not 0.20.
- Miss, in part: crashes stay within +-2 only for the policy through 1.00. The gate and the combined grid crash.
- Miss: the policy is below the gate in 2 cells with psi0 <= 0.75 (0.50, b = 0, 150 ms: 4 vs 6; 0.75, b = 0.05,
  150 ms: 0 vs 1).
- Miss on mechanism: the physics section said heading does not enter the tilt estimate, so tilt and altitude would not
  depend on it. They do (the tilt p95 above). The linear analysis put the loss of stability near 0.9 rad; the success cliff
  is at 0.4-0.5, about half that. I first saw the coupling in a test mutant before the run (M3, a sign flip: a 3 s hover
  from a tumble at effective psi = -0.5 ended with 0.068 rad of tilt error). The registration was not edited.

**Attribution (diagnostic, not registered, `bin/throw_heading_diag`, sha 6dfc582, clean).** Same throws and signs, no
estimator: the controller sees the true attitude through a fixed heading error R_z(s psi0) (`Attitude::TruthRotated`),
so tilt is exact and the heading error neither grows nor drifts. Ideal-state sim with a fixed heading error. psi0 = 0
reproduces E9-sim.

| psi0 (rad) | 0 | 0.30 | 0.50 | 0.75 | 1.00 | 1.50 |
|---|---|---|---|---|---|---|
| ok of 300, 150 ms | 293 | 293 | 291 | 288 | 8 | 0 |
| lowest at 50-150 ms | 293 | 293 | 291 | 288 | 8 | 0 |

The controller alone holds the line through 0.75 rad and fails at 1.00, where the linear analysis put it (about 0.9).
With the estimator in the loop the cliff is at 0.4-0.5. So most of the lost tolerance is in the estimator: with a heading
error, the position loop's correction goes in a rotated direction, the drone keeps accelerating sideways, and accelerometer
samples admitted during that motion pull the tilt estimate off (the tilt p95 above). Not proven: no per-throw trace was
inspected, and the policy's 2 s window, after which it is the magnitude gate, was not separated out.

**Session 18 (#40).** The controls now compute their reference rows at the commit they run on (`sim::refrows`, the
E9-sim, E9-sim-est, -est2 and -est3 loops) instead of comparing with fixed counts. At e3a8663 (clean)
`bin/throw_heading` prints what it printed at aa609bb, every line but the provenance line. No line or threshold changed.

**Session 30 (#50).** The diagnostic `bin/throw_heading_diag`'s psi0 = 0 control now computes E9-sim at the commit it
runs on (`sim::refrows::e9`). At 082ccaa (clean) it prints what it printed at 053dc51, every line but the provenance
line. No line or threshold changed.

## E9-sim-detect registration (session 08, committed before any E9-sim-detect code or run)

**Question (#23).** Every throw so far armed the motors on a timer: "arm delay is an input, not a throw detector" (BUILDLOG,
2026-12-03). Can a release detector built only from the IMU, in `murmur-core`, replace the timer? Three parts: (a) how
late it fires after true release, (b) whether it fires without a release, and (c) the throw line with it in the loop.

**Domain.** (a), (b): IMU-model sim, PLACEHOLDER hand model. (c): estimated-attitude, ideal-position sim, PLACEHOLDER hand
model, with heading at release set to truth by construction (below).

**The detector (D1, IMU only, every number PLACEHOLDER).** Armed only while the session-06 `HeldTrigger` is in held mode
(after an accepted table calibration). It fires when the accelerometer magnitude stays below 0.3 g (2.94 m/s^2) for 100
consecutive 1 kHz samples, and then stays fired (latched). A sample at or above 0.3 g, or any sample while not held, resets
the count. Informational second setting D1-50: the same with 50 samples, for (a) and (b) only.

**Hand model (PLACEHOLDER).** Session 06's pre-release (table 10 s with the calibration in its last 1 s, pick-up 0.3 s, hold
T_h = 2 s with tremor, residual "cal" from a true bias of 0.2 rad/s), then session 05's wind-up over its full grid:
T_w = 0.15, 0.3, 0.5 s x A = 0.25, 0.5, 1, 2 g x Omega = 0, 4 rad/s (24 wind-ups). Seeds and draw order as in session 06's
`bin/held_trigger` (IC 42, bias direction 7, hand directions 43, motion 53, pre-release gyro 31 / accel 37; flight 11 / 13).
New: **the release itself**, a contact force that falls linearly to zero over T_r = 0 or 20 ms (PLACEHOLDER). During it,
the drone sags (acceleration -g t/T_r along world z). It is built backward, like the other phases, so that the state at
contact end is still the E9-sim release state. True release is contact end, and latency is measured from it.

**Handling sequences with no release (PLACEHOLDER), for (b).** Every one starts with the same table, pick-up and hold.
- Pump fake (24 x 300): the throw's wind-up, then a brake that takes the drone from the release velocity back to rest over
  T_b = T_w, with acceleration -(pi v0 / 2 T_b) sin(pi tau) and the body rate ramping down to zero. Then a 1 s tremor hold.
- Carry (300): 10 s of walking, a vertical bob of 0.25 g at 2 Hz plus the tremor.
- Set-down (2 x 300): a lowering of zero net velocity over 0.6 s, acceleration -a_d g sin(2 pi tau) along z, with
  a_d = 0.3 or 0.6 g. Then 1 s still.
- Stress (no line): set-down with a_d = 0.8 and 0.9 g.

**Metrics and pass lines.**
- **(a) Latency** from contact end to the sample at which D1 fires, as the time that sample is processed (100 samples of
  free fall give 100 ms). Reported as p50 / p95 / max over each of the 48 throw conditions (24 wind-ups x 2 T_r). Budget,
  from the throw line: the timer passes at arm delays <= 150 ms. The BUILDLOG design target puts detection, motor arm and
  spin-up inside that, so the budget is latency + arm (5 ms, PLACEHOLDER) + spin-up (20 ms, the modelled motor lag) <= 150 ms,
  which is **latency <= 125 ms**. The sim already models the spin-up after its arm delay, so this counts the 20 ms twice; I'm
  keeping the design target's accounting as margin. **Pass (a):** every release detected after contact end, and the max
  latency <= 125 ms in every condition. Throws where D1 fired before release are excluded from (a) and counted in (b).
- **(b) False triggers.** A false trigger is D1 firing in a no-release sequence, or before contact end in a throw sequence
  (motors armed in the hand). A near miss is a sub-threshold run of at least 50 samples (half of D1) while held that does not
  fire. Both are counted per condition. **Pass (b):** zero false triggers in all 8,100 no-release sequences (pump fake,
  carry, set-down) and all 14,400 throw sequences. The stress set-downs and D1-50 are reported, with no line.
- **(c) End to end.** Each throw is flown from the pre-release estimator state, with the session-06 throw policy, at
  arm delay = latency + 5 ms (the spin-up is the sim's motor lag). An early fire, a missed release (no fire within 1 s) or a
  refused calibration counts as a failed throw. Heading at release is set to truth by construction: the release truth is
  turned about vertical to the estimate's heading (`heading_aligned`, session 06), so the heading error at release is 0 rad,
  inside the 0.1 rad spec from #20. Tilt and bias are whatever the pre-release left. **Pass (c):** >= 95% success in every
  one of the 48 throw conditions.

**Controls (VOID before any detector row).** C1: truth reproduces E9-sim at 50 / 100 / 150 ms. C2: through the refactored
pre-release path, the condition T_w 0.5, Omega 4, A = 1 and A = 0.25, T_r = 0, flown on the timer without heading alignment,
reproduces session 06's rows "T1 cal 2 tremor" (A 1: tilt p50 / p95 / max 0.002 / 0.005 / 0.006 rad, ok 62 / 61 / 60,
crash 4 / 7 / 12; A 0.25: 0.006 / 0.016 / 0.026, ok 62 / 61 / 60, crash 7 / 7 / 14). These are from `bin/held_trigger`
rerun at the base 03f1666.

**What the physics suggests.**
- After release with the motors off, the accelerometer reads only drag and noise. Drag is at most 0.01 x 3 = 0.03 m/s^2, and
  the noise is 0.05 m/s^2 per axis. Both are far below 2.94, so D1 counts from the first free-flight sample: latency is
  100 ms at T_r = 0. With the ramp, the reading crosses 0.3 g at 0.7 T_r, 6 ms before contact end, so latency is 94 ms at
  T_r = 20 ms. The IMU sits at the centre of mass, so the spin adds nothing (not true on a real board).
- An accelerometer reads near zero whenever the hand accelerates the drone downward at about 1 g. That is free fall as
  far as any magnitude test can tell. In this hand model it happens in two ways (idealized, no other terms):
  - Swing at A = 1 g within about 15 degrees of vertical (either lobe): below 0.3 g for up to 127 ms at T_w = 0.5 s,
    76 ms at 0.3 and 38 ms at 0.15. About 3.4% of directions are within 15 degrees. A = 2 g gives only short crossings
    (<= 28 ms). A <= 0.5 g never goes below 0.3 g.
  - Push straight down (a downward throw) with peak P = pi v0 / (2 T_w g) near 1: below 0.3 g for up to 253 ms (T_w 0.5,
    v0 3.1 m/s), 152 ms (T_w 0.3, 1.9 m/s) and 76 ms (T_w 0.15, 0.94 m/s). The pump-fake brake does the same for upward
    throws. Only near-vertical directions (within about 17 degrees) and speeds in a band qualify, so it is rare: about 0.2%
    of draws at T_w 0.3.
  - Set-down: 97 ms at a_d = 0.8 g and 130 ms at 0.9 g. Never at 0.3 or 0.6 g (|f| >= 0.4 g).
- So D1's 100 ms window can't reject every hand motion in this registered range. Making it longer runs out of budget: the
  vertical A = 1 g swing at T_w 0.5 needs more than 127 ms. Separating the two needs more than accelerometer magnitude. The
  hand torques the drone, and free flight is torque-free, so the gyro could tell them apart, but that needs the inertia (a
  PLACEHOLDER), and it is not built. A grip or button input would also work, but that is out of scope, and it is noted on #23
  for Scott.

**Prediction.**
- (a) **PASS.** Every release is detected. Latency is 100 ms at T_r = 0 and 94 ms at T_r = 20 ms in every condition,
  within 1 ms. The max is 100 ms.
- (b) **FAIL.**
  - Pump fakes: 10-50 false triggers in 7,200. Most are at A = 1 g, T_w = 0.5 s (about 7 per 300). The rest come from
    downward pushes and upward brakes at T_w >= 0.3. There are none at T_w = 0.15.
  - Throw sequences: 15-80 early fires in 14,400, from the same wind-ups.
  - Carry and set-down at 0.3 and 0.6 g: zero, with no near misses.
  - Stress: a_d = 0.8 gives 0 fires and near misses in all 300; a_d = 0.9 gives 300 fires.
  - D1-50: 3-5 times D1's false-trigger count.
- (c) **PASS** in all 48 conditions. The lowest are at A = 1 g, T_w = 0.5 s, where early fires cost about 7 throws. The
  others are within 2 throws of the 100 ms timer rate. This is the soft call: the A = 1, T_w = 0.5 conditions start with a
  margin of about 10 throws.
- Calibration: session 07's tolerance was off by about a factor of 2.5, optimistic, and session 06 missed. The false-trigger
  counts are the least certain numbers here. They depend on how often the draws land near vertical, which I estimated, not
  counted.

## E9-sim-detect result (session 08; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_detect` at a597540, tree clean, rustc 1.99.1, release, started
2026-12-04T02:06:16Z, 7.7 s wall. Every hand, IMU, airframe and detector number is PLACEHOLDER. Controls reproduced: C1
truth = E9-sim (ok 299 / 298 / 293, crash 1 / 2 / 7); C2 both session-06 rows (A 1: 0.002 / 0.005 / 0.006 rad, ok 62 / 61 / 60,
crash 4 / 7 / 12; A 0.25: 0.006 / 0.016 / 0.026 rad, ok 62 / 61 / 60, crash 7 / 7 / 14). The calibration was accepted 300 / 300
in all 48 throw conditions.

**(a) PASS** (IMU-model sim, PLACEHOLDER hand model). Every release was detected (0 missed in 14,356 throws without an early
fire). Latency was 100 / 100 / 100 ms (p50 / p95 / max) in every T_r = 0 condition, and 95 / 95 / 95 or 94 / 95 / 95 ms at
T_r = 20 ms. The max is 100 ms, against a 125 ms budget.

**(b) FAIL** (IMU-model sim, PLACEHOLDER hand model). D1 fired 30 times in the 8,100 no-release sequences and 44 times before
contact end in the 14,400 throws. Per wind-up (Omega and T_r change no count by more than 2):

| T_w | A (g) | throws: early fires / near misses (per 300) | pump fakes: fired / near misses (per 300) |
|---|---|---|---|
| 0.15 | 0.25 / 0.5 / 1 / 2 | 0 / 1, 0 / 0-1, 0 / 0, 0 / 0 | 0 / 1, 0 / 0, 0 / 0, 0 / 0 |
| 0.3 | 0.25 / 0.5 / 1 / 2 | 0 / 1, 0 / 2, 0 / 12, 0 / 0 | 1 / 1, 1 / 2, 1 / 12, 1 / 0 |
| 0.5 | 0.25 / 0.5 / 1 / 2 | 0 / 0, 0 / 0, 11 / 3-5, 0 / 0 | 0 / 0, 0 / 0, 11 / 5, 0 / 0 |

- Every early fire is at A = 1 g, T_w = 0.5 s: 11 of 300 in each of the 4 conditions. The pump fakes there also fire 11. Their samples are identical to the throws' up
  to the brake, so a wind-up fire happens in both by construction, and the brake added none.
- The 8 pump-fake fires at T_w = 0.3 are 1 per condition, at every A, so they come from the brake, not the swing. The throws
  with the same wind-ups do not fire.
- Carry and set-down at a_d = 0.3 and 0.6 g: 0 fires and 0 near misses. The longest sub-threshold run was 0 samples.
- Stress set-down: at a_d = 0.8 g, 0 fires and a near miss in all 300 (longest run 99 samples, one short); at 0.9 g, 300 fires.
- D1-50 (informational): 72 no-release fires and 126 early fires.

**(c) PASS** (estimated-attitude, ideal-position sim, PLACEHOLDER hand model, heading at release = truth by construction).
Success was at least 285 of 300 in all 48 conditions. The lowest are 285 (T_w 0.5, A 1, Omega 4) and 286 (Omega 0), exactly at
and one above the 95% line; there, the 11 early fires count as failed throws. Every other condition is 296-298, against 298 for
the 100 ms timer with true attitude. Crashes were 2-4 per condition.

**Prediction scored.**
- (a): hit. PASS; 100 ms at T_r = 0; 94-95 ms at T_r = 20 ms (predicted 94 within 1 ms); max 100.
- (b): FAIL, a hit, and the counts fall inside the predicted ranges: 30 pump-fake fires (10-50) and 44 early fires (15-80).
  Most were at A = 1, T_w = 0.5, and none were at T_w = 0.15. Carry and gentle set-downs gave 0 with no near misses. The
  stress rows came out as predicted.
- Miss: about 7 per 300 at A = 1, T_w = 0.5. It was 11.
- Miss: D1-50 at 3-5 times D1. It was 2.7 times (198 vs 74).
- Miss in detail: I put the T_w >= 0.3 extras on downward pushes and upward brakes. Only the brake fired; no throw's push did.
- (c): PASS, a hit, and the lowest conditions are where I said. But I put the margin at about 10 throws, and it was 0 and 1.
  The soft call held by one throw.

**Session 30 (#50).** `bin/throw_detect`'s C1 and C2 now compute their reference rows at the commit they run on
(`sim::refrows::e9`, `trigger`: `bin/held_trigger`'s loop). At 082ccaa (clean) it prints what it printed at 053dc51,
every line but the provenance line. No line or threshold changed.

## E9-sim-detect2 registration (session 09, committed before any E9-sim-detect2 code or run)

**Question (#23, way out 1).** D1 cannot tell free fall from a hand that accelerates the drone downward at about 1 g:
E9-sim-detect (b) failed with 30 no-release fires and 44 early fires. Free flight with the motors off is torque-free and a
hand is not. Does adding a gyro test of that (D2) remove the false triggers without costing latency or the throw line? IMU
only. A new input (grip, button: way out 3 on #23) stays Scott's call.

**Domain.** As E9-sim-detect. (a), (b): IMU-model sim, PLACEHOLDER hand model. (c): estimated-attitude, ideal-position sim,
PLACEHOLDER hand model, heading at release = truth by construction (`heading_aligned`).

**The detector D2 (IMU only, every number PLACEHOLDER).** D1's magnitude run with a torque-free check on the gyro over the
same run.
- Inputs per 1 kHz sample: armed (held mode, as D1), the accelerometer, and the bias-corrected gyro (raw minus the calibrated
  bias, the gyro the estimator uses).
- A sample with |accel| >= 0.3 g, or not armed, resets the run (as D1).
- The first sample of a run sets the prediction w_p = gyro. Each later sample first steps w_p as a torque-free rigid body,
  w_p <- w_p - dt J^-1 (w_p x J w_p) (explicit Euler, dt = 1 ms, the step the sim plant takes), then compares. If
  |gyro - w_p| < 0.5 rad/s, the run continues. Otherwise the run restarts at this sample (w_p = gyro, run = 1).
- It fires when the run reaches 100 samples, and latches.
- Detector inertia J = diag(2.4e-5, 2.4e-5, 4.0e-5) kg m^2, micro45's, so in sim the model matches the plant exactly.
  PLACEHOLDER twice over: the plant's inertia is itself a guess.
- By construction, D2 fires only on a sample where D1's run is at least 100. So D2 cannot fire in a sequence where D1 does
  not, and it is never earlier than D1 in the same run.

**What the physics suggests.**
- **What a hand looks like.** With the motors off, J w' + w x J w = 0 (the sim has no angular drag). A hand changes that by
  tau_hand = J (w' - w'_tf). The detector sees it as the gyro leaving the torque-free path, by about |w' - w'_tf| t after t.
  At the 0.5 rad/s threshold that takes 62 ms at 8 rad/s^2 and 100 ms at 5.
  - micro45 is axisymmetric (Ixx = Iyy). Torque-free motion keeps w_z constant, and w_xy precesses at k w_z, with
    k = (Izz - Ixx) / Ixx = 0.667. w'_tf is perpendicular to w, with magnitude at most k |w|^2 / 2: 21 rad/s^2 at
    8 rad/s, 6.8 at 4.5.
  - The PLACEHOLDER wind-up spins the drone up linearly: w = w0 tau + Omega a sin(pi tau), so
    w' = (w0 + pi Omega cos(pi tau) a) / T_w. At Omega = 0, w' = w0 / T_w lies along w and w'_tf is perpendicular, so
    |w' - w'_tf| >= |w0| / T_w >= 8 rad/s^2 at T_w = 0.5 s (every |w0| >= 4 rad/s). The residual passes 0.5 rad/s within
    62 ms of any start, so no 100-sample run survives. All 22 Omega = 0 early fires go, and so do their 11 pump fakes.
  - Pump-fake brake: w = w0 (1 - tau), so w' = -w0 / T_b along w, at least 13 rad/s^2 at T_b = 0.3 s. The 8 brake fires go.
  - At Omega = 4 rad/s, the wobble's w' along a (up to 25 rad/s^2 at T_w 0.5) can cancel the spin-up along a. That needs a
    nearly anti-parallel to w0, around tau* with cos(pi tau*) = |w0| / (4 pi). The A = 1 g swing's near-0 g phase is
    tau of about 0.12-0.38. tau* falls inside it only for |w0| of about 5.5 rad/s or more, and the perpendicular part keeps
    the residual under 0.5 only within about 20 degrees of anti-parallel. About 26% of spins are that fast and about 3% of
    axes that close: roughly 0.8% of draws, or about 0.1 of the 11 draws on which D1 fires. Those draws are shared by both
    throw T_r and the pump fake.
  - **Not separable at all:** a hand that accelerates the drone without changing its rotation. w = 0, or any torque-free
    spin, is free flight to a gyro. The set-down has no rotation, so the a_d = 0.9 g stress row should still fire 300 of 300.
    Whether D2 helps therefore rests on the PLACEHOLDER hand spinning the drone up during its near-0 g phase. New stress row
    (no line), **late spin-up**: the A = 1 g, T_w = 0.5 s, Omega = 0 wind-up with the spin-up moved into its last 0.1 s
    (w = 0 before tau = 0.8, then linear to w0), at T_r = 0. Its accelerometer magnitude stream is identical, so D1 fires on
    the same 11 draws, and D2 should too.
- **Noise.** Gyro white noise is 0.05 rad/s per axis per sample. The residual is the difference of two noisy samples (start
  and now): sigma 0.071 per axis, typically 0.11 rad/s in norm. 0.5 rad/s is 7 sigma per axis, so free fall restarts by noise
  at about 1e-6 per sample. On the release ramp (T_r = 20 ms) the run starts about 6 samples before contact end, while the hand
  holds w = w0 (not torque-free). That offset is at most w'_tf x 6 ms <= 0.13 rad/s. So D2's latency should equal D1's.
- **Inertia.** In sim J is exact. For an axisymmetric body only k matters. A detector k off by dk gives a residual of about
  |w_xy| |w_z| dk t <= |w|^2 dk t / 2.
  - Izz off by 10% (dk = 0.167): at most 0.53 rad/s at 100 ms for |w| = 8 rad/s in the worst direction, and 0.17 at 4.5.
  - An isotropic detector J (no gyroscopic term, dk = 0.667): the residual exceeds 0.5 rad/s at 100 ms when
    |w|^2 sin(2 phi) > 15, with phi the spin's angle from body z. That is 25% of directions at 4 rad/s and 51% at 4.5, and
    those releases restart every window and are missed.
  - Stress rows (no line), through the same sequences: detector Izz x 0.9, Izz x 1.1, and J isotropic (2.4e-5 per axis).
- **Lever arm.** A real board's IMU is not at the centre of mass, but the sim's stays there for every registered row.
  - An IMU at r reads f_cg + w' x r + w x (w x r). The gyro is unaffected (rigid body).
  - In free fall f_cg is about 0, so the accelerometer reads at most (|w'| + |w|^2) |r|: at 8 rad/s, 0.85 m/s^2 at
    r = 10 mm and 2.55 m/s^2 at 30 mm, against D1's and D2's 2.94 m/s^2.
  - Stress rows (no line), after release only: r = 10 and 30 mm in a random body direction per throw (`Rng(73)`), for D1 and
    D2, from the released state.
  - Not modeled in the hand, where the wobble takes |w| to about 12 rad/s (1.4 m/s^2 of centripetal at 10 mm), and not in (b).

**Unchanged from E9-sim-detect.** The hand model, sequences, seeds and draw order; the 48 throw conditions and the 8,100 +
stress no-release sequences; the arming, the 5 ms arm and the 125 ms budget; `heading_aligned` for (c); C1 and C2. New seeds:
D2's gyro after release, `Rng(71)` (0.05 rad/s white noise plus the calibration residual), and lever-arm directions, `Rng(73)`.
Before release, D2 reads the pre-release gyro stream (seed 31), the same one the estimator reads.

**Pass lines (as E9-sim-detect, with D2 in place of D1).**
- (a) Every release is detected after contact end, and D2's max latency is <= 125 ms in all 48 throw conditions.
- (b) Zero D2 false triggers in the 8,100 no-release and 14,400 throw sequences.
- (c) >= 95% success in every one of the 48 throw conditions, with D2 setting the arm time.
- The stress rows have no line.

**Controls (VOID before any D2 row).**
- C1 and C2 as in session 08.
- D1, run in the same binary on the same sequences, reproduces session 08 (run at a597540; rerun identical at 832b6e3):
  - (b): 30 false triggers in 8,100, 44 early fires in 14,400, 42 no-release near misses;
  - (a): latency p50 / p95 / max 100 / 100 / 100 ms over 14,356 detected releases;
  - (c): 14,212 successes over the 48 conditions (lowest 285), 144 crashes.

**Prediction.**
- (a) **PASS.** D2's latency equals D1's for every detected throw except at most 3 of 14,400 (noise restarts). Max 100 ms.
- (b) **PASS**, 0 + 0. The Omega = 0 and brake fires go by the bound above. Softest call: A 1 g, T_w 0.5 s, Omega 4 rad/s,
  where an anti-parallel wobble can hide the spin-up. I expect 0 there. Anything that does fire will be there, in the same
  draws for both T_r and the pump fake.
- (c) **PASS.** Every condition >= 290. A 1 g, T_w 0.5 s rises from 285-286 to >= 294. Every other condition equals D1's.
- Stress:
  - set-down: 0.8 g, 0 fires (max run <= 99); 0.9 g, 300 fires;
  - late spin-up: D2 early fires = D1's 11, within 1;
  - Izz x 0.9 and x 1.1: at most 3 missed per condition, and the rest have max latency <= 125 ms;
  - isotropic J: 20-50% of throws missed;
  - lever arm: at 10 mm, every latency equals r = 0's; at 30 mm, at most 2 per condition delayed past 100 ms or missed.
- Calibration: sessions 03 and 07 were optimistic by 1.5-2.5x on tolerances; session 08's counts fell inside their ranges.
  The soft spots here are the Omega = 4 cancellation estimate and the isotropic range.

## E9-sim-detect2 result (session 09; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_detect2` at e364015, tree clean, rustc 1.99.1, release, output file
written 2026-12-04T16:39:11Z (wall time not recorded). Every hand, IMU, airframe and detector number is PLACEHOLDER. Controls
reproduced before any D2 row:
- C1 truth = E9-sim (ok 299 / 298 / 293, crash 1 / 2 / 7).
- C2 both session-06 rows.
- D1 = session 08: 30 false, 44 early, 42 no-release near misses; latency 100 / 100 / 100 ms over 14,356; (c) sum ok 14,212,
  lowest 285, crashes 144.

The calibration was accepted 300 / 300 in all 48 throw conditions.

**(a) PASS** (IMU-model sim, PLACEHOLDER hand model). D2 detected every one of the 14,400 releases (D1's 44 early fires
included), with 0 missed and 0 early. Latency was 100 / 100 / 100 ms (p50 / p95 / max) over all of them. It differed from D1's in
0 of the throws both detected after release.

**(b) PASS** (IMU-model sim, PLACEHOLDER hand model). 0 false triggers in the 8,100 no-release sequences and 0 early fires in the
14,400 throws.
- The 44 D1 early fires and the 22 matching pump-fake fires (A 1 g, T_w 0.5 s) are gone.
  - The longest D2 run there was 64 samples (Omega 0) and 63 (Omega 4).
  - D2 near misses (run >= 50) were 8 / 7 / 1 / 0 in the four throw conditions (Omega 0 T_r 0, Omega 0 T_r 0.02, Omega 4 T_r 0,
    Omega 4 T_r 0.02), and 8 / 1 in the pump fakes. Every other throw and pump condition had 0.
- The 8 brake fires at T_w 0.3 s are gone (longest run there 33-42).
- Set-down stress: a_d 0.8 g, 0 fires and 300 near misses (longest 99); 0.9 g, 300 fires. This is D1's result, as the physics
  said: a hand that does not rotate the drone looks like free fall to D2 as well.

**(c) PASS** (estimated-attitude, ideal-position sim, PLACEHOLDER hand model, heading at release = truth by construction). Every
condition had at least 296 of 300. At A 1 g, T_w 0.5 s the four conditions went from 286 / 286 / 285 / 285 to
297 / 297 / 296 / 296. Every other condition equals D1's. Sum ok was 14,256 (D1 14,212), and crashes were 144 in both.

**Stress rows (no line).**
- Late spin-up (A 1 g, T_w 0.5 s, Omega 0, T_r 0; w = 0 before tau 0.8): D1 fired early 11, D2 7 (near 8, missed 0, latency
  100 / 100 / 100).
- Detector inertia:
  - Izz x 0.9: missed 0, latency max 194 ms, 120 of 14,400 over 125 ms.
  - Izz x 1.1: missed 0, latency max 250 ms, 328 over 125 ms. Filed as #25.
  - Isotropic J: 6,736 of 14,400 missed (46.8%; worst condition 142 of 300), p95 513 ms. None fired early or in a
    no-release sequence.
- Lever arm, after release only:
  - 10 mm: D1 and D2 missed 0, latency unchanged in every throw;
  - 30 mm: the same.

**Diagnosis of the late spin-up miss** (scratch copy of the binary with one `eprintln`, not in the tree; same SHA, same seeds).
D1's 11 early-fire runs in the base condition cover tau 0.128-0.332 in 3 draws and tau 0.600-0.840 in 8.
- The registration put the A = 1 g near-0 g phase at tau 0.12-0.38 only. With an upward swing direction, sin(2 pi tau) < 0
  puts it in the second half.
- In the late path the spin-up starts at tau 0.8 (40-80 rad/s^2 over the last 0.1 s), inside those second-half windows. D2
  still fired on every run that reached 100 samples by tau 0.824, and on none that needed tau 0.828-0.840 (D2's longest run
  88-96).
- So, of the 11: 4 runs (the 3 first-half ones and the one ending at tau 0.798) had no rotation in them, and D2 fired on
  all 4. 3 caught 6-12 ms of the spin-up (ending at tau 0.812-0.824, 500 samples per wind-up), still under 0.5 rad/s, and
  D2 fired. The 4 that caught 14-20 ms restarted, and D2 separated them. (Corrected while writing the sessions 08-09
  post: this first said that 7 had no rotation.)

**Prediction scored.**
- (a) Hit. PASS, latency equal to D1's in all but 0 (I allowed 3), max 100 ms.
- (b) Hit. PASS, 0 + 0. Omega 4 held: longest run 63.
- (c) Hit. PASS: lowest 296 (said >= 290); A 1 g, T_w 0.5 s at 296-297 (said >= 294); the others equal to D1's.
- Set-down: hit (0 at 0.8 g with longest 99; 300 at 0.9 g).
- Late spin-up: **miss**. 7, not 11 within 1. The physics behind it was wrong about where the 0 g phase falls (above). The
  Omega 4 cancellation estimate used the same wrong window. It came out 0 anyway, but its 0.1-draw figure is not supported.
- Izz x 0.9 / x 1.1: **miss**. Missed was 0 (said at most 3 per condition), but I also said the rest stay within 125 ms, and
  120 and 328 did not. Each restart costs a whole new 100-sample run, so a restart is a delay, not a miss. I predicted misses
  only. The 2.7 times asymmetry between x 0.9 and x 1.1 is unexplained.
- Isotropic J: hit (46.8%, said 20-50%).
- Lever arm: hit (10 mm identical; 30 mm 0 changed, allowed 2 per condition).

**What this does NOT show.**
- That a real hand rotates the drone during a near-0 g phase. D2's (b) pass rests on the PLACEHOLDER hand doing so. A hand
  that pushes down without turning the drone (set-down 0.9 g; the late spin-up's 4 runs with no rotation in them) fires D2 exactly as it fires D1.
- A real inertia. In sim the detector's J is the plant's. A 10% error delays 0.8-2.3% of releases past budget (#25).
- Rotor angular momentum after release, angular drag, gyro scale and misalignment, vibration, and the lever arm before release
  or in (b).
- Hardware of any kind. No code here arms a motor.

**Session 30 (#50).** `bin/throw_detect2`'s C1 and C2 now compute their reference rows at the commit they run on
(`sim::refrows::e9`, `trigger`). D1 is still fixed: it needs `bin/throw_detect`'s whole harness (#50, left for Scott).
At 082ccaa (clean) it prints what it printed at 053dc51, every line but the provenance line. No line or threshold
changed.

**Session 31 (#50).** `bin/throw_detect2`'s D1 now computes E9-sim-detect's D1 totals at the commit it runs on, with
`bin/throw_detect`'s harness (`sim::exp::throw_detect::grid`, through `sim::refrows::detect_d1`); (c) is the sum ok /
lowest / sum crash a person took from its printed rows, now in code. At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E9-sim-detect3 registration (session 10, committed before any E9-sim-detect3 code or run)

**Question (#25).** D2 predicts the gyro with the airframe inertia. In E9-sim-detect2, with the detector's Izz off by 10%,
nothing was missed, but 120 (x 0.9) and 328 (x 1.1) of 14,400 latencies went past 125 ms (max 194 / 250 ms). micro45's
inertia is itself a guess. Can D2 be made robust to an inertia-ratio error of at least 10%, IMU only, and still reject the
hand?

**Domain.** As E9-sim-detect2: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim,
heading at release = truth by construction (`heading_aligned`), reported only.

**What an inertia error does.** micro45 is axisymmetric (Ixx = Iyy).
- Torque-free motion, for any Izz, keeps w_z and |w_xy| constant. w_xy precesses about body z at k w_z, with
  k = Izz / Ixx - 1 = 0.667.
- A detector whose Izz is s times the truth predicts k' = 1.667 s - 1, so dk = k' - k = 1.667 (s - 1). That is +-0.167 at
  +-10%, +-0.333 at +-20% and +-0.5 at +-30%. An isotropic J gives k' = 0 (dk = -0.667).
- So the error rotates the prediction about body z by dk w_z t, and changes neither w_z nor |w_xy|.
- Explicit Euler drifts |w_xy| by (k'^2 - k^2) w_z^2 dt^2 / 2 per step, at most 0.02 rad/s over 100 ms.
- **Session 09's x 1.1 / x 0.9 asymmetry** (unexplained in #25). On the T_r = 20 ms ramp the run starts about 6 samples
  before contact end, while the hand holds w0 and nothing precesses. The prediction precesses at k' from the start. The
  angle error after release is (k - k') t - 0.006 k (times w_z).
  - For k' > k (x 1.1) the two terms add; for k' < k (x 0.9) they partly cancel.
  - So the excess at x 1.1 should be in the T_r = 20 ms rows.
  - Testable on the D2 control rows split by T_r (no line).

**The detector D3 (IMU only, every number PLACEHOLDER).** D2, with one change: the comparison.
- The residual is the distance from the gyro to the nearest point of the arc {R_z(theta) w_p : |theta| <= theta_max}.
  R_z is a rotation about body z, and theta_max = min(beta |w_p,z| t, pi), where t is the time since the run's first
  sample.
  - Nearest point: theta = clamp(atan2((w_p x g)_z, w_p,xy . g_xy), +-theta_max).
  - That accepts, exactly (not to first order), every precession rate within +-beta of the detector's k' over the run.
- beta = 0.35 covers |dk| <= 0.333 (Izz +-20% at micro45's ratio) with a 5% slope margin.
- Everything else is D2's: 0.5 rad/s, 100 samples, a restart on a break, latched, the bias-corrected gyro, and the detector
  J = micro45's.
- With beta = 0, D3 does D2's arithmetic exactly; that is a control.

**What the physics suggests.**
- **Inertia error inside the band (|dk| <= beta): absorbed.** What is left is D2's own residual at the true inertia: noise,
  and the ramp offset at T_r = 20 ms.
  - The ramp angle beyond the band is |(k - k') t - 0.006 k| - beta t, at most 0.006 k at the start of the run, at every s
    in 0.8-1.2. That is 0.13 rad/s at |w_xy| |w_z| = 32, the same as D2 at the true inertia, where D2 had 0 latencies
    different from D1's.
  - So at s = 0.8-1.2, D3's latency should be D2's at s = 1.
- **Outside the band (stress).**
  - s = 0.7 and 1.3 (|dk| = 0.5): the excess slope is 0.15 |w_xy| |w_z|, close to D2's 0.167 at +-10%. So D3 x 0.7 should
    look like D2 x 0.9, and D3 x 1.3 like D2 x 1.1, the ramp asymmetry included.
  - D3 with an isotropic J: excess slope 0.317, like D2 at +-20%.
  - D2 at s = 0.8 / 1.2: a restart whenever 0.333 |w_xy| |w_z| t passes about 0.5 rad/s within 100 ms. That needs
    |w|^2 sin(2 phi) > 30 (phi from body z), so |w| > 5.5 rad/s, which is 27% of draws (|w| = 8 (0.5 + 0.5 min(|N|/3, 1))).
    Each restarted run crosses again at the same time, so it is a miss, not a delay.
- **What D3 gives up in (b).** D2 rejects the hand in two ways.
  - (1) The hand changes |w| (the wind-up's spin-up along w, the pump fake's brake).
  - (2) The hand does not precess, while the prediction precesses at k' |w_xy| |w_z|.
  - D3 keeps (1) whole. R_z preserves |w_xy| and w_z, so the residual is at least the change in (|w_xy|, w_z), and at
    least ||g| - |w_p||. At Omega = 0, T_w = 0.5 s, that is at least 8 rad/s^2 x t, past 0.5 rad/s within 62 ms as for D2.
    Brakes are at least 13 rad/s^2.
  - D3 gives up (2) up to beta. At s = 1 about half remains, (0.667 - 0.35) / 0.667. At s = 1.2 (k' = 1.0), 65%
    remains. At s = 0.8 (k' = 0.333 < beta), none does.
  - So the Omega = 0 and brake cases stay separated by (1).
  - Omega = 4 is the soft spot, where the wobble can cancel the spin-up in |w|. Over a 100-sample run in the second-half
    window (tau about 0.6-0.84) at T_w = 0.5 s, the hand's net change is about 0.2 w0 - 1.5 a. Cancelling it needs the
    wobble axis a within about 20 degrees of w0 (3% of axes) and |w0| of about 7-8 rad/s (about 4% of draws). Over the 11
    draws on which D1 fires there, that is well under 0.1 expected.
- **Late spin-up.** Before tau = 0.8, w = 0, so the run's prediction starts at w_p of about 0, the arc is a point, and D3
  is D2: 7.
- **Set-down.** There is no rotation: 0.8 g gives 0 fires (longest run 99), 0.9 g gives 300.
- **Plant asymmetry (stress, after release only).** The true Ixx is 1.1 times micro45's, while the detector stays
  axisymmetric at the nominal values.
  - w_z drifts as w_z' = 0.06 w_x w_y: at most 0.19 rad/s over 100 ms at |w| = 8.
  - w_xy traces an ellipse, with an asymmetric part of at most 0.02 |w_xy| |w_z| t (0.06 rad/s).
  - The mean precession shifts by dk = -0.08, which D3's band absorbs and D2's does not.

**Unchanged from E9-sim-detect2.** The hand model, sequences, seeds and draw order; the 48 throw conditions and 8,100 no-release
sequences plus the stress set-downs and the late spin-up; the arming, the 5 ms arm and the 125 ms budget; the pre-release gyro
(seed 31) and the post-release gyro (`Rng(71)`) for every detector; C1 and C2. The lever-arm rows are dropped.

**Pass lines (D3, beta = 0.35).**
- (a) At each detector Izz scale s = 0.8, 0.9, 1.0, 1.1 and 1.2 separately: every release is detected after contact end,
  and the max latency is <= 125 ms in all 48 throw conditions. This includes D2's 120 and 328 over-budget throws at
  s = 0.9 and 1.1; their D3 latencies are reported by name.
- (b) At each of those s: zero false triggers in the 8,100 no-release and 14,400 throw sequences.
- (c) is reported at s = 1 with no line. A detector reaches (c) only through its latency.
- The stress rows have no line: s = 0.7, 1.3 and isotropic for D3; D2 at s = 0.8 and 1.2; the plant with Ixx x 1.1 for
  D2 and D3; D2 at s = 0.9 / 1.1 split by T_r.

**Controls (VOID before any D3 row).**
- C1, C2 and D1 as in E9-sim-detect2.
- D2 reproduces E9-sim-detect2 (run at e364015):
  - at s = 1: 0 + 0, latency 100 / 100 / 100 ms over 14,400, (c) sum ok 14,256, lowest 296, crashes 144, late spin-up 7;
  - at s = 0.9 / 1.1: 0 / 0 missed, 120 / 328 over 125 ms, max 194 / 250 ms;
  - isotropic: 6,736 missed.
- D3 with beta = 0 at s = 1 equals D2 on every sequence (pre-release fired_at and max run, post-release latency):
  0 mismatches.

**Prediction.**
- (a) **PASS** at all five s. D3's latency equals D2's at s = 1 in all but at most 3 throws per s; max 100 ms; 0 over
  125 ms. D2's 120 / 328 over-budget throws come in at 100 ms (94-95 at T_r = 20 ms).
- (b) **PASS** at all five, 0 + 0.
  - Longest D3 run at A 1 g, T_w 0.5 s: at Omega 0, <= 72 at every s (D2: 64); at Omega 4, <= 95, highest at s = 0.8.
  - Softest call: A 1 g, T_w 0.5 s, Omega 4, at s = 0.8. Anything that fires will be there, in the same draw for both
    T_r and the pump fake.
- (c) at s = 1: equal to D2's (14,256 / 296 / 144).
- Stress:
  - late spin-up: 7 at every s;
  - set-down: 0.8 g gives 0 fires (longest 99), 0.9 g gives 300;
  - D3 x 0.7: 50-150 over budget; x 1.3: 150-400 over budget; missed <= 10 each;
  - D3 isotropic: 5-20% missed;
  - D2 at s = 0.8 / 1.2: 5-20% missed each;
  - plant Ixx x 1.1: D3 at most 10 over budget in all; D2 at s = 1: 0-100 over budget;
  - D2 x 1.1's over-budget throws: more at T_r = 20 ms than at T_r = 0. D2 x 0.9's: the reverse. The T_r = 0 counts at
    x 0.9 and x 1.1 within a factor of 1.5 of each other.
- Calibration: session 09 missed both stress rows that depended on the hand model's timing and on how restarts cost
  latency. The soft spots here are Omega 4 at s = 0.8 and the stress ranges, which rest on rough estimates of the spin
  distribution.

## E9-sim-detect3 result (session 10; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_detect3` at 06a57d1, tree clean, rustc 1.99.1, release, started
2026-12-04T17:12:41Z, 14 s wall. Every hand, IMU, airframe and detector number is PLACEHOLDER. Controls reproduced before any
D3 row:
- C1 truth = E9-sim; C2 both session-06 rows.
- D1 = session 08: 30 / 44 / 42; 100 / 100 / 100 ms over 14,356; (c) 14,212 / 285 / 144.
- D2 = session 09:
  - at s = 1: 0 + 0; 100 / 100 / 100 ms over 14,400; (c) 14,256 / 296 / 144; late spin-up 7;
  - at s = 0.9 / 1.1: 0 / 0 missed, 120 / 328 over 125 ms, max 194 / 250 ms;
  - isotropic: 6,736 missed.
- D3 with no band = D2 at s = 1: 0 mismatches over every throw and no-release sequence.

**(a) PASS at all five s** (IMU-model sim, PLACEHOLDER hand model). At s = 0.8, 0.9, 1.0, 1.1 and 1.2:
- 0 missed of 14,400;
- latency 100 / 100 / 100 ms;
- 0 over 125 ms;
- the outcome differs from D2's at s = 1 in 0 throws.

D2's over-budget throws all came in. At s = 0.9, 120 of 120 were detected at 100 / 100 / 100 ms; at s = 1.1, 328 of 328 at
95 / 100 / 100 ms.

**(b) PASS at all five s** (IMU-model sim, PLACEHOLDER hand model). 0 false triggers in the 8,100 no-release sequences and 0 early
fires in the 14,400 throws, at each s.
- The longest D3 run at A 1 g, T_w 0.5 s (throws and pump fakes), at s = 0.8 / 0.9 / 1.0 / 1.1 / 1.2, was:
  - 67 / 67 / 67 / 64 / 64 at Omega 0;
  - 67 / 64 / 64 / 64 / 63 at Omega 4.
  - D2 at s = 1 had 64 / 63.
- At s = 1, D3's near misses there were 11 / 10 / 2 / 1 in the four throw conditions (D2: 8 / 7 / 1 / 0). Every other
  throw condition had 0.
- The T_w 0.3 brake pumps' longest runs were 31-43 at every s.

**(c)** at s = 1, reported (estimated-attitude, ideal-position sim, heading = truth): 14,256 / 296 / 144. This equals D2's in
every condition.

**Stress rows (no line).**

| detector | missed of 14,400 | latency p50 / p95 / max (ms) | over 125 ms |
|---|---|---|---|
| D3 Izz x 0.7 | 0 | 100 / 100 / 197 | 72 |
| D3 Izz x 1.3 | 0 | 100 / 100 / 281 | 224 |
| D3 isotropic J | 784 (5.4%) | 100 / 194 / 888 | 1,616 |
| D2 Izz x 0.8 | 1,040 (7.2%) | 100 / 194 / 760 | 1,752 |
| D2 Izz x 1.2 | 1,144 (7.9%) | 100 / 194 / 750 | 2,592 |
| plant Ixx x 1.1, D2 at s = 1 | 0 | 100 / 100 / 100 | 0 |
| plant Ixx x 1.1, D3 at s = 1 | 0 | 100 / 100 / 100 | 0 |

- None of these fired early or in a no-release sequence.
- Late spin-up: early fires were D1 11, every D2 variant 7, and every D3 variant 7.
- Set-down: 0.8 g gave 0 fires (longest run 99), and 0.9 g gave 300, at every s.
- D2's over-budget throws, split by T_r:

  | D2 detector | T_r 0 | T_r 20 ms |
  |---|---|---|
  | Izz x 0.9 | 120 | 0 |
  | Izz x 1.1 | 120 | 208 |

  This is #25's asymmetry: at T_r = 0 the two are equal, and the excess at x 1.1 is the release ramp, as the registration's
  physics said.

**Prediction scored.**
- (a) Hit. PASS at all five; latency equal to D2's at s = 1 in every throw (allowed 3 per s); D2's 120 / 328 at 100 ms and
  95-100 ms.
- (b) Hit. PASS, 0 + 0 at all five.
  - Longest runs: Omega 0 at most 67 (said <= 72); Omega 4 at most 67 (said <= 95), and highest at s = 0.8, as said.
  - The Omega 4 soft spot never came near.
- (c) Hit: equal to D2's.
- Stress counts:
  - late spin-up 7 at every s: hit;
  - set-down: hit;
  - D3 x 0.7: 72 over budget (said 50-150), hit;
  - D3 x 1.3: 224 (said 150-400), hit;
  - D3 isotropic: 5.4% missed (said 5-20%), a hit at the low edge;
  - D2 at s = 0.8 / 1.2: 7.2% / 7.9% (said 5-20%), hits;
  - plant asymmetry: D3 0 over (said <= 10), D2 0 (said 0-100), hits;
  - the T_r split: hit, all three parts.
- **Miss, in the mechanism.** For D2 at s = 0.8 / 1.2 I wrote that a restarted run "crosses again at the same time, so it is
  a miss, not a delay". In fact 1,752 / 2,592 throws were delayed past budget, more than the 1,040 / 1,144 missed.
  - A likely cause, not checked: at T_r = 20 ms the first run carries the ramp offset, and a run after a restart is all
    free flight, so it can complete.
  - The counts landed in range anyway.

**What this does NOT show.**
- A real inertia. The band covers |dk| <= 0.35: Izz within about +-21% at micro45's guessed ratio. It covers the plant
  asymmetry tried (Ixx x 1.1) but not larger asymmetry. Beyond +-30% the restarts return.
- That the band costs nothing against real hands. D3 forgives a hand that turns the drone's rate about body z by up to
  0.35 |w_z| t, i.e. at any precession rate within 0.35 of the detector's. The PLACEHOLDER hand never does that on purpose, so (b) rests, as for D2, on the hand changing |w|. At s = 0.8 the band
  forgives all of the hand's missing precession, and (b) still passed on |w| alone.
- Rotor momentum after release, gyro scale and misalignment, vibration, a lever arm, real hands, and hardware. No code here
  arms a motor.

**Session 30 (#50).** `bin/throw_detect3`'s C1 and C2 now compute their reference rows at the commit they run on
(`sim::refrows::e9`, `trigger`). D1 and D2 are still fixed: they need `bin/throw_detect`'s and `bin/throw_detect2`'s
whole harnesses (#50, left for Scott). At 082ccaa (clean) it prints what it printed at 053dc51, every line but the
provenance line. No line or threshold changed.

**Session 31 (#50).** `bin/throw_detect3`'s D1 and D2 (s = 1, Izz x0.9 and x1.1, J iso) now compute their references at
the commit they run on, with `bin/throw_detect`'s and `bin/throw_detect2`'s harnesses (`sim::refrows::detect_d1`,
`detect2_d2`); J iso had been repointed by hand in session 27. At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E9-sim-lh registration (session 11, committed before any E9-sim-lh code or run)

**Question (#29; #20, #2).** Scott decided on #20 that Lighthouse is the heading source. This registration uses a
PLACEHOLDER Lighthouse model and a yaw fix fused into the Mahony estimator. Two questions:
- (a) Is the release estimate inside the #20 spec (heading within 0.1 rad, together with tilt within 0.2 rad) across the
  session 08 hand range?
- (b) Does the throw line hold end to end, with D3 deciding when to arm and heading no longer set by construction?

**Domain.**
- (a): IMU- and Lighthouse-model sim, PLACEHOLDER hand and Lighthouse models.
- (b): estimated-attitude, ideal-position sim, same models.
- Position is ideal: the controller gets the true position, and the E2 position EKF is not built. The yaw fit fits its own
  position as a nuisance and does not use the true one.

**Lighthouse model (sim; every number PLACEHOLDER).**
- **Room.** Two base stations at (-1.5, -1.5, 3.0) and (1.5, 1.5, 3.0) m. Each looks at (0, 0, 1.5) with its x axis
  horizontal. The throw world frame is the Lighthouse frame.
- **Sweeps.**
  - Each station measures two angles of every photodiode it sees: azimuth atan2(x, z) and elevation atan2(y, z) in its own
    frame.
  - Rate: once every 20 ms (50 Hz). Station 1 is offset by 10 ms.
  - Both angles are taken at one instant. LH2's two slanted planes, and the time between them, are not modelled.
  - Noise: white, sigma = 5e-4 rad per angle, from its own Rng. It is drawn for every photodiode on every sweep, seen or not.
- **Receiver.** 4 photodiodes at the corners of a 30 x 15 mm rectangle in the body xy plane, centred on the body origin (the
  IMU and centre of mass). All face body +z: sensors on top, #20's grip constraint.
- **Visibility.** A station sees a photodiode when all three hold:
  - the station is within 70 deg of body +z;
  - the photodiode is inside the station's field of view (+-75 deg azimuth, +-55 deg elevation);
  - the hand is not covering it.

  Not modelled: airframe self-occlusion, reflections, the floor.
- **Hand.** While the drone is held (table end to contact end), a fraction f of the photodiodes is covered. f = 0.25: one of
  the four, chosen per throw from Rng(67).
- **Tumble.** No sweep is used for L = 0.3 s after contact end. This stands in for the loss of sync and the sweep skew at up
  to 8 rad/s, which are not modelled. After that, visibility alone decides.
- **Position before release.** Fixed at (0, 0, 1.2) m for the table and the hand; the wind-up's travel is not modelled.
  After release, the flight's true position.

**Table attitude (a change to the session 08 path).** Sessions 06-10 built the pre-release backward from the release
attitude, so the drone sat on the table at a random attitude, upside down in some throws. With the receiver on top, that
alone decides whether the table sees a station. So the table is now level:
- From pick-up on, the session 08 ramp path is unchanged.
- The table attitude is the level attitude closest to the old one (same heading).
- A new 1.0 s turn between table and pick-up takes the drone from there to the old attitude. It rotates about a fixed body
  axis through the old table's tilt (0-pi rad), with a half-sine rate profile and no acceleration.
- The calibration still uses the table's last 1 s. Every IMU sample from pick-up on is the session 08 sample; the noise draws
  shift by 1,000 samples.

Baselines on this path are reported (below).

**The yaw fix (murmur-core, flight logic; every number PLACEHOLDER).** It runs on one station's sweep when that sweep saw at
least 3 photodiodes.
- **Unknowns.** The receiver position p (a nuisance, discarded) and a turn delta of the attitude estimate about world
  vertical. Tilt comes from the estimate. The photodiode positions are p + R_z(delta) q_est a_i.
- **Fit.** Gauss-Newton on the angle residuals, at most 12 iterations. It starts from delta = 0, with p at the starting
  position (the true position here, used only as the first guess; the fit moves it).
  - Converged when |d delta| < 1e-5 rad.
  - If that start does not converge, or its chi-square fails the gate, it tries delta = pi/2, pi and -pi/2 and keeps the
    lowest chi-square.
- **Gates.**
  - Chi-square per residual degree of freedom (2n - 4) at most 9, at the assumed sigma = 5e-4 rad.
  - The fit's predicted sd of delta, sigma sqrt((J^T J)^-1)_dd, at most 0.3 rad.
- **Fusion.** Each accepted fix turns the estimate about world vertical by g delta, with g = 0.05 (q <- R_z(g delta) q).
  - This leaves "up" in the body frame unchanged. So the tilt estimate, the accelerometer gate and the policy are untouched.
  - The bias estimate is not touched either: there is no yaw integral.
  - The fix is used in the pre-release (from t = 0, table included) and in flight, with the same gain.

**Conditions.**
- Session 08's 48 throw conditions: T_w 0.15, 0.3, 0.5 s x A 0.25, 0.5, 1, 2 g x Omega 0, 4 rad/s x T_r 0, 20 ms. 300
  throws each.
- Its draws and seeds: IC 42, bias direction 7, hand 43, motion 53, pre-release 31 / 37, flight 11 / 13, post-release gyro
  71. True bias 0.2 rad/s, calibrated.
- New seeds: occlusion 67, boot heading 73, Lighthouse noise 79 (pre-release) and 83 (flight).
- The estimate boots at the true attitude, as in sessions 06-10. Boot heading is a stress row.

**Metrics and pass lines.**
- **(a) Release estimate.**
  - Heading error at contact end: the angle of the estimate's turn about world vertical away from the truth (the angle
    `heading_aligned` returns).
  - Tilt error as before.
  - **Pass (a):** heading p95 <= 0.1 rad and tilt p95 <= 0.2 rad, in every one of the 48 conditions.
- **(b) End to end.** Each throw is flown from the true release state, with the Lighthouse-fused estimator state and
  Lighthouse in flight.
  - (b1) D3 at the true inertia (session 10's s = 1) decides the arm time: latency + 5 ms. An early fire, a missed release
    or a refused calibration counts as a failed throw.
  - (b2) The timer, at arm delays 50, 100 and 150 ms.
  - **Pass (b):** >= 95% (285 of 300) in every one of the 48 conditions, for (b1) and at each (b2) delay.

**Controls (VOID before any Lighthouse row).**
- C1: truth reproduces E9-sim (ok 299 / 298 / 293, crash 1 / 2 / 7).
- C2: session 06's two rows, through the session 08 path, as in sessions 08-10.
- C3, heading by construction on the session 08 path (sum ok / lowest / sum crash):
  - D1 (c): 14,212 / 285 / 144 (session 08);
  - D3 at s = 1 (c): 14,256 / 296 / 144 (session 10).
- C4, heading by construction, session 07: the policy rows at tilt 0, psi0 = 0, 0.1 and 0.2, b = 0 and 0.05, delays 50-150
  ms. Ok and crash as printed by `bin/throw_heading` at this session's base, e0317d4 (clean). Ok at 50 / 100 / 150 ms
  (crash): psi0 0, b 0 and b 0.05: 299 / 298 / 293 (1 / 2 / 7); psi0 0.1, b 0 and b 0.05: 299 / 299 / 293 (1 / 1 / 7);
  psi0 0.2, b 0: 299 / 297 / 293 (1 / 3 / 7); psi0 0.2, b 0.05: 297 / 293 / 289 (1 / 3 / 7).
- C5, identity: the Lighthouse code paths with both stations off reproduce C2 (tilt, ok, crash) exactly.
- C6, independence: in every sequence, D1 and D3 fire on the same sample and have the same longest run with and without
  Lighthouse. The fix does not touch the detectors' inputs.

**Reported with the result (no line).**
- On the level-table path: heading by construction with D3 (`heading_aligned`, b1 and b2), and Lighthouse off, flown as run.
- Per condition:
  - fixes accepted on the table, while held, and in flight;
  - release heading p50 / p95 / max, and heading error at 8 s;
  - for table fixes, the median predicted sd and the RMS of delta minus the true correction.

**Stress rows (no line; all 48 conditions; (a) and (b1)).**
- Noise sigma x 4 and x 20 (the fit's assumed sigma scaled with it).
- Rectangle / 3 (10 x 5 mm) and x 2 (60 x 30 mm).
- Hand occlusion f = 0, 0.5 and 1.0.
- Tumble dropout L = 1, 2 and 8 s (8 s: no Lighthouse in flight).
- Hold T_h = 10 and 30 s, with f = 0.5.
- Boot heading uniform in (-pi, pi].
- One station (station 1 off).

**What the physics suggests.**
- **One fix.**
  - Face-on, a turn delta moves photodiode i by rho_i delta across the line of sight. So
    sd(delta) ~ sigma r / sqrt(sum rho_i^2) = 5e-4 x 2.78 / 0.0335 = 0.041 rad at the hand (r = 2.78 m).
  - Obliquity and the position nuisance cost more. Linearized at this geometry (a scratch script, not the sim), the per-fix
    sd over yaw is:
    - 0.044-0.057 rad at the hand;
    - 0.042-0.057 rad at hover;
    - 0.063 rad median (max 0.072) with 3 photodiodes.
  - It scales with sigma and with 1 / baseline: 0.20 rad at x 4 noise, 0.15 at / 3 baseline, 0.025 at x 2 baseline.
- **The filter.**
  - With gain g per fix, the steady-state heading noise is sd x sqrt(g / (2 - g)) = 0.16 sd: 0.008 rad with 4 photodiodes,
    0.010 with 3.
  - Time constant 1 / (g x fix rate): 0.2 s at 100 Hz (both stations).
- **Bias lag.**
  - Before calibration, the estimate turns at the vertical part of the 0.2 rad/s bias, which gravity does not see.
  - The P-only fix holds that at a lag of 0.2 cos(theta) / (g x 100 Hz) = 0.04 cos(theta) rad. theta is the angle between
    the bias and the table's vertical; cos(theta) is uniform, so |lag| p95 = 0.038 rad.
- **In the hand.**
  - After calibration, the residual is about 0.0016 rad/s per axis (0.05 / sqrt(1000)).
  - Fixes go on in the hand only when a station is within 70 deg of body +z and 3 photodiodes are uncovered. At the hand
    position, a random attitude sees at least one station 58% of the time (scratch script).
  - In the other 42%, the estimate coasts from the turn to release, about 3.8 s. It keeps the table-end lag, 0.04 cos(theta),
    plus about 0.006 rad of drift.
  - Integration does not turn a tilt error into heading, because the truth and the estimate integrate the same body rate.
    So the wind-up adds only the residual's drift.
- **Tilt alias.** The fit takes tilt from the estimate.
  - A tilt error e moves the photodiodes vertically by up to e rho. Seen obliquely, part of that looks like a turn: the
    scratch fit gives |delta| up to 0.8 e (median 0.35 e).
  - It matters only when fixes arrive with a tilt error: in the hand (tremor tilt p95 <= 0.03 rad, so <= 0.024) and right
    after release.
- **After release.**
  - The top faces a station once the controller has leveled the drone. The release heading error then decays with
    tau = 0.2 s.
  - Session 07's tolerance (0.2 rad at tilt 0, 0.1 at tilt 0.2) is for a heading error held for the whole flight. A release
    error <= 0.06 rad that decays should cost nothing.
- **Gates.** At nominal noise, the chi-square and sd gates should reject almost no table fixes. At sigma x 20, sd ~ 1 rad
  > 0.3, so every fix is rejected.

**Prediction.**
- Controls C1-C6 reproduce.
- (a) **PASS.**
  - Heading p95 0.03-0.06 rad in every condition, dominated by the table lag in the throws that coast.
  - Tilt p95 within 0.001 rad of Lighthouse off on the same path.
- (b) **PASS.**
  - (b1): lowest >= 290 of 300.
  - (b2): lowest >= 288 at 150 ms, and within 3 of heading by construction on the same path at each delay.
- Reported rows:
  - Heading by construction with D3 on the level-table path: within 3 throws of C3's D3 row in each condition.
  - Lighthouse off fails like session 06: release heading p50 0.9-1.7 rad, 10-30% success at 150 ms.
  - Table fixes: the RMS of delta minus the true correction is within 15% of the median predicted sd, which is 0.044-0.057
    rad.
- Stress:
  - sigma x 4: (a) worst p95 0.07-0.11 rad, borderline; (b1) lowest >= 288.
  - sigma x 20: every fix is rejected, so it is identical to Lighthouse off.
  - Rectangle / 3: worst p95 0.06-0.09 rad. x 2: 0.03-0.05 rad (the lag dominates, so less than linear).
  - f = 0: within 0.005 rad of main.
  - f = 0.5: no fixes in the hand; worst p95 0.04-0.06 rad.
  - f = 1.0: bit-identical to f = 0.5.
  - L = 1, 2 and 8 s: (a) identical to main (same pre-release). (b1) within 3 of main at each, 8 s included.
  - T_h = 10 s (f = 0.5): worst p95 0.05-0.07 rad.
  - T_h = 30 s (f = 0.5): worst p95 0.10-0.15 rad, FAIL in some conditions. The drift is 0.0016 x 32 s = 0.05 rad sd, plus
    the lag.
  - Boot heading uniform: within 0.005 rad of main. It converges on the table in about 1.1 s.
  - One station: (a) within 0.01 rad of main; (b1) within 3.
- Calibration:
  - Session 10's counts all landed; sessions 06 and 07 missed on mechanism.
  - The softest calls here are the hand visibility (the 58% rests on a guessed FOV) and the sigma x 4 row.

## E9-sim-lh result (session 11; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_lh` at d00a4e4, tree clean, rustc 1.99.1, release, started
2026-12-04T19:08:36Z, 147 s wall, exit 0. Every hand, IMU, airframe, detector and Lighthouse number is PLACEHOLDER. Position
is ideal. Controls reproduced before any Lighthouse row:
- C1 truth = E9-sim: ok 299 / 298 / 293, crash 1 / 2 / 7.
- C2 both session-06 rows; C5, the Lighthouse paths with both stations off, equal to C2 in tilt, ok and crash.
- C3 on the session 08 path: D1 14,212 / 285 / 144; D3 at s = 1 14,256 / 296 / 144.
- C4 all six session-07 policy rows, as registered.
- C6: 0 mismatches in D1 and D3 (fired_at, longest run) with and without Lighthouse, in every sequence.

**(a) PASS** (IMU- and Lighthouse-model sim). Over the 48 conditions:
- heading p95 0.032-0.037 rad (p50 0.007-0.011, max 0.057-0.095);
- tilt p95 0.004-0.018 rad;
- the calibration accepted 300 of 300 in every condition.

**(b) PASS** (estimated-attitude, ideal-position sim).
- (b1) D3-armed: 298 ok, 2 crash, 0 early, 0 missed in every condition. Sum 14,304 ok, 96 crash.
- (b2) timer: ok 299 / 298 / 293 at 50 / 100 / 150 ms (crash 1 / 2 / 7) in every condition. That is C1's truth row.
- Heading at 8 s: p95 0.006-0.007 rad.

**Reported (no line).**
- Fixes per throw: 1,000 on the table, 152-162 while held, 769 in flight.
- Table fixes: median predicted sd 0.0501-0.0512 rad; the RMS of delta minus the true turn is 0.0508-0.0518 rad, a ratio of
  1.011-1.016.
- Heading by construction with D3, level-table path: (b1) 14,256 / 297 / 144; (b2) lowest 299 / 297 / 294. Lighthouse minus
  it is the same in every condition: (b1) +1; (b2) 0 / +1 / -1 at 50 / 100 / 150 ms. It minus C3's D3 row (session 08
  path), per condition: -1 to +1.
- Lighthouse off, level-table path: release heading p50 1.140-1.145 rad; (b1) 58-60 of 300; 150 ms 58. Tilt p95, Lighthouse
  minus off: 0.0000 rad at most.

**Stress rows (no line; all 48 conditions).** Worst heading p95 / conditions failing (a) / (b1) lowest, sum ok, sum crash /
fixes per throw (table / held / flight) / median predicted table sd.

| row | heading p95 (rad) | fail (a) | (b1) lowest / sum / crash | fixes | sd (rad) |
|---|---|---|---|---|---|
| main | 0.037 | 0 | 298 / 14,304 / 96 | 1000 / 156 / 769 | 0.0501-0.0512 |
| dropout 1, 2, 8 s | = main | 0 | 298 / 14,304 / 96 | | |
| sigma x 4 | 0.282 | 48 | 297 / 14,308 / 92 | 957 / 84 / 714 | 0.1957-0.1983 |
| sigma x 20 | 1.942 | 48 | 68 / 3,720 / 374 | 6 / 1 / 6 | 0.2687-0.2714 |
| rectangle / 3 | 0.210 | 48 | 297 / 14,300 / 100 | 997 / 122 / 766 | 0.1498-0.1520 |
| rectangle x 2 | 0.021 | 0 | 298 / 14,304 / 96 | 1000 / 156 / 769 | 0.0249-0.0257 |
| cover f 0 | 0.029 | 0 | 298 / 14,304 / 96 | 1000 / 157 / 769 | |
| cover f 0.5 | 0.048 | 0 | 298 / 14,304 / 96 | 1000 / 0 / 769 | |
| cover f 1.0 | 0.048 | 0 | 298 / 14,304 / 96 | 1000 / 0 / 769 | |
| hold 10 s, f 0.5 | 0.063 | 0 | 298 / 14,304 / 96 | 1000 / 0 / 769 | |
| hold 30 s, f 0.5 | 0.120 | 48 | 298 / 14,304 / 96 | 1000 / 0 / 769 | |
| boot heading U(-pi, pi] | 0.037 | 0 | 298 / 14,304 / 96 | 1000 / 156 / 769 | |
| one station | 0.045 | 0 | 298 / 14,305 / 95 | 500 / 80 / 384 | |

Worst tilt p95 is 0.017-0.018 rad in every row. No row had an early fire or a missed release.

In-flight Lighthouse changed nothing measurable here: dropout 8 s (no Lighthouse in flight) equals main in every printed
number. The throws already succeed on the release estimate.

**Prediction scored.**
- Controls: hit, all six.
- (a) Hit: PASS, heading p95 0.032-0.037 (said 0.03-0.06). Tilt within 0.001 of Lighthouse off: hit (0.0000). That the table
  lag dominates was not checked.
- (b) Hit: PASS. (b1) lowest 298 (said >= 290); (b2) 293 at 150 ms (said >= 288), within 1 of heading by construction at each
  delay (said 3).
- Reported rows: by construction on the level path within 3 of C3's D3 (-1 to 1), hit. Lighthouse off p50 1.14 rad and 58 of
  300 (19%) at 150 ms (said 0.9-1.7 rad, 10-30%), hit. Table RMS / predicted sd 1.011-1.016 with sd 0.050-0.051 (said within
  15%, 0.044-0.057), hit.
- Stress, hits: f 0.5 (no fixes in the hand, 0.048); f 1.0 equal to f 0.5 in every printed number (bit identity not checked);
  dropout rows; T_h 10 s (0.063); boot heading (= main); one station (0.045, 298); sigma x 4's (b1) (297).
- **Miss: sigma x 4.** Worst p95 0.282 rad, FAIL in all 48 (said 0.07-0.11, borderline). The per-fix sd landed (0.196-0.198,
  said 0.20). The filter's 0.16 x sd would give about 0.03 rad of noise, so the shortfall is not the per-fix scatter.
- **Miss: rectangle / 3.** 0.210 rad, FAIL in all 48 (said 0.06-0.09). Its per-fix sd landed too (0.150-0.152, said 0.15).
- **Miss: sigma x 20.** Not identical to Lighthouse off: about 6 table fixes per throw passed both gates, with a median
  predicted sd of 0.27 rad, not the 1 rad I said every fix would have. (b1) lowest 68, against Lighthouse off's 58-60.
- **Miss: rectangle x 2.** 0.021 rad (said 0.03-0.05, "the lag dominates"). Main falls to 0.021 when the baseline doubles, so
  per-fix noise is a larger part of main than I said.
- **Miss: f 0.** 0.029 rad, 0.008 from main (said within 0.005).
- **Half miss: T_h 30 s.** 0.120 rad, in the range, but FAIL in all 48, not "some".
- Calibration: I named sigma x 4 as the softest call; it missed by a factor of 3. The hand-visibility guess (58%) was not
  measured directly.

**After the run (unregistered diagnostic, not a result; #30).**
- A fit whose inverse failed got sd 0 and passed both gates (`inv.max(0.0)`); some fits put the receiver tens of millions of
  metres away.
- Rejecting those and gating the fitted position (variant B, scratch) moves sigma x 4 to 0.182 and rectangle / 3 to 0.192.
  Both still fail (a).
- The rest of the sigma x 4 miss is a per-pose bias. At a fixed pose with one photodiode covered, the mean fix error reaches
  0.256 rad (p90 0.117) over 40 poses, so the filter converges onto it while the drone is held. Nominal: 0.006 at most.
- The mechanism is a hypothesis, not checked: nonlinearity, and selection by the sd gate on a fitted range correlated with
  delta.
- The registered result above stands at d00a4e4.

**Session 30 (#50).** `bin/throw_lh`'s C1, C2 and C4 now compute their reference rows at the commit they run on
(`sim::refrows::e9`, `trigger`, `heading`: `bin/throw_heading`'s loop). C3 is still fixed: it needs `bin/throw_detect`'s
and `bin/throw_detect3`'s whole harnesses (#50, left for Scott). At 082ccaa (clean) it prints what it printed at
053dc51, every line but the provenance line. No line or threshold changed.

**Session 31 (#50).** `bin/throw_lh`'s C3 now computes E9-sim-detect's D1 and E9-sim-detect3's D3 s = 1 (c) totals at
the commit it runs on, with those binaries' harnesses (`sim::refrows::detect_d1`, `detect3_c3`). At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E9-sim-lh2 registration (session 13, committed before any E9-sim-lh2 code or run)

**Question (#30; #29).** Session 11's yaw fix passed (a) and (b), and missed three stress rows: sigma x 4 (worst heading
p95 0.282 rad), rectangle / 3 (0.210) and sigma x 20 (1.942, not equal to Lighthouse off). #30 names two defects. This
registration fixes each, keeps session 11's lines, and asks:
- Do (a) and (b) still pass at nominal noise?
- Do sigma x 4 and rectangle / 3 come inside (a)'s spec? If not, how far does the fixed fit go, and what limits it?
- Is sigma x 20 identical to Lighthouse off?

**Domain.** As E9-sim-lh: (a) IMU- and Lighthouse-model sim, (b) estimated-attitude, ideal-position sim. Every hand,
Lighthouse, IMU, airframe and detector number is PLACEHOLDER. The fit's start position is the true position (ideal
position); the fit still fits its own position.

**Diagnostics behind this registration (unregistered, session 11's fit, not results).** Scratch worktree at d4be959 with a
scratch patch, rustc 1.99.1, release. Sources go on #30.
- In the throw (throw_lh's draws and seeds, pre-release only), the sigma x 4 error is born in the hand. Heading error p95
  over all throws: 0.068 rad at table end, 0.136 after the turn and pick-up, 0.241 at the end of the hold. The per-throw mean
  error of the hold's fixes has |p95| 0.412 rad (main: 0.023). Rectangle / 3: 0.059, 0.102, 0.194; hold mean 0.320. The
  harness reproduces the registered worst p95 (main 0.037, sigma x 4 0.282, rectangle / 3 0.210).
- At a fixed pose (uniform random attitude at the hand position, estimate = truth, 1,000 sweeps, 300 poses), |per-pose mean
  turn| p95, under three acceptance rules on the same fixes:

  | case | as built | no sd gate, failed inverse rejected | that, plus fitted position within 1 m |
  |---|---|---|---|
  | nominal, 4 photodiodes | 0.005 | 0.005 | 0.005 |
  | nominal, 3 photodiodes | 0.008 | 0.008 | 0.007 |
  | sigma x 4, 4 photodiodes | 0.389 | 0.033 | 0.024 |
  | sigma x 4, 3 photodiodes | 0.642 | 0.094 | 0.064 |
  | rectangle / 3, 4 photodiodes | 0.170 | 0.020 | 0.019 |
  | rectangle / 3, 3 photodiodes | 0.387 | 0.038 | 0.040 |

- Linearized at the truth (J^T J from the fit's own normal equations; not the sim), the predicted sd of the turn at nominal
  noise: level table p50 0.0507 rad (max 0.0566); hand, uniform attitude, 4 photodiodes p50 0.066 (p90 0.100), 3
  photodiodes p50 0.081 (p90 0.137, max 0.210). Range sd p50 0.13-0.17 m.

**The physics.**
- **Defect 1, the gate.** `sd = sigma sqrt(max(inv, 0))`: a failed inverse gives sd 0 and passes the sd gate, and nothing
  checks the fitted position. At sigma x 20, fits 3.7e7 m away were accepted (#30).
- **Defect 2, the bias: selection by the sd gate.** The gate is evaluated at the fitted point. The predicted sd there depends
  on the fitted range and turn: a noise draw that fits the receiver nearer, or turned more face-on, predicts a smaller sd.
  Where a pose's sd is near the 0.3 rad gate, the gate keeps a one-sided subset of the draws, and its mean is not the truth.
  The hand holds the pose for 2 s, five to ten time constants of the fusion (0.2-0.4 s with one or two stations), so the estimate converges onto that mean. The table
  above shows it: removing the gate takes sigma x 4, 3 photodiodes, from 0.642 to 0.094. At nominal the gate does not bind
  (sd about 0.05-0.08 against 0.3), so nominal is unchanged.
- **Rectangle / 3 is sigma x 3.** The fit sees the angles in units of the receiver's angular size, so the per-fix sd scales
  with m = (sigma / 5e-4) x (30 mm / baseline). Session 11's per-fix sd (0.150 against 0.197) and its misses (0.210 against
  0.282) both have the ratio 3 : 4.
- **What is left once the selection is gone.**
  - Nonlinearity: a bias of order sd^2. Sigma x 4, 3 photodiodes: p95 0.064 rad (max 0.155) in the table above.
  - The fusion's noise floor: per-fix sd x sqrt(g / (2 - g)) = 0.16 sd at g = 0.05. At m = 4, hand sweeps (3 photodiodes,
    f = 0.25) have sd about 0.25-0.3, so the floor is about 0.04-0.05 rad and its p95 alone is about 0.08-0.09. This is the
    session 11 prediction for sigma x 4 (0.07-0.11, borderline), which assumed an unbiased fit.
- **Where the fixed fit stops.** The prior-point sd gate (below) passes a sweep while m x sd_nominal <= 0.3.
  - 3-photodiode hand sweeps: 94%, 72%, 39%, 12% and 0% pass at m = 2, 3, 4, 5 and 6.
  - The level table (4 photodiodes, sd p10 0.044, max 0.057): all pass up to m = 5, 46% (by heading) at m = 6, none at m = 8.
  - Past m = 6 the fit is silent and the estimator is Lighthouse off by construction. A table that does not pass the gate gets
    no fixes, and its heading carries the 10 s of uncalibrated bias drift (Lighthouse off: release p50 1.14 rad).
  - At m = 20 no geometry can pass: the face-on bound is 0.041 rad at the hand, x 20 = 0.8.

**The fixed fit (murmur-core, flight logic; a new function; session 11's `yaw_fix` is unchanged and is the control).**
Same receiver model, the same 4 unknowns, the same Gauss-Newton, starts and convergence test. The gates, in order:
1. At least 3 photodiodes (as before).
2. **Prior sd (new, for defect 2).** sigma sqrt((J^T J)^-1)_dd evaluated at the prior point: the start position p0 and the
   estimate's heading (turn 0), with the photodiodes this sweep saw. It must be finite, positive and <= 0.3 rad. It uses the
   geometry and the estimate, not this sweep's angles, so it cannot select on this sweep's error.
3. Converged, chi-square per degree of freedom <= 9 (as before; the multi-start rule unchanged).
4. **Inverse at the solution (new, defect 1).** (J^T J)^-1_dd at the fitted point finite and positive; otherwise the fit
   failed.
5. **Position (new, defect 1).** The fitted position within 1 m of p0 (PLACEHOLDER; about 6 range sd at nominal). At m = 4 it
   is about 1.5 range sd and trims the draws: in the table above it lowered the bias.

Fusion unchanged: q <- R_z(g delta) q, g = 0.05, before release and in flight. The sd reported for a fix is the prior-point
sd.

**Rows.** Session 11's 48 conditions, draws, seeds and path, with the fixed fit before release and in flight:
- Main (cover f 0.25, dropout 0.3 s): (a), (b1), (b2), the dropout rows and the reported baselines, as in E9-sim-lh.
- All 11 of session 11's stress rows.
- New stress rows: m = 2, 3, 5, 6 and 8 by noise (sigma and the fit's assumed sigma scaled together).

**Pass lines.**
- **(a) and (b), main grid:** session 11's lines, unchanged. (a) heading p95 <= 0.1 rad and tilt p95 <= 0.2 rad in all 48;
  (b) >= 285 of 300 in all 48, (b1) and each (b2) delay.
- **Spec rows:** sigma x 4 and rectangle / 3 each meet (a)'s line in all 48 conditions. Each is scored PASS or FAIL. A FAIL is
  answered by the limit statement above, checked against the m rows.
- **Sigma x 20:** 0 fixes accepted (table, held and flight). In every condition, each throw's release heading and tilt are
  bit-equal to Lighthouse off on the same path, and (b1) ok and crash are equal.

**Controls (VOID before any fixed-fit row).**
- C1-C6 as in E9-sim-lh.
- C7: session 11's fit reproduces E9-sim-lh: main worst heading p95 0.037, (b1) sum ok 14,304, crash 96; sigma x 4: 0.282,
  14,308, 92; sigma x 20: 1.942, 3,720, 374; rectangle / 3: 0.210, 14,300, 100.

**Reported with the result (no line).** For each row:
- the rejects before release by gate (too few, prior sd, no fit, chi-square, inverse, position);
- fixes per throw (table, held, flight);
- heading p95 at table end and at the end of the hold.

**Prediction.**
- Controls C1-C7 reproduce.
- Main, (a) PASS: worst heading p95 0.034-0.040 rad, within 0.003 of session 11 per condition. (b) PASS: (b1) lowest >= 297,
  (b2) as session 11 within 2.
- Rejects at nominal: at most 1 in 1,000 sweeps by the inverse or position gates.
- Sigma x 4: (a) PASS, worst heading p95 0.07-0.10 rad, borderline, and the softest call. (b1) lowest >= 290.
- Rectangle / 3: (a) PASS, 0.05-0.08.
- Sigma x 20: 0 fixes, bit-equal to Lighthouse off, (b1) lowest 58-60.
- m rows, worst heading p95:
  - m = 2: 0.04-0.06, PASS;
  - m = 3: 0.05-0.08, PASS, within 0.01 of rectangle / 3;
  - m = 5: 0.09-0.13, FAIL in some conditions;
  - m = 6: FAIL in all 48, worst p95 > 1 rad (the tables that do not pass the gate);
  - m = 8: equal to Lighthouse off in every printed number, at most a few fixes in all.
- The other stress rows: within 0.005 rad of session 11 (rectangle x 2, the f rows, the hold rows, boot heading, one
  station, the dropout rows). Hold 30 s still fails: it is drift, not the fit.
- Calibration: the softest calls are sigma x 4 (the floor sits at the line) and m = 5.

## E9-sim-lh2 result (session 13; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_lh2` at 0ebe283, tree clean, rustc 1.99.1, release. It finished at
2026-12-04T21:42:20Z after about 249 s (the binary before it in the run ended at 21:38:11Z), exit 0. It was not a separate
command: my identity script runs every binary at the new commit, and that now includes `throw_lh2`, so this is the first and
only run of the registered binary. Every hand, IMU, airframe, detector and Lighthouse number is PLACEHOLDER. Position is
ideal. Controls reproduced before any gated-fit row:
- C1-C6 as in E9-sim-lh (C6: 0 mismatches under the gated fit).
- C7: session 11's fit gave main 0.037 / 14,304 / 96, sigma x 4 0.282 / 14,308 / 92, sigma x 20 1.942 / 3,720 / 374, and
  rectangle / 3 0.210 / 14,300 / 100: E9-sim-lh's numbers.

**(a) PASS** (IMU- and Lighthouse-model sim). Heading p95 0.031-0.037 rad, tilt p95 0.004-0.018, the calibration 300 of 300,
in all 48. Gated minus session 11's fit, per condition: heading p95 -0.0015 to +0.0005 rad.

**(b) PASS** (estimated-attitude, ideal-position sim). (b1) 298 ok, 2 crash, 0 early, 0 missed in every condition (sum
14,304 / 96, as session 11). (b2) lowest 299 / 298 / 293. Heading at 8 s p95 0.006-0.007.

**Spec rows: sigma x 4 PASS, rectangle / 3 PASS.**

| row | worst heading p95 (rad) | fail (a) | (b1) lowest / sum / crash | fixes table / held / flight | rejects per 1,000 sweeps: prior sd / position |
|---|---|---|---|---|---|
| main | 0.037 | 0 | 298 / 14,304 / 96 | 1000 / 156 / 769 | 0.0 / 0.0 |
| sigma x 4 | 0.081 (session 11: 0.282) | 0 | 298 / 14,306 / 94 | 920 / 76 / 695 | 50.0 / 68.0 |
| rectangle / 3 | 0.077 (0.210) | 0 | 298 / 14,304 / 96 | 965 / 116 / 744 | 21.9 / 29.6 |

**Sigma x 20 = Lighthouse off: PASS.** 0 fixes accepted, and 0 conditions differ from Lighthouse off in release heading,
tilt (bit for bit, every throw) or (b1). Worst heading p95 1.915 rad; (b1) lowest 58, sum 2,864.

**How far the fixed fit goes (m rows, no line).** m = (sigma / 5e-4) x (30 mm / baseline).

| m | worst heading p95 (rad) | fail (a) | (b1) lowest / sum | fixes table / held / flight | heading p95 at table end / hold end |
|---|---|---|---|---|---|
| 1 (main) | 0.037 | 0 | 298 / 14,304 | 1000 / 156 / 769 | 0.045 / 0.041 |
| 2 | 0.074 | 0 | 298 / 14,304 | 996 / 145 / 767 | 0.052 / 0.072 |
| 3 | 0.078 | 0 | 298 / 14,304 | 968 / 118 / 745 | 0.061 / 0.076 |
| 3 (rectangle / 3) | 0.077 | 0 | 298 / 14,304 | 965 / 116 / 744 | 0.061 / 0.078 |
| 4 | 0.081 | 0 | 298 / 14,306 | 920 / 76 / 695 | 0.070 / 0.085 |
| 5 | 0.089 | 0 | 298 / 14,324 | 867 / 23 / 655 | 0.079 / 0.086 |
| 6 | 1.531 | 48 | 295 / 14,222 | 338 / 0 / 379 | 1.536 / 1.531 |
| 8 | 1.915 | 48 | 96 / 4,737 | 0 / 0 / 32 | 1.909 / 1.915 |
| 20 | 1.915 | 48 | 58 / 2,864 | 0 / 0 / 0 | 1.909 / 1.915 |

- (a) holds to m = 5 and fails at m = 6, where the level table passes the prior gate in only some headings (338 table fixes
  per throw, against 1,000).
- From m = 2 to 5 the worst p95 barely moves (0.074-0.089); it does not grow with m. A hypothesis, not checked: the gate
  caps the accepted per-fix sd at 0.3 rad, so above m = 2 the worst accepted hand fixes are about equally poor at every m,
  and they set the p95.
- In flight the drone is nearer the stations than the hand, so flight fixes pass the gate at m = 8 (32 per throw), and at m = 6
  they turn a release heading p95 of 1.53 rad into (b1) 295 of 300. Session 11 saw no in-flight effect because its release
  heading was already good.

**The other stress rows** equal session 11's in worst heading p95 and (b1): rectangle x 2 0.021, cover f 0 0.029, f 0.5 and
1.0 0.048, hold 10 s 0.063, hold 30 s 0.120 (fail in all 48: drift, not the fit), boot heading 0.037, one station 0.045
(b1 298 / 14,305 / 95), the dropout rows 298 / 14,304 / 96. Worst tilt p95 0.017-0.018 in every row; no early fire or missed
release in any row.

**Rejects at nominal** (main, per 1,000 sweeps before release): too few 151.3, prior sd 0.0, no fit 0.3, chi-square 0.0,
inverse 0.0, position 0.0. Table fixes: median prior-point sd 0.0497-0.0513 rad against an RMS error of 0.0508-0.0518, a
ratio of 1.007-1.025.

**Prediction scored.**
- Controls C1-C7: hit.
- Main: hit. (a) worst 0.037 (said 0.034-0.040, within 0.003 of session 11: -0.0015 to +0.0005). (b1) 298 (said >= 297);
  (b2) as session 11.
- Rejects at nominal by the inverse or position gates: 0.0 per 1,000 (said at most 1). Hit.
- Sigma x 4: PASS at 0.081 (said 0.07-0.10, borderline). Hit. (b1) 298 (said >= 290). Hit.
- Rectangle / 3: PASS at 0.077 (said 0.05-0.08). Hit.
- Sigma x 20: 0 fixes, bit-equal to off, (b1) lowest 58. Hit.
- m = 3: 0.078, within 0.001 of rectangle / 3. Hit. m = 6: FAIL in all 48, worst > 1 rad. Hit.
- **Miss: m = 2.** 0.074 (said 0.04-0.06). It sits near m = 3-5, not halfway to main.
- **Miss: m = 5.** PASS in all 48 at 0.089 (said 0.09-0.13, FAIL in some). I scaled the floor with m; the p95 stayed flat.
- **Miss: m = 8.** Not equal to off: 32 flight fixes per throw and (b1) 96 against off's 58. My limit statement used the hand's
  geometry and forgot that the drone flies nearer the stations.
- The other stress rows within 0.005 of session 11: hit (all equal).
- Calibration: I named sigma x 4 and m = 5 the softest calls. Sigma x 4 landed; m = 5 missed in direction.

**What #30 asked, answered.** Both defects are fixed in `yaw_fix_gated`, and the misses they caused are gone: sigma x 4
and rectangle / 3 are inside the spec, and sigma x 20 is Lighthouse off. With the registered gain and gates, the fit holds
(a) up to m = 5 and stops at m = 6. Above m = 2, the worst p95 tracks the 0.3 rad gate, not the noise (unchecked). Further
reach would need a different fusion gain or gate, which is a new registration.

**Session 30 (#50).** `bin/throw_lh2`'s C1, C2 and C4 now compute their reference rows at the commit they run on
(`sim::refrows::e9`, `trigger`, `heading`). C3 and C7 are still fixed: they need whole harnesses (#50, left for Scott).
At 082ccaa (clean) it prints what it printed at 053dc51, every line but the provenance line. No line or threshold
changed.

**Session 31 (#50).** `bin/throw_lh2`'s C3 (as `bin/throw_lh`'s) and C7 now compute their references at the commit they
run on; C7's are E9-sim-lh's main row (its `main_cond`) and three stress rows, with `bin/throw_lh`'s harness
(`sim::refrows::lh_row`). At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E9-sim-sens registration (session 14, committed before any E9-sim-sens code or run)

**Question (#34).** E9-sim-lh2's throw line passes on PLACEHOLDER parameters. Which of those guesses could break it? Each
is varied alone, the rest nominal, with the gated Lighthouse fit and D3 on. The result is a ranked "measure these first"
list for the bench kit (#34).

**Domain.** (a) IMU- and Lighthouse-model sim; (b1) estimated-attitude, ideal-position sim. Every number is PLACEHOLDER,
including the plausible ranges below, which are my estimates, not measurements or datasheet values I checked. **Truth
varies; the firmware does not.** The controller, mixer, estimator, calibration, D3 and the fit keep their nominal
parameters, including micro45's mass and inertia and the fit's assumed sigma. This is the situation on the first
hardware: unmeasured truth against fixed firmware.

**Base.** E9-sim-lh2's main row (`bin/throw_lh2` at 0ebe283): the 48 conditions, 300 throws each, its draws, seeds and
path; cover f 0.25, dropout 0.3 s, hold 2 s, the gated fit before release and in flight; (b1) D3-armed at latency + 5 ms.

**Metric (per row).**
- H = worst release heading p95 over the 48 conditions; T = worst tilt p95; B = lowest (b1) ok of 300 over the 48.
- The line is E9-sim-lh2's (a) and (b1): H <= 0.1 rad, T <= 0.2 rad, B >= 285.
- Margin M = min(1 - H / 0.1, 1 - T / 0.2, 1 - (300 - B) / 15). Each term is the fraction of that line's room left; M < 0
  fails a line. Nominal: H 0.037, T 0.018, B 298, so M0 = 0.63, set by heading.

**Ranking (per parameter).**
- M is linear-interpolated between adjacent swept values, nominal included. Every parameter's sweep includes both ends of
  its plausible range.
- F = the fraction of the plausible range (linear in the swept unit) where the interpolated M < 0. This is the chance
  the line fails if the true value is uniform over my range.
- Rank by F, descending. Ties (F = 0) are ranked by M_plaus ascending, where M_plaus = the lowest M at a swept value
  inside the plausible range (nominal included).
- Reported for each parameter: F, M_plaus, M_all (the lowest over everything swept) and the break values (the
  interpolated M = 0 crossings).
- "Measure these first" is every parameter with F > 0, then those with M_plaus < 0.3 (more than half the nominal margin
  eaten).

**Parameters, swept values and plausible ranges** (truth only; nominal in brackets):

| # | parameter | nominal | swept | plausible | why that range |
|---|---|---|---|---|---|
| 1 | gyro white noise, motors off (pre-release, D3 after release), rad/s per 1 kHz sample | 0.05 | 0.003, 0.01, 0.025, 0.075, 0.1, 0.15 | 0.003-0.05 | a still MEMS gyro is well under 0.05; nominal is the pessimistic end |
| 2 | accelerometer white noise, motors off, m/s^2 | 0.05 | 0.01, 0.1, 0.2, 0.5 | 0.01-0.1 | still sensor, no vibration |
| 3 | gyro bias magnitude (calibrated), rad/s | 0.2 | 0.01, 0.05, 0.4, 0.8 | 0.01-0.2 | turn-on bias; nominal is the pessimistic end |
| 4 | accelerometer bias magnitude (new; constant, body frame, direction per throw from Rng(89)), m/s^2 | 0 | 0.1, 0.25, 0.4, 0.5, 0.6, 1.0 | 0-0.6 | an uncalibrated consumer part's offset |
| 5 | gyro white noise, motors on (flight), rad/s | 0.05 | 0.01, 0.1, 0.2, 0.3, 0.5 | 0.01-0.3 | prop vibration |
| 6 | accelerometer white noise, motors on (flight), m/s^2 | 0.05 | 0.2, 0.5, 1, 2, 4 | 0.05-2 | prop vibration, up to about 0.2 g |
| 7 | plant Izz / Ixx (Izz varies) | 1.667 | 1.0, 1.2, 1.4, 1.9, 2.0, 2.2, 2.5 | 1.2-2.0 | a flat X frame is about 2; a battery and boards stacked on it lower it |
| 8 | plant inertia, all axes, x | 1 | 0.5, 0.6, 0.8, 1.25, 1.6, 2.0 | 0.6-1.6 | never weighed or swung |
| 9 | plant mass, x (max thrust fixed) | 1 | 0.8, 0.9, 1.15, 1.3, 1.5 | 0.9-1.3 | builds come in heavy |
| 10 | plant max thrust per motor, x | 1 | 0.7, 0.8, 1.2 | 0.8-1.2 | prop, motor and battery sag |
| 11 | plant motor time constant, s | 0.02 | 0.01, 0.03, 0.04, 0.05, 0.08 | 0.01-0.05 | small brushed and brushless motors |
| 12 | arm latency, detection to first motor command (ESC start included), ms | 5 | 20, 50, 80, 100, 120, 150, 200 | 5-150 | from motors that are stopped in the hand: a brushed motor starts at once, and a sensorless brushless start can take 100 ms or more |
| 13 | plant linear drag, x | 1 (0.01 /s) | 0, 10, 30 | 0-30 | rotor drag is not modelled |
| 14 | plant yaw torque coefficient, x | 1 | 0.5, 2 | 0.5-2 | prop choice |
| 15 | true sweep noise, x (the fit still assumes 5e-4 rad) | 1 | 0.2, 0.5, 2, 3, 4, 6 | 0.2-4 | unknown |
| 16 | receiver baseline, x (a design value: truth and fit both) | 1 (30 x 15 mm) | 0.5, 1/3, 1/5, 1/6, 2 | 1/3-2 | 10-60 mm fits a 45 g frame |
| 17 | photodiode field of view, half-angle from body +z, deg | 70 | 45, 50, 55, 60, 80 | 45-80 | the part and its window are not chosen |
| 18 | one station's sweep period, ms | 20 | 30, 40, 60 | 20-40 | unknown |
| 19 | hand cover fraction f | 0.25 | 0, 0.5, 0.75, 1.0 | 0-0.5 | a grip on the sides |
| 20 | Lighthouse dropout after release, s | 0.3 | 0.1, 1, 2, 8 | 0.1-2 | sync loss in the tumble |
| 21 | station field of view, x | 1 | 0.7, 0.85 | 0.85-1 | a product value |
| 22 | time on the table, s | 10 | 1.5, 3, 30 | 1.5-30 | |
| 23 | hold, s | 2 | 0.5, 5, 10, 30 | 0.5-10 | |
| 24 | tremor rate amplitude, x | 1 (0.5 rad/s, 8 Hz) | 0, 0.5, 2, 4 | 0.5-2 | |
| 25 | tremor acceleration, x | 1 (0.05 g) | 0, 0.5, 2, 4 | 0.5-2 | |
| 26 | sway in the hold, g (1 Hz, horizontal) | 0 | 0.05, 0.1, 0.15, 0.2 | 0-0.15 | 0.15 g at 1 Hz is about 4 cm |
| 27 | throw spin, max, rad/s | 8 | 4, 12, 16 | 4-12 | |
| 28 | throw speed, max, m/s | 3 | 1, 4, 5, 6 | 1-5 | |
| 29 | wind-up amplitude grid A, x | 1 (0.25-2 g) | 1.5, 2 | 1-2 | |
| 30 | wind-up wobble grid Omega, x | 1 (0, 4 rad/s) | 2, 3 | 1-2 | |
| 31 | release ramp grid T_r, x | 1 (0, 20 ms) | 2.5, 5 | 1-2.5 | |
| 32 | wind-up time grid T_w, x | 1 (0.15-0.5 s) | 0.67, 0.33 | 0.67-1 | |

**Plumbing (sim only).**
- `simulate` gains a plant / model split: the plant (dynamics, specific force) is varied, and the model (position
  controller, rate controller, mixer, hover thrust) stays micro45.
- An accelerometer bias is added to the pre-release, flight and post-release (D3) streams.
- The existing functions delegate with plant = model and zero bias. Every existing binary's output must be unchanged.
- Motors off and on: the pre-release and D3 streams use rows 1-2; flight uses rows 5-6.

**Excluded, and why.**
- Firmware choices (gains, gates, thresholds, calibration and D3 parameters, the fit's gain and gates): they are designs,
  not measurements.
- Station placement and the room: an installation choice. Row 17's break depends on it.
- LH2's slanted planes and timing, and sync loss: not modelled. Position: ideal, since E2 is not built.
- Release height and setpoint: test design. Arm length and IMU lever arm: a ruler measures them. Tremor and sway
  frequencies: amplitudes only.

**Controls (VOID before any sweep row).**
- C1: the nominal row = E9-sim-lh2 main: worst heading p95 0.037, (b1) lowest 298, sum 14,304, crash 96.
- C2: baseline / 3 = E9-sim-lh2 rectangle / 3: 0.077, 14,304, 96.
- C3: cover f 0.5 = E9-sim-lh2's f 0.5: 0.048, 14,304, 96.
- C4: every existing binary's output equals 0f7b131's apart from provenance (the identity diff).
- C5: every plant-only row (7-14 and flight noise 5-6) gives each throw's release heading and tilt bit-equal to nominal.
  The pre-release does not see the plant.

**Reported with the result.** Per row: H, T, B, (b1) sum ok and crash, calibration refusals, early fires, missed, fixes
per throw, and whether (a) is bit-equal to nominal. Per parameter: F, M_plaus, M_all, the breaks. A tornado figure of M
over each parameter's plausible range, if at least one M_plaus differs from M0 by more than 0.1. Every value also goes in
a table.

**What the physics suggests (the predictions).**
- **Arm latency (12).** The total arm delay is D3's latency (100 ms) + this. E9-sim truth gives 293 of 300 at 150 ms and
  283 at 200 ms. So the break is at 80-100 ms, inside 5-150: F 0.3-0.45. **Rank 1.**
- **Accelerometer bias (4).**
  - The calibration refuses a table window when | |mean a| - g | > 0.05 g = 0.49 m/s^2. On the level table that is
    |b_z| > 0.49, a fraction 1 - 0.49 / |b| of uniform directions.
  - So 0 refused up to 0.49; 2% (6 throws) at 0.5; 18% at 0.6; 51% at 1.0. Break 0.51-0.53, F 0.1-0.15.
  - Before that, tilt p95 is about |b| / g (at most 0.06). Heading gains the fit's tilt alias, +0.01-0.03.
  - **Rank 2 or 3.**
- **Photodiode field of view (17).** The level table on its 1.2 m stand sees both stations 49.7 deg from body +z. Below
  that the table gets no fix, and its 10 s of uncalibrated drift reach release (Lighthouse off: about 1.1 rad). Break
  between 45 and 50 deg, F 0.1-0.14, H > 1 rad at 45. **Rank 2 or 3.**
- **Sway (26).** Session 06 saw release tilt p95 up to 0.163 rad at 0.15 g (longer holds, no Lighthouse). In a 2 s hold,
  tilt p95 is 0.05-0.10 at 0.15 g, and the tilt alias carries it into heading: H 0.07-0.12. F 0-0.2. **Rank 4.**
- **Rank 5-7, F 0-0.1:**
  - motor time constant (11): the rate loop crosses over near 25 rad/s, and a 0.05 s lag puts a pole at 20; B 280-292
    at 0.05;
  - true sweep noise (15): the chi-square gate passes about 60% at x 3 and 35-45% at x 4, and the prior gate no longer
    caps per-fix noise; H 0.09-0.13 at x 4;
  - throw speed (28): B 285-292 at 5 m/s, FAIL at 6.
- **Everything else F = 0.**
  - Gyro noise off (1) breaks only above the plausible range: the calibration refuses std > 0.10, so about half the
    windows at 0.1 and all at 0.15.
  - Izz / Ixx (7): M_plaus 0.3-0.6. D3's band covers 1.32-2.02; outside it, latency grows on the spinning throws (session
    10: 72 and 224 of 14,400 over 125 ms at detector Izz x 0.7 and x 1.3).
  - Mass (9): B 290-296 at x 1.3, 275-290 at x 1.5. Hold (23): H 0.07-0.11 at 30 s, 0.04-0.06 at 10 s.
  - Within 0.01 of M0: rows 2, 3, 5, 6, 8, 10, 13, 14, 18-22, 24, 25, 27, 29, 30, 32.
  - Rows 31 (T_r x 5: B 285-292) and 16 match E9-sim-lh2's m rows (/ 3: 0.077, / 5: 0.089, / 6: about 1.5).
  - Rows bit-equal to nominal in (a): 5-14 (C5), 20.
- **Predicted "measure these first":** motor start latency, the accelerometer bias (with the calibration's 0.05 g check),
  the photodiode FOV (with the station placement), hand sway.

## E9-sim-sens result (session 14; registration above unchanged)

Run once: `cargo run --release -p murmur-sim --bin throw_sens` at a2423a8, tree clean, rustc 1.99.1, release. It started at
2026-12-04T22:37:42Z and took 1,020 s, exit 0. Every parameter and plausible range is PLACEHOLDER. Truth varies and the
firmware is nominal; position is ideal. The tables below are the run's output, turned into Markdown by a script
(the only edit: 0.3333333333333333 and 0.16666666666666666 are written 0.333 and 0.167).

**Controls, before any sweep row.**
- C1: nominal = E9-sim-lh2 main (0.037, 298, 14,304 / 96).
- C2: baseline / 3 = rectangle / 3 (0.077, 298, 14,304 / 96).
- C3: cover f 0.5 (0.048, 298, 14,304 / 96).
- C4: the identity diff at 71a3ada, provenance aside. The 15 simulation binaries, murmur-sim and its CSVs equal
  0ebe283's outputs (no simulation source changed between 0ebe283 and 0f7b131), and fig's 16 files equal 0f7b131's.
- C5: every plant-only row's (a) is bit-equal to nominal.

**Ranking** (domain: (a) IMU- and Lighthouse-model sim, (b1) estimated-attitude, ideal-position sim; M0 = 0.631):

| rank | parameter | plausible | F | M_plaus / highest in range | M_all | breaks (M = 0) |
|---|---|---|---|---|---|---|
| 1 | #12 arm latency (ms) | 5-150 | 0.391 | -2.133 / 0.631 | -5.667 | 93.333 |
| 2 | #15 true sweep noise, x (fit assumes 5e-4) | 0.2-4 | 0.375 | -0.680 / 0.867 | -2.948 | 2.575 |
| 3 | #9 plant mass, x (thrust fixed) | 0.9-1.3 | 0.364 | -19.000 / 0.631 | -19.000 | 1.155 |
| 4 | #4 accel bias (m/s^2) | 0-0.6 | 0.162 | -4.400 / 0.631 | -15.600 | 0.503 |
| 5 | #17 photodiode field of view (deg) | 45-80 | 0.138 | -16.454 / 0.633 | -16.454 | 49.815 |
| 6 | #16 receiver baseline, x (design) | 0.333-2 | 0.000 | 0.229 / 0.792 | -14.360 | 0.200 |
| 7 | #26 sway in the hold (g) | 0-0.15 | 0.000 | 0.375 / 0.631 | 0.375 | - |
| 8 | #8 plant inertia, x | 0.6-1.6 | 0.000 | 0.400 / 0.631 | 0.067 | - |
| 9 | #22 time on the table (s) | 1.5-30 | 0.000 | 0.456 / 0.685 | 0.456 | - |
| 10 | #10 plant max thrust, x | 0.8-1.2 | 0.000 | 0.467 / 0.631 | -0.533 | 0.753 |
| 11 | #19 hand cover fraction f | 0-0.5 | 0.000 | 0.524 / 0.706 | 0.524 | - |
| 12 | #28 throw speed max (m/s) | 1-5 | 0.000 | 0.533 / 0.631 | 0.267 | - |
| 13 | #23 hold (s) | 0.5-10 | 0.000 | 0.548 / 0.631 | 0.080 | - |
| 14 | #18 sweep period (ms) | 20-40 | 0.000 | 0.552 / 0.666 | 0.487 | - |
| 15 | #11 plant motor time constant (s) | 0.01-0.05 | 0.000 | 0.600 / 0.631 | -19.000 | 0.051 |
| 16 | #27 throw spin max (rad/s) | 4-12 | 0.000 | 0.600 / 0.631 | 0.600 | - |
| 17 | #24 tremor rate, x | 0.5-2 | 0.000 | 0.602 / 0.631 | 0.602 | - |
| 18 | #3 gyro bias, calibrated (rad/s) | 0.01-0.2 | 0.000 | 0.603 / 0.636 | 0.173 | - |
| 19 | #31 release ramp grid, x | 1-2.5 | 0.000 | 0.612 / 0.631 | 0.612 | - |
| 20 | #32 wind-up time grid, x | 0.67-1 | 0.000 | 0.614 / 0.631 | 0.614 | - |
| 21 | #25 tremor acceleration, x | 0.5-2 | 0.000 | 0.618 / 0.631 | 0.542 | - |
| 22 | #30 wind-up wobble grid, x | 1-2 | 0.000 | 0.621 / 0.631 | 0.621 | - |
| 23 | #1 gyro noise, motors off (rad/s) | 0.003-0.05 | 0.000 | 0.629 / 0.635 | -19.000 | 0.076 |
| 24 | #2 accel noise, motors off (m/s^2) | 0.01-0.1 | 0.000 | 0.630 / 0.632 | 0.602 | - |
| 25 | #29 wind-up amplitude grid, x | 1-2 | 0.000 | 0.631 / 0.635 | 0.631 | - |
| 26 | #7 plant Izz / Ixx | 1.2-2 | 0.000 | 0.631 / 0.631 | -4.800 | 1.116, 2.235 |
| 27 | #5 gyro noise, motors on (rad/s) | 0.01-0.3 | 0.000 | 0.631 / 0.631 | 0.631 | - |
| 28 | #6 accel noise, motors on (m/s^2) | 0.05-2 | 0.000 | 0.631 / 0.631 | 0.631 | - |
| 29 | #13 plant drag, x | 0-30 | 0.000 | 0.631 / 0.631 | 0.631 | - |
| 30 | #14 plant yaw coefficient, x | 0.5-2 | 0.000 | 0.631 / 0.631 | 0.631 | - |
| 31 | #20 Lighthouse dropout after release (s) | 0.1-2 | 0.000 | 0.631 / 0.631 | 0.631 | - |
| 32 | #21 station field of view, x | 0.85-1 | 0.000 | 0.631 / 0.631 | 0.631 | - |

**Measure these first (F > 0):** arm latency, the true sweep noise (against the fit's assumed sigma), plant mass,
accelerometer bias, photodiode field of view. **Then (F = 0, M_plaus < 0.3):** receiver baseline (a design value).

**Every row** (H, T: worst release heading and tilt p95 over the 48 conditions, rad; B: lowest (b1) of 300):

| parameter | value | H (rad) | T (rad) | B | (b1) sum ok / crash | refused / early / missed | fixes table / held / flight | M | (a) = nominal |
|---|---|---|---|---|---|---|---|---|---|
| nominal | - | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | - |
| #1 gyro noise, motors off (rad/s) | 0.003 | 0.037 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.633 | no |
| #1 gyro noise, motors off (rad/s) | 0.01 | 0.036 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.635 | no |
| #1 gyro noise, motors off (rad/s) | 0.025 | 0.037 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.629 | no |
| #1 gyro noise, motors off (rad/s) | 0.075 | 0.039 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.614 | no |
| #1 gyro noise, motors off (rad/s) | 0.1 | 0.302 | 0.259 | 0 | 0 / 0 | 14400 / 0 / 14400 | 1000 / 156 / 0 | -19.000 | no |
| #1 gyro noise, motors off (rad/s) | 0.15 | 0.301 | 0.259 | 0 | 0 / 0 | 14400 / 0 / 14400 | 1000 / 156 / 0 | -19.000 | no |
| #2 accel noise, motors off (m/s^2) | 0.01 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.630 | no |
| #2 accel noise, motors off (m/s^2) | 0.1 | 0.037 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.632 | no |
| #2 accel noise, motors off (m/s^2) | 0.2 | 0.040 | 0.015 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.602 | no |
| #2 accel noise, motors off (m/s^2) | 0.5 | 0.040 | 0.011 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.605 | no |
| #3 gyro bias, calibrated (rad/s) | 0.01 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.603 | no |
| #3 gyro bias, calibrated (rad/s) | 0.05 | 0.036 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.636 | no |
| #3 gyro bias, calibrated (rad/s) | 0.4 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.603 | no |
| #3 gyro bias, calibrated (rad/s) | 0.8 | 0.083 | 0.138 | 298 | 14305 / 95 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.173 | no |
| #4 accel bias (m/s^2) | 0.1 | 0.040 | 0.020 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.600 | no |
| #4 accel bias (m/s^2) | 0.25 | 0.048 | 0.035 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.519 | no |
| #4 accel bias (m/s^2) | 0.4 | 0.061 | 0.052 | 296 | 14279 / 100 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.392 | no |
| #4 accel bias (m/s^2) | 0.5 | 0.072 | 0.064 | 287 | 13925 / 96 | 192 / 0 / 192 | 1000 / 156 / 758 | 0.133 | no |
| #4 accel bias (m/s^2) | 0.6 | 0.128 | 0.138 | 219 | 10686 / 48 | 2832 / 0 / 2832 | 1000 / 156 / 617 | -4.400 | no |
| #4 accel bias (m/s^2) | 1 | 0.227 | 0.285 | 51 | 2770 / 48 | 7392 / 0 / 7392 | 1000 / 155 / 374 | -15.600 | no |
| #5 gyro noise, motors on (rad/s) | 0.01 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #5 gyro noise, motors on (rad/s) | 0.1 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #5 gyro noise, motors on (rad/s) | 0.2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #5 gyro noise, motors on (rad/s) | 0.3 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #5 gyro noise, motors on (rad/s) | 0.5 | 0.037 | 0.018 | 295 | 14198 / 100 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #6 accel noise, motors on (m/s^2) | 0.2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #6 accel noise, motors on (m/s^2) | 0.5 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #6 accel noise, motors on (m/s^2) | 1 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #6 accel noise, motors on (m/s^2) | 2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #6 accel noise, motors on (m/s^2) | 4 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #7 plant Izz / Ixx | 1 | 0.037 | 0.018 | 272 | 13108 / 492 | 0 / 0 / 800 | 1000 / 156 / 725 | -0.867 | yes |
| #7 plant Izz / Ixx | 1.2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #7 plant Izz / Ixx | 1.4 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #7 plant Izz / Ixx | 1.9 | 0.037 | 0.018 | 297 | 14284 / 116 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #7 plant Izz / Ixx | 2 | 0.037 | 0.018 | 297 | 14276 / 124 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #7 plant Izz / Ixx | 2.2 | 0.037 | 0.018 | 296 | 14232 / 168 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #7 plant Izz / Ixx | 2.5 | 0.037 | 0.018 | 213 | 10417 / 799 | 0 / 0 / 3184 | 1000 / 156 / 597 | -4.800 | yes |
| #8 plant inertia, x | 0.5 | 0.037 | 0.018 | 300 | 14400 / 0 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #8 plant inertia, x | 0.6 | 0.037 | 0.018 | 299 | 14376 / 24 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #8 plant inertia, x | 0.8 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #8 plant inertia, x | 1.25 | 0.037 | 0.018 | 295 | 14184 / 216 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #8 plant inertia, x | 1.6 | 0.037 | 0.018 | 291 | 14028 / 372 | 0 / 0 / 0 | 1000 / 156 / 767 | 0.400 | yes |
| #8 plant inertia, x | 2 | 0.037 | 0.018 | 286 | 13823 / 577 | 0 / 0 / 0 | 1000 / 156 / 765 | 0.067 | yes |
| #9 plant mass, x (thrust fixed) | 0.8 | 0.037 | 0.018 | 300 | 14400 / 0 | 0 / 0 / 0 | 1000 / 156 / 767 | 0.631 | yes |
| #9 plant mass, x (thrust fixed) | 0.9 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #9 plant mass, x (thrust fixed) | 1.15 | 0.037 | 0.018 | 294 | 14152 / 248 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.600 | yes |
| #9 plant mass, x (thrust fixed) | 1.3 | 0.037 | 0.018 | 0 | 0 / 384 | 0 / 0 / 0 | 1000 / 156 / 769 | -19.000 | yes |
| #9 plant mass, x (thrust fixed) | 1.5 | 0.037 | 0.018 | 0 | 0 / 988 | 0 / 0 / 0 | 1000 / 156 / 769 | -19.000 | yes |
| #10 plant max thrust, x | 0.7 | 0.037 | 0.018 | 277 | 13350 / 913 | 0 / 0 / 0 | 1000 / 156 / 763 | -0.533 | yes |
| #10 plant max thrust, x | 0.8 | 0.037 | 0.018 | 292 | 14047 / 353 | 0 / 0 / 0 | 1000 / 156 / 767 | 0.467 | yes |
| #10 plant max thrust, x | 1.2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #11 plant motor time constant (s) | 0.01 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #11 plant motor time constant (s) | 0.03 | 0.037 | 0.018 | 295 | 14196 / 204 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #11 plant motor time constant (s) | 0.04 | 0.037 | 0.018 | 295 | 14160 / 240 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #11 plant motor time constant (s) | 0.05 | 0.037 | 0.018 | 294 | 14112 / 288 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.600 | yes |
| #11 plant motor time constant (s) | 0.08 | 0.037 | 0.018 | 0 | 0 / 14400 | 0 / 0 / 0 | 1000 / 156 / 418 | -19.000 | yes |
| #12 arm latency (ms) | 20 | 0.037 | 0.018 | 295 | 14184 / 216 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #12 arm latency (ms) | 50 | 0.037 | 0.018 | 293 | 14064 / 336 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.533 | yes |
| #12 arm latency (ms) | 80 | 0.037 | 0.018 | 289 | 13950 / 450 | 0 / 0 / 0 | 1000 / 156 / 766 | 0.267 | yes |
| #12 arm latency (ms) | 100 | 0.037 | 0.018 | 283 | 13608 / 792 | 0 / 0 / 0 | 1000 / 156 / 766 | -0.133 | yes |
| #12 arm latency (ms) | 120 | 0.037 | 0.018 | 276 | 13250 / 1150 | 0 / 0 / 0 | 1000 / 156 / 765 | -0.600 | yes |
| #12 arm latency (ms) | 150 | 0.037 | 0.018 | 253 | 12367 / 2033 | 0 / 0 / 0 | 1000 / 156 / 763 | -2.133 | yes |
| #12 arm latency (ms) | 200 | 0.037 | 0.018 | 200 | 9780 / 4620 | 0 / 0 / 0 | 1000 / 156 / 760 | -5.667 | yes |
| #13 plant drag, x | 0 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #13 plant drag, x | 10 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #13 plant drag, x | 30 | 0.037 | 0.018 | 299 | 14376 / 24 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #14 plant yaw coefficient, x | 0.5 | 0.037 | 0.018 | 296 | 14216 / 184 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #14 plant yaw coefficient, x | 2 | 0.037 | 0.018 | 299 | 14352 / 48 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #15 true sweep noise, x (fit assumes 5e-4) | 0.2 | 0.012 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 157 / 769 | 0.867 | no |
| #15 true sweep noise, x (fit assumes 5e-4) | 0.5 | 0.021 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 157 / 769 | 0.792 | no |
| #15 true sweep noise, x (fit assumes 5e-4) | 2 | 0.078 | 0.018 | 297 | 14296 / 104 | 0 / 0 / 0 | 944 / 132 / 721 | 0.224 | no |
| #15 true sweep noise, x (fit assumes 5e-4) | 3 | 0.117 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 587 / 89 / 455 | -0.166 | no |
| #15 true sweep noise, x (fit assumes 5e-4) | 4 | 0.168 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 267 / 57 / 211 | -0.680 | no |
| #15 true sweep noise, x (fit assumes 5e-4) | 6 | 0.395 | 0.018 | 298 | 14337 / 63 | 0 / 0 / 0 | 75 / 23 / 62 | -2.948 | no |
| #16 receiver baseline, x (design) | 0.167 | 1.536 | 0.018 | 294 | 14218 / 128 | 0 / 0 / 0 | 330 / 0 / 361 | -14.360 | no |
| #16 receiver baseline, x (design) | 0.2 | 0.090 | 0.018 | 298 | 14321 / 79 | 0 / 0 / 0 | 844 / 22 / 638 | 0.103 | no |
| #16 receiver baseline, x (design) | 0.333 | 0.077 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 965 / 116 / 744 | 0.229 | no |
| #16 receiver baseline, x (design) | 0.5 | 0.072 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 996 / 144 / 767 | 0.279 | no |
| #16 receiver baseline, x (design) | 2 | 0.021 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.792 | no |
| #17 photodiode field of view (deg) | 45 | 1.745 | 0.018 | 256 | 12606 / 94 | 0 / 0 / 0 | 0 / 62 / 22 | -16.454 | no |
| #17 photodiode field of view (deg) | 50 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 88 / 46 | 0.633 | no |
| #17 photodiode field of view (deg) | 55 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 111 / 500 | 0.604 | no |
| #17 photodiode field of view (deg) | 60 | 0.039 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 127 / 757 | 0.613 | no |
| #17 photodiode field of view (deg) | 80 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 185 / 770 | 0.604 | no |
| #18 sweep period (ms) | 30 | 0.033 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 667 / 104 / 513 | 0.666 | no |
| #18 sweep period (ms) | 40 | 0.045 | 0.018 | 298 | 14309 / 91 | 0 / 0 / 0 | 500 / 78 / 384 | 0.552 | no |
| #18 sweep period (ms) | 60 | 0.051 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 334 / 52 / 256 | 0.487 | no |
| #19 hand cover fraction f | 0 | 0.029 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 157 / 769 | 0.706 | no |
| #19 hand cover fraction f | 0.5 | 0.048 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 0 / 769 | 0.524 | no |
| #19 hand cover fraction f | 0.75 | 0.048 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 0 / 769 | 0.524 | no |
| #19 hand cover fraction f | 1 | 0.048 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 0 / 769 | 0.524 | no |
| #20 Lighthouse dropout after release (s) | 0.1 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 778 | 0.631 | yes |
| #20 Lighthouse dropout after release (s) | 1 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 700 | 0.631 | yes |
| #20 Lighthouse dropout after release (s) | 2 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 600 | 0.631 | yes |
| #20 Lighthouse dropout after release (s) | 8 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 0 | 0.631 | yes |
| #21 station field of view, x | 0.7 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 768 | 0.631 | yes |
| #21 station field of view, x | 0.85 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | yes |
| #22 time on the table (s) | 1.5 | 0.054 | 0.019 | 298 | 14316 / 84 | 0 / 0 / 0 | 150 / 156 / 769 | 0.456 | no |
| #22 time on the table (s) | 3 | 0.045 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 300 / 156 / 769 | 0.549 | no |
| #22 time on the table (s) | 30 | 0.032 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 3000 / 156 / 769 | 0.685 | no |
| #23 hold (s) | 0.5 | 0.038 | 0.016 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 105 / 769 | 0.624 | no |
| #23 hold (s) | 5 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 258 / 769 | 0.602 | no |
| #23 hold (s) | 10 | 0.045 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 428 / 769 | 0.548 | no |
| #23 hold (s) | 30 | 0.092 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 1107 / 769 | 0.080 | no |
| #24 tremor rate, x | 0 | 0.039 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.608 | no |
| #24 tremor rate, x | 0.5 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.603 | no |
| #24 tremor rate, x | 2 | 0.040 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.602 | no |
| #24 tremor rate, x | 4 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.630 | no |
| #25 tremor acceleration, x | 0 | 0.037 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | no |
| #25 tremor acceleration, x | 0.5 | 0.037 | 0.017 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.628 | no |
| #25 tremor acceleration, x | 2 | 0.038 | 0.029 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.618 | no |
| #25 tremor acceleration, x | 4 | 0.046 | 0.054 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.542 | no |
| #26 sway in the hold (g) | 0.05 | 0.040 | 0.028 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.601 | no |
| #26 sway in the hold (g) | 0.1 | 0.056 | 0.040 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.442 | no |
| #26 sway in the hold (g) | 0.15 | 0.062 | 0.055 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.375 | no |
| #26 sway in the hold (g) | 0.2 | 0.041 | 0.022 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.593 | no |
| #27 throw spin max (rad/s) | 4 | 0.039 | 0.018 | 294 | 14300 / 92 | 0 / 8 / 0 | 1000 / 159 / 768 | 0.600 | no |
| #27 throw spin max (rad/s) | 12 | 0.039 | 0.017 | 298 | 14328 / 72 | 0 / 0 / 0 | 1000 / 153 / 769 | 0.611 | no |
| #27 throw spin max (rad/s) | 16 | 0.038 | 0.017 | 296 | 14208 / 192 | 0 / 0 / 0 | 1000 / 151 / 769 | 0.618 | no |
| #28 throw speed max (m/s) | 1 | 0.039 | 0.015 | 300 | 14400 / 0 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.608 | no |
| #28 throw speed max (m/s) | 4 | 0.039 | 0.017 | 294 | 14136 / 264 | 0 / 0 / 0 | 1000 / 156 / 767 | 0.600 | no |
| #28 throw speed max (m/s) | 5 | 0.037 | 0.016 | 293 | 14088 / 312 | 0 / 0 / 0 | 1000 / 156 / 765 | 0.533 | no |
| #28 throw speed max (m/s) | 6 | 0.039 | 0.015 | 289 | 13936 / 384 | 0 / 0 / 0 | 1000 / 156 / 760 | 0.267 | no |
| #29 wind-up amplitude grid, x | 1.5 | 0.037 | 0.011 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.631 | no |
| #29 wind-up amplitude grid, x | 2 | 0.037 | 0.008 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.635 | no |
| #30 wind-up wobble grid, x | 2 | 0.038 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 155 / 769 | 0.621 | no |
| #30 wind-up wobble grid, x | 3 | 0.036 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.636 | no |
| #31 release ramp grid, x | 2.5 | 0.039 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.612 | no |
| #31 release ramp grid, x | 5 | 0.037 | 0.018 | 298 | 14304 / 96 | 0 / 0 / 0 | 1000 / 156 / 769 | 0.630 | no |
| #32 wind-up time grid, x | 0.67 | 0.039 | 0.011 | 298 | 14304 / 96 | 0 / 0 / 0 | 1002 / 154 / 769 | 0.614 | no |
| #32 wind-up time grid, x | 0.33 | 0.038 | 0.006 | 298 | 14304 / 96 | 0 / 0 / 0 | 1004 / 153 / 769 | 0.616 | no |

**What the top five are.**
- **Arm latency (12):** D3's latency plus this is the arm delay, and recovery falls with it as in E9-sim. B is 289 at
  80 ms and 283 at 100 ms, so the break is 93 ms. A motor that starts from a stop in 100 ms or more breaks the line.
- **True sweep noise (15):** the fit keeps assuming 5e-4 rad, so the prior-point gate, which caps per-fix noise only
  when the assumed sigma is right, lets noisier fixes in. H grows roughly in proportion (0.021, 0.037, 0.078, 0.117,
  0.168 at x 0.5-4) and breaks at x 2.6. Compare E9-sim-lh2's m rows, where the fit's sigma was scaled with the noise:
  flat at 0.074-0.089 up to m = 5. So the measured sigma has to go into the fit.
- **Plant mass (9), not predicted.** The position controller's hover thrust uses the firmware's mass, so a plant k times
  heavier needs a_z = (k - 1) g from the loop.
  - The P term alone gives that at an error of (k - 1) g / kp_z = 1.23 (k - 1) m. The integrator only runs within
    0.3 m of the setpoint (`i_zone`), so for k above 1.245 it never starts, and the drone hovers short of the setpoint.
  - At x 1.3: 0 of 300 recovered in every condition, and only 384 of the 14,400 throws crashed. The rest end more than
    0.10 m RMS from the setpoint.
  - The registered interpolation puts the break at 1.155 (F 0.364). The physics says 1.245, which was not swept, and F
    0.14. An analysis after the run, not a result. A scale settles it, and the integrator is a finding (filed).
- **Accelerometer bias (4):** as predicted, through the calibration's 0.05 g check on the level table.
  - Refused: 192, 2,832 and 7,392 of 14,400 at 0.5, 0.6 and 1.0 m/s^2 (predicted 2%, 18%, 51%).
  - Break 0.503 m/s^2. Before it, tilt p95 reaches 0.064 and heading 0.072.
- **Photodiode field of view (17):** the level table sees the stations 49.7 deg from body +z. At 45 deg the table gets
  0 fixes and H is 1.745 rad. Break 49.8 deg. It depends on where the stations are.

**Also found (no line).**
- Gyro noise, motors off (1): the calibration refuses every table at 0.1 rad/s (its 0.10 std check), break 0.076. That
  is outside my range for a still gyro, and it is the calibration's threshold sitting at 2x the assumed noise.
- Izz / Ixx (7) has no effect in 1.2-2.0. It breaks at 1.116 and 2.235, where D3 misses releases (800 and 3,184 missed
  of 14,400 at 1.0 and 2.5).
- Motor time constant (11): 294 at 0.05 s, every throw crashes at 0.08 (break 0.051).
- Sway (26) is not monotonic: H 0.062 at 0.15 g, 0.041 at 0.2 g. Likely the held policy rejecting the larger sway
  (not checked).
- Flight noise (5, 6): B moves only at gyro 0.5 rad/s (295). A diagnostic after the run (unregistered, scratch code,
  one flight) confirmed the flight accelerometer noise reaches the estimator: tilt error at the end 0.0047 to 0.033 rad
  from 0.05 to 4 m/s^2, position RMS over 6-8 s 0.040-0.054 m.

**Prediction scored.**
- Controls: hit.
- Arm latency: rank 1, F 0.391, break 93 ms (said F 0.3-0.45, break 80-100). Hit.
- Accelerometer bias: rank 4, F 0.162, break 0.503 (said rank 2-3, F 0.1-0.15, break 0.51-0.53). Refused fractions hit;
  rank and F narrow misses.
- Field of view: rank 5, F 0.138, H 1.745 at 45 (said rank 2-3, F 0.1-0.14, H > 1). Hit except the rank.
- **Miss: true sweep noise.** Rank 2, F 0.375, break x 2.6 (said rank 5-7, F 0-0.1, H 0.09-0.13 at x 4; it was 0.168). I
  named the mechanism (the prior gate no longer caps per-fix noise) and still put its size at about half.
- **Miss: mass.** Rank 3, 0 of 300 at x 1.3 (said F = 0, B 290-296 at x 1.3, 275-290 at x 1.5). The prediction assumed
  the loop absorbs the extra weight; I did not look at the integrator's zone in `control.rs`.
- **Miss: sway.** Rank 7, F 0, H 0.062 at 0.15 g (said rank 4, H 0.07-0.12).
- Count with F > 0: 5 (said 3-6). Hit.
- **Misses in the rest.**
  - Motor time constant: 294 at 0.05 (said 280-292).
  - Throw speed: 293 at 5 m/s and 289 at 6 (said 285-292 and FAIL).
  - Release ramp x 5: 298 (said 285-292).
  - Izz / Ixx: M_plaus 0.631 (said 0.3-0.6).
  - "Within 0.01 of M0" over the plausible range: 9 of the 19 rows named (2, 5, 6, 13, 14, 20, 21, 29, and 30 at 0.010).
    The p95 moves by about 0.003 rad with any change, about 0.03 in M, so the call was too tight.
- Hits in the rest:
  - hold 30 s 0.092 and 10 s 0.045 (said 0.07-0.11 and 0.04-0.06);
  - baseline / 5 and / 6: 0.090 and 1.536, matching E9-sim-lh2's m rows (0.089 and 1.531);
  - rows bit-equal to nominal in (a): 5-14 and 20, as said (21 too).
- "Measure these first": I said motor latency, accelerometer bias, FOV and sway. It is motor latency, sweep noise, mass,
  accelerometer bias and FOV.

**What this does not show.**
- Joint variation: one parameter at a time. Two in-range guesses together can break the line where neither does alone.
- The ranking rests on my plausible ranges. F is range-dependent; the break values and M_all are not.
- The grid is coarse at the cliffs. Mass shows how much the interpolation can overstate F.
- Firmware sensitivity: every gain, gate and threshold is held at nominal. Several breaks are a firmware threshold
  meeting the truth (the calibration's checks, the integrator zone, the fit's sigma), and the firmware could be changed
  instead.
- Position is ideal, hands are made up, and nothing touched hardware.

Under the floor model (session 27, #74): three rows move and no verdict does; see "Floor reaction result".

**Session 31 (#50).** `bin/throw_sens`'s C1-C3 now compute E9-sim-lh2's main, "rect /3 (10 x 5 mm)" and "cover f 0.5"
rows at the commit they run on, with `bin/throw_lh2`'s harness (`sim::refrows::lh2_row`). Its inline tests stay in the
binary, unedited. At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E9-sim-izone registration (session 15, committed before any E9-sim-izone code or run)

**Question (#37).** E9-sim-sens found the throw line failing at a plant 1.3x heavier than the firmware's mass: 0 of 300
recovered in every condition, only 384 of 14,400 crashed. My analysis after that run: the position controller's hover
feed-forward uses the firmware's mass, so a plant k times heavier needs a_z = (k - 1) g from feedback. P alone gives it at a
z error of (k - 1) g / kp_z = 1.23 (k - 1) m, and the integrator only runs within `i_zone` = 0.3 m of the setpoint. For k
above k* = 1 + i_zone kp_z / g = 1.245 the drone settles outside the zone and the integrator never starts. Session 15
checks that mechanism, then fixes it without giving back session 00's takeoff fix (overshoot 18.6% to 3.1%).

**The fix (decided unless Scott objects).** The integrator also runs outside the zone once the drone has been nearly
still, |v| < `i_still_speed` = 0.3 m/s, for at least `i_still_time` = 0.5 s; any faster sample resets the timer. A
takeoff or a throw recovery is moving when it is outside the zone, so the old rule applies. A drone stalled short of
the setpoint is still, so the integrator closes the gap. It is the new default in `PositionGains`, and
`i_still_time = INFINITY` is the old rule (the control). The alternatives I rejected:
- a larger zone only moves the cliff (k* = 1.41 at 0.5 m) and lets more windup into the takeoff;
- an online mass or hover-thrust estimate is a new estimator, out of scope for one session.
`ki_z * i_limit` = 6 m/s^2 still caps the integrator, at k = 1.61.

**Domain.** Throws: estimated-attitude, ideal-position sim, with the release heading and tilt from the IMU- and
Lighthouse-model sim as in E9-sim-sens. Hover: ideal-state sim. Every parameter PLACEHOLDER. Truth varies (plant mass,
max thrust fixed) and the firmware keeps the nominal mass, as in E9-sim-sens.

**Base.** E9-sim-sens's nominal (E9-sim-lh2's main row: 48 conditions x 300 throws, its seeds and draws, D3-armed, gated
Lighthouse fit). New binary `bin/throw_izone`, with E9-sim-sens's machinery copied and the position gains as a parameter.
Metric as E9-sim-sens: H, T, B over the 48 conditions; line H <= 0.1 rad, T <= 0.2 rad, B >= 285.

**Controls (any mismatch VOIDs the run, before any other row).** The old rule (`i_still_time` infinite) reproduces
E9-sim-sens:
- C1: nominal, H 0.037, T 0.018, B 298, sums 14,304 / 96;
- C2: mass x 1.3, B 0, sums 0 / 384;
- C3: mass x 1.15, B 294, sums 14,152 / 248.

**Pass lines.**
- **L1, the fix on throws.** With the fix, plant mass x 0.9, 1.15, 1.2, 1.25 and 1.3 each give B >= 285 in all 48
  conditions, so M >= 0 at every swept value in E9-sim-sens's plausible range (0.9-1.3) and F = 0 for mass.
- **L2, nominal regression.** With the fix, the nominal row's per-throw outcomes are bit-equal to the old rule's: every
  throw's ok, crash and RMS.
- **L3, other regressions.** At the fix commit every existing binary except `throw_sens` gives output identical to
  32c427b's, provenance aside: the 15 simulation binaries (E9-sim-lh2's `throw_lh2` included), murmur-sim with its CSVs,
  and fig's files (hover-integrator included). `throw_sens` ran its one registered time at a2423a8 and is not run again;
  L2 and C1-C3 cover its rows. If any binary differs, L3 fails, and that binary's own registered lines are re-checked
  and reported.
- **L4, hover with a heavy plant** (new test file, `sim/tests/izone.rs`, ideal-state sim). E1-sim's scenario (hover at
  1 m from the ground, 20 s, gyro noise 0.05, seed 7), plant mass x 1.3, firmware nominal:
  - with the fix, RMS over 10-20 s < 0.10 m (E1-sim's line) and peak z < 1.10 m (the takeoff line);
  - the old rule fails the RMS line. That's the control: without it the test couldn't tell the fix from no change.
- The inherited tests stay untouched and pass, including `takeoff_overshoot_under_10_percent` and `tests/fig.rs`'s pin of
  the hover-integrator "after" peak at 1.031 m.

**Mechanism probes (old rule; predictions, both directions; not pass lines for the fix).** If the zone sets the cliff,
moving the zone moves it:
- i_zone 0.30 at x 1.2 (below k* = 1.245): B >= 285 in all 48;
- i_zone 0.45 at x 1.3 (k* = 1.37): B >= 285 in all 48;
- i_zone 0.15 at x 1.15 (k* = 1.12): B < 285 in at least 40 of 48;
- x 0.7 at i_zone 0.30 (the drone settles 0.37 m above the setpoint): B < 285 in at least 40 of 48.

**Also reported (with the fix, no line).** x 0.7, 1.4, 1.5.

**Prediction.**
- C1-C3 reproduce.
- L1 PASS. With the fix, x 0.9, 1.15 and 1.2 are bit-equal to the old rule, because they settle inside the zone and
  never meet the stillness condition outside it. x 1.25 gives B 290-298 and x 1.3 gives B 286-296.
- The risk to L1 is speed. Once the integrator runs, the z error decays with time constant kp_z / ki_z = 2.7 s. At
  x 1.3 it starts at 0.37 m about 2 s after arming, so it is near 0.08 m at 6 s, against a 0.10 m RMS line over 6-8 s.
- L2 PASS (bit-equal). L3 PASS (every output identical).
- L4 PASS: RMS 0.005-0.03 m with the fix, peak 0.99-1.01 m. The old rule's RMS is 0.36-0.38 m.
- Mechanism probes: all four as stated. 0 of 300 in every condition at i_zone 0.15 / x 1.15 and at x 0.7.
- With the fix, x 0.7 passes (288-298), x 1.4 is borderline (270-292) and x 1.5 fails on speed, not on the cliff
  (200-285).

## E9-sim-izone result (session 15; registration above unchanged)

**Runs.**
- The registered throw run: `bin/throw_izone` once, at a9f3d09, tree clean, rustc 1.99.1, release.
  2026-12-05T00:48:41Z to 00:50:37Z, 116 s, exit 0.
- L3: every existing binary except `throw_sens` and `throw_izone`, at 32c427b (00:27:59Z-00:39:18Z) and at a9f3d09
  (00:39:18Z-00:47:49Z), both clean.
- L4: `sim/tests/izone.rs` at 6d6bafe, clean.

Domain: throws, estimated-attitude, ideal-position sim (heading and tilt from the IMU- and Lighthouse-model sim); hover,
ideal-state sim. Every parameter PLACEHOLDER. "Fix" is the stillness rule at a9f3d09's default gains.

**Controls.** C1 (old nominal: 0.037, 0.018, 298, 14,304 / 96), C2 (old x 1.3: B 0, 0 / 384) and C3 (old x 1.15: 294,
14,152 / 248) reproduce E9-sim-sens.

**Lines.**

| line | result |
|---|---|
| L1, the fix at x 0.9, 1.15, 1.2, 1.25, 1.3: B >= 285 in all 48 | **FAIL**: x 1.3 gives B 279, with all 48 conditions under 285 |
| L2, fix nominal bit-equal to the old rule, throw by throw | PASS |
| L3, every other binary's output identical to 32c427b's | **FAIL**: 8 of 15 simulation binaries and murmur-sim differ; 2 of them now VOID on their own controls |
| L4, plant x 1.3 on E1-sim's hover: fix RMS 10-20 s < 0.10 m and peak < 1.10 m; the old rule fails | PASS: fix 0.0022 m, peak 1.0000 m; old rule 0.3679 m |

**Throw rows** (H, T in rad; B the fewest recovered of 300 over 48 conditions; M the E9-sim-sens margin):

| rule | plant mass | H | T | B | sum ok / crash | conditions under 285 | M |
|---|---|---|---|---|---|---|---|
| fix | x 1 (nominal) | 0.037 | 0.018 | 298 | 14,304 / 96 | 0 | 0.631 |
| fix | x 0.7 | 0.037 | 0.018 | 300 | 14,400 / 0 | 0 | 0.631 |
| fix | x 0.9 | 0.037 | 0.018 | 298 | 14,304 / 96 | 0 | 0.631 |
| fix | x 1.15 | 0.037 | 0.018 | 294 | 14,152 / 248 | 0 | 0.600 |
| fix | x 1.2 | 0.037 | 0.018 | 294 | 14,112 / 288 | 0 | 0.600 |
| fix | x 1.25 | 0.037 | 0.018 | 287 | 13,811 / 308 | 0 | 0.133 |
| fix | x 1.3 | 0.037 | 0.018 | 279 | 13,393 / 384 | 48 | -0.400 |
| fix | x 1.4 | 0.037 | 0.018 | 229 | 11,064 / 504 | 48 | -3.733 |
| fix | x 1.5 | 0.037 | 0.018 | 133 | 6,662 / 988 | 48 | -10.133 |
| old | x 0.7 | 0.037 | 0.018 | 63 | 3,158 / 0 | 48 | -14.800 |
| old | x 0.9 | 0.037 | 0.018 | 298 | 14,304 / 96 | 0 | 0.631 |
| old | x 1.15 (C3) | 0.037 | 0.018 | 294 | 14,152 / 248 | 0 | 0.600 |
| old | x 1.2 | 0.037 | 0.018 | 288 | 13,827 / 288 | 0 | 0.200 |
| old | x 1.3 (C2) | 0.037 | 0.018 | 0 | 0 / 384 | 48 | -19.000 |
| old, i_zone 0.45 | x 1.3 | 0.037 | 0.018 | 287 | 13,812 / 384 | 0 | 0.133 |
| old, i_zone 0.15 | x 1.15 | 0.037 | 0.018 | 0 | 0 / 248 | 48 | -19.000 |

Every row's release heading and tilt are bit-equal to C1's, since these are plant-only rows. With the fix, mass by
E9-sim-sens's rule has F 0.094 over 0.9-1.3, and the break is at x 1.2625 (computed from these rows after the run).
That compares with F 0.364 in E9-sim-sens.

**The mechanism is confirmed.** All four probes came out as predicted:
- x 1.2 under the old rule recovers (288);
- moving the zone to 0.45 m moves the cliff past x 1.3 (287);
- shrinking it to 0.15 m moves the cliff below x 1.15 (0 of 300 in all 48);
- x 0.7, which settles 0.37 m above the setpoint, fails in all 48 (63).

The zone sets the cliff in both directions. The crash counts at each mass are the same under both rules, so the
remaining losses are throws that haven't settled within 0.10 m RMS by 6-8 s.

**L3, what changed.** Identical: `throw`, `throw_est`, `throw_detect`, `throw_detect2`, `throw_detect3`,
`throw_heading_diag`, `throw_lh`, and all 18 figure files. The hover-integrator figure is among them, as is its
1.031 m peak. Different:
- **`throw_lh2`:** only the m = 8 stress row changed, ok 4,737 to 4,734. Its five registered lines are unchanged and
  PASS.
- **`throw_est2`:** only the informational b = 0.2 rows changed, for example 117 to 113 ok at 50 ms. Its line still
  PASSes.
- **`throw_est3`:** 42 of 210 rows changed, with 210 more throws unsettled in total and no change in crashes.
  - Three of those rows are on its line: policy, e0 = 0.1, b = 0.05 drops from 299 / 298 / 293 to 298 / 294 / 290 at
    50 / 100 / 150 ms.
  - The line (>= 95% at every delay <= 150 ms, e0 <= 0.10) still PASSes.
- **`hand_throw`:** the magnitude gate's throw counts ("gate ok") drop in 43 rows, by up to 12 of 300. The worst is 292
  to 280 at 100 ms (b 0.05, T_w 0.5, A 0.5, Om 4). The held policy's counts are unchanged. Line (a) is still FAIL and
  (b) still PASS, as before.
- **`held_trigger` and `held_trigger_diag`:** only the failing T1 sway rows and the drift rows, all near 60 of 300.
  T1 is still FAIL, as before.
- **murmur-sim:** `step_and_gust` RMS over the last 5 s dropped from 0.0162 to 0.0078 m. A steady gust holds the drone
  still outside the zone, and the rule now closes it. Its CSVs differ.
- **`gyro_cal` and `throw_heading`:** both exit 2, CONTROL MISMATCH. Their controls hard-code E9-sim-est2's b = 0.2 rows
  and E9-sim-est3's tilt rows, and the fix moves those rows. In a diagnostic with the two exits skipped (scratch code,
  unregistered), every registered line still PASSes: E9-sim-cal A, B and C, and E9-sim-heading's line.

So the fix doesn't only act on the heavy plant. It acts wherever the drone moves slowly outside the zone: a steady gust,
or the slow drift of a wrong attitude estimate. Every existing verdict holds, but the record no longer reproduces at this
commit, and two binaries can't run to completion. Why the drift regimes come out unsettled was not checked.

**Prediction scored.**
- **Hits:**
  - controls;
  - L2;
  - L4's old rule (0.36-0.38; it was 0.368) and peak (0.99-1.01; it was 1.000);
  - all four mechanism probes, with 0 of 300 in all 48 at i_zone 0.15 / x 1.15;
  - x 0.9 bit-equal.
- **Misses:**
  - **L1.** I named speed as the risk and still predicted 286-296 at x 1.3; it was 279.
  - **L3.** I predicted every output identical and didn't think of slow drift with a wrong estimate, or a steady gust.
  - x 1.15 and x 1.2 aren't bit-equal to the old rule. x 1.2 is better: 294, against 288.
  - x 1.25: 287, against my 290-298.
  - x 1.4: 229, against 270-292. x 1.5: 133, against 200-285.
  - x 0.7: 300, against 288-298, better than predicted.
  - L4's fix RMS: 0.0022 m, against 0.005-0.03, better than predicted.

**Decided after the result, unless Scott objects:** the stillness rule doesn't become the default. L3 is a registered
regression line, and it failed. The next commit puts the default back to the zone-only rule and keeps the stillness rule
as `PositionGains::still_rule()`. `throw_izone`, `izone.rs` and `position_still.rs` name it explicitly, with the same
values. A follow-up needs its own registration. Candidates: z only, since mass is a z problem; a faster rate outside the
zone, since L1 failed on speed; or gating on the estimate's health. Checked at that commit (6eba7a2, clean): every existing binary
except `throw_sens` and `throw_izone` gives output identical to 32c427b's, provenance aside. That's 17 outputs, the
CSVs and 18 figure files, all exit 0.

**What this does not show.**
- Joint variation, or a real airframe. Position is ideal: on hardware "still" would come from E2's velocity estimate.
- Why the drift regimes come out unsettled.
- Whether a z-only rule would keep L3. That's the follow-up.

**Session 31 (#50).** `bin/throw_izone`'s C1-C3 now compute E9-sim-sens's nominal row and its #9 rows at x 1.3 and 1.15
at the commit they run on, with `bin/throw_sens`'s harness (`sim::refrows::sens_row`), T included. At 6151a04 (clean; the same code as 459ab22) it prints what it printed at 4e462a6, every line but the provenance line.
No line or threshold changed.

## E2-sim registration (session 16, committed before any E2-sim code or run)

**Question (E2).** E2 asks how accurate each localization stack is against ground truth: fused < 3 cm static, < 5 cm
moving. This is the Lighthouse stack in sim. An IMU-driven position filter takes the same PLACEHOLDER sweeps as the yaw
fix (E9-sim-lh2). Does it meet E2's line in hover and in motion? And with the controller flying on it instead of on the
truth, does E1-sim's hover line still hold? Every earlier sim fed the controller the true position.

**Domain.**
- Open loop: the estimate is estimated-state sim (it sees only IMU and sweeps); the controller flies on the true position
  and the estimated attitude.
- Closed loop: estimated-state sim (position, velocity and attitude all from estimators).
- IMU- and Lighthouse-model sim throughout, every number PLACEHOLDER. Only the Lighthouse stack (no flow / ToF, no UWB).

**Estimator (firmware; new `murmur-core` module).** A linear Kalman filter on x = (p, v), world frame, 6 states.
- Predict, every 1 ms IMU sample: a = R(q_est) f - g z, with f the accelerometer reading and q_est the Mahony estimate.
  p += v dt + a dt^2 / 2, v += a dt. Process noise is white acceleration, per axis q_a [[dt^3/3, dt^2/2], [dt^2/2, dt]],
  q_a = 0.01 m^2/s^3. PLACEHOLDER.
- Update, per station sweep: every seen photodiode's azimuth, then its elevation, as scalar updates in turn. Each is
  linearized at the current estimate, at the photodiode's world point p + R(q_est) s_i. The noise is the fit's assumed
  sigma (`FixParams::sigma`, 5e-4 rad, equal to the truth's at x 1). Joseph form. A measurement whose predicted point is
  not in front of the station is skipped.
- No innovation gate. The sim has no outliers, so a gate could only reject good sweeps; reflections and the gate they need
  are a bench question.
- Start: p_hat = the true start + (0.2, -0.3, 0.1) m, v_hat = 0, P = diag(1 m^2, 1 m^2/s^2).
- Why q_a = 0.01, from a steady-state analysis of the filter (about 0.7 mm per-sweep position noise per axis), not from a
  run. At q_a = 1 the velocity estimate's noise is about 0.1 m/s. At 0.01 it is about 2 cm/s, and the attitude
  estimate's roughly 1 m/s^2 tilt leak in a 2 rad/s turn lags the estimate by under 1 mm.

**Attitude and the rest (inherited).**
- Mahony, default gains, starting at the true attitude with zero bias. Magnitude gate (no throw).
- Session 13's gated yaw fix, fused as in E9-sim-lh2's flight, but started at the position estimate instead of the truth.
  Each sweep goes to the yaw fit first, then to the position update with the turned estimate.
- `LhSim::placeholder()` with `FitRule::Gated`: E9-sim-lh's two stations, receiver, 50 Hz sweeps per station (offset
  10 ms), visibility, angle model and noise.
- IMU: gyro noise 0.05 rad/s, accelerometer noise 0.05 m/s^2, no biases. micro45, plant = model, default position gains
  (zone only).

**Scenarios.** Both start on the ground at the origin, at rest, and run for 20 s.
- H: E1's hover, setpoint (0, 0, 1.0).
- C: a circle, setpoint (0.7 cos 2t, 0.7 sin 2t, 1.0). The velocity setpoint is 0, as in every scenario, so the drone lags
  inside the setpoint. A linear analysis of the position loop (not a run) puts it at a radius of about 0.52 m and about
  1.0 m/s. "Moving" is this circle, my choice: E2 does not define it.

**Runs.**
- 20 seeds per row, i = 0-19: gyro 1600 + i, accelerometer 1700 + i, Lighthouse 1800 + i.
- Window [10, 20) s, sampled every 10 ms (the trace rate).
- RMS_e = sqrt(mean |p_hat - p|^2), 3D. NaN fails.
- Open loop: the controller gets the true p and v. Closed loop: it gets (p_hat, v_hat) at its 100 Hz update.

**Pass lines (E2-sim passes only if all four do).**
- L1, open H: RMS_e < 0.03 m in every seed.
- L2, open C: RMS_e < 0.05 m in every seed. VOID unless every seed's mean true speed over the window is >= 0.8 m/s.
- L3, closed H: in every seed, RMS_e < 0.03 m, not killed, and RMS |p - p_des| over the window < 0.10 m (E1-sim's line).
- L4, closed C: in every seed, RMS_e < 0.05 m and not killed. Same speed guard as L2.

**Controls.** Each must hold, or the run exits 2 and prints no line.
- C1: in open loop, with the yaw fit started at the true position, the new loop equals `simulate_split` bit for bit:
  trace, kill flag and EstStats. Same attitude (`EstimatedFromStateLh`, dropout 0), plant = model, zero bias, default
  gains; seed 0 of H and of C.
- C2: both stations off, open H. RMS_e >= 0.03 m in every seed: nothing corrects the 0.37 m start error, so the line can
  fail.
- C3: closed H's trace differs from open H's in every seed, so the controller reads the estimate.

**Stress rows (open loop, H and C, 20 seeds each; informational, no pass line).**
- S1: sigma x 4, 16, 64, 256, truth and assumed together (the yaw fit's too). Break = the smallest multiplier that fails
  L1's or L2's threshold.
- S2: station 1 off.
- S3: both stations off over [12, 13) s. Report max |e| over [12, 14), |e| at 13 s, and the time after 13 s until
  |e| < 1 cm, each the worst over seeds.
- S4: the firmware's station poses are wrong and the sim's are not. Station 0's origin is +2 cm in x, and it is turned
  2 mrad about its own y axis; station 1's origin is -2 cm in y, turned 2 mrad about its own x axis. The yaw fit and the
  position update both use the wrong poses.

**Printed per row.** Worst and median RMS_e; worst max |e| in the window; lowest mean speed over seeds; the share of
sweeps that saw at least 3 photodiodes; yaw fixes accepted; worst final heading error. Closed loop also: worst
RMS |p - p_des| and kills.

**Predictions (scored in the result).**
- L1 PASS, worst seed RMS_e 0.2-1.5 mm.
- L2 PASS, worst 0.5-3 mm, above L1: in the 2 m/s^2 turn the attitude estimate's tilt lags, and it rotates the
  photodiode offsets. Lowest mean speed 0.9-1.05 m/s.
- L3 PASS: RMS_e within 1.5x of L1's. Hover RMS |p - p_des| 1-10 mm, against E1-sim's 0.2 mm, because the controller
  now sees the velocity estimate's noise.
- L4 PASS, within 1.5x of L2.
- C1-C3 hold.
- S1: L2 breaks first, between x 16 (passes) and x 64 (fails). L1 holds at every multiplier, worst 1-3 cm at x 256.
- S2: L1 and L2 fail. Hover worst 2-6 cm, the error along station 0's ray (one station cannot range).
- S3: hover max |e| 1-5 cm, circle 10-40 cm. Both recover within 0.1 s after the outage.
- S4: the error is an offset, not noise. Hover and circle RMS_e 1-3 cm, L1 at its edge.

**What this will not show.**
- Other stacks: flow / ToF, UWB.
- LH2's two slanted planes and the time between them. At 1 m/s a 10 ms skew is 1 cm, and here both angles are taken at
  one instant.
- Timing jitter common to one sweep's photodiodes; reflections (hence no gate); calibration error beyond S4's; more than
  two stations; people or drones in the beam.
- Throws: position through a tumble and its reacquisition.
- A real IMU, an accelerometer bias, the update's cost and latency on the MCU (zero here).

## E2-sim result (session 16; registration above unchanged)

**Run.** `bin/pos_lh`, one run, sha f09c8b8, clean, rustc 1.99.1, release, 2026-12-05T02:22:33Z to 02:22:36Z, 2.6 s,
exit 0. Domain as registered: the estimate is estimated-state sim; open loop the controller flies on the true position,
closed loop on the estimate. IMU- and Lighthouse-model sim, every number PLACEHOLDER.

**Controls.**
- C1: H and C, seed 0, bit-equal.
- C2: Lighthouse off, lowest RMS_e 1040.8 mm, so every seed is over the line.
- C3: closed H differs from open H in every seed.
- All ok.

**Main rows (20 seeds each, window [10, 20) s).**

| row | RMS_e worst / median | max \|e\| | lowest mean speed | yaw fixes (min) | heading end (worst) | track RMS (worst) | kills | line |
|---|---|---|---|---|---|---|---|---|
| H open | 0.95 / 0.91 mm | 2.56 mm | 0.004 m/s | 2000 | 0.0317 rad | - | - | L1 PASS (< 30 mm) |
| C open | 2.15 / 2.11 mm | 4.56 mm | 1.418 m/s | 1999 | 0.0601 rad | - | - | L2 PASS (< 50 mm) |
| H closed | 0.95 / 0.91 mm | 2.57 mm | 0.005 m/s | 2000 | 0.0317 rad | 4.37 mm | 0 | L3 PASS (< 30 mm; track < 100 mm) |
| C closed | 2.21 / 2.17 mm | 4.73 mm | 1.461 m/s | 1999 | 0.0637 rad | 597.56 mm | 0 | L4 PASS (< 50 mm) |

Every sweep in every row saw at least 3 photodiodes (share 1.000). **E2-sim: PASS** (L1-L4). C closed's 597.56 mm
tracking RMS is the controller lagging a setpoint that carries no velocity, not the estimate: its RMS_e is 2.21 mm.

**Stress rows (open loop, 20 seeds, informational).**

| row | H: RMS_e worst / median | H max \|e\| | H under 30 mm | C: RMS_e worst / median | C max \|e\| | C under 50 mm |
|---|---|---|---|---|---|---|
| S1 sigma x 4 | 2.73 / 2.65 mm | 6.83 mm | yes | 8.49 / 8.29 mm | 14.81 mm | yes |
| S1 sigma x 16 | 8.17 / 7.60 mm | 19.30 mm | yes | 21.65 / 20.74 mm | 40.99 mm | yes |
| S1 sigma x 64 | 24.49 / 21.30 mm | 57.48 mm | yes | 84.79 / 80.03 mm | 136.27 mm | **no** |
| S1 sigma x 256 | 73.60 / 60.85 mm | 156.98 mm | **no** | 262.10 / 245.70 mm | 411.11 mm | no |
| S2 station 1 off | 42.00 / 33.91 mm | 121.69 mm | **no** | 350.20 / 341.78 mm | 701.94 mm | **no** |
| S3 outage [12, 13) s | 5.06 / 3.44 mm | 60.12 mm | yes | 181.09 / 174.57 mm | 1180.15 mm | no |
| S4 station poses 2 cm / 2 mrad | 15.32 / 15.29 mm | 17.65 mm | yes | 15.84 / 15.80 mm | 20.75 mm | yes |

- S1: the circle breaks between x 16 and x 64, the hover between x 64 and x 256. From x 16 up, the gated yaw fit accepts
  no fix (min 0). The circle's heading then drifts to 0.4811 rad by the end, and its position stays within the line at x 16.
- S3 (worst over seeds):
  - Hover: max |e| 60.12 mm, all of it at the outage's end; under 1 cm again 0.010 s later.
  - Circle: 880.68 mm at 13 s, max 1180.15 mm after it; under 1 cm again 0.120 s later.
  - Session 19 note: "|e| at 13 s" is the first trace sample at or after 13 s. That step's sweep has already run, so it
    is not the error at the outage's end. "Max after it" cannot be told apart from the last sample before that sweep.
- S4: worst and median agree to 0.03 mm in hover. The error is an offset, not noise.

**Predictions scored.**
- L1 0.2-1.5 mm: hit (0.95).
- L2 0.5-3 mm, above L1: hit (2.15).
- "Moving", 0.9-1.05 m/s: **miss**. The lowest mean speed is 1.418 m/s. The registration's linear analysis of the position
  loop used the z gains (kp 8, kd 5), which give 1.040 m/s. The x and y gains (4, 3.2) give 0.875 m/s. Neither matches the
  run, and the difference is not explained. The speed guard (>= 0.8) holds. "Moving" here means a circle at about
  1.4 m/s, faster than registered.
- L3: hit. RMS_e equals L1's to the 0.01 mm printed, and the hover's tracking RMS is 4.37 mm (said 1-10).
- L4: hit (2.21 against L2's 2.15).
- C1-C3: hit.
- S1: partly.
  - The circle breaking first, between x 16 and x 64: hit.
  - "L1 holds at every multiplier, worst 1-3 cm at x 256": **miss**. It fails at x 256 with 73.60 mm.
- S2: hit. Both lines fail, and the hover's worst, 42.00 mm, is inside the 2-6 cm I said. That the error lies along
  station 0's ray was not measured (the run prints no direction). #47.
- S3: **three misses.**
  - Hover max 60.12 mm, said 1-5 cm.
  - Circle 1180.15 mm, said 10-40 cm.
  - The circle's recovery took 0.120 s, said under 0.1 s. The hover's recovery, 0.010 s: hit.
- S4: the 1-3 cm range and the offset are a hit (15.32 / 15.84 mm). "L1 at its edge" is a **miss**: it's half the line.

**Found while writing the tests (before the run, not registered).** With Lighthouse off and the controller flying on the
estimate, closed loop runs away. From a hover start, the truth is at (-4.05, 5.84, 0.71) m after 5 s (seed index 102,
`sim/tests/position.rs`). The attitude estimate's tilt follows the thrust axis under sustained acceleration, so the
estimate under-reads the acceleration the controller keeps commanding. S3's 1.18 m in a 1 s outage in the circle comes
from the same leak, in open loop. #46.

**What this does not show.**
- Other stacks.
- LH2's slanted planes and their time skew; timing jitter common to one sweep's photodiodes; reflections, for which there
  is no gate; calibration error beyond S4's; people or drones in the beam.
- Throws, with position through a tumble.
- A real IMU or any accelerometer bias; the MCU's cost and latency.
- An outage in closed loop, which the test above says runs away.
- Where C2's 1.04 m comes from. Before lift-off the sim's accelerometer reads no ground-contact force, which may be part
  of it. Not separated.
- Three mutants survive: Joseph to simple form, predicting with the post-update attitude, and sampling the estimate 1 ms
  early. The alignment test resolves 10 ms, not 1 ms.

## REF-bench registration (session 17, #42; committed before any reader or analysis code, and before any hardware exists)

**What this is.** Bench stage 1 (#42): proxy measurements on the reference platform, a Crazyflie 2.1 Brushless with the
Lighthouse positioning deck and the micro SD card deck, plus two SteamVR Base Station 2.0. These are the reference
platform's parts, not murmur's: its BMI088 IMU, its Lighthouse deck and its brushless motors. Each number replaces a sim
PLACEHOLDER as a proxy only, labelled as such, until murmur's own parts are measured (#43-#45). Nothing has arrived; this
fixes what will be measured, how, and what each number is compared with, before any of it exists.

**Domain.** bench, reference platform. Never flight.

**Safety (CLAUDE.md rule 12).** Every motor run (REF-start) is done by Scott in person, commanded from cfclient. No code
in this repo arms or commands a motor. REF-throw is motors off.

**Logging (all five).**
- The SD deck logs a `fixedFrequency` event at 1000 Hz, synchronous mode, configured on the card. The decoder is
  murmur-sim's `cflog`, written in session 17 from the format of crazyflie-firmware's `usddeck.c` and
  `tools/usdlog/cfusdlog.py` at 2231bbf.
- Variable names, verified in that firmware's source:
  - `acc.{x,y,z}` [g] and `gyro.{x,y,z}` [deg/s], both filtered by the firmware;
  - `lighthouse.rawAngle{0,1}{x,y}lh2` [rad]: sensor 0, channels 1 and 2, sweeps 1 and 2;
  - `motor.m1`-`m4` (PWM) and `motor.m1_rpm`-`m4_rpm` (65535 = no value);
  - `baro.temp`.
- The firmware version flashed at bring-up is recorded with every result.
- **Fail closed.** A log is VOID for every measurement below if any of these holds:
  - its magic byte, version (1 or 2) or CRC does not check;
  - a variable the measurement needs is missing;
  - more than 0.1% of its expected `fixedFrequency` samples are missing, counting a timestamp gap over 1.5 ms as a
    missing sample.
- Each result prints the log's size and stored CRC, the reader's commit, and the analysis's commit.

**REF-imu (#5; replaces gyro noise 0.05 rad/s and accelerometer noise 0.05 m/s^2 per 1 kHz sample, gyro bias, and the
accelerometer bias).**
- Still log: motors off, USB power, on a level fixture, 30 min. Report the temperature range from `baro.temp`.
- Six-face log: the airframe on each face of a cube fixture, 60 s per face, motors off.
- Noise density N per axis: the overlapping Allan deviation at tau = 1 s of the still log, after conversion to rad/s and
  m/s^2 (g = 9.81). Valid only if the log-log slope over tau in [0.1, 1] s is -0.5 +- 0.1; otherwise no N, reported as
  such. Equivalent per-1 kHz-sample sd: N sqrt(1000 Hz). It is compared with the PLACEHOLDERs, not the logged sample sd,
  because the logged signals are filtered.
- Gyro bias per axis: the still log's mean. It is compared with 0.05 rad/s (the E9-sim-est2 and -cal lines) and 0.2 rad/s
  (the uncalibrated stress).
- Accelerometer bias per axis: half the sum of the face-up and face-down means. It is compared with E9-sim-sens's break,
  0.503 m/s^2 (rank 4).
- Bias instability: the Allan deviation's minimum, and the tau where it falls, per axis. Reported; there is no sim
  counterpart yet.
- Prediction: every N under its PLACEHOLDER, so the PLACEHOLDERs are conservative. Gyro bias under 0.05 rad/s on at
  least two axes. Accelerometer bias under 0.503 m/s^2 on every axis.

**REF-lh (#38; replaces the sweep-angle sigma 5e-4 rad).**
- The deck on a tripod, still, both stations in view, 60 s at each of 5 poses: (0, 0, 1.0) m in the stations' frame,
  and four points 1 m from it horizontally.
- Per pose, channel and sweep: the sd of the distinct updates of `rawAngle..lh2`, after a linear trend is removed.
  Consecutive equal values are one update, because the logged angle is held between sweeps. sigma_lh = the largest over
  the poses.
- Compared with the fit's assumed 5e-4 rad; E9-sim-sens's heading break at x 2.6 (1.3e-3 rad, #38); and E2-sim's circle
  break between x 16 and x 64 (8e-3 to 3.2e-2 rad). LH2's raw angles are two slanted sweeps, not the sim's azimuth and
  elevation, so the comparison is per-angle noise only.
- Prediction: sigma_lh under 1.3e-3 rad at every pose.

**REF-place (rank 5 on #34, #47; the photodiode field of view and two-station coverage).**
- Stations mounted as Scott places them for the room. Their poses come from the Crazyflie's Lighthouse geometry estimate,
  saved by cfclient; the file format is read at bring-up.
- A grid of points over the intended flight volume, at most 0.5 m apart, Scott's choice of volume. At each point the deck
  is level on a tripod for 10 s.
- Per point and station: whether its angles update (at least 10 distinct updates in the 10 s), and the angle between the
  station's direction and body vertical, from the geometry and the point.
- Compared with E9-sim-sens's field-of-view break, 49.8 deg, and with #47's requirement of both stations in view.
- Reported: the share of points with both stations updating, the largest off-vertical angle among the stations that
  update, and the points with only one or none.
- No prediction: it depends on the room.

**REF-start (rank 1 on #34; the arm latency, which breaks the throw line at 93 ms).**
- Scott runs it, in person: the airframe clamped to a fixture, props on, 20 starts from stop, each commanded from cfclient.
- Per start: from the first logged sample with `motor.mN` > 0 to the first with `motor.mN_rpm` valid and > 0, per motor.
  The start's latency is the slowest of its four motors.
- Reported: p50 and p95 over the 20 starts, compared with the 93 ms break.
- What it does not include: the time from release detection to the motor command, which is murmur's own firmware, and
  thrust build-up after the first RPM telemetry. #45's thrust stand measures that on murmur's motors.
- Prediction: p95 under 93 ms.

**REF-throw (#13; the PLACEHOLDER hand model).**
- Motors off. Scott throws the Crazyflie by hand into a net, 30 throws, logged.
- Per throw:
  - Release: the first sample of murmur's D1 rule (|a| < 0.3 g for 100 ms), applied to the log offline.
  - Wind-up: from the last 100 ms with | |a| - 1 g | < 0.05 g before the release, to the release. Its duration is T_w,
    and its peak specific force is A, in g.
  - |omega| at release.
  - Release speed, from Lighthouse positions in free flight if the deck tracks, otherwise reported as missing.
- Compared with the hand model's ranges: T_w 0.15-0.5 s, A 0.25-2 g, spin <= 8 rad/s, speed <= 3 m/s.
- Also murmur's D3 detector, run on each log: whether it fires once per throw, and whether it fires before the wind-up
  (a false trigger).
- Prediction: T_w and A inside the model's ranges in at least 27 of 30 throws, and D3 fires once per throw with no false
  trigger.

**What none of this shows.** murmur's own IMU, receiver, motors or airframe; flight; anything about the controller.
Each number is the reference platform's, and a proxy until #43-#45 measure murmur's parts.

## E2-sim-out registration (session 19, #46; committed before any E2-sim-out code or run)

**Question (#46).** In E2-sim, a 1 s outage of both stations in the circle cost 1180.15 mm (S3), and closed loop on dead
reckoning ran away. The attitude estimate's tilt follows the thrust axis in a sustained turn. So the accelerometer,
rotated by that estimate, loses the horizontal acceleration. Two questions:
- Does a filter that also estimates tilt from the sweeps keep a usable position estimate through an outage of up to 1 s?
  The cases are E2-sim's hover and circle, and a throw whose hand covers the receiver, with the controller on the estimate.
- Does it keep E2-sim's lines?

**Domain.**
- Closed loop: estimated-state sim (position, velocity and attitude from estimators).
- Open loop (informational rows and controls): the estimate is estimated-state sim, and the controller flies on the truth.
- IMU-, Lighthouse- and hand-model sim. Every number is PLACEHOLDER.

**Estimator, tilt mode (firmware; new `murmur-core` module `tiltpos`; E2-sim's filter is not changed).** A linear Kalman
filter on x = (p, v, theta), 8 states, world frame. theta = (theta_x, theta_y) is a small world-frame rotation, with the
true attitude about R(theta) q_est.
- **Predict**, every 1 ms IMU sample. Let u = R(q_est) f, with f the accelerometer reading.
  - a = u - g z. theta's mean is 0 between sweeps (see the reset).
  - F = [[I, dt I, dt^2/2 G], [0, I, dt G], [0, 0, I]], with G's columns x cross u = (0, -u_z, u_y) and
    y cross u = (u_z, 0, -u_x).
  - Process noise on (p, v): E2-sim's white acceleration, q_a per axis. On theta: a random walk, q_theta dt per axis.
- **Update**: E2-sim's per-photodiode scalar updates, azimuth then elevation.
  - Each is linearized at w = p + (I + [theta]x) o_i, with o_i = R(q_est) s_i.
  - The gradient in theta is the lever arm: grad . (x cross o_i) and grad . (y cross o_i).
  - Joseph form, E2-sim's skip rule, no gate.
- **Reset**: after each station's sweep, turn the attitude estimate by theta in the world frame, q_est <- exp(theta) q_est.
  This is a new `Mahony` method, and the bias estimate is unchanged. Then set theta <- 0 and keep P.
- **Values (PLACEHOLDER)**:
  - q_a = 1e-4 m^2/s^3 and q_theta = 1e-5 rad^2/s.
  - sigma from `FixParams` (5e-4 rad).
  - Start sd: p0 1 m, v0 1 m/s, theta0 0.02 rad.
- **Why q_theta.** The sim's gyro noise, 0.05 rad/s per 1 kHz sample, is an angle random walk of 2.5e-6 rad^2/s. q_theta is
  4 times that.
- **Why q_a = 1e-4, not E2-sim's 0.01.** 0.01 was chosen to absorb the tilt leak, about 1 m/s^2, which the tilt states now
  model.
  - What stays unmodelled: the accelerometer noise (2.5e-6 m^2/s^3), the heading error (not a state), and the half step of
    stale thrust in each reading.
  - From a steady-state analysis (not a run), the velocity estimate's sd drops from about 2 cm/s to about 3.4 mm/s. That
    term is the larger one in a 1 s hover outage.
  - The tilt states and q_a are two changes. Attribution rows A1 and A2 separate them.

**Attitude in tilt mode.** Mahony with default gains integrates the gyro. Its accelerometer is used as follows.
- H and C: never. The filter corrects the tilt.
- Throws, before release: `ThrowAccelPolicy::admit_held` (E9-sim-hand b).
- Throws, after release: the throw-mode policy until 2 s after arming, then never.
- Heading is not a filter state. It comes from session 13's gated yaw fix, as in E2-sim: started at the estimate, and
  fused before the position update.
- Gyro bias is not estimated in flight, because Mahony's integral runs only while the accelerometer is used. The main rows
  have zero bias, as in E2-sim. One stress row adds a bias.

**E2 mode.** E2-sim's estimator and attitude, unchanged: the magnitude gate. In throws, E2 mode uses the held policy
before release and the throw policy for 2 s after arming, then the magnitude gate. E2 mode appears only in controls and
attribution rows.

**Scenarios H and C.** E2-sim's, unchanged: 20 s from the ground, seeds i = 0-19, the same streams and the same start
error.
- **Outage**: both stations off over [12, 12 + L).
  - L = 0.25, 0.5 and 1.0 s are registered. L = 2.0 s is informational.
  - Sweeps are still drawn, so the streams stay aligned.
- **p_ref**: the same seed's closed-loop run without an outage (R3 or R4). Up to 12 s it is the same trajectory.

**Scenario T (throws).** The E9 protocol:
- 300 throws, IC seed 42 (spin <= 8 rad/s, speed <= 3 m/s), released at (0, 0, 2.0) m.
- Setpoint (0, 0, 1.5), 8 s from release, arm delays 50, 100 and 150 ms.
- Success: no ground contact (min z >= 0.05 m) and RMS |p - p_des| over [6, 8) s < 0.10 m.

Before release (PLACEHOLDER hand):
- **Path.** `level_table_path` with table 3.0 s, no pick-up, no hold, no release ramp and a 1.0 s turn:
  - held level and still for 3.0 s;
  - E9-sim-lh's turn to the wind-up's start attitude;
  - E9-sim-hand's wind-up: T_w 0.3 s, A 0.5 g, Omega 4 rad/s, swing direction and wobble axis from Rng(43) per throw.
- **Truth position.** Integrated backward from the release state through the hand's world acceleration. The drone is
  still through the hold and the turn, and the wind-up ends at release.
- **IMU.**
  - Before release: gyro noise 0.05 rad/s (seed 31), accelerometer noise 0.05 m/s^2 (seed 37), no bias.
  - In flight: E9-sim's streams, 11 and 13.
- **Lighthouse.** `placeholder()` with the gated fit.
  - Before release: seed 79, swept at the true position.
  - In flight: seed 83. Nothing for 0.3 s after release (E9-sim-lh's tumble dropout; those sweeps are not drawn). After
    that, visibility alone decides.
- **Hand cover.** While held, one photodiode of four is covered: E9-sim-lh's f = 0.25, from Rng(67). Over the last L s
  before release, all four are.
  - L = 0, 0.3, 0.5 and 1.0 s are registered. L = 2.0 s is informational.
  - The outage, release included, is L + 0.3 s.
- **Start**, at the hold's start: p_hat = truth + E2-sim's (0.2, -0.3, 0.1) m, v_hat = 0, E2-sim's P0. Mahony starts at
  the true attitude with zero bias.

In flight:
- The controller flies on (p_hat, v_hat) and the attitude estimate.
- E9's throw mode: motors off until the arm delay, and the tilt kill at 4.0 rad for 2 s after arming.

**Pass lines.** E2-sim-out passes only if every line does.
- **R1-R4**: E2-sim's L1-L4, unchanged, in tilt mode.
- **O1**, closed H, at each registered L and in every seed:
  - max |p_hat - p| over [12, 13 + L) < 0.10 m;
  - max |p - p_ref| over [12, 13 + L) < 0.10 m;
  - RMS_e over [13 + L, 20) < 0.03 m;
  - not killed.
- **O2**, closed C: O1's terms, with 0.05 m after the outage. L2's speed guard applies.
- **O3**, closed T in tilt mode: >= 285 of 300 (E9's 95%), at each registered L and each arm delay.
- **Why 0.10 m.** E1-sim's hover line, taken as a maximum. Through an outage the drone may lose E2's accuracy, but not
  the hover tolerance, and it must be back inside E2's line within 1 s. This is my choice: #46 sets no line.

**Controls.** If any fails, the run exits 2 and prints no line.
- **C1**: E2 mode equals `simulate_pos` bit for bit: trace, kill flag, EstStats and PosTrace. H and C, open and closed,
  with no outage and with [12, 13), every seed.
- **C2**: E2 mode, open C, L = 1.0. Max |e| over [12, 14) is >= 0.10 m in at least one seed, so the O lines can fail.
- **C3**: in tilt mode, closed H's trace differs from open H's in every seed.
- **C4**: E2-mode throws, with the controller on the true position and the fit started at the truth, equal
  `simulate_split` with `EstimatedFromStateLh` bit for bit. That run starts from the pre-release estimator state and uses
  the flight Lighthouse with a 0.3 s dropout. Every throw, each delay, L = 0.
- **C5**: the hand truth. Integrating forward from the hold's start lands within 1e-4 m and 1e-4 m/s of the release state,
  and the speed before the wind-up is below 1e-4 m/s. Every throw.
  - Amended before any registered run (session 19). As first registered, C5 said the position moves less than 1e-4 m
    before the wind-up. The 300-step half-sine wind-up sums to v0 (1 - 9.14e-6), not v0. So the backward integration
    leaves the hold moving at up to 2.74e-5 m/s, which is 0.110 mm over the 4 s hold and turn at 3 m/s. The test
    measured 0.123 mm at |v0| = 2.69 m/s (analysis 0.098 mm; the rest is f32 rounding). The 1e-4 m tolerance would
    have VOIDed the run on the fastest throws. That was my error in the tolerance, not a defect in the construction. No
    pass line changes.
- **C6**: in tilt mode, closed T's trace differs from the open-loop one in every throw (100 ms, L = 0).

**Informational rows (no line).**
- L = 2.0 in H, C and T.
- Open loop in tilt mode, H and C at L = 1.0: E2-sim's S3 with the new estimator.
- Attribution, closed H and C at L = 1.0:
  - A0: E2 mode;
  - A1: tilt mode at q_a = 0.01;
  - A2: E2 mode at q_a = 1e-4.
- Gyro bias 0.01 rad/s, in a random direction per seed or throw from Rng(7), in tilt mode: closed H and C at L = 1.0, and
  T at L = 1.0.
- E2-mode throws, closed, at L = 0 and 1.0.

**Printed per row.**
- H and C, each the worst over seeds unless noted:
  - max |e| over [12, 13 + L), worst and median;
  - |e| at 12 + L;
  - max |p - p_ref|;
  - RMS_e after the outage;
  - kills and the lowest speed;
  - the attitude estimate's tilt and heading error at 12 s.
- T:
  - ok, crash and unsettled;
  - p95 of |e| at arming;
  - p95 of max |e| over [0, 2) s after release;
  - throws with no position update in the hold.

**Predictions (scored in the result).**
- R1 0.3-1.0 mm; R2 0.4-1.5 mm, below E2-sim's 2.15; R3 like R1, with tracking 1-5 mm; R4 like R2. All PASS.
- O1 PASS: worst max |e| 10-40 mm at L = 1.0, under 5 mm at 0.25.
- O2 PASS: 20-80 mm at L = 1.0. The heading error is the largest term.
- O3 PASS. Each cell is within 5 throws of the same delay's L = 0 cell, and the lowest L = 0 cell is >= 288.
- C1-C6 hold.
- A0: C over 0.5 m, as in S3 or worse. A1: H 40-80 mm (the velocity noise), C 40-100 mm. A2: C over 0.5 m (the tilt leak
  stays).
- Bias 0.01 rad/s: H and C 30-80 mm at L = 1.0.
- E2-mode throws: within 5 throws of tilt mode in each cell. The hold is still, so the cover costs little either way.
- L = 2.0: H 50-150 mm; C over 0.10 m.
- Throws with no update in the hold: a few percent. A level drone held above about 2.2 m does not see a station within
  70 deg of body +z.

**What this will not show.**
- A real venue's outages: occlusion by dancers, drones or the frame. Here both stations go off for a fixed time.
- Gyro or accelerometer bias in flight, beyond one stress row. There are no bias states.
- Heading as a filter state, and the stale-thrust half step.
- What the position loop should do when fixes stop: hold, land or limit acceleration (#46, open).
- The 8-state filter's cost on the MCU.
- LH2's slanted planes and their time skew, reflections, more stations.
- Throws: one hand condition, not the 48; no table, pick-up or tremor; the tumble's sweep skew, for which the 0.3 s
  dropout stands in.

## E2-sim-out result (session 19; registration above unchanged but for C5's amendment, ab0dfb2)

**Run.** `bin/pos_out`, one run.
- sha 7f7012b, clean tree, rustc 1.99.1, release build.
- 2026-12-05T04:25:28Z to 04:25:36Z, 7.5 s, exit 0.
- Domain as registered: closed loop is estimated-state sim; open-loop rows and controls fly on the truth. IMU-,
  Lighthouse- and hand-model sim, every number PLACEHOLDER.

**Controls.** All held.
- C1: 160 of 160 bit-equal.
- C2: E2 mode, open C, L = 1.0. Worst max |e| 1180.15 mm, which is E2-sim's S3 number reproduced.
- C3: closed H differs from open H in every seed.
- C4: 300, 300 and 300 of 300 bit-equal.
- C5: worst landing error 1.046e-5 m and m/s; worst speed before the wind-up 2.790e-5 m/s.
- C6: 300 of 300 differ.

**Regression rows (tilt mode, window [10, 20) s, 20 seeds).**

| row | RMS_e worst / median | max \|e\| | lowest mean speed | track RMS (worst) | kills | line |
|---|---|---|---|---|---|---|
| R1 H open | 0.61 / 0.58 mm | 1.51 mm | 0.003 m/s | - | - | PASS (< 30 mm) |
| R2 C open | 0.61 / 0.59 mm | 1.56 mm | 0.954 m/s | - | - | PASS (< 50 mm) |
| R3 H closed | 0.61 / 0.58 mm | 1.51 mm | 0.004 m/s | 4.04 mm | 0 | PASS (< 30 mm; track < 100 mm) |
| R4 C closed | 0.61 / 0.59 mm | 1.56 mm | 0.953 m/s | 846.35 mm | 0 | PASS (< 50 mm) |

E2-sim had 0.95 mm (hover) and 2.15 mm (circle). The circle is also slower, 0.954 m/s against E2-sim's 1.418.
- In open loop both fly the controller on the true position, so the difference is the attitude estimate.
- At 12 s, the E2-mode circle's tilt error is up to 233.83 mrad (C2 row); tilt mode's is up to 2.80 mrad (open C,
  L = 1.0).
- The old estimate under-read the lean, so the attitude loop leaned further and the circle ran faster. That is a
  measured cause for E2-sim's unexplained speed miss: 1.418 m/s against an analysis of 0.875. The 0.954 here is still 9%
  above that analysis.
- R4's 846.35 mm tracking RMS is the slower drone lagging a setpoint with no velocity in it.

**Outage rows (tilt mode, closed loop, worst over 20 seeds).**

| row | max \|e\| over [12, 13 + L), worst / median | max \|p - p_ref\| | RMS_e after | kills | line |
|---|---|---|---|---|---|
| H, L = 0.25 | 2.78 / 1.82 mm | 2.28 mm | 0.62 mm | 0 | O1 PASS |
| H, L = 0.5 | 6.61 / 3.72 mm | 6.33 mm | 0.63 mm | 0 | O1 PASS |
| H, L = 1.0 | 19.31 / 8.77 mm | 22.41 mm | 0.64 mm | 0 | O1 PASS |
| H, L = 2.0 | 65.92 / 39.23 mm | 75.00 mm | 0.66 mm | 0 | informational |
| C, L = 0.25 | 3.79 / 1.75 mm | 4.33 mm | 0.62 mm | 0 | O2 PASS |
| C, L = 0.5 | 10.37 / 3.55 mm | 12.93 mm | 0.63 mm | 0 | O2 PASS |
| C, L = 1.0 | 31.39 / 11.98 mm | 35.49 mm | 0.63 mm | 0 | O2 PASS |
| C, L = 2.0 | 86.73 / 47.83 mm | 99.51 mm | 0.65 mm | 0 | informational |

- O2's speed guard holds: the lowest mean speed is 0.953, 0.953 and 0.950 m/s at L = 0.25, 0.5 and 1.0.
- The attitude estimate at 12 s, worst over seeds:
  - tilt error 2.87 mrad (H) and 2.85 mrad (C);
  - heading error 15.79 mrad (H) and 18.73 mrad (C).
- The registered "|e| at 12 + L" is the first trace sample at or after 12 + L. That step's sweep has already run, so it
  is not the error at the outage's end, and it is left out of the table. The window maximum includes the last sample
  before that sweep.

**Informational rows (closed loop unless named, L = 1.0).**

| row | H: max \|e\| worst / median | H: max \|p - p_ref\| | C: max \|e\| worst / median | C: max \|p - p_ref\| |
|---|---|---|---|---|
| tilt mode, open loop | 19.25 / 8.71 mm | - | 31.33 / 11.87 mm | - |
| A0 E2 mode | 65.49 / 24.33 mm | 56.20 mm | 2901.96 / 2523.55 mm | 7871.90 mm |
| A1 tilt mode, q_a 0.01 | 45.76 / 29.14 mm | 52.64 mm | 42.21 / 28.96 mm | 54.10 mm |
| A2 E2 mode, q_a 1e-4 | 48.36 / 27.11 mm | 73.04 mm | 251518.22 / 212260.77 mm | 253683.58 mm |
| gyro bias 0.01 rad/s | 52.70 / 37.15 mm | 63.26 mm | 62.66 / 34.38 mm | 88.79 mm |
| C2: E2 mode, open loop | 60.12 / 18.90 mm | - | 1180.15 / 1141.25 mm | - |

- A0, the circle: the drone leaves the room.
  - Its lowest mean speed is 8.537 m/s, and RMS_e after the outage is 13847.34 mm.
  - Before the outage (at 12 s), the tilt error is already 245.62 mrad.
- A2, the circle: it ran away before the outage. At 12 s the tilt error is 2929.55 mrad, and the lowest mean speed is
  22.339 m/s. Without tilt states, the lower q_a trusts dead reckoning that the tilt leak has biased.
- Kills: 0 in every row. The tilt kill never trips.
- In hover, either change alone gives 45.76 mm (A1) or 48.36 mm (A2), against A0's 65.49 mm and 19.31 mm with both. In
  the circle, the tilt mode is what holds; q_a alone is worse than nothing.

**Throw rows (closed loop, 300 throws per cell).**

| row | ok at 50 / 100 / 150 ms | \|e\| at arming p95 | max \|e\| over [0, 2) s p95 | line |
|---|---|---|---|---|
| tilt, L = 0 | 299 / 298 / 293 | 13.53 / 14.79 / 16.31 mm | 19.70 / 20.58 / 22.02 mm | O3 PASS |
| tilt, L = 0.3 | 299 / 298 / 293 | 13.64 / 15.17 / 16.16 mm | 20.43 / 20.89 / 22.05 mm | O3 PASS |
| tilt, L = 0.5 | 299 / 298 / 293 | 13.01 / 14.12 / 15.21 mm | 21.80 / 21.56 / 21.84 mm | O3 PASS |
| tilt, L = 1.0 | 299 / 298 / 293 | 12.04 / 12.97 / 14.10 mm | 21.02 / 19.42 / 21.93 mm | O3 PASS |
| tilt, L = 2.0 | 299 / 298 / 293 | 31.17 / 32.45 / 33.78 mm | 43.45 / 43.44 / 49.42 mm | informational |
| E2 mode, L = 0 | 299 / 298 / 293 | 48.20 / 50.95 / 53.41 mm | 62.65 / 63.45 / 66.01 mm | informational |
| E2 mode, L = 1.0 | 299 / 298 / 293 | 32.41 / 34.04 / 35.82 mm | 66.52 / 66.06 / 73.85 mm | informational |
| bias 0.01, tilt, L = 1.0 | 299 / 298 / 293 | 20.97 / 23.22 / 24.46 mm | 31.00 / 31.02 / 31.36 mm | informational |

- Every row: crashes 1 / 2 / 7, unsettled 0, killed 0. 2 of 300 throws got no position update in the hold.
- Every cell equals E9-sim's, which flies on the true position and attitude: 299 / 298 / 293. So the throw line does
  not tell the estimators apart.
  - E2 mode holds it, and so does every cover up to 2.0 s.
  - C6 shows the controller does fly the estimate: all 300 traces differ from open loop.
  - In this protocol, a position error of a few cm at arming changes no throw's outcome.
- O3 passing says the hand cover costs no throw here. It does not say that throws need the new filter.
- Not explained: E2 mode's error at arming is lower with the cover (L = 1.0: 32.41-35.82 mm) than without (L = 0:
  48.20-53.41 mm). Tilt mode moves the same way, by less. Not separated.

**E2-sim-out: PASS** (R1-R4, O1, O2, O3).

**Predictions scored.**
- R1 0.3-1.0 mm: hit (0.61).
- R2 0.4-1.5 mm, below 2.15: hit (0.61).
- R3: hit. Like R1 (0.61), and tracking 1-5 mm (4.04).
- R4, like R2: hit (0.61).
- O1: hit. 19.31 mm at L = 1.0 (said 10-40), and 2.78 mm at 0.25 (said under 5).
- O2: hit, 31.39 mm (said 20-80). "The heading error is the largest term" is not scored: the run prints no breakdown.
- O3: hit. Every cell equals its L = 0 cell (said within 5), and the lowest L = 0 cell is 293 (said >= 288).
- C1-C6: hit.
- A0: hit. The circle reached 2901.96 mm (said over 0.5 m).
- A1: hit. H 45.76 mm (said 40-80), C 42.21 mm (said 40-100).
- A2: the number is a hit (251518.22 mm, said over 0.5 m). The mechanism is a **miss**: it ran away before the outage,
  not through it.
- Bias 0.01 rad/s: hit. H 52.70 mm, C 62.66 mm (said 30-80).
- E2-mode throws within 5 of tilt mode: hit, every cell equal.
- L = 2.0:
  - H: hit (65.92 mm, said 50-150).
  - C: **miss**. 86.73 mm, against a prediction of over 0.10 m. Its departure from p_ref is 99.51 mm, 0.49 mm under the
    line.
- Throws with no update in the hold: **miss**. 2 of 300 (0.7%), said a few percent.

**What this does not show.** Everything the registration lists, and also:
- Which part of the change keeps the error small: the tilt correction, or turning Mahony's accelerometer off. The
  registered rows do not separate the two. A mutant that never applies the correction (M3) passed the test suite as it
  stood at the run. The unregistered diagnostic below separates them.
  - Corrected after that diagnostic ran: I first wrote here that, with zero gyro bias, the gyro alone holds the attitude
    for 20 s. It does not. The gyro alone drifts up to 12.98 mrad of tilt by 12 s (row D2), and M3 survived because the
    tests were short and their thresholds loose.
- That throws need the new filter. E2 mode gives the same counts.
- The error at the instant an outage ends (see the note under the outage rows).

## E2-sim-out diagnostic (session 19; unregistered, written after the result was recorded, 945f28f)

**Run.** `pos_out --diag`.
- sha 490e202, clean tree, 2026-12-05T04:31:17Z, 0.2 s, exit 0.
- Not registered: attribution only, no pass line. The forecast was committed before the code (7ec062b, in
  docs/sessions/19.md).
- Domain: closed loop estimated-state sim, every number PLACEHOLDER.
- At 490e202 the registered rows print exactly what they printed at 7f7012b, except the provenance line and the
  elapsed time.

**Question.** Does the tilt correction matter, or is it enough to turn Mahony's accelerometer off? Each D row runs
E2-sim's 6-state filter with the accelerometer off and no tilt correction. Closed loop, L = 1.0, 20 seeds, each row
against its own no-outage run.

| row | H: max \|e\| worst / median | H: max \|p - p_ref\| | C: max \|e\| worst / median | C: max \|p - p_ref\| | tilt error at 12 s, worst (H / C) |
|---|---|---|---|---|---|
| D1 accel off, q_a 0.01 | 98.12 / 40.17 mm | 96.22 mm | 96.45 / 44.65 mm | 89.59 mm | 13.01 / 12.79 mrad |
| D2 accel off, q_a 1e-4 | 90.69 / 43.49 mm | 80.56 mm | 89.23 / 49.51 mm | 73.57 mm | 12.98 / 12.77 mrad |
| D3 D2 with bias 0.01 rad/s | 810.39 / 627.39 mm | 916.41 mm | 831.05 / 619.40 mm | 1061.76 mm | 127.31 / 127.47 mrad |
| tilt mode (registered O rows) | 19.31 / 8.77 mm | 22.41 mm | 31.39 / 11.98 mm | 35.49 mm | 2.87 / 2.85 mrad |
| tilt mode, bias 0.01 (registered stress row) | 52.70 / 37.15 mm | 63.26 mm | 62.66 / 34.38 mm | 88.79 mm | 5.38 / 6.32 mrad |

- The tilt correction matters at zero bias too.
  - The gyro alone drifts up to about 13 mrad of tilt by 12 s (its noise), and a 1 s outage then costs up to 98.12 mm.
  - With the correction, the drift is 2.87 mrad and the worst error 19.31-31.39 mm.
- With a 0.01 rad/s bias, the accelerometer off without the correction reaches 810.39-831.05 mm. With it: 52.70-62.66.
- Without an outage, the D rows' RMS_e is worst 0.95 mm (D1) and 1.64 / 1.70 mm (D2), against tilt mode's 0.61. With the
  bias (D3) it is 14.35 / 14.16 mm.
- Turning the accelerometer off alone would meet the 0.10 m outage terms at L = 1.0 with zero bias, but only just: D1's
  hover reaches 98.12 mm.

**Forecast scored.**
- D2 (said H 15-30 mm, C 25-45 mm): **miss**, 90.69 / 89.23 mm.
- D1 (said within 30% of A1): **miss**, 98.12 / 96.45 against 45.76 / 42.21.
- D3 (said over 300 mm, about 0.12 rad of tilt): hit, 810.39 / 831.05 mm and 127.31 / 127.47 mrad.

## E2-sim-bias registration (session 20, #53; committed before any E2-sim-bias code or run)

**Question (#53).** In tilt mode (E2-sim-out), nothing estimates the gyro bias in flight. Mahony's accelerometer is off,
so its integral does not run. A 0.01 rad/s bias took a 1 s outage from 19.31 / 31.39 mm (hover / circle) to
52.70 / 62.66 mm. Do gyro-bias states in the filter, fed by the same sweeps, take that cost back? And do E2-sim's and
E2-sim-out's lines still hold?

**Domain.** As in E2-sim-out:
- Closed loop is estimated-state sim. Open-loop rows and controls fly the controller on the truth.
- IMU-, Lighthouse- and hand-model sim. Every number is PLACEHOLDER.

**Estimator, bias mode (firmware; new `murmur-core` module `biaspos`; `tiltpos` is not changed).** E2-sim-out's
8-state filter plus db, the error of Mahony's gyro-bias estimate, body frame, 3 states: 11 in all,
x = (p, v, theta, db).
- **Dynamics.** If Mahony's bias estimate is short of the true bias by db, the estimate turns by an extra db (body
  frame). The tilt correction then drifts: theta_dot = -[R(q_est) db]_xy.
  - Let B be the x and y rows of R(q_est), 2 x 3. Next to E2-sim-out's F, the new blocks are:
    - F[theta][db] = -dt B;
    - F[v][db] = -dt^2/2 G B;
    - F[p][db] = -dt^3/6 G B.
  - db is a random walk, q_b dt per axis.
  - The heading row of R(q_est) db is dropped, because heading is not a state.
- **Feeding.** The bias states have no measurement of their own. The sweeps correct theta, and the db states follow
  through the covariance that the dynamics build.
- **Reset.** After each station's sweep, theta goes into Mahony as in E2-sim-out. db goes into Mahony's bias estimate,
  through a new method (`Mahony::add_bias`, bias += db, clamped as Mahony clamps it). Then theta and db are set to 0,
  and P is kept.
- **Values (PLACEHOLDER).**
  - E2-sim-out's: q_a 1e-4, q_theta 1e-5, sigma 5e-4, start sd p0 1 m, v0 1 m/s, theta0 0.02 rad.
  - New: q_b = 1e-8 rad^2/s^3 (0.45 mrad/s of drift in 20 s), and a start sd of 0.02 rad/s per bias axis.
  - Why 0.02: the registered bias levels reach 0.02 rad/s, and E9-sim-cal's calibration leaves up to 0.0056.
- **Attitude.** As in tilt mode: in flight Mahony integrates the gyro, minus its bias estimate, with the accelerometer
  off. Before release it uses the held policy, and for 2 s after arming the throw policy. Mahony's own integral still
  runs whenever its accelerometer is used. The yaw fit is unchanged.
- **Why states and not Mahony's integral fed from the tilt correction** (#53 named both; decided unless Scott objects):
  - With states, the covariance carries the bias uncertainty, so an outage's P growth includes the bias.
  - The alternative needs a gain with no model behind it.
  - The cost is 11 states instead of 8. Its MCU cost is not measured.

**Scenarios.**
- **H, C and T**: E2-sim-out's, unchanged: seeds, streams, start error, outage [12, 12 + L), throws, hand, cover and
  dropout.
- **Gyro bias** b rad/s in a random direction:
  - for H and C, the i-th draw of Rng(7) for seed i;
  - for T, the throw's draw. These are E2-sim-out's stress-row draws.
  - b = 0.005, 0.01 and 0.02 are registered; 0.05 is informational.
  - The bias is in the gyro before release and in flight. The estimate starts at zero bias.
- **p_ref** for a biased row: the same seed, same bias, closed loop, no outage.

**Pass lines.** E2-sim-bias passes only if every line does.
- **R1-R4**: E2-sim's L1-L4, in bias mode, zero bias.
- **O1-O3**: E2-sim-out's, in bias mode, zero bias. L = 0.25, 0.5, 1.0 in H and C; 0, 0.3, 0.5, 1.0 in T.
- **B1**, closed H and C, each registered b and L, every seed:
  - O1's or O2's terms: max |e| and max |p - p_ref| over [12, 13 + L) under 0.10 m, RMS_e over [13 + L, 20) under
    0.03 m (H) or 0.05 m (C), and not killed;
  - the no-outage run meets E2's line (RMS_e over [10, 20) under 0.03 or 0.05 m) and is not killed;
  - in C, L2's speed guard (>= 0.8 m/s), in both runs.
- **B2**: at b = 0.01 and L = 1.0, the worst max |e| over [12, 14) is under 0.05 m, in H and in C.
  - Why 0.05 m: E2's moving line, taken as a maximum. It asks whether the bias cost is taken back, not only survived.
  - Chosen knowing session 19's numbers: 19.31 / 31.39 mm without bias, 52.70 / 62.66 mm with it. Session 19's filter
    misses this line.

**Controls.** If any fails, the run exits 2 and prints no line.
- **C1**: E2 mode equals `simulate_pos` bit for bit, as in E2-sim-out: H and C, open and closed, no outage and [12, 13),
  every seed.
- **C2**: tilt mode, closed, L = 1.0, reproduces E2-sim-out's printed worst max |e| to the printed 0.01 mm:
  - 19.31 / 31.39 mm at b = 0;
  - 52.70 / 62.66 mm at b = 0.01. B2 can fail.
- **C3**: in bias mode, closed H's trace differs from open H's in every seed.
- **C5**: E2-sim-out's hand truth check, unchanged: landing within 1e-4 m and 1e-4 m/s, and speed before the wind-up
  under 1e-4 m/s.
- **C6**: in bias mode, closed T's trace differs from open loop in every throw (100 ms, L = 0).

**Informational rows (no line).**
- b = 0.05, and L = 2.0, in bias mode.
- Tilt mode, closed H and C, at every b and L = 1.0: session 19's filter at the same biases.
- Bias mode throws at b = 0.01, L = 1.0.

**Printed per row.**
- E2-sim-out's columns.
- Mahony's bias-estimate error at 12 s, worst over seeds, split into body x-y and body z. Mahony's bias is the bias
  actually used, after the resets.

**Predictions (scored in the result).**
- R1-R4 PASS, RMS_e 0.55-0.8 mm.
- O1 and O2 PASS at zero bias, within 20% of E2-sim-out's 19.31 / 31.39 mm at L = 1.0.
- O3 PASS at 299 / 298 / 293 in every row (the line is blind, #52).
- B1 PASS at every registered b.
- B2 PASS: 20-35 mm in H and 30-45 mm in C.
- The bias estimate at 12 s:
  - body x-y within 1 mrad/s at every registered b, every seed;
  - body z not converged, with an error up to |b_z| in hover.
- C1-C6 hold.
- Tilt mode: at 0.005, 30-40 mm; at 0.02, over 0.10 m in at least one of H and C.
- Bias mode at b = 0.05: under 0.10 m at L = 1.0.
- Runtime under 2 min.

**What this will not show.**
- Accelerometer bias.
- A bias that changes with temperature or time, beyond q_b's random walk.
- The z bias in hover, which is not observable here.
- Heading as a state.
- The 11-state filter's MCU cost.
- A real venue's outages.
- What the position loop does when fixes stop.
- Throws: the throw line cannot tell estimators apart (#52).

## E2-sim-bias result (session 20; registration above unchanged)

**Run.** `bin/pos_bias`, one run.
- sha 50db652, clean tree, rustc 1.99.1, release build.
- Ended 2026-12-05T19:45:42Z (the log's file time), 10.5 s, exit 0.
- Order: registration 5a4e4f0 at 19:37:30Z; code dd428e5 and 50db652; then this run.
- Domain as registered: closed loop is estimated-state sim; open-loop rows and controls fly on the truth. IMU-,
  Lighthouse- and hand-model sim, every number PLACEHOLDER.

**Controls.** All held.
- C1: 160 of 160 bit-equal.
- C2: tilt mode reproduces E2-sim-out's printed numbers, 19.31 / 31.39 mm at b = 0 and 52.70 / 62.66 mm at b = 0.01.
- C3: closed H differs from open H in every seed.
- C5: worst landing error 1.046e-5 m and m/s; worst speed before the wind-up 2.790e-5 m/s.
- C6: 300 of 300 differ.

**Regression rows (bias mode, zero bias, window [10, 20) s, 20 seeds).** R1-R4: RMS_e worst 0.61 mm in each (medians
0.58-0.59), as in tilt mode. R3's track RMS is 4.18 mm (tilt mode: 4.04), and R4's 846.39 mm. The lowest mean circle
speed is 0.953 m/s. No kills. All four PASS.

**Outage rows, L = 1.0, closed loop.** Worst max |e| over [12, 14) over 20 seeds, mm.

| gyro bias b (rad/s) | H, bias mode | H, tilt mode | C, bias mode | C, tilt mode |
|---|---|---|---|---|
| 0 | 20.75 | 19.31 | 37.72 | 31.39 |
| 0.005 | 20.77 | 30.99 | 37.93 | 47.02 |
| 0.01 | 20.79 | 52.70 | 38.13 | 62.66 |
| 0.02 | 20.83 | 96.20 | 38.54 | 105.84 |
| 0.05 (informational) | 20.95 | 226.82 | 39.78 | 235.44 |

- Over the 18 registered B1 rows (b = 0.005-0.02, L = 0.25-1.0, H and C):
  - worst max |e| 38.54 mm;
  - worst departure from p_ref 44.41 mm;
  - worst RMS_e after the outage 0.64 mm;
  - no kills, and the lowest mean circle speed 0.950 m/s.
- The six no-outage runs at those biases have a worst RMS_e of 0.61 mm and no kills. The lowest circle speed is
  0.953 m/s.
- Zero bias, bias mode:
  - At L = 0.25 / 0.5 / 1.0 the worst is 2.78 / 6.52 / 20.75 mm in H and 4.21 / 11.82 / 37.72 mm in C.
  - At L = 2.0 (informational) it is 82.08 mm in H and 121.76 mm in C, with departures of 93.94 and 133.96 mm.
  - Tilt mode at L = 2.0 had 65.92 and 86.73 mm (E2-sim-out).
- Mahony's bias-estimate error at 12 s, worst over seeds:
  - Body x-y: 1.175-1.31 mrad/s in every bias-mode row, zero bias included (1.244 mrad/s in H and 1.194 in C).
  - Body z, hover: not converged. It is 4.857 / 9.806 / 19.704 / 49.404 mrad/s in the no-outage runs at
    b = 0.005 / 0.01 / 0.02 / 0.05. The true |b_z| is at most 4.947 / 9.894 / 19.788 / 49.469 mrad/s (tilt mode leaves
    Mahony's bias at 0, so its z error is |b_z|).
  - Body z, circle: 3.034-6.224 mrad/s. The lean makes body z partly observable.
- At 12 s, the tilt error is at most 2.78-3.59 mrad and the heading error at most 14.22-18.42 mrad, over the
  bias-mode rows.

**Throw rows (bias mode, closed loop, 300 throws per cell).**
- Every cell is 299 / 298 / 293: zero bias at L = 0, 0.3, 0.5, 1.0 and 2.0, and b = 0.01 at L = 1.0. O3 PASS.
- The error at arming, p95, at L = 0 is 15.52 / 17.13 / 18.67 mm. Tilt mode had 13.53 / 14.79 / 16.31 mm.
- The throw line still does not separate estimators (#52).

**E2-sim-bias: PASS** (R1-R4, O1-O3, B1, B2): 35 PASS lines, no FAIL or VOID.

**What it says.**
- With the bias states, a 1 s outage costs the same at every bias tried. From b = 0 to 0.05 rad/s it goes
  20.75 -> 20.95 mm in hover and 37.72 -> 39.78 mm in the circle. Tilt mode goes 19.31 -> 226.82 and
  31.39 -> 235.44 mm.
- The states cost something at zero bias:
  - L = 1.0: 1.44 mm in hover and 6.33 mm in the circle.
  - L = 2.0: 82.08 against 65.92 mm, and 121.76 against 86.73 mm.
  - The circle at L = 2.0 is over 0.10 m, which tilt mode was not. That row is informational.
- Bias mode wins from b = 0.005 up, in both scenarios. Tilt mode wins at zero bias. Where the two cross between 0 and
  0.005 rad/s is not measured.
- The bias estimate's x-y error is about 1.2 mrad/s whatever the true bias, zero included. Bias mode therefore puts a
  bias of that size into a drone that has none. Not separated: whether this is the estimate's noise floor at 12 s. The
  run does not print the filter's bias covariance.

**Predictions scored.**
- R1-R4, 0.55-0.8 mm: hit (0.61).
- O1 within 20% of 19.31 mm: hit, 20.75 mm (1.075x).
- O2 within 20% of 31.39 mm: **miss**, 37.72 mm (1.2017x).
- O3, 299 / 298 / 293 in every row: hit.
- B1 PASS: hit.
- B2: hit. H 20.79 mm (said 20-35), C 38.13 mm (said 30-45).
- Bias estimate, body x-y within 1 mrad/s at every registered b and seed: **miss**. It is 1.184-1.271 mrad/s over the
  registered rows, over 1 in every one.
- Bias estimate, body z not converged in hover, up to |b_z|: hit. Not predicted: the circle's partial convergence.
- C1-C6 hold: hit (C4 is not in this registration).
- Tilt mode at 0.005, 30-40 mm: H hit (30.99), C **miss** (47.02).
- Tilt mode at 0.02, over 0.10 m in at least one of H and C: hit (C 105.84; H 96.20).
- Bias mode at 0.05, under 0.10 m at L = 1.0: hit (20.95 / 39.78).
- Runtime under 2 min: hit (10.5 s).

**What this does not show.** Everything the registration lists, and also:
- Why the x-y bias error sits near 1.2 mrad/s at every bias.
- Whether a smaller start sd or q_b removes the zero-bias cost. That would be a new registration.
- The crossover bias.
- That throws need the bias states: every cell equals tilt mode's and E9-sim's.

**Session 31 (#50).** `bin/pos_bias`'s C2 now computes E2-sim-out's worst max |e| at the commit it runs on, with
`bin/pos_out`'s harness (`sim::exp::pos_out`, through `sim::refrows::E2Rows`), instead of comparing with printed values.
At f9a1b7a and at f057df3 (both clean) it prints what it printed at 4e462a6, every line but the provenance line. No line or threshold changed.

## E9-sim-pos registration (session 21, #52; committed before any E9-sim-pos code or run)

**Question (#52).** E9's throw line is no ground contact and RMS |p - p_des| over [6, 8) s under 0.10 m, in at least
95% of 300 throws. It gives 299 / 298 / 293 with every position filter tried: E2-sim-out's (session 19), E2-sim-bias's
(session 20) and E2-sim's older filter, at every hand cover up to 2 s and with a gyro bias. Those are E9-sim's counts
with the true state. So the line cannot fail a position estimate. What throw line can, and do the current filters pass
it? E9's lines and verdicts are not changed. This adds one.

**Domain.**
- Closed loop is estimated-state sim. The reference and control runs fly the position controller on the truth, with
  the attitude still estimated.
- IMU-, Lighthouse- and hand-model sim. Every number is PLACEHOLDER.

**Protocol.** E2-sim-out's throws (`bin/pos_out`, `bin/pos_bias`), unchanged:
- 300 throws from IC seed 42, released at 2.0 m, setpoint z 1.5 m, 8 s, arm delays 50 / 100 / 150 ms;
- the hand, the cover (f 0.25, and all of it over the last L s), the 0.3 s dropout after release;
- the pre-release and flight seeds, and the bias directions from Rng(7).

**What it measures (new).** For each throw and arm delay:
- **p_ref**: the same throw, seeds and estimator, with the position controller fed the true position and velocity
  (E2-sim-out's open loop). The attitude estimate runs the same code in both runs.
- **D** = max |p - p_ref| over the trace samples from the arm delay to 8 s, true positions. This is where the drone
  actually went because of its position estimate.
- **ok_pos**: E9's ok (no ground contact, RMS over [6, 8) s under 0.10 m) and D under 0.05 m.
- Why 0.05 m: E2's moving line. A recovered drone should be within 5 cm of where a perfect position estimate would have
  put it, a swarm-spacing scale.
  - Chosen knowing the printed estimate errors in these throws. |e| at arming, p95, at L = 0: tilt mode 13.53-16.31 mm,
    bias mode 15.52-18.67 mm, E2 mode 48.20-53.41 mm. Max |e| over [0, 2) s, p95: 19.70-22.02, 24.26-27.80 and
    62.65-66.01 mm.
  - D itself has never been computed.
- Printed per row, with no line:
  - E9's ok counts;
  - D's p95 and worst over ok throws;
  - |e| at arming, p95, and max |e| over [0, 2) s, p95;
  - max |p - p_des| over [arm + 2 s, 8), p95: how far it strays after the recovery.

**Estimators.** Each with its registered parameters:
- tilt mode (E2-sim-out);
- bias mode (E2-sim-bias);
- E2 mode (E2-sim's filter, q_a 0.01).

**Feedback offset (new sim option, controls only).**
- From release, the position controller is fed p_fb + (d, 0, 0) m, a constant horizontal offset. The estimator and
  the yaw fit are not changed.
- A drone flown on the truth plus d settles d from p_ref.
- With no offset, the flight loop is bit-equal to E2-sim-out's.

**Pass lines.** E9-sim-pos passes only if both do.
- **P1**: tilt mode, zero bias, L = 0 and L = 1.0: ok_pos >= 285 of 300 at each delay.
- **P2**: bias mode, the same.
- E9's lines and E2-sim-out's O3 are unchanged. They are re-measured only as K0.

**Controls.** If any fails, the run exits 2 and prints no line.
- **K0**, the flights are E2-sim-out's and E2-sim-bias's. Each row must reproduce the printed ok counts
  (299 / 298 / 293) and the |e| at arming p95, to the printed 0.01 mm:
  - tilt mode: 13.53 / 14.79 / 16.31 mm at L = 0, and 12.04 / 12.97 / 14.10 mm at L = 1.0;
  - bias mode: 15.52 / 17.13 / 18.67 mm at L = 0, and 13.49 / 13.96 / 14.68 mm at L = 1.0;
  - E2 mode: 48.20 / 50.95 / 53.41 mm at L = 0.
- **K1**, it passes a small error: the truth plus 0.02 m (tilt mode's attitude path, L = 0) gives ok_pos >= 285 at
  each delay.
- **K2**, it fails a large error: the truth plus 0.08 m gives ok_pos < 285 at each delay. Also printed: E9's ok count
  for the same runs, which is the old line's verdict on a drone that settles 8 cm off.
- **K3**, it fails a filter with a defect: tilt mode plus 0.08 m gives ok_pos < 285 at each delay.
- **K4**: in tilt mode at L = 0 and 100 ms, the closed loop differs from p_ref in every throw, so D is not 0 by
  construction.

**Informational rows (no line).**
- E2 mode at L = 0 and 1.0.
- Tilt and bias mode at b = 0.01 rad/s, L = 1.0.
- Tilt and bias mode at L = 2.0.
- The truth plus 0.04 and 0.06 m (the line's edge).

**Predictions (scored in the result).**
- K0-K4 hold.
- K1: ok_pos equals the ok counts, 299 / 298 / 293. D p95 20-25 mm.
- K2: ok_pos 0-5 at each delay, while E9's ok stays at 299 / 298 / 293: the old line passes a drone 8 cm off.
- K3: ok_pos 0-10 at each delay.
- P1 PASS: D p95 10-30 mm. ok_pos 290-299 / 288-298 / 285-293. 150 ms is the tightest, with 8 throws to spare after
  E9's 7 crashes.
- P2 PASS: D p95 within 20% of tilt mode's.
- E2 mode: D p95 30-60 mm, and ok_pos under 285 at every delay. The line separates it from tilt mode.
- At b = 0.01, L = 1.0: tilt mode's D p95 is above bias mode's.
- Runtime under 1 min.

**What this will not show.**
- Hardware; throws outside E9's draw; a real hand.
- Whether 5 cm is the right spacing for a real swarm.
- The attitude estimate's own cost, which p_ref shares.
- E9 on hardware.

## E9-sim-pos result (session 21; registration above unchanged)

**Run.** `bin/throw_pos`, one run.
- sha d47b49a, clean tree, rustc 1.99.1, release build.
- Ended 2026-12-05T21:17:27Z (the log's file time), 48.9 s, exit 0.
- Order: registration f21d3cb; code d9063f0 and d47b49a; then this run.
- Domain as registered.

**Controls.** All held.
- K0: every row reproduces E2-sim-out's and E2-sim-bias's printed numbers: ok 299 / 298 / 293, and the |e| at arming
  p95 to 0.01 mm. The rows are tilt mode at L = 0 and 1.0, bias mode at L = 0 and 1.0, and E2 mode at L = 0.
- K1, truth plus 0.02 m: ok_pos 299 / 298 / 293.
- K2, truth plus 0.08 m: ok_pos 0 / 0 / 0. E9's ok for the same runs is 298 / 296 / 292, so the old line passes a drone
  that settles 8 cm from where it was told.
- K3, tilt mode plus 0.08 m: ok_pos 0 / 0 / 0.
- K4: 300 of 300 closed-loop traces differ from p_ref.

**Rows (300 throws per cell; at 50 / 100 / 150 ms).** E9's ok is 299 / 298 / 293 in every estimator row.

| row | ok_pos | D p95 (ok throws) | D worst | \|e\| at arming p95 | max \|e\| over [0, 2) s p95 | line |
|---|---|---|---|---|---|---|
| tilt, L = 0 | 298 / 298 / 293 | 37.49-40.31 mm | 139.30 mm | 13.53-16.31 mm | 19.70-22.02 mm | P1 PASS |
| tilt, L = 1.0 | 298 / 298 / 292 | 37.69-40.15 mm | 128.33 mm | 12.04-14.10 mm | 19.42-21.93 mm | P1 PASS |
| bias, L = 0 | 298 / 298 / 293 | 33.36-35.52 mm | 1268.93 mm | 15.52-18.67 mm | 24.26-27.80 mm | P2 PASS |
| bias, L = 1.0 | 298 / 297 / 292 | 33.62-35.68 mm | 858.46 mm | 13.49-14.68 mm | 21.96-25.08 mm | P2 PASS |
| E2 mode, L = 0 | 297 / 296 / 292 | 25.97-28.06 mm | 110.93 mm | 48.20-53.41 mm | 62.65-66.01 mm | informational |
| E2 mode, L = 1.0 | 298 / 297 / 290 | 26.47-27.89 mm | 1035.64 mm | 32.41-35.82 mm | 66.06-73.85 mm | informational |
| tilt, b = 0.01, L = 1.0 | 298 / 296 / 292 | 38.38-39.88 mm | 1040.73 mm | 20.97-24.46 mm | 31.00-31.36 mm | informational |
| bias, b = 0.01, L = 1.0 | 298 / 295 / 293 | 33.70-36.19 mm | 149.12 mm | 16.90-20.19 mm | 26.57-27.69 mm | informational |
| tilt, L = 2.0 | 299 / 298 / 292 | 37.94-38.25 mm | 89.85 mm | 31.17-33.78 mm | 43.44-49.42 mm | informational |
| bias, L = 2.0 | 299 / 296 / 292 | 34.10-35.98 mm | 178.64 mm | 45.71-49.06 mm | 53.72-56.63 mm | informational |
| truth + 0.02 m (K1) | 299 / 298 / 293 | 22.00-22.17 mm | 33.89 mm | - | - | control |
| truth + 0.04 m | 299 / 298 / 291 | 43.93-44.33 mm | 71.22 mm | - | - | informational |
| truth + 0.06 m | 0 / 0 / 0 | 65.93-66.47 mm | 956.01 mm | - | - | informational |
| truth + 0.08 m (K2) | 0 / 0 / 0 | 87.87-88.70 mm | 1086.59 mm | - | - | control |
| tilt + 0.08 m (K3) | 0 / 0 / 0 | 100.95-103.00 mm | 1088.55 mm | - | - | control |

- After the recovery, the drone strays 171.55-294.58 mm from the setpoint over [arm + 2 s, 8) (p95), in every row
  including the truth-fed ones. That is the recovery itself, not the estimate.
- Some ok throws depart from p_ref by over 0.5 m at some instant (D worst up to 1268.93 mm), and still meet E9's
  settle line. Not separated: whether p_ref or the tested run took the long way.

**E9-sim-pos: PASS** (P1, P2).

**What it says.**
- The new line fails a constant feedback error of 6 cm or more (ok_pos 0) and passes 4 cm (291-299). The old line
  passes them all, down to an 8 cm offset (298 / 296 / 292).
- It does **not** separate the filters tried. E2 mode passes it too. E2 mode's D is the lowest of the three, 25.97-28.06
  mm against tilt mode's 37.49-40.31, though its estimate error at arming is about three times tilt mode's. So in these
  throws, the size of the estimate error early in the recovery is not what sets how far the drone departs.
- Not explained: why tilt and bias mode depart further than E2 mode.

**Predictions scored.**
- K0-K4 hold: hit.
- K1: hit. ok_pos equals the ok counts, and D p95 is 22.00-22.17 mm (said 20-25).
- K2:
  - ok_pos 0 at each delay: hit (said 0-5).
  - "E9's ok stays at 299 / 298 / 293": **miss** in the counts (298 / 296 / 292). The point holds: the old line passes
    it.
- K3, ok_pos 0-10: hit (0).
- P1 PASS: hit, ok_pos within the predicted ranges. D p95 10-30 mm: **miss** (37.49-40.31).
- P2 PASS: hit. D p95 within 20% of tilt mode's: hit (0.88-0.91x).
- E2 mode D p95 30-60 mm and failing the line: **miss**. It is 25.97-28.06 mm, and it passes (297 / 296 / 292 and
  298 / 297 / 290). The line does not separate it from tilt mode.
- At b = 0.01, tilt mode's D above bias mode's: hit (38.38-39.88 against 33.70-36.19).
- Runtime under 1 min: hit (48.9 s).

**What this does not show.** Everything the registration lists, and also:
- why E2 mode departs less than the newer filters;
- whether a line can be built in this protocol that separates filters whose errors are a few cm and transient.
  Constant offsets are separated; these filters are not.

**Session 31 (#50).** `bin/throw_pos`'s K0 now computes E2-sim-out's and E2-sim-bias's T rows (ok, |e| at arming p95)
at the commit it runs on, with `bin/pos_out`'s and `bin/pos_bias`'s harnesses (`sim::exp`, through `sim::refrows::E2Rows`),
instead of comparing with printed values. Its row list and `--diag`'s row loop moved out of `main` and `diag` unchanged.
At f9a1b7a and at f057df3 (both clean) it prints what it printed at 4e462a6, every line but the provenance line, with and without `--diag`.
No line or threshold changed.

## E9-sim-pos diagnostic (session 21; unregistered, written after the result was recorded, 24c72ae)

**Run.** `throw_pos --diag`.
- sha 719a87d, clean tree. It ended 2026-12-05T21:20:47Z, after 50.0 s.
- The forecast was committed first, at 8268709.
- No pass line. Domain as the result.
- At 719a87d, the registered output is identical to d47b49a's apart from provenance and elapsed time.

**Question.** Why does E2 mode depart less than tilt and bias mode? Rows at L = 0, ok throws only, p95, at
50 / 100 / 150 ms.

| row | D | D over [arm, arm + 2 s) | D over [arm + 2 s, 8) | max \|e\| over [2, 8) s |
|---|---|---|---|---|
| tilt mode | 38.60 / 40.31 / 37.49 mm | 17.56 / 18.08 / 16.86 mm | 37.65 / 38.77 / 37.49 mm | 4.22 / 4.55 / 4.19 mm |
| bias mode | 34.31 / 35.52 / 33.36 mm | 16.39 / 16.91 / 16.46 mm | 33.86 / 34.65 / 33.36 mm | 4.02 / 4.06 / 3.97 mm |
| E2 mode | 25.97 / 28.06 / 26.61 mm | 18.56 / 16.61 / 13.40 mm | 25.67 / 26.99 / 26.33 mm | 2.14 / 2.17 / 2.19 mm |
| tilt mode, q_a 0.01 | 28.30 / 28.34 / 27.69 mm | 19.67 / 17.40 / 14.25 mm | 27.56 / 27.14 / 27.24 mm | 2.35 / 2.41 / 2.42 mm |

**What it says.**
- In every filter, most of D comes after the first 2 s. Over the first 2 s the filters are alike (13.40-19.67 mm).
- Over [2, 8) s, tilt and bias mode's estimate error is about twice E2 mode's.
- With E2 mode's q_a, tilt mode's D drops to within 9% of E2 mode's (1.01-1.09x).
- So the gap is consistent with the newer filters' q_a of 1e-4. A low q_a trusts dead reckoning more, so a late error
  decays more slowly.
- Not shown: why a late estimate error of 2-5 mm moves the true path by 25-40 mm. The window [arm + 2 s, 8) includes
  the tail of the recovery, where the drone is still 17-29 cm from the setpoint (p95) and moving.
- Not tested: q_a 0.01 in tilt mode's outage rows. E2-sim-out's A1 row gave 45.76 / 42.21 mm there, against 19.31 /
  31.39 mm at 1e-4, so q_a trades throws against outages.

## E2-sim-qa registration (session 23, #58; committed before any E2-sim-qa code or run)

**Question (#58).** In E9-sim-pos's throws, the newer filters depart further from p_ref than E2 mode:
- D p95 at L = 0 is 37.49-40.31 mm in tilt mode and 33.36-35.52 mm in bias mode, against 25.97-28.06 mm in E2 mode.
- Session 21's diagnostic put tilt mode at E2 mode's q_a (0.01) at 27.69-28.34 mm.
- But q_a 1e-4 is what made the outage rows good. Tilt mode's 1 s outage cost 19.31 / 31.39 mm (hover / circle) at
  1e-4, and 45.76 / 42.21 mm at 0.01 (E2-sim-out's A1).

Does one q_a, or a q_a that changes after release, bring the newer filters' throw departure down to E2 mode's while
keeping E2-sim's, E2-sim-out's, E2-sim-bias's and E9-sim-pos's lines?

**Domain.** As in E2-sim-out, E2-sim-bias and E9-sim-pos.
- Closed loop is estimated-state sim. Open-loop rows, p_ref and the controls fly the position controller on the truth,
  with the attitude still estimated.
- IMU-, Lighthouse- and hand-model sim. Every number is PLACEHOLDER, q_a and the schedule's thresholds included.

**Candidates.** Each runs in tilt mode and in bias mode. Nothing else in either filter changes: q_theta, q_b, sigma
and the start sd are as registered. E2 mode (E2-sim's filter at q_a 0.01) does not change; it is the reference.
- **One q_a**: 3e-4, 1e-3, 3e-3 and 1e-2 m^2/s^3, everywhere (H, C, before release and in flight). These are
  half-decade steps from the registered 1e-4 to E2 mode's 0.01.
- **S, q_a by flight phase**:
  - 1e-4 in H and C and before release, as registered.
  - 0.01 from release.
  - From the end of the throw window (arm + 2 s), at each position-controller update: if |p_hat - p_des| < 0.10 m and
    |v_hat| < 0.10 m/s, q_a goes back to 1e-4 for the rest of the flight.
  - Why arm + 2 s: that is where tilt and bias mode stop using Mahony's accelerometer.
  - Why 0.10 m: E1's hover line. The 0.10 m/s is my choice (PLACEHOLDER).
  - S uses only onboard quantities. It is a small `murmur-core` type, so the firmware would run the same code.
- **Base**: 1e-4, the registered value, run as a control (K0).
- A change of q_a in flight changes only the process noise added from then on. The state and covariance carry over.

**Pass lines.** Per candidate and per filter: a candidate passes for a filter only if every line of that filter does.
- Tilt mode:
  - **R1-R4**: E2-sim's L1-L4.
  - **O1, O2, O3**: E2-sim-out's: H and C at L = 0.25, 0.5 and 1.0; T at L = 0, 0.3, 0.5 and 1.0. p_ref for H and C
    is the candidate's own no-outage run.
  - **P1**: E9-sim-pos's, at L = 0 and 1.0.
  - **N1 (new)**: at L = 0 and L = 1.0 and each delay, D p95 over ok throws <= 1.10 x E2 mode's D p95 at the same delay
    and L, in the same run.
- Bias mode: R1-R4; O1-O3 (E2-sim-bias's, zero bias); B1 and B2 (E2-sim-bias's); P2; N1.
- **Why 1.10.** In session 21 one filter's D p95 spread by 1.065-1.080x across the three delays (bias, tilt and E2
  mode). 10% is just above that spread.
  - Chosen knowing the session 21 diagnostic. Tilt mode at 0.01 gave 1.0897 / 1.0100 / 1.0406 x E2 mode's at L = 0.
  - So N1's outcome for that one cell (tilt, 1e-2, L = 0) is already known: it passes, with 0.27 mm to spare at 50 ms.
    The other cells are not.
- Every recorded line and verdict stays as it is. These lines apply to the candidates only.

**Reading, fixed now.**
- For each filter:
  - if any one-q_a candidate passes, one q_a serves both. I put the smallest passing value to Scott, because outages
    favour a low q_a;
  - else, if S passes, a q_a that changes after release serves both, and one q_a does not;
  - else neither does, and the result reports the trade.
- Nothing is adopted in this session. `TiltPosParams::default()` and `BiasPosParams::default()` stay at 1e-4, and the
  registered binaries set q_a themselves. Adoption is Scott's decision.

**Controls.** If any fails, the run exits 2 and prints no line.
- **K0**: the new binary reproduces these printed numbers, to the printed 0.01 mm.
  - Base, tilt mode (E2-sim-out):
    - RMS_e worst 0.61 mm in R1-R4, and R3's track RMS 4.04 mm;
    - worst max |e| at L = 1.0, 19.31 mm (H) and 31.39 mm (C), with departures of 22.41 and 35.49 mm;
    - T: ok 299 / 298 / 293 at every registered L, and |e| at arming p95 13.53 / 14.79 / 16.31 mm at L = 0.
  - Base, bias mode (E2-sim-bias): worst max |e| at L = 1.0 of 20.75 / 37.72 mm at b = 0, and 20.79 / 38.13 mm at
    b = 0.01.
  - D p95 at L = 0 and 50 / 100 / 150 ms (E9-sim-pos): tilt 38.60 / 40.31 / 37.49, bias 34.31 / 35.52 / 33.36 and
    E2 mode 25.97 / 28.06 / 26.61 mm.
  - One q_a 1e-2, tilt mode:
    - worst max |e| at L = 1.0, 45.76 / 42.21 mm (E2-sim-out's A1);
    - D p95 at L = 0, 28.30 / 28.34 / 27.69 mm (E9-sim-pos diagnostic).
- **K1**, N1 can fail: base fails N1 in both filters at L = 0, at every delay.
- **K2**: S's H and C runs are bit-equal to base's, in every row and seed (S acts only in throws). S's closed-loop
  throws differ from base's in every throw at 100 ms, L = 0.
- **K3**, S's switch is exercised: at L = 0, in each delay, q_a goes back to 1e-4 before 8 s in at least 1 throw.
  Otherwise S is one q_a in flight.

**Informational rows (no line).**
- H and C at L = 2.0, every candidate and filter.
- At L = 0, every candidate and filter, and E2 mode:
  - p95 over ok throws of D over [arm, arm + 2 s) and over [arm + 2 s, 8);
  - p95 over all throws of max |e| and max |v_hat - v| over [arm + 2 s, 8).
- S: the share of throws that switch back, and the median and p95 switch time.

**Predictions (scored in the result).**
- K0-K3 hold.
- Every candidate passes R1-R4, O1-O3 and P1 / P2 in both filters. RMS_e worst under 1.5 mm in R1-R4.
- Every T cell's ok counts are within 2 of 299 / 298 / 293.
- Tilt mode, worst max |e| at L = 1.0 (H / C):
  - 3e-4: 19-24 / 31-35 mm;
  - 1e-3: 22-29 / 32-37 mm;
  - 3e-3: 28-37 / 34-40 mm;
  - 1e-2: K0's 45.76 / 42.21 mm.
- Bias mode, B2 (under 50 mm at b = 0.01 and L = 1.0): passes at 3e-4, 1e-3 and 3e-3. At 1e-2 it is 47-55 mm in at
  least one of H and C, and fails (55%).
- D p95 at L = 0 falls as q_a rises, in both filters.
- N1:
  - Tilt mode fails at 3e-4 and 1e-3. At 3e-3 it is within 5% of the line. It passes at 1e-2, L = 1.0 as well.
  - Bias mode passes from 3e-3 up.
- S: D p95 within 5% of 1e-2's at each delay, in both filters. N1 passes in both.
- So the reading I expect: one q_a serves both in each filter, 3e-3 or 1e-2 in tilt mode and 3e-3 in bias mode.
- Mechanism: at base, max |v_hat - v| over [arm + 2 s, 8) p95 is at least 1.5x E2 mode's, and it falls with q_a, as D
  does.
- Runtime under 5 min.

**What this will not show.**
- Hardware, a real IMU's noise or its accelerometer bias, or what q_a a real airframe needs.
- Why q_a has this effect, beyond the velocity-error column.
- An outage in flight after a throw. The throws' only outages are the hand cover and the 0.3 s dropout.
- Other schedules or thresholds, or a q_a per axis.
- Whether 10% is the right closeness to E2 mode.

## E2-sim-qa result (session 23; registration above unchanged)

**Run.** `bin/pos_qa`, one run.
- sha 63788ed, clean tree, rustc 1.99.1, release build.
- 2026-12-06T20:33:22Z to 20:36:10Z, 167.6 s, exit 0.
- Order: registration 4cc2241; code fdbaff9 and 42d7a1f; mutant predictions c845fc4; a test added at 63788ed; then
  this run.
- Domain as registered: closed loop estimated-state sim; open-loop rows, p_ref and controls fly the position controller
  on the truth. IMU-, Lighthouse- and hand-model sim, every number PLACEHOLDER.

**Controls.** All held.
- K0: all 24 printed numbers reproduced, to the printed 0.01 mm. These are E2-sim-out's base rows, E2-sim-bias's,
  E9-sim-pos's D p95 for all three filters, and tilt mode at 1e-2 (A1 and the session 21 diagnostic).
- K1: base fails N1 in both filters at every delay.
- K2: S's H and C rows are bit-equal to base's (48 of 48 rows). S's throws differ from base's in 300 of 300, in both
  filters.
- K3: S switched back to 1e-4 in 300 of 300 throws at every delay, in both filters.

**Rows.** H and C are the worst max |e| over [12, 14) at L = 1.0, zero bias. B2 is the same at b = 0.01. D p95 is over
ok throws, at 50-150 ms.

| filter | candidate | H / C, L = 1.0 | B2 H / C | D p95, L = 0 | D p95, L = 1.0 | lowest ok_pos | verdict |
|---|---|---|---|---|---|---|---|
| tilt | base (1e-4) | 19.31 / 31.39 mm | - | 37.49-40.31 mm | 37.69-40.15 mm | 292 | not PASS (N1) |
| tilt | 3e-4 | 24.29 / 25.50 mm | - | 37.80-40.47 mm | 38.63-39.96 mm | 291 | not PASS (N1) |
| tilt | 1e-3 | 31.11 / 29.75 mm | - | 36.58-38.23 mm | 36.50-38.19 mm | 292 | not PASS (N1) |
| tilt | 3e-3 | 39.51 / 37.22 mm | - | 32.31-35.00 mm | 32.03-36.69 mm | 293 | not PASS (N1) |
| tilt | 1e-2 | 45.76 / 42.21 mm | - | 27.69-28.34 mm | 27.34-29.17 mm | 291 | **PASS** (18 of 18 lines) |
| tilt | S | 19.31 / 31.39 mm | - | 54.85-73.28 mm | 55.11-71.09 mm | 277 | not PASS (P1, N1) |
| bias | base (1e-4) | 20.75 / 37.72 mm | 20.79 / 38.13 mm | 33.36-35.52 mm | 33.62-35.68 mm | 292 | not PASS (N1) |
| bias | 3e-4 | 24.16 / 32.57 mm | 24.19 / 33.17 mm | 32.80-34.97 mm | 32.47-34.31 mm | 292 | not PASS (N1) |
| bias | 1e-3 | 30.28 / 30.09 mm | 30.30 / 30.44 mm | 30.54-31.94 mm | 30.29-32.64 mm | 292 | not PASS (N1) |
| bias | 3e-3 | 37.77 / 36.50 mm | 37.70 / 36.94 mm | 26.49-27.47 mm | 26.03-28.16 mm | 293 | **PASS** (38 of 38 lines) |
| bias | 1e-2 | 56.42 / 41.97 mm | 54.75 / 42.18 mm | 23.17-24.35 mm | 21.67-22.17 mm | 293 | not PASS (B2 H) |
| bias | S | 20.75 / 37.72 mm | 20.79 / 38.13 mm | 31.32-38.71 mm | 33.67-39.98 mm | 281 | not PASS (P2, N1) |
| E2 mode | (0.01, the reference) | - | - | 25.97-28.06 mm | 26.47-27.89 mm | 290 | - |

- Every candidate passes R1-R4, O1, O2, O3 and B1 in both filters. The worst RMS_e in R1-R4 is 0.95 mm. Every T cell's
  E9 ok count is within 2 of 299 / 298 / 293; bias mode's S is the only row off them (296 at 100 ms, 292 at 150 ms).
- Of the 336 candidate lines, 313 PASS and 23 FAIL. None is VOID.
- N1's thresholds, 1.10 x E2 mode's D p95: 28.57 / 30.86 / 29.27 mm at L = 0, and 29.11 / 30.68 / 29.90 mm at L = 1.0.
  Tilt mode at 3e-3 misses by 10-18% (33.59, 35.00, 32.31 mm at L = 0). Bias mode at 1e-2 departs less than E2 mode.

**Informational, at L = 0, p95 at 50 / 100 / 150 ms.**
- S switches back early: the median is 2.00 s after arming, the first instant the rule allows, in both filters at every
  delay. The p95 is 4.40-5.44 s in tilt mode and 3.05-4.00 s in bias mode.
  - Early in the flight S departs the least of any row (D over [arm, arm + 2 s): 8.40-10.92 mm tilt, 7.85-10.42 mm bias).
  - After the switch it departs the most (over [arm + 2 s, 8): 49.10-73.28 mm tilt, 30.04-37.72 mm bias).
- The velocity column does not track D.
  - max |v_hat - v| over [arm + 2 s, 8) is 60.17 / 60.22 / 62.57 mm/s for tilt mode at base, and 57.77 / 60.04 /
    60.91 for E2 mode (0.92-1.04x across both newer filters).
  - In tilt mode it goes 60.17-62.57 (base), 50.22-51.83 (1e-3) and 61.04-62.42 mm/s (1e-2), while D falls throughout.
  - The position error over [arm + 2 s, 8) does fall with q_a in tilt mode: 4.10-4.38 mm at base, 2.35-2.42 at 1e-2.

**E2-sim-qa, by the registered reading:**
- **Tilt mode: one q_a serves both, and the smallest passing value is 1e-2.** The 1 s outage then costs 45.76 / 42.21 mm,
  against 19.31 / 31.39 at 1e-4.
- **Bias mode: one q_a serves both, and the smallest passing value is 3e-3.**
  - The outage costs 37.77 / 36.50 mm at b = 0 (base: 20.75 / 37.72), and B2 is 37.70 / 36.94 mm (base: 20.79 / 38.13).
  - 1e-2 fails B2 in hover, at 54.75 mm.
- S serves neither. Raising q_a from release and dropping it on recovery departs further than never raising it.
- Nothing is adopted. The defaults stay at 1e-4. Adopting 1e-2 (tilt) or 3e-3 (bias) is Scott's decision.

**What it says.**
- #58's gap is q_a, in both filters. At the passing values D p95 is within 10% of E2 mode's, or below it. The trade is
  in the hover outage, which costs 1.8-2.4x as much; the circle's costs 0.97-1.34x.
- A q_a that changes after release, in this form, is worse than either constant. Not separated: whether the drop itself
  (a step in the filter's gain while the drone still moves) or the switch rule's timing causes it.
- Not explained: why q_a moves D. It is not the velocity error's p95, which stays about flat while tilt mode's D falls by 26-30%.

**Predictions scored.**
- K0-K3 hold: hit.
- Every candidate passes R1-R4, O1-O3 and P1 / P2: **miss**. S fails P1 (ok_pos down to 277) and P2 (down to 281). R
  RMS_e under 1.5 mm: hit (0.95).
- T ok counts within 2 of 299 / 298 / 293: hit.
- Tilt mode outages at L = 1.0, H / C:
  - 3e-4, said 19-24 / 31-35: **miss** both (24.29 / 25.50; the circle improved);
  - 1e-3, said 22-29 / 32-37: **miss** both (31.11 / 29.75);
  - 3e-3, said 28-37 / 34-40: H **miss** (39.51), C hit (37.22).
  - The hover cost rises faster than I modelled, and the circle's does not rise until 3e-3.
- Bias mode B2 passes at 3e-4, 1e-3 and 3e-3: hit. At 1e-2, 47-55 mm and fails (55%): hit (54.75 mm in H).
- D p95 falls as q_a rises: bias mode hit. Tilt mode **miss** at the first step (3e-4 is 0.16-0.46 mm above base at
  L = 0), then falls.
- N1:
  - tilt fails at 3e-4 and 1e-3: hit. "At 3e-3 within 5% of the line": **miss** (10-18% over). Passes at 1e-2,
    L = 1.0 too: hit.
  - bias passes from 3e-3 up: hit.
- S within 5% of 1e-2 and passing N1: **miss**. It is the worst row, at 1.97-2.59x 1e-2's D in tilt mode.
- The expected reading (tilt 3e-3 or 1e-2, bias 3e-3): hit, at 1e-2 and 3e-3.
- Mechanism, the velocity error at least 1.5x E2 mode's and falling with q_a: **miss** on both counts.
- Runtime under 5 min: hit (167.6 s).

**What this does not show.** Everything the registration lists, and also:
- why q_a moves D, or why S makes it worse;
- whether a q_a between 3e-3 and 1e-2 serves tilt mode;
- any other schedule, such as a gradual return or a later switch;
- an outage during a throw's recovery at the raised q_a.

**After the result: bias mode's 3e-3 is held (Scott, 2026-12-06; #58, #65).** Scott asked to adopt bias mode at
3e-3. Before that, an unregistered probe ran (estimated-state sim, one seed): `bias_out.rs`'s still, biased drone with
q_a passed in, at b34cd08 with one untracked probe file. It found a cost these lines do not measure.
- After 20 s, the tilt-estimate error is 2.043 / 2.184 mrad at headings 2.5 / 1.6 rad and q_a 3e-3, against 0.488 / 0.598 at 1e-4.
- The gyro-bias estimate error is 0.263 / 0.238 mrad/s, against 0.035 / 0.017.
- At 3e-3 the inherited test's tilt line (`t < 2e-3`) fails.
- `Default` can't move in any case: `with_no_bias_uncertainty_bias_mode_is_tilt_mode` holds bias mode and tilt mode to
  one q_a.

Scott chose to hold. Both filters stay at 1e-4, and no code changed.

**Session 31 (#50).** `bin/pos_qa`'s K0 (24 cells) now computes its references at the commit it runs on: E2-sim-out's,
E2-sim-bias's and E9-sim-pos's rows and one `throw_pos --diag` row, each with its binary's harness (`sim::exp`, through
`sim::refrows::E2Rows`), instead of comparing with printed values (three of which session 27 repointed by hand). At
f9a1b7a and at f057df3 (both clean) it prints what it printed at 4e462a6, every line but the provenance line. No line or threshold changed.

**Session 32.** One K0 cell is an unregistered tripwire, not a registered row: tilt mode at q_a 0.01, T, L = 0, D p95.
Its reference is `throw_pos --diag`'s D4 row, E9-sim-pos's unregistered diagnostic (session 21, 719a87d). It was
pinned at 42d7a1f as 28.30 / 28.34 / 27.69 mm and is recomputed since session 31. A mismatch there means this binary's
tilt-mode throws no longer match that diagnostic's, not that a registered result moved. Comment and doc only.

## E2-sim-bias-lo registration (session 24, #55; committed before any E2-sim-bias-lo code or run)

**Question (#55).** Two open questions from E2-sim-bias, and nothing is adopted either way.
1. **The floor.** Bias mode's x-y bias-estimate error at 12 s is 1.175-1.31 mrad/s in every row, zero bias included
   (1.244 mrad/s in H and 1.194 in C at b = 0). Why?
2. **The crossover.** At zero bias, bias mode's 1 s outage costs more than tilt mode's: 20.75 / 37.72 mm against
   19.31 / 31.39 mm (H / C). At 2 s it is 82.08 / 121.76 against 65.92 / 86.73 mm. From b = 0.005 rad/s up, bias mode
   is better. Where between 0 and 0.005, or above it at L = 2, does bias mode start to beat tilt mode, in H and C?

Whether bias mode replaces tilt mode is Scott's decision. This experiment informs it.

**Domain.** As in E2-sim-bias:
- closed loop estimated-state sim;
- IMU-, Lighthouse- and hand-model sim;
- every number PLACEHOLDER.

The still-drone line S1 is a hand-made unit case: no gyro or accelerometer noise, sweep noise only.

**What the physics suggests (before any run).**
- At 12 s the error is the same at b = 0 and at b = 0.05 rad/s. So it is not what is left of the start error: a
  50 mrad/s start error would still show.
- The sim's gyro noise is white, sd 0.05 rad/s per 1 ms step. Its PSD is 0.05^2 x 0.001 = 2.5e-6 rad^2/s, PLACEHOLDER.
  - To the filter, gyro noise and a bias look alike: both turn the attitude estimate.
  - A filter that starts with a wide bias prior (0.02 rad/s) and sees the tilt well would put the mean tilt rate since
    the start into its bias estimate.
  - That mean of white noise over t seconds has sd sqrt(2.5e-6 / t) per axis: 0.46 mrad/s at 12 s.
  - The worst of 20 seeds of a two-axis norm is about 2.6 sd, so about 1.2 mrad/s. That is the size seen.
  - This model (H1) says the floor:
    - falls as 1 / sqrt(t), and is not steady at 12 s (the filter's time constant, sqrt(q_theta / q_b) = 32 s, is
      longer than the flight so far);
    - hardly depends on q_b or the start sd at 12 s;
    - goes away without gyro noise. The accelerometer's white noise, PSD 2.5e-6 (m/s^2)^2/s, confounds the bias far
      less: it is two integrations further from it.
- If H1 holds, bias mode at b = 0 behaves in an outage like tilt mode carrying a bias of its own estimate error, so the
  crossover sits near that error's size.
  - Tilt mode's L = 1.0 rows fit sqrt(e0^2 + (k b)^2) with k about 4.8 mm per mrad/s in H (4.7-4.9 from the b = 0.005,
    0.01, 0.02 rows).
  - That puts H's crossover near 1.6 mrad/s.
  - In C, k is 5.0-7.0, which puts it near 3-4 mrad/s.

**Rows (bias directions: the i-th draw of Rng(7) for seed i, as E2-sim-bias; 20 seeds; outage [12, 12 + L)).**
- **G, the crossover grid.**
  - Tilt mode and bias mode, E2-sim-bias's registered parameters, closed H and C.
  - L = 1.0 and 2.0.
  - b = 0, 0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.005, 0.0075 and 0.01 rad/s.
  - The metric is E2-sim-bias's: worst max |e| over [12, 13 + L) over 20 seeds. Also printed: how many of the 20 seeds
    have bias mode's max |e| below tilt mode's.
- **V, the floor.** b = 0, closed H and C, no outage, L = 1.0 and L = 2.0.
  - V0: as registered.
  - V1: gyro noise 0.
  - V2: accelerometer noise 0.
  - V3: both 0.
  - V0-V3 run in both filters. The noise switches set `Scenario::gyro_noise` and `ImuParams::accel_noise`; every draw
    is still taken, so no other stream shifts.
  - V4: bias mode with q_b 1e-10, 1/100 of the registered 1e-8.
  - V5: bias mode with a bias start sd of 0.006 rad/s, about E9-sim-cal's worst residual (0.0056).
  - V4 and V5 are diagnostics, not candidates. Each also runs b = 0.01, L = 1.0, as B2's row (informational).
  - Printed per V row, from the no-outage runs:
    - the x-y bias-estimate error (Mahony's bias after the resets, minus the truth) at 6, 12 and 20 s, worst and RMS
      over seeds;
    - the filter's own x-y bias sd, sqrt(P_bx + P_by), at 12 s, as the RMS over seeds;
    - the zero-bias outage cost at L = 1.0 and 2.0 (bias mode's worst max |e| minus tilt mode's in the same noise
      variant). For V4 and V5 it is against V0's tilt mode.
- **S1 rows.** `bias_out.rs`'s still drone, at headings 2.5 and 1.6 rad and 20 s, in bias mode with V0's, V4's and V5's
  parameters. It is copied into the binary with the parameters passed in. Gyro bias (0.015, -0.01, 0) rad/s, Lighthouse
  seed 2000.

**Pass line (one).**
- **S1**: at both headings, the x-y bias-estimate error is under 1e-3 rad/s and the tilt error under 2e-3 rad after 20 s.
  - These are the inherited test's thresholds (`the_bias_states_find_a_body_frame_gyro_bias_at_two_headings`).
  - It applies to every bias-mode parameter set run here: V0, V4 and V5.
  - Why: #65. An at-rest cost that the registered lines did not measure caught a q_a recommendation, so it is a line
    here.

The two questions are answered by the reading rules below, not by a pass line.

**Reading rules (registered now).**
- **Crossover**, per scenario and L:
  - b* is the smallest grid b at which bias mode's worst max |e| is at or below tilt mode's, and stays so at every
    larger grid b. It is reported as the bracket (previous grid b, b*].
  - If bias mode wins at no grid b, the answer is "above 0.01".
  - If the order flips back after a win, the answer is "not single", with every flip printed.
- **Floor:**
  - "Gyro noise averaged since the start" (H1) if all three hold:
    - V1's worst x-y error at 12 s is at most 1/3 of V0's in H and in C;
    - V2's is within +/-25% of V0's;
    - V0's worst at 20 s is below its worst at 12 s, in H and C.
  - "Accelerometer noise" if V2's is at most 1/3 of V0's in H and in C.
  - "Both combined" if neither alone reaches 1/3 and V3 does.
  - "Not the IMU's white noise" if V3 is above 1/3.
- **The zero-bias cost follows the floor** if, with the floor's source switched off, H's cost at L = 2.0 is at most 1/3
  of V0's.
- **Recommendation to Scott** (decided unless he objects), on L = 1.0 and 2.0, H and C. The comparison is E9-sim-cal
  A's residual after calibration: p50 0.0023, p95 0.0044, max 0.0056 rad/s.
  - If every crossover bracket's top is at or below the p50 (0.0023), I'll recommend bias mode for a calibrated drone.
  - If any bracket's bottom is at or above the p95 (0.0044), I'll recommend tilt mode.
  - Otherwise I'll recommend neither and say what would decide it.
  - That residual is a three-axis norm and only x-y matters here, so the comparison leans towards tilt mode.

**Controls.** If any fails, the run exits 2 and prints no reading.
- **K0**: G's and V0's rows reproduce E2-sim-bias's printed numbers to the printed digits:
  - bias / tilt mode at L = 1.0, b = 0: 20.75 / 19.31 mm (H) and 37.72 / 31.39 (C);
  - b = 0.005: 20.77 / 30.99 and 37.93 / 47.02;
  - b = 0.01: 20.79 / 52.70 and 38.13 / 62.66;
  - L = 2.0, b = 0: 82.08 / 65.92 and 121.76 / 86.73;
  - bias mode's x-y error at 12 s, b = 0: 1.244 (H) and 1.194 mrad/s (C).

  S1 at V0 reproduces #65's printed probe: 0.000035 rad/s / 0.000488 rad at 2.5, and 0.000017 / 0.000598 at 1.6.
- **K1**: V1, V2 and V3 each differ from V0 in every seed's trace, in H and C, in both filters. V0 run through the
  variant code path is bit-equal to the unmodified E2 case.
- **K2**: the printed filter bias sd at the first trace sample is within 1% of sqrt(2) x the start sd: 0.028284 rad/s in
  V0, 0.008485 in V5. Tilt mode prints none.

**Predictions (scored in the result).**
- K0-K2 hold. S1 passes for V0 (a control in effect), V4 (85%) and V5 (85%).
- Floor:
  - V1 at most 1/3 of V0 in H and C (75%). V2 within +/-25% (70%). So the reading is H1 (65%).
  - V0's worst at 20 s over 12 s is 0.65-0.90, and at 6 s over 12 s 1.15-1.7, in H and C (55%).
  - The filter's sd over the actual RMS at 12 s is 1.5-3.0 (55%). The filter's q_theta, 1e-5, is 4x the sim's gyro PSD.
  - V4 within +/-20% of V0 at 12 s (60%). V5 within +/-10% (60%).
  - B2's row for V4 and V5: under 50 mm in H and C (80%).
  - The zero-bias cost follows the floor (60%).
- Crossover:
  - H, L = 1.0: (0.001, 0.002] (60%). C, L = 1.0: (0.002, 0.004] (55%).
  - H, L = 2.0: (0.001, 0.003] (50%). C, L = 2.0: (0.002, 0.005] (45%).
  - Single in every case (80%).
  - Bias mode's worst stays within 1 mm of its b = 0 value up to b = 0.01 at L = 1.0 (85%), and within 5 mm at
    L = 2.0 (60%).
- Recommendation: "neither" (50%), "bias mode" (35%), "tilt mode" (15%).
- Runtime under 2 min (70%).

**What this will not show.**
- Hardware, or a real IMU's noise. The gyro's 0.05 rad/s per step is PLACEHOLDER, and under H1 the floor scales with it.
- A bias that drifts (temperature, time): every bias here is constant, so q_b's random walk is never exercised.
- Outages at other times than 12 s. Under H1 the floor falls with flight time, and only 6, 12 and 20 s are printed.
- Sweep noise as a source (not switched off), accelerometer bias, heading as a state.
- Throws. No parameter changes, so E9-sim-pos's and E2-sim-qa's rows stand as recorded.
- The 11-state filter's MCU cost.

**Amendments.** Dated and reasoned, with the old and new text and whether any data was seen. A line is never loosened.

## E2-sim-bias-lo result (session 24; registration above unchanged)

**Run.** `bin/pos_bias_lo`, one run.
- sha 10c98a8, clean tree, rustc 1.99.1, release build.
- 2026-12-07T05:31:57Z to 05:32:02Z, 5.2 s, exit 0.
- Order: registration 6d5230c; code 927da8c and 59b8c6c; mutant predictions 08d7b52; a test added at 10c98a8 after M2
  survived; then this run.
- Domain as registered: closed loop estimated-state sim; IMU-, Lighthouse- and hand-model sim, every number
  PLACEHOLDER. S1 is a hand-made still drone.
- 140 rows x 20 seeds, no kills.

**Controls.** All held.
- K0: E2-sim-bias's 16 printed outage numbers reproduced, and its bias errors at 12 s (1.244 / 1.194 mrad/s, from its
  L = 1.0 rows). #65's still-drone probe reproduced: 0.000035 / 0.000488 at 2.5 rad, 0.000017 / 0.000598 at 1.6.
- K1: V0 through the variant path is bit-equal to the plain E2 case, 20 of 20, in H and C and both filters. V1, V2 and
  V3 each differ from V0 in 20 of 20.
- K2: the filter's bias sd at the first sample is sqrt(2) x the start sd to 1e-5 (0.028284 in V0, 0.008485 in V5).
  Tilt mode prints none.

**G, the crossover.** Worst max |e| over [12, 13 + L) over 20 seeds, mm, bias mode / tilt mode. The last column
counts the seeds with bias mode below tilt mode.

| b (rad/s) | H, L = 1.0 | C, L = 1.0 | H, L = 2.0 | C, L = 2.0 |
|---|---|---|---|---|
| 0 | 20.75 / 19.31 (12) | 37.72 / 31.39 (14) | 82.08 / 65.92 (10) | 121.76 / 86.73 (11) |
| 0.0005 | 20.75 / 18.43 (10) | 37.74 / 32.95 (12) | 82.09 / 61.98 (11) | 121.89 / 97.07 (12) |
| 0.001 | 20.75 / 18.31 (12) | 37.76 / 34.52 (12) | 82.10 / 69.09 (11) | 122.01 / 107.66 (14) |
| 0.0015 | 20.76 / 19.65 (12) | 37.78 / 36.07 (12) | 82.13 / 79.95 (14) | 122.13 / 118.34 (15) |
| 0.002 | 20.76 / 21.00 (13) | 37.80 / 37.64 (13) | 82.13 / 91.02 (17) | 122.26 / 129.14 (15) |
| 0.003 | 20.76 / 23.71 (13) | 37.84 / 40.77 (14) | 82.16 / 113.37 (17) | 122.52 / 150.95 (18) |
| 0.004 | 20.77 / 26.67 (16) | 37.89 / 43.89 (16) | 82.19 / 135.88 (17) | 122.79 / 172.96 (19) |
| 0.005 | 20.77 / 30.99 (17) | 37.93 / 47.02 (18) | 82.22 / 158.47 (17) | 123.05 / 195.08 (19) |
| 0.0075 | 20.78 / 41.83 (17) | 38.03 / 54.84 (20) | 82.28 / 215.14 (19) | 123.68 / 250.74 (20) |
| 0.01 | 20.79 / 52.70 (18) | 38.13 / 62.66 (20) | 82.36 / 271.96 (19) | 124.33 / 306.63 (20) |

**V, the floor.** b = 0, closed loop. The x-y bias error comes from the no-outage runs, worst / RMS over seeds,
mrad/s. "20 s" is the last sample, 19.99 s. The sd is the filter's own sqrt(P_bx + P_by) at 12 s, RMS over seeds,
then its ratio to the actual RMS. The cost is the zero-bias outage cost, mm: bias mode's worst minus tilt mode's in the
same noise variant (V0's tilt mode for V4 and V5).

| row | 6 s | 12 s | 20 s | filter sd at 12 s (ratio) | cost L = 1.0 / 2.0 |
|---|---|---|---|---|---|
| H V0 | 1.651 / 0.879 | 1.234 / 0.626 | 0.849 / 0.543 | 1.367 (2.18) | +1.44 / +16.16 |
| H V1, no gyro noise | 0.573 / 0.320 | 0.332 / 0.152 | 0.146 / 0.087 | 1.367 (9.00) | +0.33 / +1.78 |
| H V2, no accel noise | 1.633 / 0.881 | 1.203 / 0.624 | 0.855 / 0.541 | 1.367 (2.19) | -0.42 / +17.47 |
| H V3, neither | 0.600 / 0.310 | 0.358 / 0.148 | 0.132 / 0.082 | 1.367 (9.22) | +1.12 / +6.16 |
| H V4, q_b 1e-10 | 1.653 / 0.879 | 1.234 / 0.627 | 0.833 / 0.537 | 1.337 (2.13) | +1.42 / +16.08 |
| H V5, start sd 0.006 | 1.571 / 0.838 | 1.207 / 0.613 | 0.839 / 0.536 | 1.353 (2.21) | +1.34 / +15.59 |
| C V0 | 1.480 / 0.855 | 1.175 / 0.621 | 0.935 / 0.593 | 1.380 (2.22) | +6.33 / +35.03 |
| C V1, no gyro noise | 0.737 / 0.402 | 0.444 / 0.208 | 0.266 / 0.128 | 1.380 (6.63) | +2.08 / +12.36 |
| C V2, no accel noise | 1.537 / 0.859 | 1.138 / 0.616 | 0.936 / 0.592 | 1.380 (2.24) | +5.86 / +23.67 |
| C V3, neither | 0.777 / 0.399 | 0.461 / 0.203 | 0.274 / 0.128 | 1.380 (6.80) | +1.76 / +4.87 |
| C V4, q_b 1e-10 | 1.489 / 0.856 | 1.170 / 0.623 | 0.906 / 0.585 | 1.350 (2.17) | +6.28 / +34.82 |
| C V5, start sd 0.006 | 1.425 / 0.813 | 1.137 / 0.605 | 0.924 / 0.586 | 1.365 (2.26) | +5.61 / +30.39 |

- The worst at 12 s, as a ratio to V0's:
  - H: V1 0.269, V2 0.975, V3 0.290, V4 1.000, V5 0.978.
  - C: V1 0.378, V2 0.968, V3 0.392, V4 0.995, V5 0.967.
- V0's worst at 20 s over 12 s: 0.688 (H), 0.795 (C).
- B2's row (b = 0.01, L = 1.0, informational): V4 20.77 / 38.08 mm, V5 21.26 / 39.94 mm (H / C).

**S1.** x-y bias error (rad/s) / tilt error (rad) after 20 s, at headings 2.5 / 1.6 rad.
- V0: 0.000035 / 0.000488 and 0.000017 / 0.000598.
- V4: 0.000039 / 0.000488 and 0.000023 / 0.000598.
- V5: 0.000231 / 0.000345 and 0.000219 / 0.000598.

**E2-sim-bias-lo S1: PASS** (V0, V4, V5).

**By the registered readings:**
- **Crossover**, every one single:
  - H, L = 1.0: (0.0015, 0.002].
  - H, L = 2.0: (0.0015, 0.002].
  - C, L = 1.0: (0.002, 0.003].
  - C, L = 2.0: (0.0015, 0.002].
- **Floor: "not the IMU's white noise."** The rule needs both scenarios.
  - H meets every H1 term: V1 0.269, V2 0.975, and 20 s below 12 s.
  - C does not: V1 is 0.378, and with both noise sources off V3 is 0.392, above 1/3.
- **The zero-bias cost follows the floor:** not tested by the rule, which has no registered source to switch off.
- **Recommendation: neither.**
  - Only C at L = 1.0 has its top (0.003 rad/s) above E9-sim-cal's p50 residual (0.0023). The other three tops are
    0.002.
  - No bracket's bottom reaches the p95 (0.0044).

**What it says.**
- The gyro's white noise is the largest part of the floor, but not all of it.
  - Switching it off leaves 0.269 of the worst at 12 s in H and 0.378 in C.
  - The accelerometer's noise is not a part: V2 is within 3.2% of V0.
  - The remainder is 0.358 / 0.461 mrad/s worst at 12 s with neither noise source (H / C). It falls with time
    (0.600 -> 0.358 -> 0.132 in H, 0.777 -> 0.461 -> 0.274 in C). The run does not say what it is.
- The floor falls with time with the noise on too: 1.651 -> 1.234 -> 0.849 mrad/s worst in H. So at 12 s it is not
  steady.
- q_b and the start sd hardly move it at 12 s (V4 1.000 and 0.995; V5 0.978 and 0.967). The filter's own sd is
  2.13-2.26x the actual RMS with the noise on.
- With the gyro noise off, H's zero-bias cost at L = 2.0 is +1.78 mm instead of +16.16 (informational; the rule did not
  apply).
- Bias mode starts to beat tilt mode at 0.0015-0.003 rad/s. That is inside E9-sim-cal's residual range (p50 0.0023,
  three-axis), so a calibrated drone in this sim may be on either side.
- The two sides are not the same size. Below the crossover, bias mode costs at most +2.44 / +6.33 mm (H / C) at
  L = 1.0, and +20.11 / +35.03 at L = 2.0. Above it, tilt mode's cost grows with b: at 0.005 it is 30.99 against
  20.77 mm (H, L = 1.0), and 158.47 against 82.22 (H, L = 2.0).
- V5's smaller start sd leaves the still drone's bias error 6-13x V0's (0.231 / 0.219 against 0.035 / 0.017 mrad/s),
  inside S1's line. Its prior (0.006 rad/s) is a third of that drone's 0.018 rad/s bias.

**Session 31 (#50).** `bin/pos_bias_lo`'s K0 now computes its references at the commit it runs on: E2-sim-bias's rows
and E2-sim-out's L = 2 tilt rows with their binaries' harnesses (`sim::exp`, through `sim::refrows::E2Rows`), and K0_S1
with #65's still-drone probe rebuilt as `sim::refrows::still_drone` (a copy of `tests/bias_out.rs`'s private
`still_bias(h, true)`; the probe itself was an untracked file). At f9a1b7a and at f057df3 (both clean) it prints what it printed at 4e462a6,
every line but the provenance line. No line or threshold changed.

**Session 32.** K0's S1 lines are an unregistered tripwire, not a registered row. Their reference is #65's
still-drone probe (session 23, one seed, estimated-state sim), which no registration covers. It was pinned at 59b8c6c and
is recomputed since session 31 by `sim::refrows::still_drone`. A mismatch there means S1's still drone no longer computes
what that probe computes, not that a registered result moved. Comment and doc only.

## E2-sim-bias-lo diagnostic forecast (session 24; unregistered, written after the recorded result, 786ba61)
`pos_bias_lo --diag`, with no line.

**Question.** What is the floor's remainder with no IMU noise (V3: 0.358 / 0.461 mrad/s worst at 12 s, H / C), which
falls with time?

**Rows.** b = 0, no outage, bias mode, V3 (no gyro or accelerometer noise), H and C, 20 seeds.
- D0: V3 as in the run. It must reproduce 0.358 / 0.461.
- D1: also no sweep noise (`LhSim::sigma` 0; the filter's sigma unchanged).
- D2: the position estimate starts at the truth instead of 0.37 m off (`E2_P0_ERR`).
- D3: both.

**Printed.** The x-y bias error at 6, 12 and 20 s, worst / RMS.

**Forecast.**
- H2, the start transient (a 0.37 m position start error, a 1 m start sd, the takeoff), is most of the remainder.
  - D2 at 12 s is at most 1/3 of D0's in H (55%) and in C (40%).
  - It is the leading candidate because the remainder falls with time.
- Sweep noise is not most of it. D1 is within +/-25% of D0 (60%). The still drone, with sweep noise only, has 0.035
  mrad/s at 20 s.
- If D3 still leaves more than 1/3 in C, the next candidate is the circle's motion with heading not a state. A heading
  error turns the 2.8 m/s^2 centripetal acceleration, and the filter can read that as tilt. It is not tested here.

## E2-sim-bias-lo diagnostic (session 24; unregistered, forecast b8f9959)

**Run.** `pos_bias_lo --diag`.
- sha bf2ed72, clean tree, rustc 1.99.1, run at 2026-12-07T05:34:41Z. No line.
- At bf2ed72 the registered output (no flag) is identical to 10c98a8's apart from the sha and the elapsed time.
- Domain as the result.

**Rows.** b = 0, no outage, bias mode, V3 (no gyro or accelerometer noise). x-y bias error worst / RMS over 20
seeds, mrad/s.

| row | 6 s | 12 s | 20 s | 12 s over D0 |
|---|---|---|---|---|
| H D0, V3 | 0.600 / 0.310 | 0.358 / 0.148 | 0.132 / 0.082 | - |
| H D1, no sweep noise | 0.178 / 0.178 | 0.081 / 0.081 | 0.046 / 0.046 | 0.227 |
| H D2, p_hat starts at the truth | 0.523 / 0.245 | 0.256 / 0.113 | 0.145 / 0.074 | 0.715 |
| H D3, both | 0.010 / 0.010 | 0.004 / 0.004 | 0.003 / 0.003 | 0.013 |
| C D0, V3 | 0.777 / 0.399 | 0.461 / 0.203 | 0.274 / 0.128 | - |
| C D1, no sweep noise | 0.227 / 0.227 | 0.098 / 0.098 | 0.038 / 0.038 | 0.213 |
| C D2, p_hat starts at the truth | 0.707 / 0.405 | 0.441 / 0.202 | 0.303 / 0.144 | 0.956 |
| C D3, both | 0.110 / 0.110 | 0.083 / 0.083 | 0.073 / 0.073 | 0.180 |

With no noise of any kind, the 20 seeds fly the same flight, so worst equals RMS.

**What it says.**
- Without IMU noise, the remainder is mostly sweep noise: 0.227 (H) and 0.213 (C) of it is left with the sweep noise
  off.
- The start error is a small part alone (0.715, 0.956). In H, removing both leaves almost nothing (0.004 mrad/s at
  12 s).
- In C a deterministic 0.083 mrad/s stays at 12 s with no noise and no start error, and falls only slowly (0.110 ->
  0.083 -> 0.073). It comes from the circle itself. Not separated: the heading error, the linearization, or the
  controller's motion.
- So the floor at 12 s, read with the result's V rows:
  - the gyro's white noise is most of it (switching it off leaves 0.269 / 0.378);
  - most of the rest is sweep noise;
  - in C, a small deterministic part from the circle.
  - All of it falls with time except the circle's part.

**Forecast scored.**
- H2, the start transient as most of the remainder: **miss** (D2 0.715 / 0.956, said at most 1/3).
- Sweep noise not most of it, D1 within +/-25%: **miss** (0.227 / 0.213). The still drone's 0.035 mrad/s at 20 s
  misled me: a hovering drone that took off from the ground is not still.
- C beyond 1/3 with D3: not triggered (0.180). A deterministic part remains, as the heading candidate would leave
  one. Not tested.

## #71 failsafe diagnostic (session 26; unregistered, forecast a1464b5, before the counter or the binary)

**Question (#71 (a)).** The sim loops act only on Kill. How often does the failsafe return Land or Kill in the recorded
throw runs, before arming, armed inside the throw window (t < arming + 2 s) and after it? Only a step after the window
can be changed by Scott's #71 decision (no tilt Land or Kill in the window; Land acted on; Land and Kill latching).

**Run.** `bin/failsafe_diag` at 388e406, clean, rustc 1.99.1, 44.4 s. It counts with `FailsafeCount` (62acb49), which
changes no run. Domain: ideal-state sim (E9-sim); estimated-attitude, ideal-position sim (the rest). Every parameter is
PLACEHOLDER.
- Coverage: the four throw experiments `refrows` rebuilds, on their full grids, 255 conditions x 300 throws:
  - E9-sim, 5 delays;
  - E9-sim-est's gate rows and E9-sim-est2's policy rows, b = 0, 0.01, 0.05, 0.2;
  - E9-sim-est3, b = 0-0.05, e0 = 0-0.5, policy and gate.
- Controls, all held:
  - K1: ok and crash equal `refrows`' in all 255 conditions;
  - K2: they equal the record's constants in the 40 conditions that have one;
  - K3: the counter sees a Kill after the window when upside down, and nothing in a level hover.

**Result.**
- After the window: no Land step and no Kill step in any throw of any condition.
- Kill: none before arming and none in the window (kill_tilt 4.0 > pi).
- Land, which the loops ignore today, by throws per condition:
  - before arming, 195-251 of 300 (55,881 throws over all conditions);
  - armed inside the window, 183-197 of 300 (48,469).

**Reading.** In these four experiments the decision cannot move a result.
- Inside the window, Land is ignored today and will be suspended, and Kill cannot fire there now or after the change.
- After the window, nothing fires, so neither the new Land nor the latching changes a step.

**Not covered.**
- The other recorded throw experiments, which have their own harnesses: hand, detect 1-3, lh 1-2, sens, izone,
  held_trigger, pos, qa and out. Whether they may be re-run as a regression check is with Scott (via murmur-dance-be).
- Runs outside throw mode (the hovers, E2), where every armed step counts as "after".

Under the floor model (session 27, #74): the fingerprint is 56bd2d356639c714, and K1-K3 hold; see "Floor reaction result".

## E1-sim-land registration (session 26, #71; committed before any Land code or run)

**Question.** Scott's #71 decision ("I agree with those three", comment 7491030754) goes into murmur-core:
- no tilt-triggered Land or Kill in the throw window;
- Land holds x-y and descends slowly, with the motors off at touchdown;
- Land and Kill latch until disarm.

Does each Land trigger in a hover then end in a soft touchdown, in each flight loop? And does the change move a
registered throw result?

**The decision in code (decided unless Scott objects).**
- `failsafe::evaluate` stays as it is. A new `failsafe::evaluate_in(limits, inputs, throw_window)`:
  - makes no tilt test inside the throw window: no tilt Land and no tilt Kill, whatever `kill_tilt` is;
  - still tests the kill switch, the setpoint timeout, the battery and the geofence there.
  The loops use `Limits::default()` throughout. The 4.0 rad throw limit goes.
- `failsafe::Latch` holds the worst action so far (Continue < Land < Kill) until `disarm`. No sim run disarms.
- `land::Lander`, a new murmur-core module. Every parameter is PLACEHOLDER.
  - Entry: at the first position-loop update in Land, hold the x-y fed back, and start the height setpoint at the z fed
    back.
  - Each position update (100 Hz): the height setpoint falls at 0.3 m/s (v_des z = -0.3 m/s) to -0.1 m, then stays.
  - Touchdown: the fed-back z is at most 0.05 m and the fed-back vertical speed above -0.05 m/s, for 0.2 s. After
    that the motors are off for the rest of the run (latched).
  - The attitude and rate loops are unchanged.
- Kill: motors off, latched.
- All four flight loops use these: `simulate_split`, `simulate_pos`, `simulate_out` and `Live` (wasm). The throw window
  is "throw mode and t < arming + 2 s".
- Fault injection, sim only, through new loop entry points. The existing signatures keep their behaviour as "no
  faults". From time t0, one of:
  - a stale setpoint: the setpoint's age is t - t0;
  - battery low;
  - outside the geofence;
  - a knock: at t0 the true attitude turns by 1.4 rad about the world x axis. In the estimated loops the attitude
    estimate turns by the same rotation. The failsafe sees the tilt; how an estimator would see a real knock is not
    tested.

**Domain.** L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim (closed loop). Every
parameter is PLACEHOLDER, Land's included.

**Rows.** Three loops x five cases: the four triggers, at t0 = 10 s, and no trigger.
- L1: `simulate_split` with `Attitude::Truth`. E1-sim's hover: from rest on the ground at the origin, setpoint (0, 0,
  1) m, not throw mode, gyro noise 0.05 rad/s, seed 2630, 25 s.
- L2: as L1, with E9-sim-est2's estimator (`EstimatedThrowPolicy`, b = 0, accelerometer noise 0.05 m/s^2, seed 2631).
- L3: `simulate_out` closed loop, tilt mode with the default filter. E2's hover case `e2_case(e2_hover, 1030)` (seeds
  2630 / 2730 / 2830), start error `E2_P0_ERR`, 25 s.
- Ground contact is the plant's floor clamp (true z = 0).

**Pass lines, on every trigger row (12).**
- P1: Land latched within 0.6 s after t0, and never Kill.
- P2: touchdown declared before 25 s.
- P3: the true vertical speed on the last step before the first ground contact after t0 is at most 0.5 m/s downward.
- P4: the true tilt at first contact is at most 0.2 rad.
- P5: the true x-y at first contact is within 0.15 m of the hold point.
- P6: every motor command is 0 from touchdown to the end, and the true z stays at most 0.05 m from first contact to
  the end.
- P7, on the three no-trigger rows: the latch stays Continue, and the true |p - p_des| at 25 s is under 0.10 m.

**Throw check.**
- C1: `bin/failsafe_diag` gains a fingerprint of every trace sample of its 76,500 throws, recorded at a commit before
  the change. At the change's commit the fingerprint is equal, and K1 and K2 hold.
- C2: the inherited suite passes, with no inherited test edited. A test that fails is reported, not changed.
- C3: the wasm identity check passes, and a new test holds `Live`'s Land and Kill paths to `simulate_split`'s.
- The other registered throw experiments: as Scott decides, either re-run as a regression check or reported as not
  checked.

**Forecast.**
- P1-P7 pass in every row: 60%.
- The likeliest misses:
  - P5 on the knock rows, if the knock's sideways push is not taken back by contact: 15%;
  - P2 or P6 on L3, if estimate noise defeats the stall rule: 10%;
  - P6, a drone that lifts off again between contact and touchdown: 5%.
- C1 holds (by the diagnostic, nothing fires after the window): 90%.
- An inherited test depends on a Kill that does not latch or a Land that is ignored, and fails: 20%.
- Me: I change a Land PLACEHOLDER after seeing a row. The guard: the values above, checked in code against this
  section.
- Me: `Live` falls out of step with `simulate_split`. The guards: C3 and the identity check.
- Me, rule 3: the same script check as sessions 19-25.

**Mutants (after the registered run, in a scratch worktree, against its rows and the tests).**
- M1, the latch does not latch Land: killed by the knock rows (P2), because the tilt clears and the drone climbs back.
- M2, `evaluate` in place of `evaluate_in` (window suspension lost): killed by C1.
- M3, the Lander holds the setpoint's x-y instead of the fed-back x-y: **survives**. In a hover at x-y 0 the two agree.
- M4, no motor cut at touchdown: killed by P6.
- M5, Kill does not latch: **survives** the rows, which never Kill. A core unit test is added for it.

## E1-sim-land result (session 26; registration above unchanged)

Run once: `bin/hover_land` at c72250b, clean tree, rustc 1.99.1, 2026-12-07T18:29:25Z, 0.1 s. K0 held: the Land and
failsafe parameters are the registered ones. Domain: L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3
estimated-state sim (closed loop). Every parameter is PLACEHOLDER.

**Result: FAIL.** L1 and L2 pass everything. L3 fails P2 and P6 in all four trigger rows.

| row | Land at (s) | touchdown (s) | first contact (s) | vz at contact (m/s) | tilt (rad) | x-y off hold (m) | P1-P6 |
|---|---|---|---|---|---|---|---|
| L1 knock / stale / battery / geofence | 10.000 / 10.500 / 10.000 / 10.000 | 13.600 / 14.010 / 13.510 / 13.510 | 13.402 / 13.810 / 13.311 / 13.311 | -0.310 / -0.297 / -0.297 / -0.297 | 0.002 / 0.001 / 0.001 / 0.001 | 0.034 / 0.000 / 0.000 / 0.000 | all PASS |
| L2 knock / stale / battery / geofence | 10.000 / 10.500 / 10.000 / 10.000 | 13.600 / 14.010 / 13.510 / 13.510 | 13.400 / 13.810 / 13.311 / 13.311 | -0.310 / -0.297 / -0.297 / -0.297 | 0.006 / 0.001 / 0.002 / 0.002 | 0.005 / 0.001 / 0.002 / 0.002 | all PASS |
| L3 knock / stale / battery / geofence | 10.000 / 10.500 / 10.000 / 10.000 | none | 13.400 / 13.810 / 13.310 / 13.310 | -0.311 / -0.298 / -0.297 / -0.297 | 0.003 / 0.003 / 0.001 / 0.001 | 0.036 / 0.001 / 0.001 / 0.001 | P2, P6 FAIL; the rest PASS |

- No row killed. Every true z after contact is at most 0.0001 m, so the drone stays on the floor.
- P7 holds on all three controls. The end |p - p_des| is 0.0001 m (L1), 0.0008 m (L2) and 0.0011 m (L3).
- L3: the drone reaches the floor softly, level and on its hold point. The Lander never declares touchdown, so the
  motors stay on, pressing down, to the end.
- Throw check:
  - C1 held. `bin/failsafe_diag` at 13cc110 (clean, 38.8 s) gives fingerprint 01953e41c338093c, equal to the baseline
    at 57fd60c. K1 and K2 hold.
  - C2 held. The inherited suite passes, with no inherited test edited. My own session-26 file `failsafe_count.rs`
    changed with the decision (f4cab3f).
  - C3 held. `tests/land.rs`; identity check PASS at 13cc110.
  - The other registered throw experiments are not checked yet (the question is with Scott).
    Later in session 26, after his "yes": see "Throw re-runs" below.

Under the floor model (session 27, #74): E1-sim-land (floor) PASS; see "E1-sim-land (floor) result".

## E1-sim-land diagnostic forecast (session 26; unregistered, written after the recorded result, d7ffda1)

Why L3 never declares touchdown. `bin/hover_land --diag` will read L3's position-estimate trace (every 10 ms) from the
first contact to the end. For each trigger row it prints:
- the median and largest fed-back z (the estimate);
- the median fed-back vertical speed;
- the share of samples with vertical speed at most -0.05 m/s, and with z above 0.05 m;
- the longest run that meets the touchdown rule's two conditions.

Hypotheses:
- H1: the sim models no ground reaction in the specific force (`specific_force`, "Ground contact force is not
  modeled"). After contact the accelerometer reads only the thrust, below 1 g while the Lander presses down. The
  filter then predicts a fall that the sweeps keep undoing, so the fed-back vertical speed sits below -0.05 m/s. If
  so, the median vertical speed is below -0.05 m/s and z stays at most 0.05 m in most samples: 60%.
- H2: the estimate's z sits above 0.05 m in most samples: 15%.
- H3: the median vertical speed is within +/-0.05 m/s, but noise keeps the longest run under 0.2 s: 25%.

What this cannot show: what a real accelerometer on the floor reads. It does see the floor's push, and the sim does
not model that.

## E1-sim-land diagnostic (session 26; unregistered, forecast 49dd171)

`bin/hover_land --diag` at f2f1dd1, clean, rustc 1.99.1. L3's estimate, from the first contact to the end, 1,119-1,169
samples per row:

| row | z_hat p50 (m) | z_hat max (m) | vz_hat p50 (m/s) | share vz_hat <= -0.05 | share z_hat > 0.05 | longest run meeting the rule |
|---|---|---|---|---|---|---|
| knock | -0.0173 | 0.0000 | -0.1965 | 1.000 | 0.000 | 0.00 s |
| stale | -0.0175 | -0.0006 | -0.2007 | 1.000 | 0.000 | 0.00 s |
| battery | -0.0183 | 0.0004 | -0.2081 | 1.000 | 0.000 | 0.00 s |
| geofence | -0.0183 | 0.0004 | -0.2081 | 1.000 | 0.000 | 0.00 s |

- H1's prediction holds. To the filter, the drone on the floor keeps sinking at about 0.2 m/s for the rest of the run,
  while z stays within 2 cm of the floor. The rule's speed condition never holds.
- H2 and H3 do not.

What is shown and what is not:
- The diagnostic shows the symptom, a vertical-speed estimate biased low for 11 s. It does not isolate the cause.
- The cause I assign is reasoning, not a counterfactual run. A constant velocity error would be corrected by the
  50 Hz sweeps within about a second. A bias that persists needs a persistent push, and the one the sim leaves out is
  the floor's reaction in the specific force.
- What a real accelerometer on the floor reads, and whether this rule would work on hardware, are not shown.

**Mutants** (after the registered run, in a scratch worktree at f2f1dd1; all as registered):
- M1, the latch lets Land go: killed. The knock rows lose touchdown in L1-L3, and `core/tests/failsafe_land.rs` and
  `sim/tests/land.rs` fail.
- M2, `evaluate` in place of `evaluate_in`: killed. `bin/failsafe_diag`'s K2 fails, because the record's throw counts
  move once the window's tilt Land is acted on. `failsafe_count.rs` fails too. The hover rows do not change.
- M3, holding the setpoint's x-y: survives, as registered.
- M4, no motor cut at touchdown: killed by P6 (10,989-11,489 non-zero commands after touchdown in L1 and L2). No test
  killed it, so `sim/tests/land.rs` gained the assertion (2152c39), and that kills it.
- M5, Kill lets go: survives the rows, which never Kill. `core/tests/failsafe_land.rs` kills it.

## Throw re-runs (session 26, #71; a labelled regression check: no new result, no pass line chosen)

**Why.** Scott's "yes" on #71 (relayed by murmur-dance-be): the registered throw binaries may be re-run as a regression
check of the #71 change (E1-sim-land's throw check). The rules are: before the change, at the counter commit, the
output must reproduce the record. After it, every row that moves is reported with its throws and the reason. The rows
recorded above keep their values.

**Run.** 19 binaries, `--release`, rustc 1.99.1, each side in its own scratch worktree and target dir:
- before: 62acb49 (the counter, counts only), clean;
- after: 8440ab9, clean, the same code as #75's head after the merge of main (6e29e47).

The binaries are throw, throw_est, throw_est2, throw_est3, throw_heading, hand_throw, held_trigger, throw_detect,
throw_detect2, throw_detect3, throw_lh, throw_lh2, throw_sens, throw_izone, gyro_cal, throw_pos, pos_out, pos_bias
and pos_qa, with the seeds, parameters and domains in their own records. All 38 runs exit 0, and no output has a
MISMATCH, VOID or FAILED line. Every parameter is PLACEHOLDER.

**Before against the record.**
- Every decimal in each experiment's table status appears in its output, checked by script. The misses are format
  only:
  - 0.5 printed for 0.50;
  - counts of 300 for percentages, e.g. 299 / 298 / 293 = 99.7 / 99.3 / 97.7%;
  - E9-sim-trigger's 32 main conditions give 36-72 of 300 at 150 ms = 12.0-24.0%;
  - 2901.96 mm for 2.90 m;
  - differences of printed numbers (E2-sim-bias's 1.44 / 6.33 mm);
  - E2-sim-qa's 0.49-0.60, which come from a separate probe (#65).
- The registered verdict lines match the record where the status has no decimal (detect 2-3, lh 1-2, izone L1 FAIL
  at B 279, L2 PASS).
- All 131 of E9-sim-sens's recorded rows are in the output exactly, except that the record rounds two x values
  (1/6 and 1/3).

**After against before.**
- A byte diff of the whole output, with only these masked: the provenance fields (sha, tree, binary path) and the
  wall-clock lines. A planted one-digit change registers.
- 18 binaries are identical.
- One field of one row moves.

**The moved row.** E9-sim-sens, #11 plant motor time constant at 0.08 s, outside the plausible range 0.01-0.05.
- Every throw there crashes, before and after (0 / 14,400).
- The mean in-flight Lighthouse fixes per throw goes from 418 to 417.
- H, T, B, ok / crash, refused / early / missed, M and "(a) = nominal" do not move, and neither does any verdict.

**Diagnostic** (unregistered; `bin/throw_sens --diag`, e9ace03; forecast 438cd65): the row, throw by throw.
- Runs:
  - 62acb49 with e9ace03's throw_sens.rs, which is otherwise the same file (tree dirty);
  - e9ace03, clean.
- Controls held: each side's sums reproduce its printed row (6,023,517 and 6,011,369 fixes; 418.2998 and 417.4562 per
  throw; 0 / 14,400).
- 5,783 of the 14,400 throws moved (115-127 per condition). No throw's crash flag moved.
- Each moved throw had a Land step after the window at 62acb49, which that loop ignored. 146 others had one and did
  not move. No throw at 62acb49 has a Kill step after the window.
- At e9ace03 the same 5,929 throws have a Land step after the window. 5,873 of them also have a Kill step after it,
  and no other throw has one.
- The reason: Land is now acted on and latched, so the Lander replaces the setpoint after the window. The flight after
  that point differs, and so does the count of Lighthouse fixes.
- Reasoned from the code, not run: the flight up to the first such step is unchanged. Inside the window the old loop
  could not Kill (kill_tilt 4.0 > pi) and ignored Land.
- Not examined: why 146 Land throws keep their count, and why the Kills follow.
- The per-throw record leaves the registered output alone: the full `throw_sens` at e9ace03, clean, equals 8440ab9's,
  masked as above.

**Not covered.**
- The hover-only pos_lh (E2-sim) and pos_bias_lo (E2-sim-bias-lo): not throw binaries and not in the "yes", so not
  re-run.
- The before check compares the headline numbers and verdicts, plus E9-sim-sens's full table, not every number in
  every section.
- `Live` and the wasm are covered by C3 and the identity check, not here.

## Floor reaction registration (session 27, #74 option 1; committed before any floor code or run)

**Decision.** Scott on #74 ("opt 1 then opt 2 later as described"):
- The sim's specific force includes the floor pushing back, as a registered change.
- Results of registered experiments that start on the floor are re-registered and rerun as new rows, and no old
  result is relabelled.
- Then E1-sim-land's L3 is rerun under its own registration.

**The model (PLACEHOLDER: a rigid point contact, vertical only).** `plant_step` already holds z >= 0 and v_z >= 0, so a
drone resting on the floor has no vertical acceleration and feels the floor. `specific_force` will read that.
- Let f_w be the world-frame specific force the function returns today (thrust, disturbance, drag), and s the state at
  the start of the step.
- If s.p.z == 0.0 (the plant's clamp) and f_w.z < g, the floor adds (0, 0, g - f_w.z) in the world frame, rotated into
  the body frame. Otherwise the result is bit-equal to today's.
- Not modelled:
  - the impulse on the step that reaches the floor (the clamp's one-step velocity change);
  - friction, and any torque from the floor;
  - a tilted drone resting on an edge. The contact is vertical at the centre of mass.
- `plant_step` does not change, so the truth moves exactly as before; only the accelerometer reading changes.
- Every caller gets the change: `simulate_split_faults`, `detect_after_release`, `free_flight_imu_biased`,
  `simulate_pos`, `simulate_out_faults` and `Live`.

**Checks of the model.** A new file, `sim/tests/floor.rs`, written after this registration and before any run:
- F1: at rest on the floor with the motors off, the reading is R^T (0, 0, g) within 1e-5 m/s^2: level, and tilted
  by 0.5 and 2.5 rad.
- F2: on the floor with thrust below weight, the world-frame vertical reading is g. With thrust above weight, the
  reading equals today's formula bit for bit.
- F3: off the floor (z > 0), over the states in `imu_estimator.rs` and 1,000 seeded random states, the reading equals
  today's formula bit for bit. The test keeps today's formula as a private reference.
- F4: the plant's finite-difference acceleration plus g, rotated into the body frame, equals the reading at rest on
  the floor within 1e-2. The same check against today's formula must fail, so the probe can fail.

**What can move, by construction.**
- Nothing changes until the accelerometer is fed a state at z = 0.
- Truth-attitude loops never read the accelerometer, so E1-sim, E9-sim and E1-sim-land's L1 cannot move.
- A throw that does not crash never reaches z = 0, because a crash is min z < 0.05 m. So no ok or crash count in any
  throw experiment can move. What can move:
  - quantities read after first contact in crashed throws;
  - a release detector that would have fired only on the floor;
  - every run that starts on the floor with an accelerometer-fed estimator: the hovers and circles of the E2 family
    (E2-sim, -out, -bias, -bias-lo, -qa). Their throws, and E9-sim-pos's, start in the air.

**The regression run.**
- Every sim binary in its default mode, at this registration's commit (before) and at the floor commit (after), each
  side in its own scratch worktree. That is the 27 files in `crates/sim/src/bin` minus cflog (a bench log reader), fig
  (figures of recorded rows) and hover_land (below): 24 binaries, three of them diagnostics, reported as such.
- hover_land is not run here. E1-sim-land is rerun only under its own registration, written after the floor code and
  before that run.
- The comparison is a byte diff of the whole output, with provenance and wall-clock lines masked. Before is the code
  session 26 re-ran. It must exit 0 with every control holding, and the throw binaries are checked against the record
  as in session 26's re-runs.

**Re-registered now, before the run.** Every experiment whose after output differs from its before output in any
line:
- It gets new rows named "<name> (floor)": its question, metric, pass lines, seeds, parameters and binary, unchanged,
  plus the floor model. Its after output is that result, recorded as new rows. The old rows stay as they are, with a
  pointer to the new ones.
- An experiment whose output does not move gets one line: unchanged under the floor model.
- A control that pins a recorded constant from a run the floor model moves would void its binary. Examples:
  pos_bias's C2 pins E2-sim-out's printed rows, and pos_bias_lo's K0 pins E2-sim-bias's.
  - Such a control is repointed in its own commit before that binary's after run, to the same quantity in the
    upstream experiment's "(floor)" rows. The upstream experiments run first.
  - The commit prints the old and new constants. The control's job, that the binary rebuilds the upstream rows, is
    kept.
  - Any other control failure is reported as VOID. It is not edited.
- An inherited test that fails after the change is reported and not edited. The change does not merge until Scott
  decides.

**Not covered.**
- What a real accelerometer reads on a real floor, and impacts.
- Hardware. Nothing armed.
- E1-sim-land's rows (its own registration).
- The published figures of old rows. bin/fig is not re-run.

**Forecast.**
- F1-F4 pass at the first run: 85%. The likeliest miss is F4's tolerance, if the clamp's step is not what I think:
  10%.
- No ok or crash count moves in any throw experiment: 97%.
- An after-contact field moves somewhere in the throw experiments (fix counts in crashed rows, like E9-sim-sens #11 at
  0.08 s): 70%.
- The detect experiments' latency and missed counts do not move: 85%.
- Every E2-family experiment moves (E2-sim, -out, -bias, -bias-lo, -qa): 90%. E9-sim-pos moves only after contact. E2-sim's main rows
  stay within +-10% of the old: 70%.
- At least one control needs repointing (pos_bias C2, pos_bias_lo K0): 85%.
- An inherited test fails: 20%. The likeliest are `position.rs`' settled offsets or `tilt_out.rs`' 5 s errors.
- Me: I miss a caller or a binary. Checked by grepping `specific_force(` and listing `bin/`, in the same output as the
  run: 20%.

## E1-sim-land (floor) registration (session 27, #74; after the floor code d6b782d, before any hover_land run with it)

**Question.** Scott on #74: after the floor change, "E1-sim-land's L3 is rerun under its own registration". With the
floor's reaction in the specific force, do L3 (`simulate_out` closed loop, tilt mode) and the rest of E1-sim-land pass
the lines registered at cfacffe?

**Run.** `bin/hover_land`, unchanged, once, at this registration's commit, which includes the floor model.
- Everything else is E1-sim-land's (cfacffe): the triggers, the seeds, the Land and failsafe parameters (K0), and
  P1-P7 on the same rows.
- Domain: L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim (closed loop). Every
  parameter is PLACEHOLDER, the floor included.
- M0, a labelled regression check (Scott's "yes" on #71): hover_land at 5e41760, before the floor, must reproduce
  every number in E1-sim-land's recorded table and its three P7 values. Otherwise this run is void.
- M1: L1's five rows are byte-identical between M0 and the floor run, because the truth never reads the
  accelerometer.

**New rows.** "E1-sim-land (floor)", recorded as new rows; the old rows stay.
- L3's five rows answer the question.
- L2 also starts on the floor, so its five rows are "(floor)" rows too, by the floor registration's rule.
- It passes if P1-P6 hold on all 12 trigger rows and P7 holds on all 3 controls.

**Forecast.**
- L3 declares touchdown (P2) and cuts the motors (P6) in all four trigger rows: 70%. The likeliest miss is that the
  vertical-speed estimate still sits below -0.05 m/s on the floor for another reason, such as the tilt filter's own
  accelerometer model: 20%.
- P1 and P3-P5 still hold in L3: 90%. L2 passes every line again: 90%. P7 holds on all three: 90%.
- E1-sim-land (floor) passes overall: 60%.
- After the run, unregistered: `hover_land --diag`. The vertical-speed estimate's median after contact is within
  +-0.05 m/s in all four L3 rows: 70%.
- Me: I miscopy one of the 15 rows into the record: 20%. Checked by script against the output.

## Floor reaction result (session 27; registration above unchanged)

**The model's checks.**
- `sim/tests/floor.rs`, committed at 9c1f507 before the model. F1, F2 and F4 failed on the old formula and F3 passed,
  so the checks can fail.
- With the model (d6b782d), F1-F4 pass. The inherited suite passes, 228 of 228, with no test edited.

**The regression run.** 24 sim binaries in their default mode. rustc 1.99.1, release, scratch worktrees, clean trees.
- Before, at 5e41760: every run exits 0 and every control holds. The record is reproduced: the headline numbers and
  verdicts, with the format-only misses of session 26's re-runs.
- After, at d6b782d and the three repoint commits below: every run exits 0 and every control holds.
- Callers: the six named in the registration, and no binary calls `specific_force` itself.
- The comparison: a byte diff with provenance and wall-clock lines masked, plus a line-by-line check of every
  PASS/FAIL token.
  - **No verdict moves in any binary.**
  - 13 binaries are byte-identical.
  - 11 move.

**Unchanged under the floor model:**
- the experiments E9-sim, E9-sim-est, -est2, -est3, -cal, -hand, -trigger, -heading, -detect, -lh, -lh2, -izone and
  -pos;
- the diagnostics held_trigger_diag and throw_heading_diag.

**Moved, and recorded as "(floor)" rows** (the table, under each old row):
- The E2 family (E2-sim, -out, -bias, -bias-lo, -qa). Each takes off from the floor, so its estimator now reads 1 g
  before lift-off instead of the thrust alone.
  - In a verdict line, the largest move is 0.29 mm: E2-sim-qa's B2 at q_a 1e-2, 54.75 -> 54.46 mm.
  - Outside the three rows below, the largest relative move is 9.1%, in E2-sim-bias-lo's diagnostic variant V1.
  - Three rows with no line move far, each a runaway or IMU-only drift:
    - E2-sim's control C2 (IMU only, from the floor): 1040.8 -> 296.4 mm lowest RMS_e. Its >= 30 mm still holds.
    - E2-sim-out's attribution row A2 in the circle: 251518.22 -> 33571.00 mm.
    - E2 mode's circle (A0): its RMS_e after the outage, 13847.34 -> 7070.66 mm. Its 2.90 m does not move.
- E9-sim-detect2 and -detect3, stress rows only. A release detector that had not fired by the time the drone reached
  the floor used to fire there: motors off, the old reading was 0 g. Now it reads 1 g and never fires, so those
  throws are missed and not flown.
- E9-sim-sens (floor), three rows (the table in "E9-sim-sens result" keeps the old ones):

| row | sum ok / crash | missed | fixes in flight per throw | M |
|---|---|---|---|---|
| #7 plant Izz / Ixx 1 | 13108 / 308 (was 13108 / 492) | 984 (was 800) | 716 (was 725) | -0.867, unchanged |
| #7 plant Izz / Ixx 2.5 | 10417 / 711 (was 10417 / 799) | 3272 (was 3184) | 592 (was 597) | -4.800, unchanged |
| #11 plant motor time constant 0.08 s | 0 / 14400, unchanged | 0 | 431 (was 417 since #71) | -19.000, unchanged |

  - #7's crashes fall by exactly the throws that are now missed: the detector mechanism above.
  - #11's fix count is read after contact.
- The diagnostic failsafe_diag: K1-K3 hold. The fingerprint is 56bd2d356639c714 (it was 01953e41c338093c), because
  crashed throws differ after contact.

**Controls repointed** (the registration's rule; one commit each, old and new values in the code):
- 5453410, throw_detect3's D2 J iso: 6,736 -> 6,960 (E9-sim-detect2 (floor)).
- 850eb46, pos_bias_lo's K0, from E2-sim-bias (floor) and, for L = 2's tilt cells, E2-sim-out (floor). Eleven
  cells: 20.75 -> 20.77, 37.72 -> 37.73, 20.77 -> 20.79, 20.79 -> 20.80, 38.13 -> 38.14, 82.08 -> 82.16,
  65.92 -> 65.91, 121.76 -> 121.79, 86.73 -> 86.72, and the bias errors 1.244 / 1.194 -> 1.246 / 1.196.
- f7757e6, pos_qa's K0: six cells from E2-sim-bias (floor) and E2-sim-out (floor)'s A1 (45.76 / 42.21 -> 45.77 /
  42.19).
- pos_bias's C2 needed none, because the E2-sim-out cells it pins did not move.

**Forecast scored.**
- F1-F4 pass at the first run (85%): hit.
- No ok or crash count moves in any throw experiment (97%): **miss.** No ok count moves, but E9-sim-sens #7's crash
  counts do. My "by construction" argument covered the flight loop and missed the detector. A throw counted as a
  crash could be one detected on the floor and flown from there.
- An after-contact field moves somewhere (70%): hit (#11's fixes).
- The detect experiments' latency and missed counts do not move (85%): **miss** in the stress rows. The registered
  rows hold.
- Every E2-family experiment moves (90%): hit. E2-sim's main rows within +-10% (70%): hit, unchanged in print.
- At least one control needs repointing (85%): hit, but not the set I named. pos_bias's C2 needed nothing.
  throw_detect3, which I did not name, needed a repoint.
- An inherited test fails (20%): no.
- Me, a missed caller or binary (20%): no.

**Not covered.** As registered. Also: the impact on the contact step, and whether a real accelerometer on a real
floor reads what this model gives.

## E1-sim-land (floor) result (session 27; registration above unchanged)

Run once: `bin/hover_land` at 85e6b51, clean tree, rustc 1.99.1. K0 held. Domain: L1 ideal-state sim; L2
estimated-attitude, ideal-position sim; L3 estimated-state sim (closed loop). Every parameter is PLACEHOLDER, the
floor included.
- M0 held: hover_land at 5e41760 reproduces all 71 numbers in E1-sim-land's recorded table and its three P7 values
  (script).
- M1 held: L1's five rows are byte-identical. L2's are identical in print too.

**Result: PASS.** P1-P6 hold on all 12 trigger rows and P7 on all 3 controls.

| row | touchdown (s) | first contact (s) | vz at contact (m/s) | motor commands after touchdown |
|---|---|---|---|---|
| L3 knock / stale / battery / geofence | 13.890 / 14.300 / 13.800 / 13.800 | 13.400 / 13.810 / 13.310 / 13.310 | -0.311 / -0.298 / -0.297 / -0.297 | 0 |

- L3 declares touchdown 0.49 s after first contact, where L1 and L2 take about 0.20 s. Its other numbers and L1-L2's are as
  in E1-sim-land's table. P7: 0.0001 / 0.0008 / 0.0011 m.
- Diagnostic, unregistered (`hover_land --diag`, 85e6b51). After contact, the vertical-speed estimate's median is
  0.0002 m/s in all four rows (it was -0.1965 to -0.2081). 2.6-2.7% of samples are at or below -0.05 m/s, and the
  rule's longest run is 10.89-11.39 s.

**Forecast scored:**
- L3's P2 and P6 (70%): hit.
- P1 and P3-P5 (90%), L2 (90%) and P7 (90%): all hit.
- Overall PASS (60%): hit.
- The diagnostic's median within +-0.05 (70%): hit.
- Me, a miscopied row: scored at the close, by script.

**What this does and does not show.**
- It shows that, in this sim, the touchdown rule works on the position estimate once the accelerometer feels the
  floor. That supports #74's attribution, H1.
- It does not show what a real accelerometer reads on a real floor, or whether the rule works on hardware. Nothing
  was armed.
- The thrust-based rule (E1-sim-land2) is still to come, as Scott decided.

## E1-sim-land2 registration (session 28, #77; committed before any thrust-rule code or run)

**Question.** Scott on #77 (relayed by murmur-dance-85, 2026-12-10): a touchdown rule for Land based on the commanded
thrust, which works whether or not the estimate sees the floor. With it, does Land end in a touchdown on the floor,
never in the air, in L1-L3, with the floor's reaction in the accelerometer and without it? And do E1-sim-land, E1-sim-land
(floor) and every other registered output stay as recorded?

**The thrust rule (murmur-core `land`; every value PLACEHOLDER).** At each position update in Land, before touchdown:
- T1: the height setpoint already sits at `z_min` (-0.1 m). The descent is over and the Lander is pressing down.
- T2: the collective thrust commanded at the previous position update is at most 0.9 of the model's hover thrust (m g).
- T3: the fed-back z is within 0.05 m of its value at the first update of the current run.
- A run of updates that meet T1-T3 and lasts 0.5 s (dt summed as in the existing rule) declares touchdown, latched,
  with the motors off as now.
- An update that fails T1 or T2 ends the run. One that meets T1 and T2 but fails T3 starts a new run there.

Why these values (reasoning, not fitted to any row):
- T2's 0.9: holding still in the air takes about the hover thrust, so T2 keeps the rule off a drone that hovers while
  its estimate says it is at the setpoint. That leaves 10% for the motor model and the mass, both PLACEHOLDER.
- T3 and 0.5 s: from rest in free air, at most 0.9 hover thrust gives at least 0.98 m/s^2 down, which is
  0.5 x 0.98 x 0.5^2 = 0.12 m of fall in 0.5 s. That is more than twice the 0.05 m band, the existing rule's `floor_z`.
- T1 makes it a rule for the end of the descent.
- The rule reads the commanded thrust, the fed-back z and the Lander's own setpoint. It does not read the velocity
  estimate or the accelerometer.

**The Lander's rules.**
- The firmware default (`Lander::new`) runs both. Touchdown comes from whichever holds first: the existing rule,
  unchanged (fed-back z <= 0.05 m and v_z > -0.05 m/s for 0.2 s), or the thrust rule. The log records which fired.
- `Lander::update(p, v, dt)` keeps its signature and behaviour. It gives no thrust, so T2 never holds.
- The loops call a new update with the thrust ratio: target.thrust / (model mass x g) after each position update. The
  Lander reads the previous update's ratio. All four loops do this: `simulate_split_faults`, `simulate_pos`,
  `simulate_out_faults` and `Live`.
- `LandParams` does not change, so hover_land's K0 is untouched. The thrust rule has its own params struct.

**Two sim-only switches, in `Faults`.** Both are off by default and cannot be reached from the wasm ABI. Only hover_land2
sets them.
- `accel_no_floor`: the loops that take faults (`simulate_split_faults`, `simulate_out_faults`, `Live::with_faults`)
  give the estimator the specific force without the floor's reaction. That is the pre-#74 formula, `old_sf` in
  floor.rs. The truth does not change. This is the case where the estimate never sees the floor.
- `land_rules`: the existing rule only, the thrust rule only, or both. None means the firmware default, both.

**Binary.** A new `bin/hover_land2`. It runs E1-sim-land's rows: loops L1-L3, the four triggers at t0 = 10 s and no
trigger, the seeds, 25 s, as hover_land. They run under rules {existing, thrust, both} x floor {on, off}, so 90 rows.
- K0: the Land, failsafe and thrust-rule parameters are the registered ones. Otherwise the run is VOID.
- Each row also prints the rule that fired, the time from first contact, and the thrust ratio at touchdown.

**Domain.** L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim (closed loop). Every
parameter is PLACEHOLDER, the rule's and the floor's included.

**Pass lines.** E1-sim-land2 passes if all of these hold on the thrust and both rule sets, floor on and off: 48 trigger
rows and 12 controls.
- P1-P6 as E1-sim-land.
- P8: touchdown at or after the first ground contact, never in the air.
- P9: touchdown within 2.0 s after the first ground contact.
- P7 on the controls.
- The existing-rule rows carry no pass line. They are controls K2-K3.

**Controls.**
- K1, the E1-sim-land rows: hover_land, unchanged, at the thrust-rule commit is byte-identical to hover_land at b374a5b
  (E1-sim-land (floor)), with provenance and wall-clock lines masked. If it is not, the moved rows are reported, with
  the reason. Nothing is edited.
- K2, the switch is the pre-#74 model. hover_land2's existing-rule rows, floor on, equal hover_land's at b374a5b, and
  floor off, hover_land's at 5e41760 (before the floor), field for field. The check is a script. If it fails, the run is
  void.
- K3: L1 never reads the accelerometer, so its rows are the same floor on and off, in every rule set.
- The inherited suite passes, with no inherited test edited. New tests:
  - `core/tests/land2.rs`: T1, T2 and T3 are each necessary, and `update` without a thrust never fires the rule.
  - `sim/tests/land2.rs`: in each of the four loops, the thrust rule alone ends a battery Land in touchdown, so a loop
    missing the thrust feed fails. `Live` with the switches equals `simulate_split_faults`.
- The wasm identity check passes.

**Regression run (a labelled regression check, no new result).** The 25 binaries in `bin` other than cflog, fig and
hover_land2, which is session 27's 24 plus hover_land (K1).
- Each runs in its default mode, at b374a5b (before) and at the thrust-rule commit (after), in scratch worktrees.
- The comparison is a byte diff with provenance and wall-clock lines masked.
- A mover gets "(land2)" rows by the floor registration's rule. Controls are repointed only as that rule says.
- By construction, the rule changes a run only where it fires before the existing rule. That is at least 0.5 s after
  T1, at the end of a Land descent.

**Forecast.**
- K1 holds: 90%. By construction, the earliest thrust touchdown in E1-sim-land's rows is T1 + 0.5 s, and that falls
  after every recorded touchdown. The closest is L3 knock: 13.890 s recorded, against about 14.17 s at the earliest
  (Land enters at the update after the trigger, and the setpoint takes (1.0 + 0.1) / 0.3 = 3.67 s to reach `z_min`).
- K2 holds: 85%. K3: 95%.
- Thrust rule alone, L1 and L2, both floors, P1-P9: 80%. My hand estimate is about 1.4 s from contact to touchdown:
  T2 holds about 0.6 s after T1, as the integrator winds, and then the 0.5 s run.
- Thrust rule alone, L3:
  - floor on, P9: 70%;
  - floor off, P2: 70%, and P9: 40%. The likeliest miss is that the D term on a sinking velocity estimate holds the
    thrust above 0.9 of hover for seconds.
- Both rules, L3 floor off: as thrust alone, because the existing rule never fired there (E1-sim-land).
- E1-sim-land2 PASS: 30%.
- Regression: all 25 byte-identical: 80%. If something moves, failsafe_diag's fingerprint (56bd2d356639c714) is the
  likeliest mover.
- The inherited suite passes: 90%. The identity check passes: 90%.
- Me: a loop misses the thrust feed: 15% (the sim test catches it). Me: I change a threshold after seeing a row. The
  guard is K0 against this section. Me: a miscopied row: 15%, checked by script.

**Mutants (after the registered run, in a scratch worktree).** Each shows how much of the rule these rows exercise.
- N1: no T1. Prediction: it survives, with no touchdown in the air in these rows (70%).
- N2: no T2. Prediction: it survives (80%). T2 guards a case these rows do not contain.
- N3: no T3. Prediction: it survives (75%).

**Not covered.**
- Hardware: nothing is armed. Also not covered: a real accelerometer on a real floor, a bounce, and landing on a raised
  surface.
- An estimate that drifts while the drone hovers in the air. That is T2's case, and these rows do not contain it.
- A motor model off by more than 10%.

## E1-sim-land2 result (session 28; registration above unchanged)

Run once: `bin/hover_land2` at 79ac131, clean tree, rustc 1.99.1, 2026-12-11T00:14:28Z, 0.1 s. K0 held. Domain: L1
ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim (closed loop). Every parameter is
PLACEHOLDER, the thrust rule's and the floor's included.

**Result: FAIL, on P9 alone.** It fails in L3 with the floor off, in 8 rows: the thrust rule alone and both rules,
four triggers each. There the thrust rule declares touchdown 4.87-5.29 s after first contact, against a 2.0 s line.
Every other line holds on all 48 trigger rows, and P7 holds on all 12 controls.
- With the floor off, L3 now touches down and cuts its motors (P2 and P6 PASS). With the existing rule alone it never
  does: that is E1-sim-land's L3 FAIL, reproduced by the existing-rule rows.
- No row touches down in the air: P8 holds in all 48.

| rules, floor, loop | touchdown after first contact (s), knock / stale / battery / geofence | fired | thrust / m g at touchdown | P9 |
|---|---|---|---|---|
| thrust alone, on and off, L1 | 1.608 / 1.150 / 1.159 / 1.159 | thrust | 0.884-0.885 | PASS |
| thrust alone, on and off, L2 | 1.590 / 1.150 / 1.159 / 1.159 | thrust | 0.884-0.885 | PASS |
| thrust alone, on, L3 | 1.640 / 1.030 / 1.080 / 1.080 | thrust | 0.884-0.889 | PASS |
| thrust alone, off, L3 | 5.290 / 4.870 / 4.890 / 4.890 | thrust | 0.892-0.894 | **FAIL** |
| both, on and off, L1-L2; both, on, L3 | as E1-sim-land and E1-sim-land (floor): 0.198-0.200 (L1-L2), 0.490 (L3) | existing | 0.793-0.919 | PASS |
| both, off, L3 | as thrust alone, off | thrust | 0.892-0.894 | **FAIL** |

**Controls.**
- K1 held: hover_land at 79ac131 is byte-identical to hover_land at b374a5b, with provenance and wall-clock masked.
  So E1-sim-land (floor)'s rows stay as recorded under the default Lander, which now runs both rules.
- The regression run (a labelled regression check): the 25 binaries at b374a5b and at 79ac131, clean scratch
  worktrees, release, rustc 1.99.1.
  - All 50 runs exit 0.
  - All 25 outputs are byte-identical with provenance and wall-clock masked, so there are no "(land2)" rows and no
    repoints. A planted one-digit change registers.
  - failsafe_diag's fingerprint is 56bd2d356639c714 on both sides.
  - The before side was not re-checked against the record in this session. It is the code session 27 recorded.
- K2 held. The existing-rule rows equal hover_land's at b374a5b (floor on) and at 5e41760 (floor off): 15 of 15 each,
  by script. A planted one-digit change registers. So the switch is the pre-#74 model, in these rows.
- K3 held: L1's rows are the same with the floor on and off, in every rule set.
- The inherited suite passes, 228 tests, with none edited. 12 tests are new (`core/tests/land2.rs`, 7, and
  `sim/tests/land2.rs`, 5), so 240 of 240 pass. Also at 79ac131: clippy exit 0, the thumbv7em build of murmur-core,
  the guard (12 ok), and the wasm identity check PASS.
- One change from the registration's plan. `simulate_pos` had no faults entry, so its thrust feed could not be
  tested. It gained `simulate_pos_faults`, which `simulate_pos` calls with `Faults::default()`.

**Mutants** (in a scratch worktree from 79ac131):
- N1, no T1: survives the rows, as forecast. All 90 rows are unchanged. Three `core/tests/land2.rs` tests kill it.
- N2, no T2: survives, as forecast: no line catches it. But 28 rows change and the verdict turns to PASS. Without
  T2, L3 with the floor off touches down 0.78-0.87 s after contact, at 0.945-0.954 of hover thrust.
  - The inherited test `failsafe_land.rs`'s `the_lander_holds_x_y_descends_at_its_rate_and_stops_at_z_min` kills it
    ("Still in the air at 1 m: no touchdown, however long"). So do `land2.rs`'s two T2 tests.
  - That inherited test is T2's case: an estimate held still in the air, with the setpoint at `z_min`.
- N3, no T3: survives the rows, as forecast. All 90 rows are unchanged. `land2.rs`'s T3 test kills it.
- F, unregistered (the loop test's probe): with `simulate_pos_faults`' thrust feed removed,
  `sim/tests/land2.rs::simulate_pos_feeds_the_thrust` fails.

**What it shows.**
- T2's 0.9 does both jobs. It delays the touchdown in L3 with the floor off, and it keeps the rule off a drone held
  still in the air. With the floor off, L3's commanded thrust on the floor sits near 0.95 of hover (N2's rows) and
  takes about 5 s to fall below 0.9.
- Why it sits there is not isolated. The forecast's mechanism, the D term acting on a sinking velocity estimate, is
  not shown: no diagnostic was run.
- It does not show what a real floor, accelerometer or motor model does. Nothing was armed.

**Forecast scored.**
- K2 (85%): hit. K3 (95%): hit.
- Thrust alone, L1 and L2, P1-P9 (80%): hit. My hand estimate of about 1.4 s is in the measured 1.150-1.608 s.
- Thrust alone, L3 with the floor on, P9 (70%): hit.
- Thrust alone, L3 with the floor off: P2 (70%) hit. P9 (40%) failed, as I thought likelier.
- Both rules, L3 floor off, as thrust alone: hit.
- PASS (30%): FAIL, as I thought likelier.
- The inherited suite (90%) and the identity check (90%): hits.
- Me, a loop missing the feed (15%): no, and probe F shows the test would see it.
- K1 (90%) and the regression run all identical (80%): hits.
- Mutants: N1 and N3 survive as forecast. N2 survives as forecast, but its rows show the latency tradeoff, which I
  did not forecast.
- Not forecast: `simulate_pos` needed a new faults entry.

## E1-sim-land2 diagnostic forecast (session 29; unregistered, written after the recorded result ec2005d, before any diagnostic code or run)

**Why.** Scott on #77, "merge 78 and proceed as recommended" (relayed by murmur-dance-85): option (c), a diagnostic of why
L3's commanded thrust stays near 0.95 of hover for about 5 s after contact with the floor off. It is not registered:
no pass line, and no new rows in the record.

**What it will read.** `hover_land2 --diag` reads L3's four trigger rows with the thrust rule alone, the floor off, and
the floor on for contrast. Domain: estimated-state sim, closed loop; every parameter PLACEHOLDER. At every position
update from first contact to touchdown it reads:
- the commanded thrust over m g;
- the height controller's three terms in m/s^2: P = kp_z (z_sp - z_hat), D = kd_z (v_sp - v_hat) and I = ki_z integ_z;
- z_hat and v_hat.

It prints these at contact + 0.5, 1, 2, 3 and 4 s and at the last update before touchdown, with medians over the
interval. The loop gains a per-update controller record, and `PositionController` gains a read-only getter for its
integrator. Neither changes what flies. A regression check of the binaries that run `simulate_out` will show it.

**Hypotheses** (with the floor on, v_hat sits near 0 after contact, E1-sim-land (floor)'s diagnostic):
- H1, 60%: the D term on the sinking velocity estimate holds the thrust up.
  - With the floor off, v_hat sits near -0.2 m/s (session 26's diagnostic), so D is about +1.0 m/s^2. Then:
    - the median D after contact is at least +0.5 m/s^2;
    - P is about -0.65 m/s^2;
    - the thrust falls below 0.9 only as I winds down, to about -1.3 m/s^2 at touchdown.
  - With the floor on, D stays within +-0.1 m/s^2.
- H2, 20%: D is small (under 0.2 m/s^2), and the integrator is what is slow: it starts near 0 or above at contact
  and winds slowly.
- H3, 10%: z_hat sits near the setpoint, -0.1 m, so P is small.
- H4, 10%: something else, such as the tilt term in the thrust, the f.z clamp or mixer saturation.

**What each would mean for step 2** (decided now, before the run):
- H1: the thrust is held up by the controller acting on a wrong velocity estimate. A T2 that ignores that would
  have to read the D term, which means reading the velocity estimate, the signal the thrust rule was made to avoid.
  So the cause points somewhere else, at the estimate or at Land's velocity setpoint. I stop and report, and register
  nothing.
- H2: a T2 relative to the thrust at the end of the descent could fire sooner, and still read no velocity. That
  points to E1-sim-land3, registered before any code.
- H3 or H4: stop and report.

**Me.** I read the controller's terms at a different instant than the controller used them, so the sum does not add
up to the thrust: 20%. The check: P + D + I + g, over g, must equal the recorded thrust ratio within 1e-3 at every
update, with the tilt factor included. Otherwise the diagnostic is void.

## E1-sim-land2 diagnostic (session 29; unregistered, forecast 9837c83)

`hover_land2 --diag` at 22953d6, clean tree, rustc 1.99.1, 2026-12-11T01:55:23Z. L3, the thrust rule alone, the four
triggers; estimated-state sim, closed loop; every parameter PLACEHOLDER. No pass line, and no rows enter the record.
- The sum check held. (P + D + I + g) x zb_z / g equals the commanded thrust ratio within 3.59e-5 at every update, so
  the terms are the ones the controller used.
- The recording changes nothing else, though the first version did. At 22953d6 the record was a `PosTrace` field.
  pos_out's and pos_bias's C1 compare `PosTrace` by its Debug text, so both voided in the regression check, and no
  other output moved. The record moved to `simulate_out_rec` (9c60ac5), and `simulate_out_faults` calls it with no
  record.
  - At 9c60ac5, the seven binaries that run `simulate_out` are byte-identical to 1384ab7, with provenance and
    wall-clock masked. They are hover_land, hover_land2, throw_pos, pos_out, pos_bias_lo, pos_qa and pos_bias. A
    planted digit registers.
  - The diagnostic, re-run there from a clean tree, prints the same output, with sha and path masked.

| floor, row | median from contact + 0.5 s: thrust / m g; P, D, I (m/s^2); vz_hat (m/s) | at the last update before touchdown: thrust / m g; D; I |
|---|---|---|
| off: knock / stale / battery / geofence | 0.925 / 0.923 / 0.920 / 0.920; P -0.719 / -0.710 / -0.712 / -0.712; D 0.630 / 0.662 / 0.651 / 0.651; I -0.646 / -0.713 / -0.716 / -0.716; vz_hat -0.1259 / -0.1323 / -0.1302 / -0.1302 | 0.894 / 0.893 / 0.892 / 0.892; D 0.906 / 0.905 / 0.897 / 0.897; I -1.269 / -1.280 / -1.285 / -1.285 |
| on: knock / stale / battery / geofence | 0.904 / 0.893 / 0.895 / 0.895; P -0.800 / -0.802 / -0.798 / -0.798; D -0.007 / -0.038 / -0.024 / -0.024; I -0.160 / -0.203 / -0.210 / -0.210; vz_hat 0.0015 / 0.0077 / 0.0048 / 0.0048 | 0.884 / 0.889 / 0.889 / 0.889; D -0.005 / -0.006 / 0.004 / 0.004; I -0.331 / -0.281 / -0.297 / -0.297 |

**H1 holds.** With the floor off, the D term on a sinking velocity estimate holds the thrust up. Its median after
contact is +0.63 to +0.66 m/s^2, where the forecast line was at least +0.5. With the floor on it is -0.04 to -0.01.
- P is about -0.71, against a forecast of -0.65.
- The integrator winds to -1.27 to -1.29 by touchdown, against a forecast of about -1.3.
- H2, H3 and H4 do not hold. The integrator winds at about the same rate floor on and off: -0.27 m/s^2 per s off
  (1 s to 4 s), and -0.30 on (0.5 s to 1 s).
- What the forecast did not say: D grows as the integrator winds, from about +0.27-0.48 at contact + 0.5 s to about +0.9
  at touchdown.
  - Each drop in thrust lowers the accelerometer reading with the floor off, so the estimate sinks faster.
  - From 1 s to touchdown, D takes back 0.43-0.49 of the integrator's 1.03-1.14 m/s^2.
  - The thrust falls at 0.56-0.58 of the rate the integrator alone would give.

**What it shows, and what follows by the rule written before the run.**
- The thrust stays up because the controller acts on a wrong velocity estimate. Under H1 the forecast's rule was to
  stop and register nothing, so E1-sim-land3 is not registered.
- That rule's reasoning was too narrow, and I say so here. I wrote that a T2 which ignores the D term would have to
  read the velocity estimate. It need not. A T2 on the controller's position and integral terms, m (g + P + I) zb_z,
  reads z_hat and the integrator and not v_hat.
  - From the diagnostic's P and I at contact + 1 s with the floor off, (g + P + I) / g is 0.912 (knock) and 0.899
    (stale, battery, geofence). The commanded thrust at that update was 0.945-0.955.
  - In the in-air case T2 guards against (an estimate held still at `z_min`), P is about 0 there, so the quantity
    stays near 1.
  - This is a candidate, not a result. It also ties the Lander to the controller's internals.
  - Whether to register it is Scott's decision.
- Not shown: what a real accelerometer on a real floor reads, and how the estimate behaves on hardware. Nothing was
  armed.

**Forecast scored.**
- H1 (60%): hit. Its numbers were D at least +0.5 (hit), P about -0.65 (-0.71, close) and I about -1.3 at touchdown
  (hit).
- Floor on, D within +-0.1: hit.
- My v_hat expectation, about -0.2 from session 26's diagnostic, was for the old floor-blind run with the existing
  rule. Here the median is -0.13, and v_hat sinks to -0.18 by touchdown.
- Me, terms read at the wrong instant (20%): no. The sum check held.
- Not forecast, about me: the record I put in `PosTrace` broke two registered controls' Debug comparison. The
  regression check caught it before any result was written down.

## E9-sim-izone2 registration (session 32, #37; committed before any E9-sim-izone2 code or run)

**Question (#37).** E9-sim-izone's stillness rule removed the heavy plant's cliff but failed two lines. L1 failed at
x 1.3 (B 279) on speed. L3 failed because 8 of 15 binaries and murmur-sim moved, through slow drift from a wrong attitude
estimate and a steady gust. Session 15 named three follow-ups. Scott (2026-12-11, via the coordinator) asked for one of
them, registered before any code, with the Land touchdown rules (P8, P9, and T2's 0.9 of hover against the firmware's
mass) covered at the mass variants. The default stays zone-only unless the registered result says otherwise and Scott
agrees.

**The candidate: z only (decided unless Scott objects).** `PositionGains` gains a switch, `i_still_z`, off by default.
`PositionGains::z_rule()` is the default gains with `i_still_time` = 0.5 s and the switch on. With it:
- x and y integrate only inside the zone (|ep| < `i_zone` = 0.3 m), as now.
- z also integrates outside the zone, on its own error only, while both of these hold: |ep_z| >= `i_zone`, and the
  vertical speed |v_z| has stayed below `i_still_speed` = 0.3 m/s for at least `i_still_time`. Any faster sample resets
  the timer.
- `i_still_time` infinite turns it off, as for the stillness rule. So the inherited tests' `old()` gains and
  `throw_izone`'s `old_rule` stay zone-only whatever the default is. `still_rule()` sets the switch off explicitly.
- It adds no number. `i_zone`, `i_still_speed` and `i_still_time` are session 15's.

Why this one:
- Mass is a z problem. The feed-forward error a heavier plant leaves is vertical.
- Session 15's L3 movers were x-y regimes: a wrong attitude estimate drifting, and a steady gust. A rule that reads only
  z's error and z's speed can't fire there unless z itself sits outside the zone and stalls.
- Part of L1's miss is the wait for x-y. The stillness rule needs |v| under 0.3 m/s in all three axes, and a throw's x-y
  settles later than its z. The z rule starts when z alone has stalled.
- A faster rate outside the zone keeps session 15's trigger set, so it would keep L3's movers.
- Gating on the estimate's health needs a health signal. The L1 throws fly on the true position, so these rows couldn't
  test it.

**Domain.** Throws: estimated-attitude, ideal-position sim, with the release heading and tilt from the IMU- and
Lighthouse-model sim (E9-sim-izone's). Hover: ideal-state sim. Land: L1 ideal-state sim, L2 estimated-attitude,
ideal-position sim, L3 estimated-state sim (closed loop), as E1-sim-land2. Every parameter is PLACEHOLDER. The plant's
mass varies, with max thrust fixed. The firmware keeps micro45's mass, in the controller and in T2's thrust ratio.

**Code.**
- murmur-core `control`: the switch and `z_rule()`. With the switch off, `update` computes what it computes now,
  operation for operation.
- sim: `simulate_out_split(plant, model, gains, ...)` is `simulate_out_rec` with two changes. The plant (dynamics,
  forces, motor limit) and the model (controllers, mixer, thrust ratio) are separated as in `simulate_split_faults`, and
  the position gains are a parameter. `simulate_out_rec` calls it with (qp, qp, the default gains). The Land rows' L3
  needs it.
- A new binary, `bin/izone2`. It reuses `bin/throw_izone`'s throw harness and `bin/hover_land2`'s Land rows through
  `sim::exp`, with their items made `pub` and no behavior changed.

**Throw rows.** E9-sim-izone's base: 48 conditions x 300 throws, its seeds and draws, with H, T, B and M as there.
- Controls. Any mismatch VOIDs the run (exit 2) before any other row.
  - C1-C3: the zone-only rule reproduces E9-sim-sens's nominal, x 1.3 and x 1.15 rows, as `throw_izone`'s C1-C3 do.
    The references are computed by `bin/throw_sens`'s harness at the same commit (`refrows::sens_row`).
  - C4: the stillness rule at x 1.3 reproduces E9-sim-izone's recorded row: H 0.037, T 0.018, B 279, sums 13,393 / 384.
    These are pinned from the record ("E9-sim-izone result").
- The candidate at nominal and at x 0.9, 1.15, 1.2, 1.25 and 1.3. Also reported, with no line: x 0.7, 1.4 and 1.5.
- The zone-only rule at x 0.9, 1.2 and 1.25, for comparison. C3 is its x 1.15.

**Land rows.** E1-sim-land2's 90 rows, with its seeds and 25 s: L1-L3 x four triggers at t0 = 10 s and no trigger x
rules {existing, thrust, both} x floor {on, off}. They run at plant mass x 0.7, 0.9, 1.0, 1.15, 1.2, 1.25 and 1.3,
under the zone-only rule and under the candidate: 1,260 rows. Each row prints P1-P9 as `hover_land2` does, plus the rule
that fired, the time from contact and the thrust ratio at touchdown.
- K1 (VOID if it fails). At x 1.0 under the zone-only rule, all 90 rows equal `bin/hover_land2`'s at the same commit,
  field for field. The comparison runs its `row` through `sim::exp`. For L3, that also checks
  `simulate_out_split(qp, qp, default)` against `simulate_out_rec`.

**Pass lines.**
- **L1, throws.** With the candidate, x 0.9, 1.15, 1.2, 1.25 and 1.3 each give B >= 285 in all 48 conditions, and
  M >= 0.
- **L2, nominal.** With the candidate, two things are bit-equal to the zone-only rule's: the nominal throw row's
  per-throw outcomes (ok, crash, RMS), and the 90 Land rows at x 1.0, field for field.
- **L3, other regressions.** The check runs at a commit where the candidate is the default. Every existing binary's
  output must be identical to the candidate commit's, provenance and wall-clock masked. That covers the 26 binaries in
  `bin` other than cflog and fig, murmur-sim with its CSVs, and fig's files. Two movers follow from construction. They
  don't count against L3 if they move only as stated here:
  - `throw_sens`, which flies the default: its mass rows (#9) at x 1.3 and 1.5, and the summary lines that read them;
  - `throw_izone`, whose C2 compares the zone-only rule against `throw_sens`'s harness: it VOIDs at C2 (exit 2).
  Any other difference fails L3, and that binary's registered lines are then re-checked and reported. The commit after
  puts the default back to zone-only.
- **L4, hover with a heavy plant.** A new test file, `sim/tests/izone2.rs`, in ideal-state sim. E1-sim's scenario: hover
  at 1 m from the ground, 20 s, gyro noise 0.05, seed 7, plant x 1.3, firmware nominal. With the candidate, the RMS over
  10-20 s is < 0.10 m and the peak z is < 1.10 m. The zone-only rule fails the RMS line; that's the control.
- **L5, Land never in the air.** With the candidate, P8 holds in every trigger row of the thrust and both rule sets,
  floor on and off, L1-L3, at x 0.9, 1.15, 1.2, 1.25 and 1.3: 240 rows.
- **L6, Land, no line lost to the candidate.** Each of P1-P6, P8 and P9 that holds in one of those 240 rows under the
  zone-only rule also holds under the candidate. P7 is held to the same rule on their 60 no-trigger rows.
- Reported, with no line:
  - every P line per row, for both rules and every mass. That's how T2's 0.9 against the firmware's mass behaves at the
    mass variants;
  - the existing-rule rows, and x 0.7.
- The inherited tests stay untouched and pass.

**The default (decided unless Scott objects, before the run).** The default changes only if L1-L6 all PASS, and then
only with Scott's agreement.

**Regression check R0** (labelled; no new result). At the candidate commit, with the default zone-only, the same set as
L3 is identical to 0647d4e's, provenance and wall-clock masked. The one exception is `throw_izone`'s two gains lines,
which gain `i_still_z: false`. A planted digit must register.

**Tests with the code** (new files):
- `core/tests/position_z.rs`, with the candidate:
  - an x-y error outside the zone never integrates, however long the drone is still;
  - a z error outside the zone integrates once |v_z| has been under 0.3 m/s for 0.5 s, and not before;
  - fast x-y motion doesn't reset the z timer, and fast z motion does;
  - |ep_z| under the zone with |ep| over it doesn't integrate.
  With the switch off, the outputs equal those of the gains without it.
- `sim/tests/izone2.rs`: L4, and the split of `simulate_out_split`. In a closed-loop hover, a 1.3x plant under the
  zone-only rule settles 0.30-0.45 m low, and its commanded thrust over the model's m g is 1.25-1.35. With the roles
  swapped (plant nominal, model 1.3x), it settles 0.30-0.45 m high. A plant/model swap anywhere in the loop fails one of
  these. R0 can't see such a swap, since plant = model there.

**Forecast.**
- C1-C4 reproduce: 95%. K1: 90%.
- L1 PASS: 45%.
  - x 0.9, 1.15 and 1.2 bit-equal to the zone-only rule, since they settle inside the zone: 70%.
  - x 1.25: B 287-296. x 1.3: B 281-292.
  - A miss would be speed again. The PID's slow pole, from s^3 + 5 s^2 + 8 s + 3, is at -0.54 1/s (tau 1.85 s).
- L2 PASS: 80%. The risk is a throw that holds z 0.3 m or more off its setpoint, nearly still in z, for 0.5 s while x-y
  moves.
- L3 PASS: 45%. The likeliest movers are the failing tails of the wrong-estimate rows (`throw_est2` and `throw_est3` at
  b = 0.2, `held_trigger`'s drift rows), where a drone may sink slowly. Next is `failsafe_diag`'s fingerprint, the
  widest net.
- L4 PASS: 85%, with RMS 0.001-0.01 m.
- L5 PASS: 75%.
- L6 PASS: 50%. The likeliest loss is P2 on the thrust-alone rows at x 1.3, or 1.25.
  - The candidate holds the heavy plant's extra weight in the integrator: ki_z I is about 0.3 g at x 1.3.
  - On the floor, T2 waits for that to unwind at ki_z x 0.1 m = 0.3 m/s^2 per second. That's about 10 s, against the
    25 s run.
- Reported rows:
  - P9 fails on the thrust-alone rows at every mass above x 1.0, under both rules, by that mechanism: 90%. T2 compares
    with the firmware's mass, and the integrator has to unwind the plant's extra weight before the commanded thrust
    falls below 0.9 of it.
  - At x 0.9, P9 holds: 80%.
  - At x 0.7, the zone-only rule touches down in the air (P8 fails) on the thrust rows: 50%.
- Me:
  - the switch-off path is not bit-identical: 10% (R0 catches it);
  - plant and model swapped somewhere in the new loop: 15% (the split test catches it);
  - a wrong count in a summary: checked by script.

**Not covered.**
- Hardware: nothing is armed. A real airframe's mass error is #34's scale.
- Joint variation: mass together with anything else.
- Position in the throws is ideal. On hardware, "still in z" would come from E2's velocity estimate. Only the Land rows'
  L3 is estimated-state.
- Max thrust is fixed, so a heavier plant with weaker motors is not here.

**Change to the split test (session 32, its own commit, after the code and before the test was written or run).** The
swapped case was wrong by my own arithmetic. With the plant nominal and the model 1.3x, P alone leaves the drone
(1/1.3 - 1) g / kp_z = 0.283 m high, not 0.30-0.45 m. That's inside the zone, so the zone-only integrator closes it, and
the case can't settle high at all. "A swap anywhere in the loop fails one of these" was a claim I hadn't checked. What
replaces it:
- The heavy case stays as registered: 1.3x plant, zone-only, closed loop, 0.30-0.45 m low, thrust over the model's m g
  1.25-1.35.
- The test also checks that the estimate stays with the truth in that hover.
- Each plant or model use in `simulate_out_split` is swapped in turn in a scratch copy and the test is run against it.
  Which swaps it kills is reported, and so is any it can't see.
No pass line changes.

## E9-sim-izone2 result (session 32; registration above unchanged, with its split-test change at 827fc51)

**Runs** (rustc 1.99.1, release, every tree clean):
- The registered run: `bin/izone2` once, at bcbcd91, from 2026-12-13T04:42:28Z to 04:44:12Z (103 s), exit 0.
- R0: the 26 binaries, murmur-sim and `fig all`, at 0647d4e and at bcbcd91, in scratch worktrees.
- L3: the same set at 90a83bd, the probe commit with the z rule as the default, against bcbcd91's outputs. R0 and L3 ran
  from 03:21Z to 04:42Z, overlapped. 6e0debc puts the default back, so its code is bcbcd91's.
- L4 and the split tests: `sim/tests/izone2.rs` at bcbcd91, at 04:46:47Z.

Domain:
- throws: estimated-attitude, ideal-position sim, with heading and tilt from the IMU- and Lighthouse-model sim;
- hover: ideal-state sim;
- Land: L1 ideal-state sim, L2 estimated-attitude ideal-position sim, L3 estimated-state sim (closed loop).
Every parameter is PLACEHOLDER. "Candidate" means `PositionGains::z_rule()`.

**Controls.**
- C1-C3 reproduce E9-sim-sens through `throw_sens`'s harness: 298 / 14,304 / 96; 0 / 0 / 384; 294 / 14,152 / 248.
- C4 reproduces E9-sim-izone's stillness rule at x 1.3: B 279, sums 13,393 / 384.
- K1 held: 90 of 90 Land rows at x 1.0, zone-only, equal `hover_land2`'s field for field.
- R0 held: 27 of 28 outputs are identical to 0647d4e's, as are murmur-sim's 3 CSVs and fig's 20 files. A planted digit
  registers in each. The one difference is `throw_izone`'s two gains lines, which gain `, i_still_z: false`; with that
  removed, the file is identical.

**Lines.**

| line | result |
|---|---|
| L1, candidate at x 0.9, 1.15, 1.2, 1.25, 1.3: B >= 285 in all 48, M >= 0 | PASS: 298 / 294 / 289 / **285** / 288; x 1.25 sits on the line (M 0.000) |
| L2, candidate nominal bit-equal to zone-only: throws, and the 90 Land rows at x 1.0 | PASS |
| L3, every other binary's output identical with the candidate as the default | **FAIL**: 12 binaries move beyond the two predicted movers |
| L4, x 1.3 on E1-sim's hover: candidate RMS 10-20 s < 0.10 m and peak < 1.10 m; zone-only fails | PASS: 0.0022 m, peak 1.0000 m; zone-only 0.3679 m |
| L5, candidate: P8 in the 240 trigger rows at x 0.9-1.3 | PASS: no touchdown in the air |
| L6, no Land line lost to the candidate (1,980 row-lines) | PASS |

**Throw rows** (H 0.037 and T 0.018 in every row; B of 300; sums ok / crash):

| plant mass | candidate | zone-only | stillness rule (E9-sim-izone) |
|---|---|---|---|
| x 0.7 (reported) | 300, 14,400 / 0 | 63 (E9-sim-izone) | 300 |
| x 0.9 | 298, 14,304 / 96 (bit-equal to zone-only) | 298 | 298 |
| x 1 | 298, 14,304 / 96 (bit-equal) | 298 (C1) | 298 |
| x 1.15 | 294, 14,152 / 248 (not bit-equal) | 294 (C3) | 294 |
| x 1.2 | 289, 13,872 / 288 | 288, 13,827 / 288 | 294 |
| x 1.25 | 285, 13,717 / 308 | 63, 3,195 / 308 | 287 |
| x 1.3 | 288, 13,850 / 384 | 0, 0 / 384 (C2) | 279 (C4) |
| x 1.4 (reported) | 274, 13,250 / 504 | - | 229 |
| x 1.5 (reported) | 208, 10,229 / 988 | - | 133 |

- The crash counts at each mass are the same under every rule.
- Against the stillness rule, the z rule is faster above x 1.25: 288 against 279 at x 1.3, 208 against 133 at x 1.5.
  It is slower below that: 289 against 294 at x 1.2, 285 against 287 at x 1.25.
- x 1.25 comes out lower than x 1.3. My unprobed reading is a gap in the hand-off. At x 1.25, P alone leaves the drone
  0.307 m low, so the z rule works only on the last 7 mm before |ep_z| falls below the zone. The zone rule then takes
  over only once the x-y errors are inside it too.

**Land rows** (P8 / P9 over the 48 trigger rows of the thrust and both sets, per rule and mass; thrust alone, time from
first contact to touchdown):

| plant mass | zone-only | candidate |
|---|---|---|
| x 0.7 (reported) | 48 / 48; 0.60-0.65 s; P7 0 of 12 (the hover sits 0.37 m high) | 48 / 48; 0.79-0.87 s; P7 12 of 12 |
| x 0.9 | 48 / 48; 0.79-0.95 s | the same rows |
| x 1.0 | 48 / 40; 1.03-5.29 s (E1-sim-land2's) | the same rows |
| x 1.15 | 48 / 20; 6.03-6.55 s | the same |
| x 1.2 | 48 / 20; 7.60-8.26 s | the same |
| x 1.25 | 48 / 20; 9.27-9.84 s | 9.28-9.84 s |
| x 1.3 | 48 / 20; 4.13-5.19 s; P7 0 of 12; P5 fails in the 8 L1 and L3 knock rows, P1 in the both set's 2 L2 knock rows | 48 / 20; 10.89-11.48 s; P7 12 of 12 |

- No row touches down in the air, at any mass, under either rule.
- **On the thrust-alone rows, P9 fails in all 24 at every mass from x 1.15 up, under both rules.** T2 compares the
  commanded thrust with 0.9 of the firmware's hover thrust. Above x 1.0, the integrator holds the plant's extra weight,
  and on the floor it unwinds at ki_z x 0.1 m = 0.3 m/s^2 per second.
- In L3 with the floor off, at x 1.15 and up, the thrust and both sets never touch down in 25 s (P2 and P6 fail),
  under both rules.
- The default at x 1.3 is a different case. Land starts the height setpoint at the fed-back z, which removes the P term
  that was holding the extra weight. So the drone reaches the floor 0.93 s after the trigger, not about 3.4 s.
  - That's faster to touch down: 4.1-5.2 s.
  - P5 fails on the knock rows, because x-y has not come back by contact.
  - P1 fails on L2 knock in the both set, with Land latched at 10.000 s, so it fails on P1's never-Kill half. That
    wasn't investigated.
- With the candidate at x 1.3, the thrust-alone rows touch down at 24.16-24.87 s, against P2's 25 s. So L6 held by
  0.13-0.84 s.
- The existing-rule rows are as E1-sim-land at every mass: L3 with the floor off never touches down.

**L3, what moved** (bcbcd91 against 90a83bd).
- Identical: 14 of 28 outputs:
  - gyro_cal, hand_throw, held_trigger_diag, hover_land, hover_land2, pos_bias, pos_bias_lo, pos_lh, pos_qa,
    throw, throw_heading_diag, throw_pos;
  - murmur-sim with its CSVs; fig's 20 files.
  Session 15's gust (`step_and_gust`) and E9-sim-hand's gate throws are among them.
- Predicted movers:
  - `throw_sens`: #9 at x 1.3 (0 to 288) and x 1.5 (0 to 208), and its summary lines. Mass moves from rank 3 (F 0.364) to
    rank 5 (F 0.000). Also #11's motor time constant 0.08 s row, not predicted: in-flight fixes per throw 431 to 433, and every
    throw still crashes.
  - `throw_izone`: VOID at C2, as predicted. Its old-rule gains line also prints `i_still_z: true`, which I didn't
    predict.
- Unpredicted movers:
  - `throw_heading`: 130 lines;
  - `held_trigger`: 44 lines, only the crash columns;
  - `throw_est3`: 15 lines;
  - `throw_detect`, `throw_detect2`, `throw_detect3`, `throw_lh` and `throw_lh2`: their control C2 and C5 rows, and
    throw_lh's and throw_lh2's sigma x20 and m 8 stress rows;
  - `throw_est` and `throw_est2`: one b = 0.2 row each;
  - `pos_out`: two circle rows in closed loop at L = 1, both ablations already metres off (A0, A2);
  - `failsafe_diag`: one row, and its fingerprint, 56bd2d356639c714 to a00a34d320be5c83.
- In every moved throw row, the success and ok counts are unchanged. Checked by script for throw_heading, throw_est,
  throw_est2, throw_est3, held_trigger, the C2 and C5 rows, and the stress rows.
  - What moves is how failed throws fail. throw_heading has 1,296 fewer crashes and as many more unsettled.
    held_trigger has 2,944 fewer crashes. The sigma x20 rows go from 374 to 155 crashes (throw_lh), and from 371 to
    144 (throw_lh2).
  - One row goes the other way: throw_est3's gate, e0 0.5, b 0.01, 100 ms, from 43 to 44 crashes. failsafe_diag's
    one row is the same condition.
  - Every printed verdict line in the movers is unchanged.
- So the z rule doesn't fire in x-y regimes, but it does fire in failed recoveries. The record would not reproduce with
  it as the default, which is what L3 tests. My reading, not probed: a wrong attitude estimate leaves a failing throw
  sinking slowly, z stalls outside the zone, and the rule holds it off the ground.

**The default.** It stays zone-only. This was decided before the run: the default changes only if L1-L6 all PASS, and
L3 failed. The z rule stays opt-in as `PositionGains::z_rule()`.

**Split test and mutants** (bcbcd91 and a scratch copy of it):
- In closed loop, a 1.3x plant under zone-only hovers 0.3678 m low, at a thrust ratio of 1.3000 against the model's
  m g. The estimate is 0.05 mm from the truth.
- At touchdown the Lander reads the same thrust ratio the controller recorded, to the bit.
- Of nine plant/model swaps in `simulate_out_split`, the tests kill five: forces, controller airframe, both thrust
  ratios, and dynamics. The four survivors fly nothing differently here:
  - the initial target, which the first update overwrites;
  - the rate loop, which reads only the inertia;
  - the mixer's geometry and the motor limit, which are the same in plant and model.
- An unmutated baseline survives.

**Forecast scored.**
- Hits:
  - C1-C4 (95%) and K1 (90%);
  - L1 PASS (45%) and x 1.3 at 281-292 (288);
  - L2 (80%);
  - L4 (85%), with RMS in the 0.001-0.01 m band;
  - L5 (75%); L6 (50%);
  - P9 failing on the thrust-alone rows above x 1.0 under both rules (90%), and holding at x 0.9 (80%);
  - the L3 movers I named: throw_est2, throw_est3, held_trigger, failsafe_diag;
  - the two "me" items at 10% and 15% did not happen.
- Misses:
  - L3 (45% PASS): FAIL. I didn't name throw_heading, the detect and Lighthouse controls, pos_out or throw_est, or
    throw_sens's #11 row.
  - x 1.15 and x 1.2 bit-equal to zone-only (70%): only x 0.9 was.
  - x 1.25 at 287-296: it was 285.
  - x 0.7 touching down in the air under zone-only (50%): it didn't, in any row.
  - L6's likeliest loss, P2 at x 1.3: it held, by 0.13 s.
- Me, not forecast:
  - the split test's swapped case was wrong by my own arithmetic (corrected at 827fc51, before it ran);
  - my first mutant runner passed cargo two test filters, so it errored and read every mutant as killed. The
    unmutated baseline I added caught that;
  - my first try at the revert commit renamed the probe commit instead (caught by a diff before any push);
  - a sign error in a new unit test's probe.

**What this does not show.**
- Hardware: nothing was armed. Joint variation. Weaker motors with a heavier plant.
- The throws fly on the true position. "Still in z" on hardware would come from E2's velocity estimate.
- Why the z rule changes failed recoveries, and why x 1.25 is below x 1.3. Both readings above are unprobed.
- Whether T2 should read the plant's own hover thrust, which the firmware doesn't know. That's a finding for #77's rule,
  not part of this registration.

## REF-bench addendum registration (session 33, #42; committed before anything is powered, logged or weighed)

**What this adds.** REF-bench (session 17, above) stands unchanged: every line, computation and prediction in it is kept.
This adds REF-mass, which REF-bench did not have, and fixes the bring-up details of REF-imu's still logs, which
REF-bench left open. Scott does every hands-on step. Nothing is armed, and the props are off for every log here (they
go on only for the whole-build weighing, with the battery in and the motors never armed). The bring-up checklist is a
comment on #42, not a file.

**Domain.** bench, reference platform (Crazyflie 2.1 Brushless). Never flight. Neither number is murmur's airframe or
IMU; each is a proxy, labelled as such, until #43-#45 measure murmur's parts.

**Safety (CLAUDE.md rule 12).** On the 2.1 Brushless, arming alone spins the motors: its defconfig sets
`CONFIG_MOTORS_REQUIRE_ARMING=y`, and armed motors run at `CONFIG_MOTORS_DEFAULT_IDLE_THRUST`, default 7000
(crazyflie-firmware `configs/cf21bl_defconfig` and `src/modules/src/Kconfig`, read in session 33 by `gh api`; Bitcraze's
arming page says a brushless platform should use "an idle thrust that spins the motors"). So "never armed" is the
barrier, and props off is the second one. The `health` and `motorPowerSet` parameter groups also drive the motors
and are never written.

### REF-mass (#34, #37, #86; the reference build's mass against the mass its firmware is configured for)

**The scale (maker's claims, not measured).** HOTO Smart Kitchen Scale, model QWCFC001 (FCC ID 2AZB9-QWCFC001), from
its manual, international edition V1.3.20241016 (https://3d.nice-cdn.com/upload/file/D6000076-_V1.3.20241016.pdf, text
extracted in session 33):
- capacity 3000 g, minimum 1 g; "Measurement accuracy: 0.1g (weight<1000g)/1g(weight<3000g)", which reads as the
  display step, so d = 0.1 g at the masses here;
- operating temperature 10-40 °C; 3 AAA batteries; a flashing battery symbol means replace them;
- "put this product on a hard and flat horizontal plane before turning it on"; a display that fails to zero means
  the same; it switches itself off after 180 s with no operation; pressing the knob while on re-zeroes (tare).
- Another edition of the manual (https://device.report/manuals/smart-kitchen-scale-user-manual-hoto-technology) and
  the maker's spec sheet (https://hoto.ph/products/hoto-smart-kitchen-scale) give "Measurement accuracy: 0.1-0.5g".
  Both returned 403 to my fetch. The figure is in search-result excerpts of device.report's copy and of resellers'
  listings; neither page was read in full.

**Why this scale is enough (reasoning, not a measured result).** The maker's 0.5 g is 1.3% of the firmware's 39.3 g.
The nearest breaks x_ref is compared with are 15% away (#86: P9 fails at every x from 1.15 up; #37: the registered
interpolation's 1.155), and #37's zone cliff is 24.5% (k* = 1.245). So the scale can place a build on one side of them
unless the build sits within about 1.5% of a break.

**Check weight.** The registered one is US nickels: 5.000 g nominal each (US Mint,
https://www.usmint.gov/learn/coins-and-medals/circulating-coins/nickel, "5.00 g"), with a legal tolerance of 0.194 g a
coin (31 U.S.C. § 5113(a), https://www.law.cornell.edu/uscode/text/31/5113: "The weight of the 5-cent coin may vary not
more than 0.194 gram"). 8 nickels, 40.000 g nominal, near the build's mass. Circulated coins wear light, so the newest
he has. The alternative, if Scott buys one: a certified 20 g or 50 g weight, class F1 or M1, entered at its certified
value and tolerance from its certificate.
- Its bound is T_c = n x 0.194 g for n nickels (1.552 g for 8, 3.9%), or the certificate's tolerance.
- Nickels catch a gross scale fault (a wrong unit, a span error of several percent), not a 1% one. A certified weight
  would tighten that. Either way the check is reported with its bound.
- No check weight: the result is reported, labelled "scale unchecked".

**Inputs recorded with the result.** The scale's model and battery state; the check weight (type, count, the coins'
years if nickels); the room temperature if a thermometer is to hand, else "not measured"; and the build as it will fly:
which deck is on top and which below, pin headers, battery (model, and a label per battery), the four props, and prop
guards or the battery holder deck if fitted.

**Procedure.** Fresh batteries in the scale; a hard, level surface; no fan or draft. Power on with the pan empty and
wait for 0.0 g. If the scale switches itself off, power on, wait for 0.0 g empty, and carry on.
1. Check weight: tare, place, read, lift off; 3 times, re-taring before each place.
2. The full flying build, battery in, props on as flown, the Crazyflie switched off: tare, place, read, lift off;
   5 times. The empty pan must read 0.0 g before each place; if not, re-tare and repeat that read.
3. Linearity: the build and the check weight on the pan together, 3 reads.
4. Each part on its own, 3 reads each: the bare airframe (motors, no decks, battery or props); the Lighthouse deck; the
   SD deck with its card in; each battery; the four props together; pin headers together; guards or holder deck if
   fitted. A part that reads under 1 g, or 0.0 g, is weighed by difference on top of the check weight.
5. The readings are typed into the result's issue comment on #42, with the time.

**Fail closed.**
- VOID (no number from this scale session is used) if the check weight's median read is outside nominal +- (T_c + d).
- No m_fly from fewer than 5 whole-build reads.

**Derived.**
- m_fly: the median of the 5 whole-build reads; spread: their max - min.
- u_m = max(d/2, spread/2). The check result is reported beside it, scaled to m_fly (error x m_fly / nominal); it is
  not folded in, because the nickels' tolerance would swamp the scale's.
- Linearity: the build-plus-weight median against the sum of the two medians, within 2d. Reported.
- Sum check: the parts' medians summed against m_fly, within (n + 1) d / 2 for n parts weighed directly (each read
  rounds by up to d/2); parts by difference count twice. Reported either way; a miss flags the parts, not m_fly.
- x_ref = m_fly / m_fw, u_x = u_m / m_fw. m_fw is `CF_MASS` in `src/platform/interface/platform_defaults_cf21bl.h` at
  the crazyflie-firmware release flashed at bring-up. At tag 2026.08 it is 0.0393 kg, with the comment "The Crazyflie
  2.1 Brushless with propeller guards, 350mAh battery, and Lighthouse deck weights 39.3g" (read in session 33 by
  `gh api`). If the flashed release is not 2026.08, m_fw is re-read at its tag before x_ref is computed.
- The vendor's own configuration, from the parts: airframe, Lighthouse deck, one 350 mAh battery, props and guards,
  against 39.3 g. Without guards it is reported without them, labelled.

**What it feeds, and what it does not replace.**
- #37, #86 and #34's plant-mass rank, as a proxy: x_ref is placed against #86's P9 (fails at every x from 1.15 up,
  holds at 0.7 and 0.9) and #37's breaks (1.155 interpolated, the cliff at 1.245). It says how far one real build sits
  from its vendor's configured mass, which is the kind of error those breaks are about. It is not murmur's mass error.
- The firmware-mass PLACEHOLDER, micro45's 0.045 kg (`QuadParams::micro45` in `crates/sim/src/lib.rs`; the sim's plant
  mass and murmur's `Airframe::mass`): m_fly is reported against it and does not replace it. Its comment ties it to
  murmur's first printed airframe being weighed, and the Crazyflie is not that airframe. If Scott decides murmur's
  firmware will fly the Crazyflie itself, m_fly becomes that build's `Airframe::mass`, measured. Decided unless Scott
  objects.

**Prediction.** From Bitcraze's figures only: 39.3 g for guards, a 350 mAh battery and the Lighthouse deck; the
Lighthouse deck 2.7 g and the SD deck 1.7 g (deck table, https://www.bitcraze.io/documentation/system/platform/cf2-expansiondecks/).
- m_fly in [37, 44] g, so x_ref in [0.94, 1.12]: under 1.15, where #86's P9 and #37's zone rule hold in sim.
- The sum check and the linearity check hold. The nickels pass.

**What it does not show.** murmur's airframe mass; the inertia; whether the Crazyflie's default controller reads
`CF_MASS` at all (the Lee, Mellinger and Brescianini controllers do; the default is not checked here); flight.

### REF-imu still logs at bring-up (#5; REF-imu's lines and computations above unchanged)

**What each number replaces** (sim PLACEHOLDERs; proxies until murmur's IMU is measured):
- noise density N, per axis: gyro white noise 0.05 rad/s and accelerometer noise 0.05 m/s^2 per 1 kHz sample (as
  REF-imu: N sqrt(1000 Hz));
- gyro bias, the still mean: the sim's constant `ImuParams::gyro_bias`, swept to 0.05 and 0.2 rad/s;
- turn-on bias spread, new here (#5 asks for "its spread over power cycles"): no sim counterpart; the sim's bias is
  constant per run. Reported;
- warm-up drift, new here: no sim counterpart; `crates/sim/src/lib.rs` lists "bias drift with temperature" as not
  modelled. Reported;
- bias instability (the Allan deviation's minimum): nothing yet, as REF-imu;
- accelerometer bias: only from REF-imu's six-face log, as registered. A still log on one face gives none.

**Card config** (`config.txt` at the card's root; FAT32; read only at boot; format from crazyflie-firmware
`tools/usdlog/config.txt`, fetched in session 33). Only what REF-imu needs, so fewer variables and fewer dropped
samples. Logging starts at boot, so the warm-up is in the log:
```
1     # version
512   # buffer size in bytes
imu   # file name
1     # enable on startup (0/1)
on:fixedFrequency
1000  # frequency
1     # mode (0: disabled, 1: synchronous stabilizer, 2: asynchronous)
acc.x
acc.y
acc.z
gyro.x
gyro.y
gyro.z
baro.temp
```
Each log is stopped from cfclient (`usd.logging` = 0, which closes the file and writes its CRC) before power is
removed. A log cut by a power-off has no CRC and is VOID, per REF-bench.

**Runs.** Props off, motors never armed, for every log.
- Power: USB from the computer, battery unplugged, if the Brushless boots on USB alone; otherwise a battery charged
  full beforehand, so no charging current heats the board in the log. Which one is recorded (the M3 LED blinking with
  M2 solid means charging, per Bitcraze's getting-started page).
- Placement: flat on the table, the same spot each time, nothing touching the table: no typing on it, no fan, no
  machinery nearby.
- S1: REF-imu's still log, at least 30 min from boot. The one REF-imu needs.
- S2-S6: five turn-on logs, at least 5 min each from boot, with the power fully off for at least 10 min before each,
  so each starts near room temperature.
- F: REF-imu's six-face log, 60 s a face, as registered.
- Temperature notes, per log: room temperature if a thermometer is to hand, else "not measured"; time of day; heating
  or air conditioning on; sun on the table. `baro.temp` at the start and end comes from the log itself.

**Derived, beyond REF-imu's.** REF-imu's N, bias and instability are computed on the whole of S1, as registered.
- Warm-up drift, per gyro axis: S1's mean over its first 60 s against its last 60 s, with `baro.temp`'s mean over each.
  Also per degree C if `baro.temp` moved by at least 1 °C.
- Turn-on spread, per gyro axis: max - min over S2-S6 of each log's mean over [60 s, end).
- Informational: N and the instability on S1 from 5 min on, to show whether the warm-up moves them.
- The windowed means are code written after this registration merges and before any real log is read;
  `cflog ref-imu-still` already gives REF-imu's numbers.

**Prediction.**
- REF-imu's predictions stand.
- Turn-on spread under 0.05 rad/s on every axis, so under the sim's registered bias.
- `baro.temp` rises at least 1 °C between S1's first and last minute (the board warms on USB power).
- No log is VOID for missing samples: 7 variables at 1 kHz with a 512-byte buffer.

**What it does not show.** Motor vibration (#5's motors-on spectrum; never here); murmur's IMU or its mounting; bias
over a temperature range wider than one room's; flight.
