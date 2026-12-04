# murmur (murmur.dance)

Indoor micro-drone ecosystem built from COTS parts and 3D-printed frames, with a from-scratch flight
controller, indoor localization and swarm coordination. This is a learning project, documented in
public, warts included: see `BUILDLOG.md` and the blog at [murmur.dance](https://murmur.dance)
(source: [murmur-dance/murmur.dance](https://github.com/murmur-dance/murmur.dance)).

## Layout

| Path | What |
|---|---|
| `crates/core` | `no_std`, hardware-independent flight logic: math, position/attitude/rate controllers, mixer, failsafe. Same code runs in sim and on the MCU. |
| `crates/sim` | Host-side rigid-body simulator + acceptance tests that mirror `docs/EXPERIMENTS.md`. |
| `docs/EXPERIMENTS.md` | The experiments, pass lines and current status. |
| `BUILDLOG.md` | Dated engineering log. Failures stay in. |
| `CLAUDE.md`, `.claude/`, `scripts/hooks/` | Claude Code practices, settings and the acceptance-test guard. |
| `docs/KICKOFF-01.md` | First Claude Code session prompt. |

## Run

```
cargo test --release            # unit + acceptance tests
cargo run --release -p murmur-sim # prints a results table, writes out/*.csv traces
cargo run --release -p murmur-sim --bin throw      # E9-sim, hand-throw Monte Carlo, true attitude
cargo run --release -p murmur-sim --bin throw_est  # E9-sim-est, same throws, estimated attitude
cargo run --release -p murmur-sim --bin throw_est2 # E9-sim-est2, same throws, throw-mode accelerometer policy
scripts/hooks/test-guard-tests.sh # acceptance-test guard, both directions
```

## Status

Controller, mixer and a Mahony attitude estimator, in simulation only, with PLACEHOLDER airframe and
IMU numbers. No position estimator, no hardware, no radio yet. The sim numbers say the controller and
mixer are sane, that the estimator's plain accelerometer gate fails the throw-recovery pass line (#1),
and that a throw-mode accelerometer policy passes it with up to 0.2 rad of release tilt error (#13). With a
PLACEHOLDER hand wind-up, the plain gate exceeds that 0.2 rad before release in some guessed conditions; a pre-release
("held") policy stays under 0.04 rad (#17). Entered by an IMU-only trigger over a longer pre-release, it keeps tilt inside
the spec but the throws fail on heading, which nothing measures yet (#20). The release *heading* estimate has to be within
0.2 rad, or 0.1 rad with the tilt error at its 0.2 rad limit (#20). An IMU-only release detector fires 100 ms after
release, inside its budget, but also fires on some PLACEHOLDER wind-ups that hold the drone near 0 g (#23). Adding a gyro check that the motion
is torque-free removes those false fires, because the PLACEHOLDER hand turns the drone while it accelerates it; a hand that
does not turn it still fools both. As first built, the check needed the airframe's inertia to better than 10%. With a band on
the precession rate it holds its latency and false-trigger lines with the inertia ratio off by 20% either way (#25). With
a PLACEHOLDER two-station Lighthouse model, a yaw fix fused into the estimator puts the release heading within 0.04 rad (p95),
and the throw line holds with the band detector deciding when to arm (#29). As first built, the fix missed the heading spec at 4 times the sweep
noise or with the photodiodes a third as far apart; with its gates fixed, it meets it up to 5 times the noise (#30). They say
nothing about flight, or about real throws, until E1 and E9 run on hardware.
The architecture and plan document is not public yet; experiments and their pass lines are in
[`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md).

## License

Apache-2.0. Copyright 2026 Scott Friedman.
