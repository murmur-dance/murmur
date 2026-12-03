# murmur (murmur.dance)

Indoor micro-drone ecosystem built from COTS parts and 3D-printed frames, with a from-scratch flight
controller, indoor localization and swarm coordination. This is a learning project, documented in
public, warts included: see `BUILDLOG.md` and `blog/`.

## Layout

| Path | What |
|---|---|
| `crates/core` | `no_std`, hardware-independent flight logic: math, position/attitude/rate controllers, mixer, failsafe. Same code runs in sim and on the MCU. |
| `crates/sim` | Host-side rigid-body simulator + acceptance tests that mirror `docs/EXPERIMENTS.md`. |
| `docs/EXPERIMENTS.md` | The experiments, pass lines and current status. |
| `BUILDLOG.md` | Dated engineering log. Failures stay in. |
| `CLAUDE.md`, `.claude/`, `scripts/hooks/` | Claude Code practices, settings and the acceptance-test guard. |
| `docs/KICKOFF-01.md` | First Claude Code session prompt. |
| `blog/` | Draft blog posts. |

## Run

```
cargo test --release            # unit + acceptance tests
cargo run --release -p murmur-sim # prints a results table, writes out/*.csv traces
```

## Status

Ideal-state controller and mixer only. No estimator, no hardware, no radio yet. The sim numbers
say the controller and mixer are sane; they say nothing about flight until E1 runs on hardware.
Architecture and plan: `drone-ecosystem-architecture.md` in the Claude project.

## License

Apache-2.0. Copyright 2026 Scott Friedman.
