# murmur-wasm: murmur-sim live runs, C ABI, ABI version 1

murmur-sim's own code, built for `wasm32-unknown-unknown`, for live runs on murmur.dance (#57; the site side is
murmur-dance/murmur.dance#37). There is no JavaScript physics. The page calls these functions and draws the state.

**Labelling.** Anything a reader sees from a live run is "a live run of murmur-sim @ <commit> in your browser, not a
result of record". The results of record are the registered runs in `docs/EXPERIMENTS.md`. `sim_info` gives the
string to show.

## What runs
The runs go through `murmur_sim::live::Live` (`crates/sim/src/live.rs`), a stepper for two scenarios.
`crates/sim/tests/live.rs` holds it to the record's `simulate`, bit for bit, on the same scenarios. It also checks
E9-sim's and E9-sim-est2's printed ok counts.

| scenario | `sim_new(scenario, seed)` | what it is |
|---|---|---|
| 1 | `seed` = gyro-noise seed (E1-sim: 7) | E1-sim. From rest on the ground at the origin, hover at (0, 0, 1) m, motors on from t = 0. Ideal state. |
| 2 | `seed` = initial-condition seed (E9-sim: 42) | E9-sim. Released at (0, 0, 2) m with a random attitude, spin and speed. Motors off until the arm delay, then throw mode, then hover at (0, 0, 1.5) m. |

Every airframe and sensor parameter is PLACEHOLDER (`QuadParams::micro45`, `docs/EXPERIMENTS.md` "Sim parameters are
placeholders"). The step is 1 ms. The position layer runs every 10th step; the attitude and rate layers and the
mixer run every step.

## Exports
All of them are `extern "C"`. In wasm, `u32` and pointers are `i32`, and `f64` is `f64`. The module imports nothing
and exports `memory`.

| export | returns |
|---|---|
| `sim_abi_version() -> u32` | 1 |
| `sim_info_ptr() -> *const u8`, `sim_info_len() -> u32` | The provenance string (ASCII, not NUL-terminated): commit, tree clean or dirty, rustc, ABI version and the label. Embedded at build time. |
| `sim_new(scenario: u32, seed: u32) -> u32` | A handle, >= 1. 0 for an unknown scenario. The run has the defaults below. Seeds 0 and 1 give the same run: the generator's state cannot be 0, so `Rng::new` stores `seed.max(1)`. |
| `sim_set(h: u32, key: u32, value: f64) -> i32` | 0 ok; -1 bad handle; -2 unknown key; -3 key fixed after the first step; -4 bad value. |
| `sim_get(h: u32, key: u32) -> f64` | The key's value. NaN for a bad handle or key. |
| `sim_step(h: u32, n: u32) -> i32` | Takes n steps of 1 ms. Returns n, or -1 for a bad handle. |
| `sim_state(h: u32, out: *mut f32, cap: u32) -> i32` | Writes the state row, at most `cap` f32s, into `out`. Returns 28 (the full row length), or -1 for a bad handle. |
| `sim_free(h: u32) -> i32` | 0 ok, -1 bad handle. A later `sim_new` may reuse the handle. |
| `sim_alloc(n: u32) -> *mut f32` | n zeroed f32s in wasm memory, for `sim_state`. Null for n = 0. |
| `sim_dealloc(ptr: *mut f32, n: u32)` | Frees an earlier `sim_alloc(n)`. |

Memory can grow on `sim_new` or `sim_alloc`, so make a fresh `Float32Array(memory.buffer, ptr, 28)` view after either.

## Keys
**Keys 1-5 are fixed once the run has taken a step.** Setting one before the first step restarts the run from its
start, and keeps any gains and setpoint already set.

| key | name | default | accepted |
|---|---|---|---|
| 1 | throw index: which draw of the initial-condition stream (E9-sim's throws are draws 0-299) | 0 | integer 0-100,000 |
| 2 | noise seed, scenario 2's gyro noise (scenario 1 uses `seed`) | 11 | integer 0-4,294,967,295 (0 and 1 give the same noise, as `seed` above) |
| 3 | arm delay, s (scenario 2; scenario 1 arms at 0 and ignores this key) | 0.15 | 0-10 |
| 4 | attitude: 0 the truth (ideal state); 1 murmur-core's Mahony estimator with the throw policy, IMU noise as E9-sim-est2 at b = 0 (estimated-attitude, ideal-position sim) | 0 | 0 or 1 |
| 5 | gyro noise sd, rad/s per sample (PLACEHOLDER) | 0.05 | 0-10 |

**Keys 10 and up can change between any two steps.** The position layer reads its gains when it next runs, at
most 9 steps later.

| key | name | default |
|---|---|---|
| 10, 11, 12 | position P, D, I, sideways (`kp_xy`, `kd_xy`, `ki_xy`) | 4.0, 3.2, 1.0 |
| 13, 14, 15 | position P, D, I, height (`kp_z`, `kd_z`, `ki_z`) | 8.0, 5.0, 3.0 |
| 16 | largest lean, rad (`max_tilt`) | 0.52 |
| 17 | largest sideways acceleration asked for, m/s² (`max_accel_xy`) | 4.0 |
| 18 | position integrator limit (`i_limit`) | 2.0 |
| 19 | position integrator zone, m (`i_zone`) | 0.3 |
| 20 | attitude P (`kq`) | 15.0 |
| 21 | attitude rate cap, rad/s (`max_rate`) | 12.0 |
| 22, 23 | rate P, roll and pitch together; yaw | 25.0; 12.0 |
| 24, 25 | rate I, roll and pitch together; yaw | 20.0; 5.0 |
| 30, 31, 32 | setpoint x, y, z, m (x front, y left, z up) | scenario 1: (0, 0, 1); 2: (0, 0, 1.5) |

The gains accept 0-1,000,000 and the setpoint -100 to 100. Anything else, NaN included, returns -4.

## State row (28 f32s)
| index | value |
|---|---|
| 0 | t, s: the time of this state (steps taken × 1 ms) |
| 1-3 | true position, m (world: x front, y left, z up) |
| 4-6 | true velocity, m/s |
| 7-10 | true attitude quaternion w, x, y, z (body to world) |
| 11-13 | true body rate, rad/s |
| 14-17 | motor pushes, N: 0 front-right, 1 front-left, 2 rear-left, 3 rear-right (`mixer.rs`) |
| 18-21 | the attitude the controller flew on in the last step, w, x, y, z: the truth (key 4 = 0) or the estimate (key 4 = 1). Before the first step, the starting attitude. |
| 22-24 | setpoint, m |
| 25 | 1 if the motors were allowed in the last step (armed), else 0 |
| 26 | 1 if the mixer saturated in the last step |
| 27 | 1 if the failsafe has killed the motors in any step so far (it is not latched: the run continues) |

## Identity check (CI job `wasm`)
`check/build.sh <out>` builds the published `.wasm`, its probe twin and the native driver `bin/trace`. It uses the
pinned toolchain from CI, `--locked`, and remapped paths. `check/identity.sh <out>` then runs the same calls on both
sides (`bin/trace.rs` natively, `check/trace.mjs` in Node with no packages) and compares the text:
- (a) the state row before the first step and after every step, as f32 bits, over six cases (both scenarios, both
  attitude modes, changed gains and knobs). It must be bit-equal: there is no tolerance (docs/sessions/22.md).
- (b) blind check: the native side changes one rate gain for the last step only. Exactly the last row must differ.
- (c) blind check: the `probe` feature flips one bit of one motor push in the row after step 10,000. Exactly that row
  must differ. `probe` is never in a published build.

The published artifact is `murmur-sim-wasm-<commit>`: `murmur-sim-<commit>.wasm`, its sha256, this file as `ABI.md`
and `BUILD.txt` (toolchain, flags, size).

**Reproducibility.**
- The bytes are the same for the same commit, toolchain and build host, whatever the checkout path or target
  directory.
- Across hosts (CI's Linux x86_64 against macOS aarch64) they differ. The crate hashes in the symbol names differ,
  which reorders the functions. Behaviour does not differ in what was checked. CI's build passes the identity
  check against both hosts' native builds, and the macOS build against macOS native. The measurements are in
  docs/sessions/22.md.
- Pin a commit by the CI artifact's sha256. CI artifacts expire, so a site that pins one should keep its own copy.

## What this does not show
- Agreement between native and wasm is agreement between two builds of the same code. It does not make the simulator
  right about a real drone: everything here is sim, with PLACEHOLDER parameters.
- A live run with changed knobs is not any registered experiment.
- The check covers the two scenarios and the six cases above, not every input a page could send.
