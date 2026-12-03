# Throwing a drone in a simulator (and the crash that was in my mixer)

*Draft. Ideal-state simulation only. No hardware has flown.*

The goal: throw a small drone by hand, in any orientation, and have it recover into stable flight
before it hits the floor, lit up the whole way.

## The setup

300 random throws per condition: random orientation, spin up to 8 rad/s, speed up to 3 m/s, released
at 2.0 m. Motors stay off for an arm delay (throw detection plus spin-up), then the normal controller
takes over. Success means no ground contact and under 10 cm RMS error over the last 2 s.

## The bug first

The first run crashed the program, not the drone. In the mixer, a `clamp(min, max)` received a minimum
a rounding hair above the maximum when the requested torque exactly used up all motor thrust. Hover
tests never got there. 300 tumbling drones did on the first batch.

## The result

| arm delay | success | median altitude lost | p95 |
|---|---|---|---|
| 50 ms | 99.7% | 0.57 m | 1.08 m |
| 100 ms | 99.3% | 0.67 m | 1.26 m |
| 150 ms | 97.7% | 0.83 m | 1.64 m |
| 200 ms | 94.3% | 1.05 m | 2.00 m |
| 300 ms | 67.0% | 1.65 m | 2.00 m |

Recovery is a race against the floor: each extra 50 ms of delay costs roughly a fifth of a meter of
altitude, and by 300 ms a third of throws crash. So the design target is detect-arm-spin-up in under
150 ms, with a release height of at least 1.7 m.

## What this does not show

True state goes straight into the controller. Real throws will have estimator lag, position fixes that
drop out mid-tumble, and ESC and motor spin-up I have not measured. Also: the normal "flipped over,
kill the motors" failsafe would have killed every inverted throw, so throw mode needs its own failsafe
rules.

*TODO: z(t) plot of one hard throw; thrust-stand measurement of real motor spin-up.*
