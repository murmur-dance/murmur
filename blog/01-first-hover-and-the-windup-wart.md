# First hover (in a simulator) and the integrator that wouldn't let go

*Draft. Ideal-state simulation only. No hardware has flown.*

The first thing the controller did was take off too hard. From the ground to a 1 m setpoint,
the drone overshot to 1.186 m (18.6%) and took 6.7 s to settle within 2 cm.

## What happened

The drone starts on the ground, so for the first moments position error is large and the
integral term keeps accumulating while the drone can't yet leave. By the time it lifts off, the
integrator is full and the drone flies past the target.

## The fix

Integrate only when the position error is under 0.3 m. After the change: overshoot 3.1%
(1.031 m), settle in 3.7 s.

| | z peak | settle to 2 cm | peak x after 1 m step + gust | RMS in last 5 s |
|---|---|---|---|---|
| before | 1.186 m | 6.7 s | 1.288 m | 2.3 cm |
| after | 1.031 m | 3.7 s | 1.154 m | 1.6 cm |

## What this does not show

True position and velocity go straight into the controller, the airframe numbers are placeholders
(45 g, guessed inertia, guessed motor lag), and nothing is modeled about sensors, latency or ESCs.
The honest summary is that the controller structure and mixer behave in an ideal world.

## Next

Sensor models, an EKF, and a thrust stand.

*TODO: add the z(t) plot from `out/hover.csv`.*
