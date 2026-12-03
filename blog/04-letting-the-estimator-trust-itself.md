# Letting the estimator trust itself (and what it costs when it shouldn't)

*Draft. Simulation only: estimated attitude, ideal position. No hardware has flown. Every sensor number is a guess.*

Last time the accelerometer lied during a throw. A quad's accelerometer reads thrust along the body's own up axis,
so whenever thrust happened to be about 1 g, the filter's "is this gravity?" check said yes, whatever the real tilt.
Recovery dropped from 97.7% to 93.3% at a 150 ms arm delay and failed its pass line. An impossible oracle that only
let the accelerometer in when it truly pointed up got all of it back.

## The fix, written down first

The oracle knows where up really is. The drone doesn't, but it has an estimate, and right after a throw that estimate
is pretty good: it starts correct and the gyro carries it through the tumble. So the throw-mode rule is: for the first
two seconds after the motors arm, use the accelerometer only if it agrees with the estimator's own idea of up to within
0.1 rad. If the filter thinks it's tilted 0.4 rad and the accelerometer says "level", believe the filter.

Both numbers were reused, not tuned: 0.1 rad is the oracle's threshold and two seconds is the window where the
flipped-over kill is already switched off. I registered the experiment, with the same throws, seeds and pass line as last
time, before writing any of the code.

## The result

It passed. With gyro bias up to 0.05 rad/s, recovery was 99.7 / 99.3 / 97.7% at 50 / 100 / 150 ms, the same as when the
controller was handed the true attitude. The accelerometer slipped through while more than 0.1 rad off true up in about
1% of the first second's steps, down from about 20%.

## The wart

With a badly biased gyro (0.2 rad/s) the new rule made things worse: it lost 15-30 throws that the old check had saved.
My guess, not yet checked: at that bias the estimate drifts more than 0.1 rad off within half a second, so the filter
starts rejecting good readings because it trusts a wrong estimate. Trusting yourself works only while you're right.

The same flaw is waiting on hardware. In the sim the filter starts each throw knowing the true attitude. A real drone
gets its estimate at release from the throw itself, a hand accelerating it hard, which is exactly the kind of motion
the 1 g check gets wrong. If that estimate is off by more than 0.1 rad, the new rule locks the accelerometer out for
the whole recovery. That's the next thing to model (#8).

## What this does not show

Position is still perfect. No hand, no wind-up, no throw detector: the motors arm on a timer. No motor vibration, no
accelerometer bias. Nothing here has touched hardware.

*TODO: estimate error vs time for one throw, gate vs policy; the release-estimate sensitivity once it is measured.*
