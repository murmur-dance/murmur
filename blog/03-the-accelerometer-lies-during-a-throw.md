# The accelerometer lies during a throw (and I predicted the lie, then underestimated it)

*Draft. Simulation only: estimated attitude, ideal position. No hardware has flown. Every sensor number is a guess.*

In the last post the simulated drone recovered from 97.7% of hand throws at a 150 ms arm delay. That run cheated: the
controller was handed the true attitude. A real drone has to work out which way is up from a gyro and an
accelerometer, and during a throw both get harder to trust.

## The setup

Same 300 throws, same seeds. Attitude now comes from a Mahony filter. It integrates the gyro and nudges toward the
accelerometer's idea of "up", but only when the accelerometer reads close to 1 g. In free fall the accelerometer
reads about zero, so it's ignored and the gyro carries the estimate alone. I wrote the experiment down before writing
the code, with a pass line (at least 95% success at every arm delay up to 150 ms, for gyro bias up to 0.05 rad/s) and
predictions.

## The result

It failed. At 150 ms the drone recovered from 93.3% of throws with zero gyro bias, against 97.7% with true attitude.
The drone didn't crash more often, and it didn't lose more altitude. It just failed to settle: it ended the run
more than 10 cm off target.

## The lie

A quadcopter's accelerometer doesn't measure gravity. It measures everything pushing on the airframe except gravity,
and on a quad that's mostly the propellers, which always push along the body's own up axis. So whenever thrust happens
to be about 1 g, the accelerometer says "you are level", whatever the real tilt. During recovery that happened in about
a fifth of the steps in the first second after the motors came on. The 1 g check let those readings through, and the
filter dragged its estimate toward a level that wasn't there.

To check, I gave the filter an impossible oracle that only lets the accelerometer in when it really points up. The
losses vanished: 99.7 / 99.3 / 97.7%, the same as true attitude.

## The wart

I named this exact mechanism in my written prediction, then predicted it would cost under one point. It cost up to
five. Half my predictions missed, all on the optimistic side. With a badly biased gyro (0.2 rad/s) I predicted 5-20
points lost; it was 40-55, because without a compass-like heading reference, yaw drifts and the position loop stops
settling.

## What this does not show

Position is still perfect. The filter starts from the true attitude at release. There's no motor vibration, which
on a real airframe will make the accelerometer far noisier than this. Nothing here has touched hardware.

## Next

A throw mode for the estimator: ignore the accelerometer until the drone has actually recovered. It gets written
down and given a pass line before it gets run.

*TODO: plot estimate error vs time for one throw where the gate let thrust through; bench-measure a real IMU on a
running frame.*
