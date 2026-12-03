# Why I'm building an indoor drone swarm from scratch

*Draft. Status: planning done, first simulator results in, no hardware yet.*

I want indoor micro-drones that know where they are, sense each other and the room, and coordinate.
Built from off-the-shelf parts, 3D-printed frames, and a flight controller I write myself, mostly
because I want to understand every layer.

## The plan in one table

| Layer | Runs on | Rate |
|---|---|---|
| Rate loop, motor mixing | flight MCU | 1-8 kHz |
| Attitude, altitude, position, estimator | flight MCU | 100-500 Hz |
| Trajectory tracking, reflexes | flight MCU / companion | 10-100 Hz |
| Swarm planner / AI | ground computer | 1-20 Hz |

Localization is four stacks measured in order: optical flow + ToF, Lighthouse, UWB ranging, and
external ground truth. Every stage gets an experiment with a number attached (see the experiments
table in the repo).

## Rules I'm holding myself to

- Every claim gets a measurement. "Works" means a number against a pass line.
- Same control code in sim and on the drone.
- Sim results are labeled as sim results.
- Failures go in the post.

## What's next

Sensor models and an estimator in sim, and the first printed frame on a scale.

*TODO before publishing: pictures of the first frame; link the repo; decide the project name.*
