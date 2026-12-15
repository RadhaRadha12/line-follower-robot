# Line Follower Robot

Arduino code for a line-following robot with an 8-sensor IR array and a two-motor driver (May 2025).

## How it works

- **Sensors:** 8 IR sensors on analog pins A0–A7. Each reading is compared with a threshold to decide whether that sensor sees the black line, and the 8 results are packed into one byte.
- **Motors:** two DC motors on an L298N-style driver (ENA/IN1/IN2 for the left motor, ENB/IN3/IN4 for the right), with PWM speed control on ENA and ENB.
- **Steering:** if the two centre sensors see the line, both motors drive forward. If the line is under the left or right sensors, the robot pivots (one motor forward, one in reverse) to turn back onto it. If no sensor sees the line, it stops.

## Files

| File | What it is |
|---|---|
| `line_follower.ino` | Arduino sketch |

## Simulation (added December 2026)

A MATLAB simulation and a Simulink model were added later, in December 2026, and are not part of the original project. It runs the robot on a test track with the sketch's exact rules, a fixed rule set and a PID controller. It found a gap in the original rules: when only one of the two centre sensors sees the line, no rule matches and the robot stops. The fixed rules and PID both complete the track; PID is the smoothest.

![Simulink model](simulation/simulink/results/lfr_simulink_model.png)

![Line follower simulation](simulation/results/lfr_paths.png)

Details, results and how to run it: [`simulation/`](simulation/README.md)
