# Line follower simulation (MATLAB)

> **Added in December 2026.** This simulation was written after the project, to test the steering logic. It is not part of the original May 2025 project.

`lfr_sim.m` simulates the robot on a closed test track (19 mm black tape, straights, corners and an S-bend):

- **Robot:** two-wheel differential drive, motors that respond to PWM with a small lag, and an 8-sensor IR array 75 mm ahead of the axle (12 mm sensor spacing). Each sensor gives an `analogRead()`-style value; the line reads low, as in the sketch.
- **Three controllers on the same robot and track:**
  1. **Original sketch:** the rules in `line_follower.ino` exactly as written (8-bit pattern, forward / pivot left / pivot right / stop). The loop runs about every 60 ms: `delay(50)`, plus 8 `analogRead`s and a `Serial.println` at 9600 baud.
  2. **Fixed rules:** the same rule-based idea with small changes: forward if *either* centre sensor sees the line, gentle turns for the next sensors out, pivots only for the outer sensors, and keep turning toward the last side instead of stopping when the line is lost.
  3. **PID:** line position from a weighted average of the 8 sensors, with a PD steering correction at 100 Hz.

Robot size, motor speed and track shape are assumptions. They are set in the script.

## Run it

```matlab
lfr_sim
```

Plain MATLAB, no toolboxes needed. Tested on MATLAB R2025b. Plots are saved to `results/`.

## Results (40 s run)

| Controller | Laps | Time stopped | RMS distance from line |
|---|---|---|---|
| Original sketch | 0.05 | 98 % | 1.9 mm |
| Fixed rules | 2.3 | 0 % | 3.9 mm |
| PID | **2.6** | 0 % | **1.4 mm** |

![Paths](results/lfr_paths.png)

![Error and speed](results/lfr_error_speed.png)

**What the simulation found:** the original sketch only drives forward when the pattern is *exactly* `00011000`. When the line drifts so that only one of the two centre sensors sees it (`00001000` or `00010000`), none of the rules match and the robot stops. Once stopped it never sees a different pattern, so it stays stopped. How quickly this happens on a real robot depends on sensor spacing and tape width, but the gap in the rules is there regardless. Both fixes keep the robot going; PID is smoother and faster.

## Model and equations

- **Differential drive:** `v = (vL + vR)/2`, `ω = (vR − vL)/B`, then `ẋ = v·cosθ`, `ẏ = v·sinθ`, `θ̇ = ω`, with wheel track `B` = 14 cm.
- **Motors:** wheel speed follows `vmax·PWM/255` with an 80 ms first-order lag. Below ~60 PWM the motor stalls.
- **IR sensors:** each sensor's reading drops from 900 (white) to 200 (black) depending on how much of the 19 mm tape is under it, plus noise. The sketch's threshold of 500 decides "on line".
- **Sensor wiring:** bit *i* of the pattern is pin A*i*. Bits 5–7 are taken as the left side, because the sketch turns left when they see the line.
- **PID:** line position is the darkness-weighted average of the sensor positions. `correction = Kp·e + Kd·de/dt` is added to one motor and subtracted from the other.

## Why the original stops

With 12 mm sensor spacing and 19 mm tape, both centre sensors see the line only while the robot is within about ±3 mm of centre. Between about 3 mm and 9 mm off-centre, only one centre sensor sees it, and no rule matches that pattern. In the simulation the robot reaches that band within 0.3 m, even on the gentle curve at the start. The exact numbers depend on the real sensor spacing and tape width.
