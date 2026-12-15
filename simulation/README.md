# Line follower simulation (MATLAB)

> **Added in December 2026.** This simulation was written after the project, to test the steering logic. It is not part of the original May 2025 project.

There are two versions of the same model, and they give the same results:

- `lfr_sim.m`: a plain MATLAB script.
- `simulink/lfr_model.slx`: a **Simulink model** with one block per part of the robot (see [Simulink model](#simulink-model) below).

Both use the same values (`lfr_params.m`), the same sensor model (`lfr_sensors.m`) and the same `loop()` logic (`lfr_controller.m`). They simulate the robot on a closed test track (19 mm black tape, straights, corners and an S-bend):

- **Robot:** two-wheel differential drive, motors that respond to PWM with a small lag, and an 8-sensor IR array 75 mm ahead of the axle (12 mm sensor spacing). Each sensor gives an `analogRead()`-style value; the line reads low, as in the sketch.
- **Three controllers on the same robot and track:**
  1. **Original sketch:** the rules in `line_follower.ino` exactly as written (8-bit pattern, forward / pivot left / pivot right / stop). The loop runs about every 51 ms: `delay(50)` plus 8 `analogRead`s (about 0.1 ms each). The `Serial.println` doesn't slow it down: it only copies about 10 bytes into the Arduino's 64-byte transmit buffer, which empties during the `delay(50)`.
  2. **Fixed rules:** the same rule-based idea with small changes: forward if *either* centre sensor sees the line, gentle turns for the next sensors out, pivots only for the outer sensors, and keep turning toward the last side instead of stopping when the line is lost.
  3. **PID:** line position from a weighted average of the 8 sensors, with a PD steering correction at 100 Hz.

Robot size, motor speed and track shape are assumptions. They are set in `lfr_params.m`.

## Code and hardware → simulation parameters

| From `line_follower.ino` / the robot | Value | Simulation parameter | Source |
|---|---|---|---|
| IR sensors on A0–A7, `analogRead() < threshold` | threshold 500 | `val < 500` | code |
| `forward()` PWM | 150 / 150 | `pwmL`, `pwmR` | code |
| `turnLeft()` / `turnRight()` PWM | 120, one wheel reversed | `pwmL`, `pwmR` | code |
| `delay(50)` + 8 `analogRead`s | ~51 ms loop (52 ms in the sim, a whole number of 2 ms steps) | `Tloop_sketch` | code (timing estimated) |
| `irPins` = A0–A7 | 8 analog inputs | 8 sensors | code: A6 and A7 exist only on a Nano / Pro Mini (or Mega), so the robot must use one of those, not an Uno |
| `ENA` pin 5, `ENB` pin 9, IN1–IN4 | L298N-style driver, PWM 0–255 | `pwmL`, `pwmR` | code (driver type inferred from the pin names) |
| Pattern rules `B00011000`, `B11100000`, `B00000111` | same rules | `mode = 'original'` | code |
| Sensor spacing / tape width | 12 mm / 19 mm | `rb.pitch`, `lineHalfW` | assumed |
| Wheel track, motor speed, lag | 14 cm, 0.7 m/s at PWM 255, 80 ms | `rb.B`, `rb.vmax`, `rb.tau` | assumed |

## Design changes suggested by the simulation

This is a suggested fix, not tested on the robot. It replaces the `if` chain in `loop()`:

```cpp
int lastTurn = 1;   // global: 1 = left, -1 = right

  if (pattern & B11000000)      { turnLeft();  lastTurn = 1;  }   // far left
  else if (pattern & B00000011) { turnRight(); lastTurn = -1; }   // far right
  else if (pattern & B00100000) { gentleLeft();  lastTurn = 1;  } // e.g. left 80, right 150
  else if (pattern & B00000100) { gentleRight(); lastTurn = -1; } // e.g. left 150, right 80
  else if (pattern & B00011000) { forward(); }                    // EITHER centre sensor
  else { if (lastTurn > 0) turnLeft(); else turnRight(); }        // lost: search, don't stop
```

Also reduce `delay(50)` to about 5 ms. Keep `Serial.println` for debugging if you like, but at a shorter loop raise the baud rate (for example 115200), or the 64-byte buffer will fill and start slowing the loop. Pins 5 and 9 also run different PWM frequencies on a Nano (about 980 Hz and 490 Hz), so the two motors may run at slightly different speeds for the same value; trim one side if the robot drifts on a straight. A PID on the weighted line position (the third controller in the sim) is the next step after that.

## Run it

```matlab
lfr_sim                      % script version, plain MATLAB
cd simulink
build_lfr_model              % builds and saves lfr_model.slx (already in the repo)
run_lfr_model                % runs the Simulink model with all three controllers
```

The script needs plain MATLAB only; the Simulink model needs Simulink. Tested on MATLAB R2025b. Plots are saved to `results/` and `simulink/results/`.

## Results (40 s run)

| Controller | Laps | Time stopped | RMS distance from line |
|---|---|---|---|
| Original sketch | 0.05 | 98 % | 1.6 mm |
| Fixed rules | 2.3 | 0 % | 4.0 mm |
| PID | **2.6** | 0 % | **1.5 mm** |

![Paths](results/lfr_paths.png)

![Error and speed](results/lfr_error_speed.png)

**What the simulation found:** the original sketch only drives forward when the pattern is *exactly* `00011000`. When the line drifts so that only one of the two centre sensors sees it (`00001000` or `00010000`), none of the rules match and the robot stops. Once stopped it never sees a different pattern, so it stays stopped. How quickly this happens on a real robot depends on sensor spacing and tape width, but the gap in the rules is there regardless. Both fixes keep the robot going; PID is smoother and faster.

## Simulink model

![Simulink model](simulink/results/lfr_simulink_model.png)

| Block | What it is on the real robot |
|---|---|
| L298N + left/right motor (MATLAB Function) + integrators `vL`, `vR` | motor driver and DC motors: wheel speed follows the PWM with a lag, and stalls below about 60 PWM |
| Differential drive (MATLAB Function) + integrators `x`, `y`, `theta` | the chassis moving on the floor |
| loop() period | one pass of `loop()` (about 51 ms for the sketch, 10 ms for PID) |
| IR sensor bar A0-A7 | the 8 IR sensors read with `analogRead()` (code in `lfr_sensors.m`) |
| Arduino loop() | the steering rules (code in `lfr_controller.m`): `ctrl_mode` 1 = `line_follower.ino` as written, 2 = fixed rules, 3 = PID |

Results from the Simulink model: original sketch 0.05 laps and stopped 98 % of the time, fixed rules 2.3 laps, PID 2.6 laps with 1.4 mm RMS error, the same as the script.

![Simulink paths](simulink/results/lfr_simulink_paths.png)

## Model and equations

- **Differential drive:** `v = (vL + vR)/2`, `ω = (vR − vL)/B`, then `ẋ = v·cosθ`, `ẏ = v·sinθ`, `θ̇ = ω`, with wheel track `B` = 14 cm.
- **Motors:** wheel speed follows `vmax·PWM/255` with an 80 ms first-order lag. Below ~60 PWM the motor stalls.
- **IR sensors:** each sensor's reading drops from 900 (white) to 200 (black) depending on how much of the 19 mm tape is under it, plus noise. The sketch's threshold of 500 decides "on line".
- **Sensor wiring:** bit *i* of the pattern is pin A*i*. Bits 5–7 are taken as the left side, because the sketch turns left when they see the line.
- **PID:** line position is the darkness-weighted average of the sensor positions. `correction = Kp·e + Kd·de/dt` is added to one motor and subtracted from the other.

## Why the original stops

With 12 mm sensor spacing and 19 mm tape, both centre sensors see the line only while the robot is within about ±3 mm of centre. Between about 3 mm and 9 mm off-centre, only one centre sensor sees it, and no rule matches that pattern. In the simulation the robot reaches that band within 0.3 m, even on the gentle curve at the start. The exact numbers depend on the real sensor spacing and tape width.
