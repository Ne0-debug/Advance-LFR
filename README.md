# Advance-LFR

A suction-assisted competition line follower built around an Arduino, a 16-channel sensor array and a 3D-printed chassis.

## Abstract

Line-following robots that run at high speed are limited by wheel grip and by how quickly they can sense and correct their position. This project presents **Dash-Droid**, a competition line follower that addresses both. A motor-driven impeller creates suction under a 3D-printed chassis, adding downforce with little added weight. A 16-channel LFS-16A sensor array estimates the position of the line as a weighted average, and a proportional-derivative (PD) controller running on an ATmega328P steers two N20 geared motors. The robot calibrates a separate threshold for every sensor at power-up, pivots in place on sharp turns, and searches toward the side where the line was last seen if it loses it. Dash-Droid has participated in competitions held during Technoxian and several college tech fests. The platform can also be extended into a maze solver by adding junction detection and the flood fill algorithm.

**Keywords:** line follower robot, suction downforce, PD control, sensor array, Arduino, flood fill

<p align="center">
  <img src="docs/photos/dash-droid.jpg" alt="Dash-Droid line follower robot" width="360">
</p>

## Photos

![Top view of Dash-Droid](docs/photos/top-view.jpg)

![Side, underside and angled views of the robot](docs/photos/build-views.jpg)

## Competitions

Participated in competitions held during:

- Technoxian
- IIT Delhi Tech Fest
- IIT Jodhpur Techfest
- Oneiros
- TechIdeate

## Features

- 16-sensor analog array (LFS-16A) with a weighted-position PD controller
- Automatic calibration at power-up, with a separate threshold for each sensor
- Impeller for downforce, ramped up over 2.5 s before the robot moves
- Pivot turns for sharp corners and for recovering a lost line
- One-button start

## Maze solving (possible extension)

The robot can be used as a maze solver running the flood fill algorithm, by making the sensor logic junction-aware. The current firmware only follows lines. Maze solving would need:

- Detecting junctions, turns and dead ends from the 16-sensor pattern
- Tracking the robot's position in the maze, for example with wheel encoders
- Storing a map and running flood fill to choose the turn at each junction

## Hardware

| Part | Notes |
|---|---|
| Arduino  Nano (ATmega328P) | Required: the code writes to `PORTC` directly |
| LFS-16A sensor array | 16 channels through a multiplexer |
| 2 × N20 gear motors, 2000 RPM/ 1230 coreless motor| Driver must accept one PWM and one DIR signal per motor |
| 1020 coreless motor and impeller | Switched by a MOSFET |
| Dual DRV8874 motor drivers | |
| Push button | Between pin 3 and GND |
| 3D-printed parts | See below |

## Wiring

| Signal | Arduino pin |
|---|---|
| Sensor S0, S1, S2, S3 | A0, A1, A2, A3 |
| Sensor SIG | A4 |
| Left motor PWM / DIR | 9 / 7 |
| Right motor PWM / DIR | 10 / 8 |
| Impeller MOSFET gate | 5 |
| Start button (to GND, internal pull-up) | 3 |
| Status LED | 13 |

## 3D-printed parts

![3D printed parts](docs/parts.png)

*Parts are not drawn to a common scale.*

Files are in [`3d`](3d). GitHub shows each one as a rotatable 3D model. The `xN` suffix in a filename is the number to print. Sizes are bounding boxes, taking the STL units as millimetres.

| File | Part | Qty | Size (mm) |
|---|---|---|---|
| `LATESTC10HASISx1.stl` | Chassis | 1 | 103.8 × 95.3 × 10.5 |
| `corelessholderlatestx2.stl` | Coreless motor holder | 2 | 45.2 × 14.1 × 9.5 |
| `impellerx2.stl` | Impeller | 2 | 34.0 × 34.0 × 9.0 |
| `sensormountx4.stl` | Sensor mount | 4 | 12.0 × 8.0 × 9.0 |
| `sensor_sledgex4.stl` | Sensor sledge | 4 | 10.0 × 11.1 × 8.5 |
| `newnewbasex2.stl` | Thin base plate | 2 | 32.0 × 28.0 × 0.7 |

## Upload the firmware

1. Open `firmware/TECHNOXIAN_line_follower_v1_simple/TECHNOXIAN_line_follower_v1_simple.ino` in the Arduino IDE.
2. Select **Arduino Uno** or **Arduino Nano** and the correct port.
3. Click **Upload**. No external libraries are needed.

## Run

> **Warning:** the robot starts spinning as soon as it powers up. Keep fingers and loose wires clear of the wheels and impeller.

1. Place the robot on the line, then power it on.
2. It spins for 4 s to calibrate. The array must sweep across both line and background.
3. The LED blinks three times when it is ready.
4. Press and release the start button. The impeller ramps up, then the robot drives.
5. To stop, switch off the power. The firmware has no stop command.

To check calibration, open the Serial Monitor at **9600 baud**. Each sensor prints its `min`, `max` and `thr`. A sensor whose `min` and `max` are close did not see the line, so reposition and restart.

## How it works

Every sensor reading above its threshold is weighted by its position (0 to 15000). The centre, 7500, is the setpoint.

| Situation | Response |
|---|---|
| Line near the centre (error below 3000) | PD steering at `maxSpeed` |
| Line further out | PD steering at `baseSpeed` |
| Position ≤ 2000 or ≥ 13000 | Pivot toward the line |
| No sensor sees the line | Pivot toward the side it was last seen |

## Tuning

| Setting | Default | Effect |
|---|---|---|
| `Kp` | 0.04 | Steering strength |
| `Kd` | 1.5 | Damping of oscillation |
| `baseSpeed` | 115 | PWM when off-centre |
| `maxSpeed` | 145 | PWM when centred, and the PD output limit |
| `TURN_SPEED` | 150 | Pivot PWM |
| `IMP_SPEED` | 150 | Impeller PWM (0–255) |
| `IMP_RAMP_MS` | 2500 | Impeller ramp time |
| `CAL_TIME_MS` | 4000 | Calibration time |
| `CAL_SPIN_SPEED` | 40 | Calibration spin PWM |
| `HARD_TURN_LEFT` / `HARD_TURN_RIGHT` | 2000 / 13000 | Where pivot turns begin |

If a wheel turns the wrong way, change that motor's `DIR` logic in `driveMotors()`.

## Repository layout

```
firmware/   Arduino sketch
3d/         STL files
docs/       Photos and part renders
```
