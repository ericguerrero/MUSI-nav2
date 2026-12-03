# Lab 1 drive comparison: lecturer notes

Reference numbers and expected answers for
[control_01_drive_comparison.md](control_01_drive_comparison.md). Not for
students before the hand-in.

## How the numbers were measured

- 2026-11-26, image `nav2_student:humble` (built 2026-11-18), `headless:=true`,
  in the worlds and at the spawn poses of the worksheet:

  | Robot | World | Spawn x, y, yaw | Real-time factor |
  |---|---|---|---|
  | TurtleBot3 | `turtlebot3_house` | -2.0, -2.5, 0 | 0.92 to 0.97 |
  | ROSbot skid-steer | `husarion_world` | 0, -2, 0 (the default) | 0.94 |
  | ROSbot mecanum | `husarion_world` | 0, -2, 0 (the default) | 0.94 |
  | Ackermann | `husarion_world` | 0, -2, 0 | 0.94 |

- The same runs in empty worlds (`empty_world`, `empty_with_plugins`, Gazebo's
  `empty.sdf`) gave the same numbers within the spread stated below, so nothing
  is touched and the floors behave alike. Smallest laser range seen during
  three consecutive runs: 0.94 m (skid-steer), 0.95 m (mecanum); 1.49 m during
  the second and third TurtleBot3 run. The Ackermann robot has no laser; its
  first run matches the empty world to the millimetre.
- Each simulation in its own container on Docker's default bridge network with
  `ROS_LOCALHOST_ONLY=1` and a non-zero `ROS_DOMAIN_ID`. Not with `./run.sh`:
  the student path (host networking, Gazebo window open) was not run. The
  image has no virtual display, so the Gazebo window was not tested at all.
- Three consecutive runs of `drive_test.py` per robot in one simulation
  session, without restarting the simulation between runs. The tables show the
  first run. The spread over the three runs is given below each table.
- **Only the first Ackermann run after a start is valid in `husarion_world`.**
  The robot ends each run about 1.5 m ahead and facing left, and the second
  run drove it into the logo: true motion 0.899 m in the straight line and
  0.003 m in the arc, while wheel odometry still read 1.000 m and 0.524 m.
  The worksheet tells students to restart the simulation before repeating.
- Each cell is `fwd m / left m / turn °` in the frame the robot had at the
  start of the manoeuvre.
- **Note of 2026-12-03 on the TurtleBot3 numbers.** When these tables were
  measured, and when the lab was held, `drive_test.py` sent every stop command
  one clock period late. The TurtleBot3 simulation publishes its clock at
  10 Hz and the robot obeys its last command until the next one arrives, so
  each TurtleBot3 manoeuvre lasted about 0.1 s too long: 0.020 m of the
  straight line, 5.7° of the spin. The other three robots have a clock that
  ticks every millisecond and were not affected. The script was corrected on
  2026-12-03. The tables below are left as they were measured, because they
  are what the students saw. With the corrected script, one run in
  `turtlebot3_house`: straight 1.000 / 0.000 / 0.0, spin -0.002 / -0.003 /
  116.1 (odometry 116.5), arc 0.415 / 0.525 / 112.1 (odometry 0.414 / 0.528 /
  112.5).

## Reference tables

**Differential (TurtleBot3 Waffle)**

| Manoeuvre | Commanded | True (Gazebo) | Wheel odometry |
|---|---|---|---|
| straight | 1.000 / 0.000 / 0.0 | 1.020 / 0.000 / 0.0 | 1.020 / 0.000 / 0.0 |
| spin | 0.000 / 0.000 / 114.6 | -0.002 / -0.003 / 122.0 | 0.000 / 0.000 / 122.5 |
| arc | 0.364 / 0.566 / 114.6 | 0.409 / 0.543 / 115.1 | 0.408 / 0.547 / 115.5 |
| sideways | 0.000 / 1.000 / 0.0 | 0.000 / 0.000 / -0.2 | 0.000 / 0.000 / -0.2 |

Spread over three runs: straight 1.020 m every time, with up to 0.022 m and
1.0° of drift to the right; spin true 120.8° to 122.0°; arc true 115.1° to
116.1°. In `empty_world`: spin 119.1° to 122.0°, arc 115.1° to 116.1°. Wheel odometry turn minus true turn: +0.4° to +0.5° in every spin and
arc.

**Skid-steer (ROSbot 2R)**

| Manoeuvre | Commanded | True (Gazebo) | Wheel odometry |
|---|---|---|---|
| straight | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 |
| spin | 0.000 / 0.000 / 114.6 | 0.039 / -0.020 / 117.1 | 0.000 / 0.000 / 114.6 |
| arc | 0.364 / 0.566 / 114.6 | 0.394 / 0.544 / 114.3 | 0.354 / 0.573 / 114.6 |
| sideways | 0.000 / 1.000 / 0.0 | 0.000 / 0.000 / 0.0 | 0.000 / 0.000 / 0.0 |

Spread over three runs: spin true 114.5° to 117.1°, with the robot 0.032 to
0.039 m forward and 0.018 to 0.026 m to the right of where it started; spin
odometry 114.6° every time (117.5° also occurs: once in three runs in the
empty world); arc true 114.3° to 118.3°, arc odometry identical in all three. Wheel odometry turn minus true turn: -3.5° to +0.4°.

**Mecanum (ROSbot 2R, `mecanum:=true`)**

| Manoeuvre | Commanded | True (Gazebo) | Wheel odometry |
|---|---|---|---|
| straight | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 |
| spin | 0.000 / 0.000 / 114.6 | 0.000 / 0.000 / 128.3 | 0.000 / 0.000 / 114.6 |
| arc | 0.364 / 0.566 / 114.6 | 0.269 / 0.583 / 128.4 | 0.354 / 0.573 / 114.6 |
| sideways | 0.000 / 1.000 / 0.0 | 0.000 / 1.000 / 0.0 | 0.000 / 1.000 / 0.0 |

Spread over three runs: none, the three runs printed the same numbers. Two
further runs in other sessions gave the same spin and arc; one of them gave
1.010 m sideways, true and odometry alike. Wheel odometry turn minus true turn:
-13.7° in the spin, -13.8° in the arc.

**Ackermann (car-like robot)**

| Manoeuvre | Commanded | True (Gazebo) | Wheel odometry |
|---|---|---|---|
| straight | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 | 1.000 / 0.000 / 0.0 |
| spin | 0.000 / 0.000 / 114.6 | 0.000 / 0.000 / 0.0 | 0.000 / 0.000 / 0.0 |
| arc | 0.364 / 0.566 / 114.6 | 0.530 / 0.475 / 86.1 | 0.525 / 0.490 / 88.8 |
| sideways | 0.000 / 1.000 / 0.0 | 0.000 / 0.000 / 0.0 | 0.000 / 0.000 / 0.0 |

One run; see above for why. Three runs in the empty world: arc true forward
0.527 to 0.530 m, left 0.475 to 0.477 m, turn 86.1° every time; straight
drifts up to 0.002 m to the left; everything else identical. Wheel odometry turn minus true turn: +2.7° in the
arc.

Arc radius from the true numbers, `sqrt(fwd² + left²) / (2 · sin(turn / 2))`,
first run of each robot:

| Robot | True arc radius | Commanded |
|---|---|---|
| Differential | 0.40 m | 0.40 m |
| Skid-steer | 0.40 m | 0.40 m |
| Mecanum | 0.36 m | 0.40 m |
| Ackermann | 0.52 m | 0.40 m (minimum 0.50 m) |

## What students should expect to differ from these tables

- TurtleBot3 numbers move by a few millimetres and up to 3° between runs (a
  spin in a freshly started simulation read 122.0°).
- ROSbot wheel odometry turns come in steps of about 2.9°: the controller runs
  at 20 Hz, and at 1 rad/s one period is 2.9°. A spin reads 114.6° or 117.5°.
- A slow computer does not change the numbers: the script times the manoeuvres
  on simulation time, not on the wall clock.

## Things about the simulation worth knowing before class

- **Do not run this lab in the `landmark` world.** The TurtleBot3 is unsteady
  there: spins of 127° and 105° in consecutive runs, and 13° to 19° of
  rotation while standing still during the sideways command, with nothing
  within reach to hit. Unlike `empty_world` and `turtlebot3_house`, the
  `landmark` world file has no solver settings and runs on Gazebo's defaults;
  that this is the cause was not tested. `turtlebot3_world` is too cramped for
  the manoeuvres and was not run.

- **TurtleBot3 `/odom` is not wheel odometry.** The Gazebo plugin fills it from
  the simulator's pose. Comparing it with the truth always gives zero error.
  `drive_test.py` therefore integrates the wheel angles from `/joint_states`
  itself, with the radius (0.033 m) and separation (0.287 m) of the model.
- **The TurtleBot3 overshoots the command**: 1.020 m for 1.000 m and about
  120° for 114.6°. The wheel odometry agrees with the truth, so the wheels
  really turned that much. The cause was not investigated; the plugin applies
  commands at 30 Hz and has no command timeout. (2026-12-03: the cause was the
  script, see the note under "How the numbers were measured".)
- **Skid-steer odometry is good here because it was calibrated here.** The
  controller multiplies the track width by 1.45
  (`wheel_separation_multiplier`), a value that makes odometry match this
  simulated floor (see [rosbot_simulation.md](../rosbot_simulation.md)). On
  another floor the value is wrong and the error returns. The skid-steer signs
  that remain visible are the 4 cm the robot leaves its place while spinning
  and an arc that ends 3 to 5 cm from where odometry puts it.
- **The mecanum robot turns 12 % more than commanded and its odometry does not
  notice.** Odometry reports the commanded 114.6° exactly. The simulated
  mecanum wheels are plain cylinders, 0.0455 m thick, with friction that
  depends on direction. In a turn the robot pivots on the inner rims of the
  wheels, not on their centres. The lever arm that fits the true turn is
  l_x + l_y = 0.133 m (0.053 m plus 0.1025 m minus half the thickness), against
  the 0.149 m the controller uses (`wheel_separation_x` 0.106 m,
  `wheel_separation_y` 0.192 m, halved and added), and 0.149 / 0.133 = 1.12.
  Measured on 2026-12-03 by making the wheels thinner, same spin command:

  | Wheel thickness | True turn | Wheel odometry |
  |---|---|---|
  | 0.0455 m (as shipped) | 128.3° | 114.6° |
  | 0.0228 m | 118.3° | 114.6° |
  | 0.002 m | 110.5° | 114.6° |

  Straight and sideways motion are exact. Note of 2026-12-03: until then this
  paragraph named the controller geometry as the likely cause, untested. That
  was wrong in direction: the wheel centres are 0.205 m apart, so the
  controller's 0.192 m alone would make the robot turn less than commanded,
  which is what the thin wheel shows (110.5°).
- **The Ackermann robot turns only as tight as its steering allows.** The
  joints stop at the angles of a 0.50 m turn. The arc asks for 0.40 m; the
  robot keeps the speed, drives at full lock and ends on a radius of 0.52 m
  with 86° of turn where 114.6° was asked. The radius is above 0.50 m; the
  time the steering needs to reach full lock and tyre slip would both do
  that, and they were not separated. Its wheel odometry is computed
  from the measured wheel speed and steering angle, so it follows the real
  motion (88.8°) and not the command. See
  [ackermann_simulation.md](../ackermann_simulation.md).
- `/odometry/filtered` adds the gyroscope. Measured once on the mecanum robot:
  spin 128.5° against a true 128.3°, arc 128.3° against 128.4°.

## Expected answers

1. **Spin on the spot.** Differential, skid-steer and mecanum turn on the
   spot: about 121°, 117° and 128°. The differential and mecanum robots stay
   within 3 mm of their place. The skid-steer robot ends about 4 cm away: its
   four wheels point straight ahead, so to turn they must slide sideways over
   the floor, and the sliding is not symmetric. The Ackermann robot turns
   0.0°: its yaw rate is speed times tan(steering angle) / wheelbase, and with
   zero speed no steering angle produces a turn.
2. **Sideways.** Only the mecanum robot moves: 1.000 m. The other three stay at
   0.000 m; their controllers have no use for `linear.y` and drop it. The
   difference is the wheel: the rollers at 45° let a wheel push diagonally, and
   four of them combine into a sideways force. An ordinary wheel cannot roll
   along its axle.
3. **Wheel odometry in a turn.** Mecanum is worst, about -14° in both turns;
   skid-steer is between -3.5° and +0.4°; differential about +0.4°. A straight
   line needs only the wheel radius. A turn also needs the distance between the
   left and right contact points. For a differential drive this is a fixed,
   known length. For skid-steer and mecanum wheels the effective length depends
   on how the wheels slip, so it is a calibration value, and here it is
   calibrated for the skid-steer robot and not for the mecanum robot. The
   Ackermann robot's error is +2.7° in the arc.

   Arc radius: Ackermann 0.52 m, the others 0.36 to 0.40 m (table above). The
   Ackermann robot kept the speed and turned at full lock, so it turned less
   (86° for 114.6°) on a wider circle. Its wheel odometry does know: it reads
   88.8°, close to the truth and far from the command, because it uses the
   measured steering angle.
4. **Which drive.** a) Mecanum: the only one with sideways motion (1.000 m
   against 0.000 m). b) Skid-steer: four driven wheels and no casters or
   rollers to sink or clog; the price is the scrubbing seen in the spin (4 cm).
   The tables do not measure rough ground, so accept any answer argued from the
   wheel layout. c) Differential: smallest turn error (0.4° against up to 3.5°
   and 14°). d) Ackermann: the straight line is exact (1.000 m) and no wheel
   has to slide to turn; what it gives up, turning on the spot (0.0°) and
   turns under 0.50 m radius, the task does not need. The tables do not
   measure speed or load, so accept an answer argued from the wheel layout.

## Tests

```bash
tests/run_unit_tests.sh -k drive_test
tests/run_drive_test_sim_test.sh            # all four robots, about 8 minutes
tests/run_drive_test_sim_test.sh rosbot     # one robot
```
