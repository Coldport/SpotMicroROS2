# gait_node (spot_micro_move)

`gait_node` walks the robot. It reads the Steam Deck's controller (`/spotmicro_deck/joy`),
works out where each foot goes, and drives the 12 servos through the PCA9685 over I2C.

> ⚠️ This node drives **real servos**. It has no dry-run mode. It starts **disarmed** and
> commands nothing until you arm it.

```bash
ros2 launch spot_micro_move move.launch.py      # gait_node + nav_node + track_node
```

You can also hold **L1 + R1** on the Deck. That starts the full stack (sensors, SLAM and
this node), still disarmed.

Parameters live in [`config/move_params.yaml`](config/move_params.yaml). Most gait and stance
values can be changed live, from the Deck's settings menu or with
`ros2 param set /gait_node <name> <value>`. The full reference is the docstring at the top of
[`gait_node.py`](spot_micro_move/gait_node.py).

## Arming and disarming

| Action | What happens |
|---|---|
| Hold **L3 + R3** for 3 s (disarmed) | **Arm**: the driver powers on, then the legs stand up one at a time, then a short bounce confirms it |
| Hold **L3 + R3** for 3 s (armed) | **Disarm (park)**: the robot lowers onto its belly, rests 5 s, then the servo driver powers off |
| Deck connection lost / `joy` stale > 0.5 s | Same park as above |
| **B** (estop) | **Immediate**: PWM released and the servo driver powered off at once. The robot drops. Also works mid-park |
| I2C error talking to the PCA9685 | Immediate power-off, same as estop. Hold the arm chord to retry |

After any disarm you have to hold the full 3 s arm chord again.

## Servo driver power (MOSFET)

A MOSFET switches the servo driver's power, controlled by a Pi GPIO pin. This is needed
because the servos are digital: they **hold their position even without PWM pulses**. Only
cutting the power makes them go limp. The PCA9685's own OE pin can't do that.

**Wiring:** BCM **GPIO17** (header **pin 11**) goes to the MOSFET gate (or its module's
signal input). By default, high = driver on.

**Power-on order (arming):**
1. GPIO goes on, and the driver gets power. *Always the first thing on.*
2. Wait `servo_power_on_delay_s` (0.3 s) for the board to start up.
3. Set up the PCA9685 from scratch. It may have lost its setup while unpowered, so this
   happens on every arm.
4. Power up the legs one at a time, `arm_leg_stagger_s` apart, to limit inrush current.
5. Confirmation bounce, then the sticks work.

**Power-off order (park):**
1. All four feet lower together at `park_speed` until the leg height is `park_z`, so the
   belly rests on the floor. Any leveling correction fades out on the way down, so no leg is
   left pushing.
2. Hold that pose for `park_hold_s` (5 s).
3. Release the PWM on all servos.
4. GPIO goes off, and the driver loses power. *Always the last thing off.*

During the park the robot still reports **ARMED**, because the servos are still powered. The
sticks, modes and the arm chord are ignored. **B** still cuts the power immediately.

If a disarm happens before the robot has finished powering up, it skips the park and powers
off straight away.

### Parameters

| Parameter | Default (yaml) | Meaning |
|---|---|---|
| `servo_power_gpio` | `17` | BCM pin for the MOSFET. `-1` = no MOSFET fitted (the driver is always on and is opened at node start, the old behaviour) |
| `servo_power_active_high` | `true` | `false` if your MOSFET turns the driver on with the pin **low** |
| `servo_power_on_delay_s` | `0.3` | Wait after power-on before the PCA9685 is set up |
| `park_on_disarm` | `true` | `false` = every disarm powers off immediately, like estop |
| `park_z` | `50.0` | Leg height (mm, hip to foot) where the belly is on the floor |
| `park_speed` | `40.0` | mm/s the feet move while lowering |
| `park_hold_s` | `5.0` | Seconds resting on the belly before power-off |

These are read when the node starts. Restart `gait_node` after changing them.

### Setting it up / checking it

- **Polarity:** on the first arm, check that the driver actually powers up. If it powers
  **off** when armed and on when disarmed, set `servo_power_active_high: false`.
- **`park_z`:** watch the first disarm. If the robot still drops when the power cuts, the
  belly wasn't down yet, so lower `park_z`. If the feet lift off the floor at the end, `park_z`
  is lower than needed. That's harmless, but you can raise it.
- **Off at boot:** between power-up and the node starting, the pin is whatever the Pi
  defaults it to. To force it off from boot, add this to `/boot/firmware/config.txt` (for an
  active-high MOSFET):
  ```
  gpio=17=op,dl
  ```
  You can also fit a pull-down resistor (~10 kΩ) from the gate to ground. Either way, the
  driver stays off if the Pi crashes or the node isn't running.
- **Permissions:** the node opens `/dev/gpiochip4`, which belongs to the `dialout` group. The
  user running the node must be in that group.

The GPIO code is `ServoPower` in [`spot_micro_ik/hardware.py`](../../spot_micro_ik/hardware.py).
It is kept separate from the I2C servo driver, so power can still be cut after an I2C fault.

## Driving (armed)

| Input | Does |
|---|---|
| Left stick | Walk forward/back and strafe |
| Right stick X | Turn |
| R1 / L1 (held) | Raise / lower the body (`z_min`…`z_max`) |
| Double-tap Y | Sentry mode: feet planted, sticks pose the body, camera object tracking |
| Hold Y + D-pad up 3 s | Servo calibration mode |
| Tap X 1/2/3×, or X + D-pad | Tricks |
| Double-tap A | Auto nav (walks to a goal picked on the Deck's map, via `nav_node`) |
| Hold Y + D-pad down 1 s | Zero the IMU (level + heading) |
| Hold Y + D-pad left 1 s | IMU axis calibration |

The [Robot Modes](https://github.com/Coldport/SpotMicroROS2/wiki/Robot-Modes) and
[Deck Controls](https://github.com/Coldport/SpotMicroROS2/wiki/Deck-Controls) wiki pages
cover these in detail.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/spotmicro_deck/joy` | `sensor_msgs/Joy` | in: Deck controller, via `deck_bridge` |
| `/spotmicro_imu/imu/data` | `sensor_msgs/Imu` | in: leveling and walking stabilisation |
| `/spotmicro_move/cmd_vel` | `geometry_msgs/Twist` | in: auto nav (`nav_node`) |
| `/spotmicro_track/status` | `std_msgs/String` (JSON) | in: sentry tracking (`track_node`) |
| `/spotmicro_move/tune_cmd` | `std_msgs/String` (JSON) | in: Deck Tune screen (autotune, servo calibration) |
| `/scan` | `sensor_msgs/LaserScan` | in: only during autotune |
| `/spotmicro_move/armed` | `std_msgs/Bool` (latched) | out: servos powered and driven (Deck ARMED badge) |
| `/spotmicro_move/mode` | `std_msgs/String` (JSON, latched) | out: current mode and notes for the Deck |
| `/spotmicro_move/stable` | `std_msgs/Bool` | out: no foot in the air (`scan_gate` uses it for SLAM) |
| TF `odom → base_link` | | out: dead-reckoned odometry with the IMU heading |

## Tests

```bash
python3 -m pytest src/spot_micro_move/test
```
