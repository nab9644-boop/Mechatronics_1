# Self-Balancing Reaction-Wheel Cube

A cube that balances on its edge using a reaction wheel, built for Mechatronics at NYU Tandon. An ESP32 runs a 500 Hz control loop. It reads tilt from an IMU and spins a BLDC reaction wheel to push the cube back upright.

![Cube balancing](media/cube_balancing.gif)
<!-- TODO: add a photo or GIF of the cube balancing, saved in a media/ folder -->

## My role
<!-- TODO: edit this to match what you did -->
- Designed the chassis and wheel parts in Fusion 360 and 3D printed them
- Wired the electronics and wrote the ESP32 firmware
- Designed and tuned the controllers (PD and discrete compensator)

## Hardware
| Part | Details |
|---|---|
| Microcontroller | ESP32 |
| IMU | MPU6050 over I2C (1 MHz), complementary filter (gyro weight 0.98) |
| Actuator | BLDC motor with integrated driver driving a reaction wheel, controlled by PWM frequency, direction and brake pins |
| Power | 3S LiPo (11.1 V) to the motor, buck converter for 5 V/3.3 V logic |

![Hardware block diagram](hardware_block_diagram.png)

## Control
The loop runs at **500 Hz** (2 ms). Each cycle it reads the tilt angle, computes the control effort, and converts it to a motor speed command.

Two controllers are included:

- **`pid_self_balancing.ino`**: PD controller on tilt angle and gyro rate (Kp = 125, Kd = 90). It includes a deadzone jump so the motor overcomes friction at low commands.
- **`Closed_loop_code.ino`**: Discrete-time compensator implemented as a difference equation:

  `u[k] = 66.50 e[k] − 130.77 e[k−1] + 64.28 e[k−2] + 1.538 u[k−1] − 0.538 u[k−2]`

  Its poles are at z = 1 and z = 0.538, so it works like a PID with a filtered derivative, discretized at 2 ms.
  <!-- TODO: say how you designed it, e.g. MATLAB root locus / c2d -->

Both controllers share the same safety and actuation logic:
- **Slew-rate limit** on motor frequency, to avoid current spikes
- **Stop-swap-go direction reversal**: the motor stops for one cycle before it changes direction
- **Fall detection**: if the tilt error gets too large, the motor stops and the cube waits until it's placed back near its balance point (on either edge)

## CAD files
| File | Part |
|---|---|
| `cad/reaction_wheel.stl` | Reaction wheel |
| `cad/....stl` | <!-- TODO: name each part --> |

## Results
<!-- TODO: one or two sentences, e.g. "Balances for X minutes and recovers from pushes of about Y°." Add a plot of the serial angle log if you have one. -->

## Tools
ESP32 (Arduino core, MCPWM), C++, Fusion 360, 3D printing
