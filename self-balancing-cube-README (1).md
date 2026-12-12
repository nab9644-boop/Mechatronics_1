# Self-Balancing Reaction-Wheel Cube

A cube that balances on its edge using a reaction wheel. Team project for Mechatronics at NYU Tandon, built by Nathaly Berrezueta, Rodrigo Chaparro and Matteo Piras.

The project covers the full mechatronics workflow: deriving the equations of motion, designing a controller in MATLAB/Simulink, running it on an ESP32 at 500 Hz, and designing and fabricating the hardware (3D-printed frame, waterjet-cut steel wheel).

![Cube with steel reaction wheel](media/cube.jpg)
<!-- TODO: add a photo or GIF in a media/ folder, e.g. Figure 10 from the report -->

## Team
This was a shared team effort. All three of us worked on every part: mechanical design and fabrication, modeling and controller design, embedded code, and testing.

## Hardware
| Part | Details |
|---|---|
| Microcontroller | ESP32, hardware MCPWM for motor commands |
| IMU | MPU6050 over I2C (1 MHz), complementary filter |
| Actuator | Nidec 24H brushless servo motor (12 V, built-in PWM drive and encoder) driving the reaction wheel |
| Power | 3S LiPo (11.1 V), buck converter for logic and sensors |
| Budget | About $306 total |

![Hardware block diagram](hardware_block_diagram.png)

## Mechanical design
- **Cube frame:** designed in Fusion 360 and 3D printed in PLA. Early prints cracked at the screw mounts, so we added thicker walls and internal reinforcement over several iterations.
- **Steel reaction wheel (about 170 g):** four-spoke design in SolidWorks, waterjet-cut from low-carbon steel to concentrate mass at the rim for more inertia.
- **PLA reaction wheel (about 75 g):** 3D printed, with perimeter holes for screws so the mass can be tuned without reprinting.

Both wheels use the same mount, so we could swap them and compare how wheel inertia affects balancing.

## Modeling
We modeled the cube as an inverted pendulum pivoting on its edge, including gravity, reaction-wheel torque and viscous friction:

`Izz·θ̈ + C·L²·cos²θ·θ̇ − M·g·L·sinθ = τw`

Linearizing about upright gives the unstable plant

`G(s) = 1 / (Izz·s² + C·L²·s − M·g·L)`

Izz was computed from measured masses and geometry (frame modeled as thin plates, wheel as ring plus spokes).

## Control
**Model-based design (`Closed_loop_code.ino`).** We designed a zero-pole-gain controller in the frequency domain:

`C(s) = 85 (s + 2)(s + 15) / [ s (s + 300) ]`

This works like a PID with a filtered derivative. The integrator removes steady-state error, the two zeros add phase lead, and the pole at 300 rad/s filters noise. The open loop has about **63° phase margin at 83 rad/s**. We discretized it with Tustin at 500 Hz and ran it as a difference equation:

`u[k] = 66.50 e[k] − 130.77 e[k−1] + 64.28 e[k−2] + 1.538 u[k−1] − 0.538 u[k−2]`

**Final tuned version (`pid_self_balancing.ino`).** A hand-tuned PD loop on tilt angle and gyro rate (Kp = 125, Kd = 90), with a deadzone jump to overcome motor friction at low commands.

Both versions share the same safety and actuation logic:
- **Ready/arm logic:** control only starts once the cube is near its balance point, on either edge
- **Fall detection:** the motor stops and the controller resets if the tilt error gets too large
- **Slew-rate limit** on the motor command, to reduce shocks and IMU noise effects
- **Stop-swap-go reversal:** PWM pauses briefly before changing direction

## Results
With the model-based controller, the cube held upright for **about one second** before falling, with both wheels. The model predicted stability, so the gap points to things the linear model leaves out: actuator saturation and bandwidth, IMU noise and bias, flex in the printed frame, and uncertain inertia and friction values. We then switched to the hand-tuned PD controller.
<!-- TODO: add how long the PD version balanced, if it did better -->

The main lesson was how strongly balancing depends on mass distribution and implementation details, beyond what the controller design predicts.

## Files
| File | Contents |
|---|---|
| `Closed_loop_code.ino` | Tustin-discretized ZPK controller |
| `pid_self_balancing.ino` | Final PD controller |
| `hardware_block_diagram.png` | Electrical architecture |
| `cad/steel_reaction_wheel.stl` | Steel reaction wheel <!-- TODO: confirm, file starting 01ac45b7 --> |
| `cad/....stl` | <!-- TODO: name the rest: PLA wheel, motor support, cube face, ... --> |
| `report.pdf` | Full project report <!-- optional: upload it if your teammates agree --> |

## Tools
ESP32 (Arduino, MCPWM), C++, MATLAB/Simulink, Fusion 360, SolidWorks, FDM 3D printing, waterjet cutting
