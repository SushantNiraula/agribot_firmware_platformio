# Agribot Embedded Firmware

Low-level embedded firmware for the **Agribot mobile robotic platform**, responsible for bridging high-level ROS 2 motion commands with the robot's physical drivetrain.

This repository contains the microcontroller-side control layer of Agribot: motor actuation, wheel encoder feedback, PID velocity control, differential-drive kinematics, odometry estimation, safety handling, and communication with ROS 2 through **micro-ROS**.

The project is developed using **C++ and PlatformIO** as part of my work on understanding and building the complete hardware–software stack of a mobile agricultural robot.

---

# 🌱 Agribot

Agribot is a mobile agricultural robotics platform that I am developing to explore and integrate concepts from:

- Embedded Systems
- Mobile Robotics
- ROS 2
- Motor Control
- Robot Kinematics
- Sensors and Feedback
- Autonomous Navigation
- Control Systems
- Hardware–Software Integration

The complete robot contains multiple layers.

```text
High-Level Autonomy / ROS 2
          │
          │  /cmd_vel
          ↓
     micro-ROS
          │
          ↓
Embedded Firmware
          │
    ┌─────┴─────┐
    │           │
Motor Control   Encoder Feedback
    │           │
    └─────┬─────┘
          ↓
 Differential Drive
          ↓
       Agribot
```

This repository focuses specifically on the **embedded drivetrain firmware**.

---

# 🎯 Purpose of This Firmware

A ROS 2 navigation system typically produces motion commands in terms of:

\[
v = \text{linear velocity}
\]

and

\[
\omega = \text{angular velocity}
\]

The motors, however, cannot directly understand these quantities.

They require PWM signals.

The purpose of this firmware is therefore to perform the complete conversion:

```text
ROS 2 velocity command
        ↓
Linear & angular velocity
        ↓
Differential-drive kinematics
        ↓
Target wheel RPM
        ↓
PID controller
        ↓
PWM motor command
        ↓
Physical motors
```

At the same time, encoder measurements flow back in the opposite direction:

```text
Wheel Rotation
      ↓
Encoders
      ↓
Encoder Ticks
      ↓
Wheel RPM
      ↓
PID Feedback

      +

Encoder Ticks
      ↓
Differential-Drive Odometry
      ↓
Robot Pose
      ↓
ROS 2 /odom
```

This creates the low-level feedback layer required by the rest of the robot.

---

# 🧠 System Architecture

The current firmware can be viewed as five main components:

```text
                    ROS 2 Computer
                         │
                     /cmd_vel
                         │
                         ↓
                  micro-ROS Node
                         │
                         ↓
              DifferentialDrive
                 Kinematics
                    /     \
                   /       \
          Left Target     Right Target
              RPM             RPM
               │               │
               ↓               ↓
           Left PID        Right PID
               │               │
               ↓               ↓
          Motor Driver     Motor Driver
               │               │
               ↓               ↓
          Left Motor       Right Motor
               ↑               ↑
               │               │
          Left Encoder    Right Encoder
                   \       /
                    \     /
                     ↓   ↓
                    Odometry
                       │
                     /odom
                       ↓
                 ROS 2 Computer
```

---

# ⚙️ Main Firmware Components

The code is divided into independent C++ classes rather than placing all drivetrain logic inside `main.cpp`.

```text
include/
├── BTS7960Motor.h
├── WheelEncoder.h
├── MotorPID.h
└── DifferentialDrive.h

src/
└── main.cpp
```

Each class handles a specific responsibility.

---

# 1️⃣ Motor Driver Abstraction

### `BTS7960Motor.h`

This class abstracts low-level motor-driver control.

The firmware uses bidirectional PWM control to command the drivetrain motors.

Conceptually:

```text
               Motor Command
                    │
           ┌────────┴────────┐
           │                 │
      speed > 0          speed < 0
           │                 │
        Forward            Reverse
           │                 │
        PWM A             PWM B
```

A zero command disables PWM in both directions.

The class also clamps the control signal to the allowed PWM range.

```text
-255 ←──────── 0 ────────→ +255
Reverse       Stop         Forward
```

### What this taught me

This part of the project helped me understand:

- PWM motor control
- direction control
- hardware abstraction
- reusable C++ classes for embedded systems
- separation between control algorithms and hardware drivers

Instead of having PID code directly manipulate GPIO pins, the PID controller outputs a command while the motor class handles how that command reaches the hardware.

---

# 2️⃣ Wheel Encoder Feedback

### `WheelEncoder.h`

Closed-loop motor control requires knowing what the wheel is actually doing.

Each motor therefore has encoder feedback.

Encoder pulses are accumulated using interrupt-driven counters.

```text
Wheel Rotation
      ↓
Encoder Pulse
      ↓
GPIO Interrupt
      ↓
Tick Counter
```

The firmware then measures the change in ticks over time to calculate wheel speed.

---

## RPM Calculation

If:

\[
\Delta N
\]

is the number of encoder ticks measured during time interval

\[
\Delta t
\]

and the encoder produces \(N_{CPR}\) ticks per revolution, wheel RPM can be estimated as:

\[
RPM =
\frac{\Delta N}{N_{CPR}}
\times
\frac{60}{\Delta t}
\]

where \(\Delta t\) is expressed in seconds.

The implementation performs the equivalent calculation using milliseconds.

### What I learned

This introduced several embedded concepts:

- hardware interrupts
- `volatile` variables
- encoder pulse counting
- atomic access to interrupt-modified data
- converting discrete sensor measurements into velocity estimates
- feedback measurement for control systems

---

# 3️⃣ Closed-Loop PID Motor Control

### `MotorPID.h`

Simply sending the same PWM value to both motors does not guarantee that both wheels rotate at the same speed.

Real motors differ because of:

- mechanical load,
- friction,
- manufacturing tolerances,
- battery voltage,
- terrain,
- wheel contact,
- motor characteristics.

For that reason, Agribot uses wheel-speed feedback.

The controller calculates:

\[
e(t)=RPM_{target}-RPM_{actual}
\]

and applies PID control:

\[
u(t)=K_p e(t)
+
K_i\int e(t)\,dt
+
K_d\frac{de(t)}{dt}
\]

where:

- \(K_p\) = proportional gain
- \(K_i\) = integral gain
- \(K_d\) = derivative gain
- \(u(t)\) = motor PWM command

---

## Current Controller

The firmware contains independent controllers for both wheels:

```text
Target Left RPM
      ↓
Compare with Encoder RPM
      ↓
Left PID
      ↓
Left Motor


Target Right RPM
      ↓
Compare with Encoder RPM
      ↓
Right PID
      ↓
Right Motor
```

Independent controllers allow each wheel to compensate for its own speed error.

---

## Integral Windup Protection

The controller also limits accumulated integral error.

Without such protection, the integral term can continue accumulating while the actuator is already saturated.

This phenomenon is known as:

```text
Integral Windup
```

Limiting the integral term keeps the controller output within the available PWM range.

### What I learned

This part connects my control-system theory directly to physical robotics:

```text
Setpoint
   ↓
Controller
   ↓
Motor
   ↓
Wheel
   ↓
Encoder
   └──────── Feedback ────────┐
                              ↓
                           Controller
```

It showed me the practical difference between **open-loop motor control** and **closed-loop velocity control**.

---

# 4️⃣ Differential-Drive Kinematics

### `DifferentialDrive.h`

Agribot uses a differential-drive base.

The high-level ROS system commands:

- linear velocity \(v\)
- angular velocity \(\omega\)

but the robot needs individual left and right wheel velocities.

For wheel separation \(L\):

\[
v_L = v-\frac{\omega L}{2}
\]

\[
v_R = v+\frac{\omega L}{2}
\]

The linear wheel velocities are then converted into wheel RPM.

For wheel radius \(r\):

\[
RPM =
\frac{v_{wheel}\times60}
{2\pi r}
\]

So the firmware converts:

```text
(v, ω)
   ↓
Differential-Drive Equations
   ↓
(v_left, v_right)
   ↓
Wheel Radius Conversion
   ↓
(RPM_left, RPM_right)
```

---

# Why This Matters

The high-level software does not need to know PWM values.

It can simply request:

```text
Move forward at 0.3 m/s
```

or:

```text
Rotate at 0.5 rad/s
```

The embedded system handles the conversion into physical wheel commands.

That separation is fundamental in robotics.

---

# 5️⃣ Wheel Odometry

The encoder counts are also used to estimate robot movement.

For wheel radius \(r\) and encoder resolution \(N\):

\[
meters\_per\_tick =
\frac{2\pi r}{N}
\]

The distance travelled by each wheel is then:

\[
d_L = \Delta ticks_L \times meters\_per\_tick
\]

\[
d_R = \Delta ticks_R \times meters\_per\_tick
\]

The center displacement becomes:

\[
d_c =
\frac{d_R+d_L}{2}
\]

and the change in robot orientation is:

\[
\Delta\theta =
\frac{d_R-d_L}{L}
\]

The estimated pose is then updated.

```text
Encoder Ticks
      ↓
Wheel Distance
      ↓
Center Displacement
      +
Heading Change
      ↓
(x, y, θ)
```

---

## Pose Update

The robot maintains:

\[
x
\]

\[
y
\]

\[
\theta
\]

representing its estimated 2D pose.

This is then used to populate the ROS 2 odometry message.

---

# 6️⃣ micro-ROS Integration

The firmware uses **micro-ROS** to connect the microcontroller with the ROS 2 ecosystem.

Conceptually:

```text
Microcontroller
     ↕
 micro-ROS
     ↕
ROS 2 Agent
     ↕
ROS 2 Graph
```

This allows the microcontroller to behave like part of the larger ROS 2 system.

---

# ROS 2 Interfaces

## Subscriber

The firmware subscribes to:

```text
/cmd_vel
```

using:

```text
geometry_msgs/msg/Twist
```

The important fields are:

```text
linear.x
angular.z
```

which become:

```text
target_v
target_w
```

for the drivetrain controller.

---

## Publisher

The microcontroller publishes:

```text
/odom
```

using:

```text
nav_msgs/msg/Odometry
```

The estimated:

```text
x
y
θ
```

pose is converted into the odometry representation expected by ROS 2.

For planar rotation, yaw is converted into quaternion components:

\[
q_z = \sin(\theta/2)
\]

\[
q_w = \cos(\theta/2)
\]

---

# 🔁 Firmware Execution Loop

One thing I wanted to avoid was a large blocking loop where ROS communication, control, and publishing all operate at the same frequency.

The firmware therefore separates tasks by timing.

---

## micro-ROS Processing

The executor is serviced frequently with a short timeout.

```text
ROS messages
     ↓
rclc_executor_spin_some()
```

Keeping this operation short prevents communication handling from blocking the motor controller.

---

## Motor Control Loop — 20 Hz

Every approximately:

```text
50 ms
```

the firmware performs:

```text
/cmd_vel target
      ↓
Compute Wheel RPM Targets
      ↓
Measure Encoder RPM
      ↓
PID Control
      ↓
Update Motor PWM
      ↓
Update Odometry
```

This gives:

\[
f=\frac{1}{0.05}=20Hz
\]

---

## Odometry Publishing — 10 Hz

Odometry is published every approximately:

```text
100 ms
```

giving:

\[
f=\frac{1}{0.1}=10Hz
\]

Publishing at a lower rate than the motor-control loop also reduces unnecessary pressure on the serial micro-ROS transport.

---

# 🛡️ Command Watchdog

Safety is particularly important when software controls physical motors.

If the ROS 2 computer disconnects while the last command was:

```text
Move forward
```

the robot should **not continue moving forever**.

The firmware therefore tracks the time of the most recent `/cmd_vel` command.

If no new command is received for approximately:

```text
500 ms
```

the requested velocities are forced to zero:

```text
target_v = 0
target_w = 0
```

Conceptually:

```text
Receive /cmd_vel
      ↓
Start / reset timer
      ↓
New command within 500 ms?
       /              \
     Yes               No
      ↓                 ↓
 Continue         Force Stop
```

This watchdog is an important fail-safe between the embedded controller and the high-level ROS system.

---

# 🧩 Firmware Data Flow

The complete control path can be summarized as:

```text
                        ROS 2
                          │
                       /cmd_vel
                          │
                          ↓
                  micro-ROS Subscriber
                          │
                    linear.x, angular.z
                          │
                          ↓
               Differential Kinematics
                    /             \
                   /               \
           Left Target RPM    Right Target RPM
                  │                 │
                  ↓                 ↓
              Left PID          Right PID
                  │                 │
             PWM Command       PWM Command
                  │                 │
                  ↓                 ↓
             Motor Driver      Motor Driver
                  │                 │
                  ↓                 ↓
              Left Wheel       Right Wheel
                  │                 │
             Encoder           Encoder
                  │                 │
                  └───────┬─────────┘
                          ↓
                     Wheel Ticks
                          │
              ┌───────────┴───────────┐
              ↓                       ↓
          RPM Feedback            Odometry
              │                       │
              └─→ PID              x,y,θ
                                      │
                                      ↓
                                    /odom
                                      │
                                      ↓
                                    ROS 2
```

---

# 📁 Project Structure

```text
agribot_firmware_platformio/
│
├── include/
│   ├── BTS7960Motor.h
│   ├── DifferentialDrive.h
│   ├── MotorPID.h
│   └── WheelEncoder.h
│
├── src/
│   └── main.cpp
│
├── lib/
│
├── test/
│
├── platformio.ini
│
└── .gitignore
```

---

# 🛠️ Technologies & Concepts

This project has allowed me to work directly with:

- C++
- Embedded C++
- PlatformIO
- Arduino framework
- ROS 2
- micro-ROS
- `rcl`
- `rclc`
- ROS 2 publishers/subscribers
- Differential-drive robotics
- PWM motor control
- Quadrature encoders
- GPIO interrupts
- PID control
- Odometry
- Real-time-ish control loops
- Serial communication
- Safety watchdogs
- Hardware abstraction
- Modular firmware architecture

---

# 🔧 Current Hardware Configuration

The values currently defined in the firmware include approximately:

```text
Wheel radius     = 0.053 m
Wheel separation = 0.51 m
Encoder CPR      = 140 ticks/revolution
```

The current motor interface is implemented for **BTS7960 motor drivers**.

Encoder channels are read through GPIO interrupts, and each wheel has its own PID velocity controller.

These values are robot-specific parameters and should be calibrated when the drivetrain hardware changes.

---

# ⚠️ Current MCU Target

The firmware currently committed in this repository targets an **ESP32 development board** through PlatformIO:

```ini
[env:esp32doit-devkit-v1]
platform = espressif32
board = esp32doit-devkit-v1
framework = arduino
```

The implementation also currently uses ESP32-specific PWM functionality.

Therefore, although Agribot's embedded architecture can be ported to other microcontrollers, this branch should currently be considered the **ESP32 implementation of the drivetrain firmware**.

A Raspberry Pi Pico 2 / RP2350 port requires adapting hardware-specific portions such as:

- PlatformIO board/platform configuration
- PWM generation
- interrupt attributes/APIs where necessary
- micro-ROS transport/configuration
- GPIO assignments
- MCU-specific timing and peripheral handling

The higher-level components such as:

```text
PID logic
Differential-drive kinematics
Odometry mathematics
ROS message architecture
```

are much more portable.

---

# ⚙️ Building With PlatformIO

Clone the repository:

```bash
git clone https://github.com/SushantNiraula/agribot_firmware_platformio.git
cd agribot_firmware_platformio
```

Open the project using VS Code with the PlatformIO extension.

Build:

```bash
pio run
```

Upload:

```bash
pio run --target upload
```

Open the serial monitor:

```bash
pio device monitor
```

The configured serial monitor baud rate is:

```text
115200
```

---

# 🤖 ROS 2 / micro-ROS Side

The firmware currently uses a serial micro-ROS transport.

Conceptually the host computer runs:

```text
ROS 2 Nodes
      ↕
micro-ROS Agent
      ↕ Serial
Microcontroller Firmware
```

Once communication is established, the firmware participates in the ROS 2 graph through:

```text
/cmd_vel    → firmware
/odom       ← firmware
```

This allows higher-level packages such as navigation, teleoperation, or velocity controllers to operate without directly handling GPIO or PWM.

---

# 🧠 What I Learned Building This

This firmware was particularly useful for connecting concepts that are often learned separately.

In control theory I learn:

\[
e(t)=r(t)-y(t)
\]

and:

\[
u(t)=K_pe(t)+K_i\int e(t)dt+K_d\frac{de}{dt}
\]

In robotics I learn:

\[
v_L=v-\omega L/2
\]

\[
v_R=v+\omega L/2
\]

In embedded systems I learn:

```text
GPIO
PWM
Interrupts
Timers
Serial Communication
```

In ROS 2 I work with:

```text
/cmd_vel
/odom
Twist
Odometry
```

This project connects all of those topics into one real system:

```text
ROS 2
  +
Robot Kinematics
  +
Control Theory
  +
Embedded Programming
  +
Physical Hardware
  =
Working Mobile Robot Base
```

That integration is the main value of this repository for me.

---

# 📚 Engineering Lessons

One of the biggest lessons from working on Agribot is that robotics software exists at multiple levels.

A high-level autonomy stack may reason in:

```text
meters
meters/second
radians
maps
poses
paths
```

while the microcontroller works with:

```text
GPIO states
encoder ticks
milliseconds
PWM duty cycles
interrupts
```

The firmware layer connects those two worlds.

For example:

```text
"Move at 0.4 m/s"
```

must eventually become:

```text
left motor PWM  = ...
right motor PWM = ...
```

and physical wheel movement must eventually return as:

```text
robot pose = (x, y, θ)
```

Understanding that complete chain has been one of the most important parts of learning mobile robotics.

---

# 🚀 Future Development

The firmware is still actively evolving along with Agribot.

Planned areas of development include:

- [ ] Raspberry Pi Pico 2 / RP2350 port
- [ ] Hardware-specific Pico 2 PWM driver
- [ ] Encoder interface validation on Pico 2
- [ ] PID tuning on the physical Agribot
- [ ] Accurate wheel-radius calibration
- [ ] Accurate wheel-base calibration
- [ ] Encoder CPR validation
- [ ] Improved odometry
- [ ] Velocity data in `/odom`
- [ ] Proper ROS frame IDs
- [ ] Odometry covariance
- [ ] Timestamp synchronization
- [ ] Motor acceleration limiting
- [ ] Improved watchdog/fault handling
- [ ] Emergency-stop integration
- [ ] Battery/voltage monitoring
- [ ] Diagnostic publishing
- [ ] Firmware unit tests
- [ ] Hardware-in-the-loop testing
- [ ] Cleaner separation between HAL and control logic
- [ ] Integration testing with the complete ROS 2 Agribot stack

---

# 🔗 Agribot Software Stack

This repository represents the **embedded firmware layer**.

The larger Agribot architecture can be thought of as:

```text
┌───────────────────────────────────┐
│        High-Level Autonomy        │
│ Navigation / Planning / Perception│
└──────────────────┬────────────────┘
                   │
                 ROS 2
                   │
┌──────────────────▼────────────────┐
│       Robot Control Layer         │
│ cmd_vel / odom / controllers      │
└──────────────────┬────────────────┘
                   │
               micro-ROS
                   │
┌──────────────────▼────────────────┐
│        Embedded Firmware          │
│ Kinematics / PID / Encoders / PWM │
└──────────────────┬────────────────┘
                   │
┌──────────────────▼────────────────┐
│            Hardware               │
│ Motors / Drivers / Encoders       │
└───────────────────────────────────┘
```

This repository is primarily concerned with the bottom two layers.

---

# 👨‍💻 Author

**Sushant Niraula**

Electronics, Communication and Information Engineering

Areas of interest:

- Robotics
- Embedded Systems
- ROS 2
- Autonomous Robots
- Control Systems
- Computer Vision
- Artificial Intelligence

GitHub: [SushantNiraula](https://github.com/SushantNiraula)

---

# 📌 Project Status

> 🚧 **Active Development — Agribot Embedded Control Firmware**

This is working development firmware for my Agribot robotics project rather than a generic motor-control library.

The repository documents my progress in developing the low-level interface between **ROS 2 software and real robotic hardware**.
