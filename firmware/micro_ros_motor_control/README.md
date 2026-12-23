# Two-wheel motor controller: ESP32 + micro-ROS

The ESP32 runs a tuned speed controller for each wheel and talks to ROS 2 over USB.
It is already flashed. To use it from the Jetson you only need the micro-ROS agent.

Tested on 23 Dec 2026 on a laptop (WSL, Ubuntu 22.04, ROS 2 Humble) with the wheels OFF the ground.
Not tested yet: on the Jetson, on the ground, or carrying the robot's weight.

## ROS interface

Node: `/motor_controller`

| Topic | Type | Content |
|---|---|---|
| `/wheel_cmd` (you publish) | `std_msgs/Float32MultiArray` | `data: [left, right]` in rad/s, max about ±24 |
| `/wheel_states` (you subscribe) | `sensor_msgs/JointState` | position (rad) and velocity (rad/s), about 50 Hz |

- Keep sending `/wheel_cmd`, at 20 Hz for example. The motors stop 500 ms after the last command, or when the agent is lost.
- `/wheel_states` is best effort. In Python, subscribe with `qos_profile_sensor_data`, or nothing will arrive.
- Positions restart from 0 whenever the ESP32 resets.

## Jetson setup

Needs ROS 2: Humble on Ubuntu 22.04, or Jazzy on Ubuntu 24.04 (JetPack 7). Check with `lsb_release -a` and `ls /opt/ros`.
`install_agent.sh` picks the installed version. On Jazzy, replace `humble` with `jazzy` in the commands below.

1. Copy this folder to the Jetson and plug the ESP32 into a Jetson USB port.
2. Check that the port exists: `ls /dev/ttyUSB*`. If not, run `bash install_ch340.sh`.
3. Allow access to it, then log out and in again: `sudo usermod -aG dialout $USER`
4. Install the agent (once, no sudo in front): `bash install_agent.sh`
5. **Lift the wheels**, turn the 12 V on, and test: `bash check_micro_ros.sh`

The wheels spin at 5, 12 and -5 rad/s. The last line should be `ALL CHECKS PASSED`.

### If /dev/ttyUSB0 does not appear

The board uses a CH340 USB chip (ID 1a86:7523). Check with `lsusb`, then `sudo dmesg | tail`.
- If dmesg mentions `brltty`, it is taking the port. If nobody uses a braille display: `sudo apt remove brltty`, then replug.
- If `zcat /proc/config.gz | grep CH341` says "is not set" (seen on our Jetson Orin Nano, L4T R39.2.1),
  the kernel lacks the driver. `install_ch340.sh` builds and installs it. Run it again after a kernel update.

## Daily use

Terminal 1, the agent (only one program can use the port at a time):

    source /opt/ros/humble/setup.bash
    source ~/microros_ws/install/local_setup.bash
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200

Terminal 2, for example slow forward (Ctrl+C stops the wheels):

    source /opt/ros/humble/setup.bash
    ros2 topic pub -r 20 /wheel_cmd std_msgs/msg/Float32MultiArray "{data: [5.0, 5.0]}"

If the node does not appear, press EN on the ESP32. All machines need the same `ROS_DOMAIN_ID`.

## Still to do

1. Confirm that positive speed drives BOTH wheels in the robot's forward direction.
2. Test on the ground from 5 rad/s. If the speed oscillates, lower `ki` first (try 12 on both motors).
3. Write a `/cmd_vel` node on the Jetson. With wheel radius r and wheel separation L, in metres:
   `left = (v - w*L/2) / r` and `right = (v + w*L/2) / r`, published to `/wheel_cmd`.
4. Compute odometry from the `/wheel_states` positions.

## Hardware

12 V motors, 34:1 gearbox, 374 PPR encoder = 1496 counts per wheel turn (4x decoding).

| | IN1 | IN2 | Encoder A | Encoder B |
|---|---|---|---|---|
| Left | 27 | 14 | 34 | 35 |
| Right | 25 | 26 | 39 | 36 |

## Controller

200 Hz loop, measured feedforward plus PI:
`duty = ks + kv*(speed + tau*accel) + kp*error + ki*integral(error)`

| | kp | ki | kd | ks | kv | tau |
|---|---|---|---|---|---|---|
| Left | 0.407 | 17.44 | 0 | 0.0992 | 0.00013189 | 0.035 |
| Right | 0.668 | 19.32 | 0 | 0.0887 | 0.00014027 | 0.030 |

kp and ki use speed as a fraction of 5729 counts/s, so do not copy them into code that uses RPM or rad/s.
Worst final result, wheels lifted: 2.3% overshoot, 140 ms settling, 0.37% steady error.

## Changing the firmware

Arduino IDE, board "ESP32 Dev Module", esp32 core 3.2.0, library micro_ros_arduino 3.0.0-iron.
**Keep `clock_fix.cpp` next to the .ino.** Without it, feedback drops to about 1 Hz on core 3.x.
To tune again, flash `motor_pid_tuner` and send `I`, then `A`, then `R` in the Serial Monitor (115200),
wheels lifted. Then copy the new gains into this sketch and flash it again.
