# az_ethip_driver

ROS 2 driver for the **Oriental Motor AZD-KEP** stepper motor driver over **EtherNet/IP**.

Provides real-time motor control via a CIP Class 1 I/O connection with cyclic UDP data exchange.

## Features

- Class 1 implicit I/O connection (Forward Open) for real-time motor control
- Direct Data Operation (DDO): absolute, incremental, and continuous speed moves
- Fixed I/O commands: home, stop, alarm reset, jog, motor free
- Parameter read/write via assembly I/O
- ROS 2 node with topics, services, and launch file
- Standalone keyboard control script for testing without ROS

## Hardware Requirements

- Oriental Motor AZD-KEP EtherNet/IP stepper driver
- Ethernet cable (straight-through)
- Host PC on the same subnet as the driver (e.g. `192.168.1.1/24`)

### Driver IP Configuration

The AZD-KEP IP address is set by the front-panel **rotary switches** (SW1/SW2). The switches set the last octet of `192.168.1.X`. The IP is only read at power-on — **power cycle after changing switches**.

Example: SW1=2, SW2=4 → `192.168.1.242`

### Network Setup

Assign your host a static IP on the same subnet:

```bash
sudo ip addr add 192.168.1.1/24 dev eno1
sudo ip link set eno1 up
```

Verify connectivity:

```bash
ping 192.168.1.242
```

## Installation

### Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10+

### 1. Install Python Dependencies

```bash
pip3 install pycomm3 ethernetip
```

### 2. Clone and Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/<your-username>/az_ethip_driver.git

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select az_ethip_driver
source install/setup.bash
```

## Quick Start (No ROS)

### Test Connection

```bash
python3 scripts/test_ethip_connection.py --ip 192.168.1.242
```

This runs a 5-step diagnostic:
1. Establish Class 1 I/O connection
2. Reset alarms
3. Read status flags
4. Read position/speed
5. Short jog test to verify motor responds

### Keyboard Control

```bash
python3 scripts/keyboard_control.py
```

| Key     | Action                        |
|---------|-------------------------------|
| **W**   | Continuous forward            |
| **S**   | Continuous reverse            |
| **D**   | Incremental +1000 steps       |
| **A**   | Incremental -1000 steps       |
| **E**   | Increase speed (+500 Hz)      |
| **Q**   | Decrease speed (-500 Hz)      |
| **H**   | Execute home                  |
| **SPACE** | Stop                        |
| **R**   | Reset alarm                   |
| **F**   | Release motor torque          |
| **I**   | Print status                  |
| **ESC** | Quit                          |

## ROS 2 Usage

### Launch

```bash
ros2 launch az_ethip_driver azd_kep.launch.py ip_address:=192.168.1.242
```

### Configuration

Edit `config/azd_kep.yaml`:

```yaml
azd_kep_node:
  ros__parameters:
    ip_address: "192.168.1.242"
    status_rate: 20.0           # Hz
    joint_name: "az_motor_joint"
    steps_per_revolution: 10000
    default_speed: 1000         # Hz
    default_accel: 1000000      # Hz/s
    default_decel: 1000000      # Hz/s
    cmd_vel_mode: true
```

### Topics

| Topic               | Type                        | Direction | Description                    |
|---------------------|-----------------------------|-----------|--------------------------------|
| `~/joint_state`     | `sensor_msgs/JointState`    | Pub       | Position (rad), velocity (rad/s) |
| `~/position`        | `std_msgs/Float64`          | Pub       | Feedback position in steps     |
| `~/velocity`        | `std_msgs/Float64`          | Pub       | Feedback speed in Hz           |
| `~/alarm`           | `std_msgs/Float64`          | Pub       | Alarm code (0 = OK)            |
| `~/cmd_vel`         | `std_msgs/Float64`          | Sub       | Velocity command in Hz         |

### Services

| Service              | Type                   | Description                 |
|----------------------|------------------------|-----------------------------|
| `~/move_absolute`    | `MoveAbsolute`         | Move to absolute position   |
| `~/move_incremental` | `MoveIncremental`      | Relative move               |
| `~/move_velocity`    | `MoveVelocity`         | Continuous speed            |
| `~/home`             | `std_srvs/Trigger`     | Return-to-home              |
| `~/stop`             | `std_srvs/Trigger`     | Stop motion                 |
| `~/reset_alarm`      | `std_srvs/Trigger`     | Clear alarm                 |
| `~/get_status`       | `GetStatus`            | Full status query           |
| `~/set_excitation`   | `std_srvs/SetBool`     | Enable/release motor torque |

### Service Examples

```bash
# Move to position 10000 at 3000 Hz
ros2 service call /azd_kep_node/move_absolute az_ethip_driver/srv/MoveAbsolute \
  "{position: 10000, speed: 3000, accel: 500000, decel: 500000, blocking: true, timeout: 10.0}"

# Continuous speed
ros2 service call /azd_kep_node/move_velocity az_ethip_driver/srv/MoveVelocity \
  "{speed: 5000, accel: 500000}"

# Stop
ros2 service call /azd_kep_node/stop std_srvs/srv/Trigger

# Velocity via topic
ros2 topic pub --once /azd_kep_node/cmd_vel std_msgs/msg/Float64 "{data: 3000.0}"
```

## Python API

```python
from az_ethip_driver.azd_kep_ethip import AZDKEPDriver

drv = AZDKEPDriver(ip_address="192.168.1.242")
drv.connect()

drv.reset_alarm()
drv.execute_home(blocking=True)

# Absolute move
drv.move_absolute(position=10000, speed=3000, blocking=True)

# Incremental move
drv.move_incremental(distance=5000, speed=3000, blocking=True)

# Continuous speed
drv.move_velocity(speed=5000)
drv.stop()

# Read status
status = drv.read_status()
print(f"Position: {status.feedback_position}, Speed: {status.feedback_speed_hz}")

drv.disconnect()
```

## EtherNet/IP Protocol Details

The AZD-KEP uses two CIP Assembly Objects for I/O:

| Assembly | Instance | Size     | Direction      |
|----------|----------|----------|----------------|
| Input    | 100      | 56 bytes | Driver → Host  |
| Output   | 101      | 40 bytes | Host → Driver  |
| Config   | 198      | 0 bytes  | Connection setup |

Motor control requires a **Class 1 I/O connection** established via CIP Forward Open. Explicit messaging (Get/Set_Attribute_Single) can read status but cannot trigger motor actions.

### Forward Open Parameters

| Parameter          | Value           |
|--------------------|-----------------|
| O→T Connection     | Point-to-Point  |
| T→O Connection     | Point-to-Point  |
| Transport          | Class 1, Cyclic |
| O→T Size           | 46 bytes (40 + 6 overhead) |
| T→O Size           | 58 bytes (56 + 2 overhead) |
| RPI                | 10 ms           |
| Config Assembly    | Instance 198    |

## Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| `ping` fails | Wrong IP / no cable | Check rotary switches, cable, `ip addr` |
| NS LED solid red | No link | Check cable, try a switch between PC and driver |
| Forward Open fails | Session issue | Power cycle the driver, retry |
| Motor doesn't move | Alarm active | Call `reset_alarm()` first |
| TLC (torque limit) | Mechanical limit | Motor is at end-of-travel or load is too high |
| Alarm 0x0030 | Communication timeout | I/O connection was lost — reconnect |

## LED Reference (AZD-KEP)

| LED | State | Meaning |
|-----|-------|---------|
| MS  | Solid green | Normal operation |
| MS  | Blinking red | Minor fault |
| NS  | Solid green | I/O connection active |
| NS  | Blinking green | Link up, no I/O connection |
| NS  | Solid red | No link / network fault |

## License

MIT
