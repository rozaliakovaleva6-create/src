# Multi-Robot Commander

External control interface for commanding multiple robots with nanosecond-precise synchronization.

## Overview

This tool allows you to control multiple robots simultaneously from a single interface, ensuring all robots execute commands at exactly the same time using peaq UMT time synchronization.

## Features

- **Multi-robot management** - Connect to multiple robots via ROS bridge
- **Time synchronization** - Automatic sync with peaq UMT master clock
- **Graphical interface** - Easy-to-use Qt-based UI
- **Nanosecond precision** - All robots execute commands simultaneously
- **Remote control** - Control robots over network using roslibpy

## Requirements

- Python 3.6+
- Network access to robots (rosbridge_server must be running on robots)
- Internet connection for time synchronization

## Installation

Install required dependencies:

```bash
cd /home/ubuntu/ros_ws/src/peaq_time_sync/external
pip3 install -r requirements.txt
```

## Robot Setup

Each robot must have:

1. **peaq_time_sync** package running:
```bash
roslaunch peaq_time_sync time_sync.launch
```

2. **rosbridge_server** running:
```bash
sudo apt install ros-noetic-rosbridge-server
roslaunch rosbridge_server rosbridge_websocket.launch
```

## Usage

### Start the commander

```bash
cd /home/ubuntu/ros_ws/src/peaq_time_sync/external
python3 multi_robot_commander.py
```

### Add robots

1. Enter robot's IP address (e.g., `192.168.1.100`)
2. Enter rosbridge port (default: `9090`)
3. Enter a name for the robot (e.g., `Robot 1`)
4. Click **Add Robot**

### Connect to robots

1. Select a robot from the list
2. Click **Connect Selected**
3. Repeat for all robots

### Execute synchronized commands

1. Enter action name (e.g., `greet`, `left_shot`, `right_shot`)
2. Set execution delay in seconds
3. Click **Execute on Selected Robots** or **Execute on ALL Robots**

All robots will execute the command at **exactly the same time**!

## Available Actions

Common actions (depends on your robot configuration):
- `greet` - Greeting gesture
- `left_shot` - Kick with left foot
- `right_shot` - Kick with right foot
- `lie_to_stand` - Stand up from lying forward
- `recline_to_stand` - Stand up from lying backward
- Any custom action defined in robot's action files

## How It Works

1. **Time Synchronization**
   - Commander syncs with peaq UMT master clock (https://ptp.peaq.xyz)
   - Maintains nanosecond-accurate time offset
   - Background sync runs every 60 seconds

2. **Command Distribution**
   - Calculate execution time = current_sync_time + delay
   - Send same timestamp to all robots via ROS topics
   - Each robot executes at the exact nanosecond specified

3. **Network Communication**
   - Uses roslibpy and rosbridge_server
   - WebSocket connection to each robot
   - Publishes to `/command_in_time_simple` topic

## Timing Accuracy

- **Time sync precision**: Nanoseconds (typically <1ms offset)
- **Command execution**: Depends on network latency
- **Best practices**:
  - Use wired network connections
  - Set delay ≥ 3 seconds for network propagation
  - Ensure all robots have stable internet for time sync

## Troubleshooting

### Cannot connect to robot

- Check robot IP address and port
- Verify rosbridge_server is running on robot:
  ```bash
  rostopic list  # Should show topics
  ```
- Check network connectivity:
  ```bash
  ping <robot_ip>
  ```

### Time sync failing

- Check internet connection
- Verify https://ptp.peaq.xyz is accessible:
  ```bash
  curl https://ptp.peaq.xyz/sync
  ```

### Commands not executing

- Verify peaq_time_sync is running on robots
- Check robot logs for errors
- Ensure action names are correct

## Example Session

```
1. Start commander: python3 multi_robot_commander.py
2. Add Robot 1: 192.168.1.100:9090
3. Add Robot 2: 192.168.1.101:9090
4. Connect both robots
5. Set action: greet
6. Set delay: 5.0 seconds
7. Click "Execute on ALL Robots"
8. Watch both robots greet simultaneously!
```

## Architecture

```
[Multi-Robot Commander]
         |
         |-- Time Sync with peaq UMT (https://ptp.peaq.xyz)
         |
         |-- roslibpy --> rosbridge --> Robot 1 --> command_executor_node --> motion_manager
         |
         |-- roslibpy --> rosbridge --> Robot 2 --> command_executor_node --> motion_manager
         |
         `-- roslibpy --> rosbridge --> Robot N --> command_executor_node --> motion_manager
```

## Notes

- Commander runs outside ROS environment (doesn't need ROS installed)
- Each robot needs ROS and peaq_time_sync package
- All robots sync to same master clock for precision
- Network latency affects command delivery, not execution timing

