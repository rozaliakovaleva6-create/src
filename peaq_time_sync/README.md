# peaq_time_sync

ROS package for nanosecond-precise time synchronization using peaq UMT (Universal Machine Time) and scheduled command execution.

## Overview

This package provides:
- **time_sync_node** - Synchronizes robot clock with nanosecond precision using PTP
- **command_executor_node** - Executes commands at precise scheduled times

## Requirements

- ROS Noetic
- Python 3
- requests library

## Installation

```bash
cd ~/ros_ws/src
# Package should already be here
cd ~/ros_ws
catkin build peaq_time_sync
source devel/setup.bash
```

## Usage

### Launch nodes

```bash
roslaunch peaq_time_sync time_sync.launch
```

### Monitor synchronization

```bash
# View synchronized time
rostopic echo /time_sync/synchronized_time_ns

# View time offset
rostopic echo /time_sync/offset_ns

# Check status
rostopic echo /time_sync/status
```

### Send timed commands

The system integrates with `motion_manager` to execute robot actions at precise times.

#### Execute action in 5 seconds

```bash
# Get current time
CURRENT_TIME=$(rostopic echo -n 1 /time_sync/synchronized_time_ns | grep data | cut -d':' -f2 | tr -d ' ')

# Execute in 5 seconds (5000000000 nanoseconds)
EXEC_TIME=$((CURRENT_TIME + 5000000000))

# Send command (action name, e.g., 'greet', 'left_shot', 'right_shot')
rostopic pub -1 /command_in_time peaq_time_sync/TimedCommand "command: 'greet'
timestamp_ns: $EXEC_TIME"
```

#### Available actions
Common action names from `motion_manager`:
- `greet` - greeting gesture
- `left_shot` - kick ball with left foot
- `right_shot` - kick ball with right foot
- `lie_to_stand` - stand up from lying forward
- `recline_to_stand` - stand up from lying backward
- Any custom action defined in your robot's action files

#### Simplified format

```bash
CURRENT_TIME=$(rostopic echo -n 1 /time_sync/synchronized_time_ns | grep data | cut -d':' -f2 | tr -d ' ')
EXEC_TIME=$((CURRENT_TIME + 3000000000))  # 3 seconds

# Simple format: "action_name|timestamp_ns"
rostopic pub -1 /command_in_time_simple std_msgs/String "data: 'greet|$EXEC_TIME'"
```

### Topics

**Published by time_sync_node:**
- `/time_sync/offset_ns` (Int64) - Clock offset in nanoseconds
- `/time_sync/synchronized_time_ns` (UInt64) - Synchronized Unix timestamp in nanoseconds
- `/time_sync/status` (String) - Synchronization status

**Subscribed by command_executor_node:**
- `/command_in_time` (TimedCommand) - Commands with timestamps
- `/command_in_time_simple` (String) - Simple format: "command|timestamp_ns"

**Published by command_executor_node:**
- `/command_executor/status` (String) - Executor status
- `/command_executor/queue_size` (Int32) - Number of queued commands

## Configuration

Edit sync interval in `nodes/time_sync_node.py`:
```python
SYNC_INTERVAL = 60.0  # seconds
```

## Integration with Robot

The `command_executor_node` integrates with `ainex_kinematics.motion_manager` to execute robot actions:

```python
from ainex_kinematics.motion_manager import MotionManager

motion_manager = MotionManager()
motion_manager.run_action('greet')  # Execute action at precise time
```

### Synchronized multi-robot actions

With nanosecond precision, multiple robots can execute actions simultaneously:

```bash
# On each robot, get synchronized time
SYNC_TIME=$(rostopic echo -n 1 /time_sync/synchronized_time_ns | grep data | cut -d':' -f2 | tr -d ' ')

# Schedule action 10 seconds from now
EXEC_TIME=$((SYNC_TIME + 10000000000))

# All robots execute at exactly the same time
rostopic pub -1 /command_in_time peaq_time_sync/TimedCommand "command: 'greet'
timestamp_ns: $EXEC_TIME"
```

## Multi-Robot Commander

For controlling multiple robots simultaneously, use the external commander tool:

```bash
cd /home/ubuntu/ros_ws/src/peaq_time_sync/external

# Install dependencies (first time only)
pip3 install -r requirements.txt

# Run commander
python3 multi_robot_commander.py
```

The commander provides a graphical interface to:
- Connect to multiple robots via rosbridge
- Synchronize with peaq UMT
- Send synchronized commands to all robots
- Execute actions simultaneously with nanosecond precision

See [external/README.md](external/README.md) for details.

**Note:** Each robot must have:
- `peaq_time_sync` package running
- `rosbridge_server` running: `roslaunch rosbridge_server rosbridge_websocket.launch`

## Links

- [peaq UMT Documentation](https://docs.peaq.xyz/sdk-reference/javascript/umt)
- [peaq Network](https://www.peaq.network/)

