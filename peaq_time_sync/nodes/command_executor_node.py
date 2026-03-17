#!/usr/bin/env python3
"""
Command Executor Node
Executes commands at precise times based on synchronized clock
Listens to /command_in_time topic for commands with timestamps
Integrates with robot motion_manager for action execution
"""

import rospy
import time
from std_msgs.msg import Int64, UInt64, String, Int32
from peaq_time_sync.msg import TimedCommand
from ainex_kinematics.motion_manager import MotionManager

# Command queue for execution
command_queue = []

# Time synchronization data
time_offset = 0  # Offset in nanoseconds
last_sync_update = 0  # Last time we received sync update

# Motion manager instance
motion_manager = None


def get_nanoseconds():
    """Get current local time in nanoseconds"""
    return int(time.time() * 1e9)


def get_synchronized_time():
    """Get current synchronized time using stored offset"""
    return get_nanoseconds() + time_offset


def execute_command(cmd):
    """Execute command using motion_manager"""
    global motion_manager
    
    execution_time = get_synchronized_time()
    
    rospy.loginfo("="*55)
    rospy.loginfo("EXECUTING COMMAND AT PRECISE TIME")
    rospy.loginfo("="*55)
    rospy.loginfo(f"Command: {cmd['command']}")
    rospy.loginfo(f"Scheduled: {cmd['scheduled_time']}")
    rospy.loginfo(f"Executed:  {execution_time}")
    diff = execution_time - cmd['scheduled_time']
    diff_ms = diff / 1e6  # Convert nanoseconds to milliseconds
    rospy.loginfo(f"Timing accuracy: {diff} ns ({diff_ms:.3f} ms)")
    rospy.loginfo("="*55)
    
    # Execute action using motion_manager
    try:
        if motion_manager is not None:
            action_name = cmd['command']
            rospy.loginfo(f"Executing action: {action_name}")
            motion_manager.run_action(action_name)
            rospy.loginfo(f"Action '{action_name}' completed")
        else:
            rospy.logwarn("Motion manager not initialized, command not executed")
    except Exception as e:
        rospy.logerr(f"Error executing action '{cmd['command']}': {e}")


def check_command_queue():
    """Check command queue and execute commands whose time has come"""
    global command_queue
    
    if not command_queue:
        return
    
    now = get_synchronized_time()
    
    # Find commands to execute
    to_execute = []
    to_keep = []
    
    for cmd in command_queue:
        # Check if execution time has arrived
        if now >= cmd['scheduled_time']:
            to_execute.append(cmd)
        else:
            to_keep.append(cmd)
    
    # Execute commands
    for cmd in to_execute:
        execute_command(cmd)
    
    # Update queue
    command_queue = to_keep
    
    if to_execute:
        rospy.logdebug(f"Executed {len(to_execute)} command(s), {len(to_keep)} remaining in queue")


def schedule_command(command, timestamp_ns):
    """Add command to queue"""
    global command_queue
    
    current_time = get_synchronized_time()
    
    cmd = {
        'command': command,
        'scheduled_time': timestamp_ns,
        'received_at': current_time
    }
    
    command_queue.append(cmd)
    
    # Sort queue by execution time
    command_queue.sort(key=lambda x: x['scheduled_time'])
    
    if time_offset != 0:
        time_to_execution = timestamp_ns - current_time
        time_to_execution_sec = time_to_execution / 1e9
        rospy.loginfo(f'Scheduled command: "{command}" at {timestamp_ns} ns (in {time_to_execution_sec:.3f}s)')
    else:
        rospy.loginfo(f'Scheduled command: "{command}" at {timestamp_ns} ns (waiting for time sync)')


def offset_callback(msg):
    """Callback for receiving time offset updates"""
    global time_offset, last_sync_update
    time_offset = msg.data
    last_sync_update = time.time()
    rospy.logdebug(f"Time offset updated: {time_offset} ns")


def command_callback(msg):
    """Callback for receiving commands via TimedCommand message"""
    rospy.loginfo(f'Received timed command: "{msg.command}" for {msg.timestamp_ns}')
    schedule_command(msg.command, msg.timestamp_ns)


def simple_command_callback(msg):
    """Callback for receiving commands in simplified text format"""
    parts = msg.data.split('|')
    if len(parts) == 2:
        command = parts[0].strip()
        try:
            timestamp = int(parts[1].strip())
            rospy.loginfo(f'Received simple timed command: "{command}" for {timestamp}')
            schedule_command(command, timestamp)
        except ValueError:
            rospy.logwarn(f'Invalid timestamp in command: "{msg.data}"')
    else:
        rospy.logwarn(f'Invalid command format: "{msg.data}". Expected "command|timestamp_ns"')


def main():
    global motion_manager
    
    # Initialize ROS node
    rospy.init_node('command_executor_node', anonymous=False)
    
    rospy.loginfo('Starting Command Executor Node...')
    
    # Initialize motion manager for robot actions
    try:
        motion_manager = MotionManager()
        rospy.loginfo('Motion manager initialized successfully')
    except Exception as e:
        rospy.logerr(f'Failed to initialize motion manager: {e}')
        rospy.logwarn('Command executor will run without motion manager')
    
    # Subscribe to time offset (updated every sync interval)
    rospy.Subscriber('/time_sync/offset_ns', Int64, offset_callback, queue_size=10)
    rospy.loginfo('Subscribed to /time_sync/offset_ns')
    
    # Subscribe to timed commands (custom message)
    rospy.Subscriber('/command_in_time', TimedCommand, command_callback, queue_size=10)
    rospy.loginfo('Subscribed to /command_in_time')
    
    # Subscribe to commands in simplified text format
    rospy.Subscriber('/command_in_time_simple', String, simple_command_callback, queue_size=10)
    rospy.loginfo('Subscribed to /command_in_time_simple (format: "command|timestamp_ns")')
    
    # Create publishers for status
    status_pub = rospy.Publisher('/command_executor/status', String, queue_size=10)
    queue_size_pub = rospy.Publisher('/command_executor/queue_size', Int32, queue_size=10)
    
    rospy.loginfo('Command Executor Node is ready!')
    rospy.loginfo('Send commands using: rostopic pub /command_in_time peaq_time_sync/TimedCommand ...')
    
    # High-frequency command queue checking (100 Hz for precise timing)
    check_rate = rospy.Rate(100)
    
    # Status publishing rate (1 Hz)
    status_counter = 0
    
    while not rospy.is_shutdown():
        # Check command queue frequently for precise execution
        check_command_queue()
        
        # Publish status every second (every 100 iterations)
        status_counter += 1
        if status_counter >= 100:
            status_counter = 0
            status = 'ready' if time_offset != 0 else 'waiting_for_sync'
            status_pub.publish(String(data=status))
            queue_size_pub.publish(Int32(data=len(command_queue)))
        
        check_rate.sleep()
    
    rospy.loginfo('Shutting down Command Executor Node...')
    rospy.loginfo(f'{len(command_queue)} commands remain in queue')


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Fatal error: {e}")
        import traceback
        rospy.logerr(traceback.format_exc())
