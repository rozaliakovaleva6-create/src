#!/usr/bin/env python3
"""
Time Synchronization Node
Synchronizes robot clock using peaq UMT (Universal Machine Time)
Publishes clock offset and synchronized time data
"""

import rospy
import requests
import time
from std_msgs.msg import Int64, UInt64, String

MASTER_URL = 'https://ptp.peaq.xyz'
SYNC_INTERVAL = 60.0  # 60 seconds (1 minute)

current_offset = 0
synchronized_time = 0


def get_nanoseconds():
    """Get current time in nanoseconds"""
    return int(time.time() * 1e9)


def make_request(url):
    """Make HTTP request to PTP server and return timestamp"""
    try:
        t_start = get_nanoseconds()
        response = requests.get(url, timeout=5)
        t_end = get_nanoseconds()
        
        if response.status_code == 200:
            data = response.json()
            server_time = int(data.get('T1', 0))
            
            return {
                'server_time': server_time,
                'local_time': t_end,
                'request_time': t_start
            }
        else:
            rospy.logerr(f"HTTP error: {response.status_code}")
            return None
    except Exception as e:
        rospy.logerr(f"Request failed: {e}")
        return None


def perform_ptp_sync():
    """
    Perform PTP synchronization
    Implements simplified Precision Time Protocol
    """
    try:
        rospy.logdebug("Performing PTP sync request 1...")
        # Sync Message - request to server
        sync = make_request(f"{MASTER_URL}/sync")
        if not sync:
            rospy.logerr("First sync request failed")
            return None
        rospy.logdebug(f"First sync: server_time={sync['server_time']}")
            
        t1 = sync['request_time']   # Request send time
        t2 = sync['server_time']    # Server time
        t3 = sync['local_time']     # Response receive time
        
        rospy.logdebug("Performing PTP sync request 2...")
        # Delay Request - second request for accuracy
        delay = make_request(f"{MASTER_URL}/sync")
        if not delay:
            rospy.logerr("Second sync request failed")
            return None
        rospy.logdebug(f"Second sync: server_time={delay['server_time']}")
            
        t4 = delay['request_time']
        t5 = delay['server_time']
        t6 = delay['local_time']
        
        # Calculate RTT (Round Trip Time)
        rtt1 = t3 - t1
        rtt2 = t6 - t4
        
        # Calculate offset
        # offset = ((t2 - t1) + (t5 - t6)) / 2
        offset1 = t2 - t1 - (rtt1 // 2)
        offset2 = t5 - t6 - (rtt2 // 2)
        offset = (offset1 + offset2) // 2
        
        # Get current synchronized time
        now = get_nanoseconds()
        sync_time = now + offset
        
        return {
            'offset': offset,
            'synchronized_time': sync_time
        }
    except Exception as e:
        rospy.logerr(f"PTP sync failed: {e}")
        return None


def main():
    global current_offset, synchronized_time
    
    # Initialize ROS node
    rospy.init_node('time_sync_node', anonymous=False)
    
    rospy.loginfo('Starting Time Sync Node...')
    rospy.loginfo(f'Master Clock Server: {MASTER_URL}')
    rospy.loginfo(f'Sync Interval: {SYNC_INTERVAL}s')
    
    # Create publishers
    offset_pub = rospy.Publisher('/time_sync/offset_ns', Int64, queue_size=10)
    sync_time_pub = rospy.Publisher('/time_sync/synchronized_time_ns', UInt64, queue_size=10)
    status_pub = rospy.Publisher('/time_sync/status', String, queue_size=10)
    
    # Publish initialization status
    status_pub.publish(String(data='initializing'))
    
    # Wait for publishers to connect
    rospy.sleep(0.5)
    
    rospy.loginfo('Starting PTP synchronization...')
    
    # Perform initial synchronization check
    rospy.loginfo('Performing initial synchronization...')
    initial_result = perform_ptp_sync()
    
    if initial_result:
        rospy.loginfo(f'Initial sync successful! Offset: {initial_result["offset"]} ns')
        rospy.loginfo('Time synchronization active!')
        status_pub.publish(String(data='active'))
    else:
        rospy.logerr('Initial synchronization failed!')
        rospy.logerr('Check internet connection and API availability')
    
    # Main synchronization loop
    rate = rospy.Rate(1.0 / SYNC_INTERVAL)  # 1 Hz
    sync_count = 0
    
    while not rospy.is_shutdown():
        result = perform_ptp_sync()
        
        if result:
            current_offset = result['offset']
            synchronized_time = result['synchronized_time']
            
            # Publish offset
            offset_pub.publish(Int64(data=current_offset))
            
            # Publish synchronized time
            sync_time_pub.publish(UInt64(data=synchronized_time))
            
            # Publish status
            status_pub.publish(String(data='synchronized'))
            
            sync_count += 1
            # Log each sync (since they are infrequent - once per minute)
            rospy.loginfo(f"Sync #{sync_count}: Offset={current_offset} ns, Time={synchronized_time}")
            
            rospy.logdebug(f"Clock Offset: {current_offset} ns")
            rospy.logdebug(f"Synchronized Time: {synchronized_time} ns")
        else:
            rospy.logwarn("Synchronization failed, retrying...")
            status_pub.publish(String(data='error'))
        
        rate.sleep()
    
    rospy.loginfo('Shutting down Time Sync Node...')
    status_pub.publish(String(data='stopped'))


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Fatal error: {e}")
        import traceback
        rospy.logerr(traceback.format_exc())
