#!/usr/bin/env python3
"""
Multi-Robot Commander
External script to command multiple robots with nanosecond-precise synchronization
Uses roslibpy to connect to robots remotely
"""

import sys
import time
import requests
import threading
from datetime import datetime
try:
    import roslibpy
    from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                                 QHBoxLayout, QPushButton, QLineEdit, QLabel, 
                                 QTextEdit, QSpinBox, QDoubleSpinBox, QListWidget,
                                 QGroupBox, QMessageBox)
    from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
    from PyQt5.QtGui import QFont
except ImportError as e:
    print(f"Missing dependency: {e}")
    print("Install required packages:")
    print("  pip3 install roslibpy PyQt5")
    sys.exit(1)


class TimeSync:
    """Synchronizes time with peaq UMT master clock"""
    
    def __init__(self, master_url='https://ptp.peaq.xyz'):
        self.master_url = master_url
        self.offset = 0
        self.synchronized_time = 0
        self.last_sync = 0
        self.sync_interval = 60  # seconds
        self._running = False
        self._thread = None
    
    def get_nanoseconds(self):
        """Get current time in nanoseconds"""
        return int(time.time() * 1e9)
    
    def make_request(self, url):
        """Make HTTP request to PTP server"""
        try:
            t_start = self.get_nanoseconds()
            response = requests.get(url, timeout=5)
            t_end = self.get_nanoseconds()
            
            if response.status_code == 200:
                data = response.json()
                server_time = int(data.get('T1', 0))
                
                return {
                    'server_time': server_time,
                    'local_time': t_end,
                    'request_time': t_start
                }
        except Exception as e:
            print(f"Request failed: {e}")
        return None
    
    def perform_ptp_sync(self):
        """Perform PTP synchronization"""
        try:
            # First sync request
            sync = self.make_request(f"{self.master_url}/sync")
            if not sync:
                return False
                
            t1 = sync['request_time']
            t2 = sync['server_time']
            t3 = sync['local_time']
            
            # Second sync request for accuracy
            delay = self.make_request(f"{self.master_url}/sync")
            if not delay:
                return False
                
            t4 = delay['request_time']
            t5 = delay['server_time']
            t6 = delay['local_time']
            
            # Calculate RTT
            rtt1 = t3 - t1
            rtt2 = t6 - t4
            
            # Calculate offset
            offset1 = t2 - t1 - (rtt1 // 2)
            offset2 = t5 - t6 - (rtt2 // 2)
            self.offset = (offset1 + offset2) // 2
            
            # Update synchronized time
            now = self.get_nanoseconds()
            self.synchronized_time = now + self.offset
            self.last_sync = time.time()
            
            return True
        except Exception as e:
            print(f"PTP sync failed: {e}")
            return False
    
    def get_synchronized_time(self):
        """Get current synchronized time in nanoseconds"""
        return self.get_nanoseconds() + self.offset
    
    def start_background_sync(self):
        """Start background synchronization thread"""
        self._running = True
        self._thread = threading.Thread(target=self._sync_loop, daemon=True)
        self._thread.start()
    
    def stop_background_sync(self):
        """Stop background synchronization"""
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)
    
    def _sync_loop(self):
        """Background synchronization loop"""
        # Initial sync
        self.perform_ptp_sync()
        
        while self._running:
            if time.time() - self.last_sync > self.sync_interval:
                self.perform_ptp_sync()
            time.sleep(1)


class RobotConnection:
    """Manages connection to a single robot"""
    
    def __init__(self, host, port, name=None):
        self.host = host
        self.port = port
        self.name = name or f"{host}:{port}"
        self.ros = None
        self.connected = False
    
    def connect(self):
        """Connect to robot"""
        try:
            self.ros = roslibpy.Ros(host=self.host, port=self.port)
            self.ros.run()
            self.connected = True
            return True
        except Exception as e:
            print(f"Failed to connect to {self.name}: {e}")
            self.connected = False
            return False
    
    def disconnect(self):
        """Disconnect from robot"""
        if self.ros and self.connected:
            self.ros.terminate()
            self.connected = False
    
    def send_timed_command(self, action_name, timestamp_ns):
        """Send timed command to robot"""
        if not self.connected:
            return False
        
        try:
            # Use simple format: "action|timestamp_ns"
            topic = roslibpy.Topic(
                self.ros, 
                '/command_in_time_simple', 
                'std_msgs/String'
            )
            
            message = roslibpy.Message({'data': f'{action_name}|{timestamp_ns}'})
            topic.publish(message)
            return True
        except Exception as e:
            print(f"Failed to send command to {self.name}: {e}")
            return False
    
    def get_sync_time(self):
        """Get synchronized time from robot (optional, for verification)"""
        # This would require subscribing to /time_sync/synchronized_time_ns
        # For simplicity, we use local sync
        pass


class MultiRobotCommander(QMainWindow):
    """Main UI for multi-robot commander"""
    
    def __init__(self):
        super().__init__()
        self.robots = []
        self.time_sync = TimeSync()
        self.init_ui()
        
        # Start background time synchronization
        self.time_sync.start_background_sync()
        
        # Update status timer
        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self.update_status)
        self.status_timer.start(1000)  # Update every second
    
    def init_ui(self):
        """Initialize user interface"""
        self.setWindowTitle('Multi-Robot Commander - peaq Time Sync')
        self.setGeometry(100, 100, 900, 700)
        
        # Central widget
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        
        # Title
        title = QLabel('Multi-Robot Synchronized Commander')
        title.setFont(QFont('Arial', 16, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(title)
        
        # Status bar
        self.status_label = QLabel('Time sync: Initializing...')
        self.status_label.setStyleSheet('padding: 5px; background-color: #f0f0f0;')
        main_layout.addWidget(self.status_label)
        
        # Robot connections section
        robot_group = QGroupBox('Robot Connections')
        robot_layout = QVBoxLayout()
        
        # Add robot controls
        add_robot_layout = QHBoxLayout()
        add_robot_layout.addWidget(QLabel('Host:'))
        self.host_input = QLineEdit('192.168.1.100')
        add_robot_layout.addWidget(self.host_input)
        
        add_robot_layout.addWidget(QLabel('Port:'))
        self.port_input = QSpinBox()
        self.port_input.setRange(1000, 65535)
        self.port_input.setValue(9090)
        add_robot_layout.addWidget(self.port_input)
        
        add_robot_layout.addWidget(QLabel('Name:'))
        self.name_input = QLineEdit('Robot 1')
        add_robot_layout.addWidget(self.name_input)
        
        self.add_robot_btn = QPushButton('Add Robot')
        self.add_robot_btn.clicked.connect(self.add_robot)
        add_robot_layout.addWidget(self.add_robot_btn)
        
        robot_layout.addLayout(add_robot_layout)
        
        # Robot list
        self.robot_list = QListWidget()
        robot_layout.addWidget(self.robot_list)
        
        # Robot control buttons
        robot_btn_layout = QHBoxLayout()
        self.connect_btn = QPushButton('Connect Selected')
        self.connect_btn.clicked.connect(self.connect_robot)
        robot_btn_layout.addWidget(self.connect_btn)
        
        self.disconnect_btn = QPushButton('Disconnect Selected')
        self.disconnect_btn.clicked.connect(self.disconnect_robot)
        robot_btn_layout.addWidget(self.disconnect_btn)
        
        self.remove_btn = QPushButton('Remove Selected')
        self.remove_btn.clicked.connect(self.remove_robot)
        robot_btn_layout.addWidget(self.remove_btn)
        
        robot_layout.addLayout(robot_btn_layout)
        robot_group.setLayout(robot_layout)
        main_layout.addWidget(robot_group)
        
        # Command section
        command_group = QGroupBox('Command Execution')
        command_layout = QVBoxLayout()
        
        # Action input
        action_layout = QHBoxLayout()
        action_layout.addWidget(QLabel('Action Name:'))
        self.action_input = QLineEdit('greet')
        self.action_input.setPlaceholderText('e.g., greet, left_shot, right_shot')
        action_layout.addWidget(self.action_input)
        command_layout.addLayout(action_layout)
        
        # Delay input
        delay_layout = QHBoxLayout()
        delay_layout.addWidget(QLabel('Execute in (seconds):'))
        self.delay_input = QDoubleSpinBox()
        self.delay_input.setRange(0.1, 3600)
        self.delay_input.setValue(5.0)
        self.delay_input.setDecimals(1)
        delay_layout.addWidget(self.delay_input)
        command_layout.addLayout(delay_layout)
        
        # Execute buttons
        execute_layout = QHBoxLayout()
        self.execute_selected_btn = QPushButton('Execute on Selected Robots')
        self.execute_selected_btn.clicked.connect(self.execute_selected)
        self.execute_selected_btn.setStyleSheet('background-color: #4CAF50; color: white; padding: 10px;')
        execute_layout.addWidget(self.execute_selected_btn)
        
        self.execute_all_btn = QPushButton('Execute on ALL Robots')
        self.execute_all_btn.clicked.connect(self.execute_all)
        self.execute_all_btn.setStyleSheet('background-color: #2196F3; color: white; padding: 10px;')
        execute_layout.addWidget(self.execute_all_btn)
        
        command_layout.addLayout(execute_layout)
        command_group.setLayout(command_layout)
        main_layout.addWidget(command_group)
        
        # Log section
        log_group = QGroupBox('Log')
        log_layout = QVBoxLayout()
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        log_layout.addWidget(self.log_text)
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)
        
        self.log('Multi-Robot Commander initialized')
        self.log('Add robots and connect to them to begin')
    
    def log(self, message):
        """Add message to log"""
        timestamp = datetime.now().strftime('%H:%M:%S')
        self.log_text.append(f'[{timestamp}] {message}')
    
    def update_status(self):
        """Update status bar"""
        sync_time = self.time_sync.get_synchronized_time()
        offset_ms = self.time_sync.offset / 1e6
        connected = sum(1 for r in self.robots if r.connected)
        
        self.status_label.setText(
            f'Time sync: Active | Offset: {offset_ms:.2f} ms | '
            f'Sync time: {sync_time} ns | '
            f'Connected robots: {connected}/{len(self.robots)}'
        )
    
    def add_robot(self):
        """Add robot to list"""
        host = self.host_input.text().strip()
        port = self.port_input.value()
        name = self.name_input.text().strip()
        
        if not host:
            QMessageBox.warning(self, 'Error', 'Host cannot be empty')
            return
        
        robot = RobotConnection(host, port, name)
        self.robots.append(robot)
        self.robot_list.addItem(f'{name} ({host}:{port}) [Disconnected]')
        self.log(f'Added robot: {name} ({host}:{port})')
        
        # Update name for next robot
        if 'Robot' in name:
            try:
                num = int(name.split()[-1])
                self.name_input.setText(f'Robot {num + 1}')
            except:
                pass
    
    def connect_robot(self):
        """Connect selected robot"""
        selected = self.robot_list.currentRow()
        if selected < 0:
            QMessageBox.warning(self, 'Error', 'Please select a robot')
            return
        
        robot = self.robots[selected]
        self.log(f'Connecting to {robot.name}...')
        
        if robot.connect():
            self.robot_list.item(selected).setText(
                f'{robot.name} ({robot.host}:{robot.port}) [Connected]'
            )
            self.log(f'✓ Connected to {robot.name}')
        else:
            self.log(f'✗ Failed to connect to {robot.name}')
            QMessageBox.critical(self, 'Error', f'Failed to connect to {robot.name}')
    
    def disconnect_robot(self):
        """Disconnect selected robot"""
        selected = self.robot_list.currentRow()
        if selected < 0:
            QMessageBox.warning(self, 'Error', 'Please select a robot')
            return
        
        robot = self.robots[selected]
        robot.disconnect()
        self.robot_list.item(selected).setText(
            f'{robot.name} ({robot.host}:{robot.port}) [Disconnected]'
        )
        self.log(f'Disconnected from {robot.name}')
    
    def remove_robot(self):
        """Remove selected robot"""
        selected = self.robot_list.currentRow()
        if selected < 0:
            QMessageBox.warning(self, 'Error', 'Please select a robot')
            return
        
        robot = self.robots[selected]
        robot.disconnect()
        self.robots.pop(selected)
        self.robot_list.takeItem(selected)
        self.log(f'Removed robot: {robot.name}')
    
    def execute_selected(self):
        """Execute command on selected robots"""
        selected = self.robot_list.currentRow()
        if selected < 0:
            QMessageBox.warning(self, 'Error', 'Please select a robot')
            return
        
        robot = self.robots[selected]
        if not robot.connected:
            QMessageBox.warning(self, 'Error', f'{robot.name} is not connected')
            return
        
        self.execute_on_robots([robot])
    
    def execute_all(self):
        """Execute command on all connected robots"""
        connected_robots = [r for r in self.robots if r.connected]
        
        if not connected_robots:
            QMessageBox.warning(self, 'Error', 'No robots are connected')
            return
        
        self.execute_on_robots(connected_robots)
    
    def execute_on_robots(self, robots):
        """Execute command on specified robots"""
        action = self.action_input.text().strip()
        delay = self.delay_input.value()
        
        if not action:
            QMessageBox.warning(self, 'Error', 'Action name cannot be empty')
            return
        
        # Calculate execution time
        current_time = self.time_sync.get_synchronized_time()
        delay_ns = int(delay * 1e9)
        exec_time = current_time + delay_ns
        
        self.log('='*50)
        self.log(f'Sending synchronized command to {len(robots)} robot(s)')
        self.log(f'Action: {action}')
        self.log(f'Delay: {delay} seconds')
        self.log(f'Execution time: {exec_time} ns')
        self.log('='*50)
        
        # Send command to all robots
        success_count = 0
        for robot in robots:
            if robot.send_timed_command(action, exec_time):
                self.log(f'✓ Command sent to {robot.name}')
                success_count += 1
            else:
                self.log(f'✗ Failed to send command to {robot.name}')
        
        self.log(f'Commands sent: {success_count}/{len(robots)}')
        self.log(f'All robots will execute "{action}" in {delay} seconds simultaneously')
    
    def closeEvent(self, event):
        """Handle window close"""
        self.log('Shutting down...')
        self.time_sync.stop_background_sync()
        
        for robot in self.robots:
            robot.disconnect()
        
        event.accept()


def main():
    app = QApplication(sys.argv)
    commander = MultiRobotCommander()
    commander.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()

