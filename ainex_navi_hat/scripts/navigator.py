#!/usr/bin/env python3
# encoding: utf-8
import rospy
import math
import json
import utm
import tf
import numpy as np
import threading
from std_srvs.srv import Empty, EmptyResponse
from std_msgs.msg import String, Float32
from sensor_msgs.msg import NavSatFix, Imu, MagneticField
from geometry_msgs.msg import Quaternion
from ainex_kinematics.gait_manager import GaitManager

class GPSNavigator:
    def __init__(self):
        rospy.init_node('gps_navigation')
        
        # Датчики и состояние
        self.current_gps = None
        self.current_mag = None
        self.imu_orientation = None
        self.mag_calibration_offset = 0.0
        self.origin_utm = None
        self.origin_yaw = None
        self.current_route = []
        self.current_target_index = 0
        self.navigation_active = False
        self.lock = threading.Lock()

        # Управление движением
        self.gait_manager = GaitManager()
        self.rate = rospy.Rate(10)  # 10 Hz
        
        # ROS интерфейсы
        rospy.Subscriber('/fix', NavSatFix, self.gps_callback)
        rospy.Subscriber('/ros_robot_controller/mag', MagneticField, self.mag_callback)
        rospy.Subscriber('/ros_robot_controller/imu_raw', Imu, self.imu_callback)
        
        # Сервисы для управления
        rospy.Service('/navigation/set_origin', SetOrigin, self.handle_set_origin)
        rospy.Service('/navigation/load_route', LoadRoute, self.handle_load_route)
        rospy.Service('/navigation/start', Empty, self.handle_start_navigation)
        rospy.Service('/navigation/stop', Empty, self.handle_stop_navigation)
        rospy.Service('/navigation/emergency_stop', Empty, self.handle_emergency_stop)
        
        # Публикаторы для статуса
        self.status_pub = rospy.Publisher('/navigation/status', String, queue_size=10)
        self.progress_pub = rospy.Publisher('/navigation/progress', Float32, queue_size=10)
        
        # Топик для ручного управления
        rospy.Subscriber('/navigation/move_command', String, self.handle_move_command)
        
        rospy.loginfo("GPS Navigation System Ready")
    
    # ... (остальные методы остаются как в предыдущей реализации)
    
    def handle_set_origin(self, req):
        """Обработчик сервиса для установки начальной позиции"""
        with self.lock:
            self.set_origin(req.latitude, req.longitude, req.yaw_deg)
            return SetOriginResponse(True, "Origin set successfully")
    
    def handle_load_route(self, req):
        """Обработчик сервиса для загрузки маршрута"""
        with self.lock:
            try:
                self.current_route = json.loads(req.route_json)
                return LoadRouteResponse(True, f"Route loaded with {len(self.current_route)} points")
            except Exception as e:
                return LoadRouteResponse(False, f"Error loading route: {str(e)}")
    
    def handle_start_navigation(self, req):
        """Обработчик запуска навигации"""
        with self.lock:
            if not self.origin_utm:
                return EmptyResponse(False, "Origin not set")
            
            if not self.current_route:
                return EmptyResponse(False, "Route not loaded")
            
            self.navigation_active = True
            self.current_target_index = 0
            threading.Thread(target=self.follow_route_thread).start()
            return EmptyResponse(True, "Navigation started")
    
    def handle_stop_navigation(self, req):
        """Обработчик остановки навигации"""
        with self.lock:
            self.navigation_active = False
            self.gait_manager.stop()
            return EmptyResponse(True, "Navigation stopped")
    
    def handle_emergency_stop(self, req):
        """Экстренная остановка"""
        with self.lock:
            self.navigation_active = False
            self.gait_manager.stop()
            return EmptyResponse(True, "EMERGENCY STOP")
    
    def handle_move_command(self, msg):
        """Обработчик ручных команд движения"""
        with self.lock:
            try:
                cmd = json.loads(msg.data)
                self.gait_manager.move(
                    cmd.get('speed', 2),
                    cmd.get('x_step', 0),
                    cmd.get('y_step', 0),
                    cmd.get('rotation', 0)
                )
            except Exception as e:
                rospy.logerr(f"Invalid move command: {str(e)}")
    
    def follow_route_thread(self):
        """Поток для выполнения навигации по маршруту"""
        total_points = len(self.current_route)
        
        while self.navigation_active and self.current_target_index < total_points:
            target = self.current_route[self.current_target_index]
            lat, lon = target['latitude'], target['longitude']
            
            # Публикация статуса
            status = {
                'state': 'MOVING',
                'current_target': self.current_target_index + 1,
                'total_targets': total_points,
                'target_position': [lat, lon]
            }
            self.status_pub.publish(json.dumps(status))
            
            # Публикация прогресса
            progress = (self.current_target_index / total_points) * 100
            self.progress_pub.publish(progress)
            
            # Движение к цели
            success = self.move_to_gps_target(lat, lon)
            
            if not success:
                status['state'] = 'ERROR'
                status['message'] = f"Failed to reach point {self.current_target_index + 1}"
                self.status_pub.publish(json.dumps(status))
                break
            
            self.current_target_index += 1
            rospy.sleep(1)
        
        # Финальный статус
        if self.current_target_index >= total_points:
            status = {
                'state': 'COMPLETED',
                'message': "Route completed successfully!"
            }
        else:
            status = {
                'state': 'STOPPED',
                'message': "Navigation interrupted"
            }
        
        self.status_pub.publish(json.dumps(status))
        self.navigation_active = False

if __name__ == "__main__":
    navigator = GPSNavigator()
    rospy.spin()