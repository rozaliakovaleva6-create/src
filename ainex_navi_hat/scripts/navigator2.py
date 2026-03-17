#!/usr/bin/env python3
# encoding: utf-8
import math
import rospy
from sensor_msgs.msg import NavSatFix, MagneticField
from ainex_kinematics.gait_manager import GaitManager
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Bool

class NavigationNode:
    def __init__(self):
        rospy.init_node('gps_navigation_node')
        
                # Подписки на топики
        rospy.Subscriber('/fix', NavSatFix, self.fix_callback)
        rospy.Subscriber('/mag', MagneticField, self.mag_callback)
        rospy.Subscriber('/rwaypoints', PoseArray, self.way_callback)
        rospy.Subscriber('/fix', NavSatFix, self.poscorr_callback)
        rospy.Subscriber('/navistate', Bool, self.navistate_callback)
        rospy.loginfo("Subscribe")
        
        
        # Параметры маршрута
        # ToDO перенести ввод маршрута из UI
        self.tolerance = 3.0  # Допустимое расстояние до цели (м)
        self.angle_threshold = 15.0  # Порог для поворота (градусы)
        self.max_rotation_step = 5.0  # Макс. поворот за шаг (градусы)
        self.current_goal_index = 0
        
        # Текущие данные

        self.current_heading = 0.0  # Азимут в градусах [0, 360)
        self.got_fix = False
        self.got_mag = False
        self.got_way = False
        self.got_cor = False
        self.navi_st = False
        
        # Инициализация GaitManager
        self.gait_manager = GaitManager()
        rospy.loginfo("GaitManager init")
        


    def fix_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        if not self.got_fix:
            rospy.loginfo(f"First GNSS data: {self.current_lat}, {self.current_lon}")
            self.got_fix = True

    def mag_callback(self, msg):
        # Преобразование азимута [-180, 180] → [0, 360)
        heading = msg.magnetic_field.z
        self.current_heading = heading + 360 if heading < 0 else heading
        if not self.got_mag:
            rospy.loginfo(f"First mag data: {self.current_heading}°")
            self.got_mag = True
    
    def way_callback(self, msg):
        self.waypoints = []
        for i, pose in enumerate(msg.poses):
            self.waypoints.append([pose.position.x, pose.position.y])
        if not self.got_way:
            rospy.loginfo("Get %d points:", len(msg.poses))
            self.got_way = True
    
    def poscorr_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        if not self.got_cor:
            rospy.loginfo(f"Pos. corrected: {self.current_lat}, {self.current_lon}")
            self.got_cor = True

    def navistate_callback(self, msg):
        self.navi_st = msg.data


    @staticmethod
    def calculate_bearing_and_distance(lat1, lon1, lat2, lon2):
        # Преобразование в радианы
        lat1_rad = math.radians(lat1)
        lon1_rad = math.radians(lon1)
        lat2_rad = math.radians(lat2)
        lon2_rad = math.radians(lon2)
        
        # Разницы координат
        dlon = lon2_rad - lon1_rad
        dlat = lat2_rad - lat1_rad
        
        # Расчёт расстояния (формула гаверсинусов)
        a = math.sin(dlat/2)**2 + math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(dlon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        distance = 6371000 * c  # Радиус Земли в метрах
        
        # Расчёт азимута
        y = math.sin(dlon) * math.cos(lat2_rad)
        x = math.cos(lat1_rad) * math.sin(lat2_rad) - math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(dlon)
        bearing = math.atan2(y, x)
        bearing = math.degrees(bearing) % 360
        
        return bearing, distance

    @staticmethod
    def normalize_angle_diff(diff):
        """Нормализация разницы углов в диапазон [-180, 180]."""
        return (diff + 180) % 360 - 180


    def run(self):
        rate = rospy.Rate(5)
        rospy.loginfo("Start navi")
        while not rospy.is_shutdown():    
            # Ожидание данных
            rospy.loginfo("Wait sensor data...")
            while not (self.got_mag or rospy.is_shutdown()):
                rate.sleep()
            rospy.loginfo("Sensor ok")   
            rospy.loginfo("Wait GNNS or manual")          
            while not(self.got_fix or self.got_cor or rospy.is_shutdown()):
                rate.sleep()
            rospy.loginfo("Pos ok")   
            rospy.loginfo("Wait Way") 
            while not (self.got_way or rospy.is_shutdown()):           
                rate.sleep()
            rospy.loginfo("Way ok")   
            rospy.loginfo("Wait to start")
            while not (self.navi_st or rospy.is_shutdown()):
                rate.sleep()
            rospy.loginfo("GO")
            while (self.navi_st or rospy.is_shutdown()):
                # Проверка завершения маршрута
                if self.current_goal_index >= len(self.waypoints):
                    self.gait_manager.stop()
                    rospy.loginfo("completed!")
                    rospy.signal_shutdown("completed")
                    self.navi_st = False
                    self.got_way = False
                    break

                # Текущая цель
                goal = self.waypoints[self.current_goal_index]
                goal_lat, goal_lon = goal
                
                # Расчёт параметров движения
                bearing, distance = self.calculate_bearing_and_distance(
                    self.current_lat, self.current_lon, goal_lat, goal_lon
                )
                
                # Логирование каждые 2 секунды
                if rospy.Time.now().to_sec() % 2 < 0.1:
                    rospy.loginfo(f"Target #{self.current_goal_index}: Dist: {distance:.2f} m, Azimuth: {bearing:.1f}°")
                
                # Проверка достижения цели
                if distance <= self.tolerance:
                    rospy.loginfo(f"Target #{self.current_goal_index} Complete!")
                    self.current_goal_index += 1
                    continue
                
                # Расчёт угла поворота
                angle_diff = self.normalize_angle_diff(bearing - self.current_heading)
                
                # Управление движением
                if abs(angle_diff) > self.angle_threshold:
                    # Поворот на месте
                    x_step = 0.0
                    yaw = math.copysign(min(self.max_rotation_step, abs(angle_diff)), angle_diff)
                    if rospy.Time.now().to_sec() % 2 < 0.1:
                        rospy.loginfo(f"turning: {yaw:.1f}°")
                else:
                    # Движение вперёд с коррекцией
                    x_step = 0.01
                    yaw = math.copysign(min(5.0, abs(angle_diff)), angle_diff)  # Мягкая коррекция
                    if rospy.Time.now().to_sec() % 2 < 0.1:
                        rospy.loginfo(f"Move: step {x_step:.3f} m, corr {yaw:.1f}°")
                
                # Отправка команды движения
                self.gait_manager.move(2, x_step, 0, yaw)
                rate.sleep()
                # TODO добавить эвент луп для обрабокти событий с камерой, возможно SLAM на основе камеры. Добавить реакцию на падения, для авт оподьема и продолжения
                # TODO Дорабокта алгоритма хотьбы, на ОС от IMU.
            self.navi_st = False
            self.got_way = False
            self.gait_manager.stop()
            
            
if __name__ == '__main__':
    try:
        node = NavigationNode()
        node.run()
        rospy.spin()  # Основной цикл обработки сообщений
    except rospy.ROSInterruptException:
        rospy.loginfo("Complete")
