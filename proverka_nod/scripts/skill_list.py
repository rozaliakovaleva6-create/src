#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import os
from std msgs.msg import String

class ActionGroupsPublisher:
    def _init_(self):
        rospy.init_node('action_groups_publisher')
        
        seld.folder_path = "/home/ubuntu/software/ainex_controller/ActionGroupsups"
        self.pub = rospy.Publisher('/action_groups_publisher', String, queue_size=10)
        rospy.Timer(rospy.Duration(1), self.publish_data)

        rospy.loginfo("ActionGroups Publisher запущен и публикует данные в /action_groups_data")

        def publish_data(self, event):
            try:
                # Получаем список файлов в папке
                files = os.listdir(self.folder_path)

                # Формируем строку с данными
                data = "Файлы в ActionGroups: " + ", ".join(files)

                # Публикуем данные
                self.pub.publish(data)

            except Exception as e:
                rospy.logerr("Ошибка при чтении папки: %s", str(e))

                if _name_ == '_main_':
                    try:
                        ActionGroupsPublisher()
                        rospy.spin()
                    except rospy.ROSInterruptException:
                        pass
