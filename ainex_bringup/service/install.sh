#!/bin/bash

# Установка и активация systemd-сервисов для робота.
# Копируем все .service-файлы из этого каталога в /etc/systemd/system
sudo cp *.service /etc/systemd/system/
cd /etc/systemd/system/ || exit 1

# Автозапуск:
#  - expand_rootfs.service        — расширение rootfs (однократно)
#  - start_app_node.service       — основной ROS bringup робота
#  - motik_emotion_neutral.service — эмоция neutral на OLED через motik (вместо oled_display.service)
sudo systemctl enable expand_rootfs.service start_app_node.service motik_emotion_neutral.service
sudo systemctl daemon-reload
echo "finish"

