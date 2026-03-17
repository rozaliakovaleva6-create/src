#!/usr/bin/env python3
import rospy
import serial
import time
from sensor_msgs.msg import Joy
import pygame.mixer # Импортируем библиотеку для воспроизведения звука
import os # Импортируем модуль os для работы с путями к файлам
from ainex_sdk import Board # Импортируем библиотеку для управления сервоприводами
from std_msgs.msg import String

def main():
    rospy.init_node('pistol_shoot_node')

    # Укажите свой порт и скорость!
    port = rospy.get_param('~port', '/dev/ttyUSB0')    # Для Windows: 'COM3'
    baud = rospy.get_param('~baudrate', 9600)

    try:
        ser = serial.Serial(port, baud, timeout=1)
        rospy.loginfo(f"Открыт порт {port} на скорости {baud}")
    except serial.SerialException as e:
        rospy.logerr(f"Не удалось открыть порт: {e}")
        return

    # Инициализация pygame mixer для воспроизведения звука
    try:
        pygame.mixer.init()
        rospy.loginfo("Pygame mixer инициализирован.")
    except Exception as e:
        rospy.logerr(f"Не удалось инициализировать pygame mixer: {e}")
        # Продолжаем работу скрипта, даже если микшер не инициализирован
        # (функционал воспроизведения звука будет недоступен)

    # Путь к вашей звуковой записи
    # Убедитесь, что файл существует и доступен!
    sound_file_path = os.path.abspath("/home/ubuntu/ros_ws/src/proverka_nod/scripts/FIRED.wav") 
    
    # Вывод текущей рабочей директории и пути к файлу для отладки
    rospy.loginfo(f"Текущая рабочая директория: {os.getcwd()}")
    rospy.loginfo(f"Попытка загрузить звуковой файл по пути: {sound_file_path}")

    sound = None
    # Дополнительная проверка существования файла
    if not os.path.exists(sound_file_path):
        rospy.logerr(f"ОШИБКА: Звуковой файл не найден по пути: {sound_file_path}")
        rospy.logerr("Пожалуйста, убедитесь, что файл существует и путь указан верно.")
        rospy.logerr("Возможно, файл должен находиться в: /home/ubuntu/ros_ws/src/proverka_nod/scripts/ (если это ваша рабочая директория)")
        sound = None # Устанавливаем sound в None, чтобы избежать ошибок при попытке воспроизведения
    else:
        try:
            sound = pygame.mixer.Sound(sound_file_path)
            rospy.loginfo(f"Звуковой файл загружен: {sound_file_path}")
        except pygame.error as e:
            rospy.logerr(f"Не удалось загрузить звуковой файл {sound_file_path}: {e}")
            # Если файл не загружен, функционал воспроизведения звука не будет работать.
            # Продолжаем работу скрипта без звука.

    # Инициализация для управления сервоприводами
    try:
        servo_control = Board()
        rospy.loginfo("AINEX SDK Board инициализирован для управления сервоприводами.")
        # Устанавливаем сервопривод в начальное положение при запуске
        servo_id = 23
        initial_position = 400 # Начальное положение сервопривода
        duration = 0.5
        servo_control.bus_servo_set_position(duration, [[servo_id, initial_position]])
        rospy.loginfo(f"Сервопривод ID {servo_id} установлен в начальное положение {initial_position}.")
    except Exception as e:
        rospy.logerr(f"Не удалось инициализировать AINEX SDK Board или установить начальное положение сервопривода: {e}")
        servo_control = None # Устанавливаем в None, чтобы избежать ошибок при попытке управления 

    last_a_state = 0
    last_x_state = 0 
    last_button_3_state = 0 # Для кнопки 3 (управление сервоприводом)

    # Создаем издателя для обратной связи
    feedback_pub = rospy.Publisher('/pistol_feedback', String, queue_size=10)
    rospy.loginfo("Издатель для /pistol_feedback инициализирован.")

    def joy_callback(msg):
        nonlocal last_a_state, last_x_state, last_button_3_state

        # Кнопка 'A' (обычно buttons[0]) для стрельбы, ожидания ответа и публикации
        a_pressed = msg.buttons[0]
        if a_pressed and not last_a_state:
            ser.write(b"FIRE\n")
            rospy.loginfo("Fire отправлен на Arduino (по нажатию кнопки A)")
            time.sleep(0.1)
        elif not a_pressed and last_a_state:
            ser.write(b"STOP\n")
            rospy.loginfo("Stop отправлен на Arduino (отпущена кнопка A)")
            time.sleep(0.1)
        last_a_state = a_pressed
        # Кнопка 'X' (обычно buttons[2] для Xbox-подобных контроллеров) для звука
        # ВНИМАНИЕ: Индекс кнопки может отличаться для разных джойстиков!
        # Проверьте вывод 'rostopic echo /joy', чтобы найти правильный индекс для кнопки X.
        x_pressed = msg.buttons[2]
        if x_pressed and not last_x_state:
            if sound: # Проверяем, что звуковой файл был успешно загружен
                sound.play()
                rospy.loginfo("Воспроизведение звука (по нажатию кнопки X)")
            else:
                rospy.logwarn("Звуковой файл не загружен, воспроизведение невозможно.")
        last_x_state = x_pressed

        # Кнопка 'buttons[3]' для активации сервопривода
        # ВНИМАНИЕ: Индекс кнопки может отличаться для разных джойстиков!
        # Проверьте вывод 'rostopic echo /joy', чтобы найти правильный индекс для кнопки 3.
        button_3_pressed = msg.buttons[3]
        if button_3_pressed and not last_button_3_state:
            if servo_control: # Проверяем, что Board был успешно инициализирован
                duration = 0.5
                try:
                    # Устанавливаем позиции для ID 13, 15, 17, 19
                    servo_control.bus_servo_set_position(duration, [[13, 253], [15, 880], [17, 480], [19, 520]])
                    servo_control.bus_servo_set_position(duration, [[13, 253], [15, 880], [17, 480], [19, 520]])
                    rospy.loginfo(f"Сервоприводы ID 13, 15, 17, 19 перемещены в положения 253, 880, 480, 520 соответственно (по нажатию кнопки 3)")
                except Exception as e:
                    rospy.logerr(f"Ошибка при перемещении сервоприводов (нажатие кнопки 3): {e}")
            else:
                rospy.logwarn("AINEX SDK Board не инициализирован, управление сервоприводами невозможно.")
        elif not button_3_pressed and last_button_3_state:
            if servo_control: # Проверяем, что Board был успешно инициализирован
                duration = 0.5
                try:
                    # Возвращаем сервоприводы ID 13, 15, 17, 19 в начальное положение
                    servo_control.bus_servo_set_position(duration, [[13, 707], [15, 840], [17, 480], [19, 133]])
                    rospy.loginfo(f"Сервоприводы ID 13, 15, 17, 19 возвращены в положения 707, 840, 480, 133 (по отпусканию кнопки 3)")
                except Exception as e:
                    rospy.logerr(f"Ошибка при перемещении сервоприводов (отпускание кнопки 3): {e}")
            else:
                rospy.logwarn("AINEX SDK Board не инициализирован, управление сервоприводами невозможно.")
        last_button_3_state = button_3_pressed

    rospy.Subscriber('/joy', Joy, joy_callback)
    rospy.loginfo("Ожидание событий от джойстика...")

    rospy.spin()

if __name__ == '__main__':
    main()
