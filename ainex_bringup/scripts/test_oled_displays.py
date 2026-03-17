#!/usr/bin/env python3
"""
Проверка работоспособности OLED дисплеев 0x3C (инфо) и 0x3D (рот).
Запуск: python3 test_oled_displays.py
"""
import sys
import time

I2C_BUS = 1

def test_display(addr, label):
    """Инициализация, рисование тестового изображения, вывод на дисплей."""
    try:
        import numpy as np
        import Adafruit_SSD1306
        from PIL import Image, ImageDraw, ImageFont
    except ImportError as e:
        print("Ошибка импорта:", e)
        return False

    try:
        screen = Adafruit_SSD1306.SSD1306_128_64(
            rst=None, i2c_bus=I2C_BUS, gpio=1, i2c_address=addr
        )
        screen.begin()
        screen.clear()
        screen.display()

        img = Image.new('1', (128, 64), 0)
        draw = ImageDraw.Draw(img)
        font = ImageFont.load_default()
        draw.text((2, 2), "{} 0x{:02X}".format(label, addr), font=font, fill=255)
        draw.text((2, 20), "TEST OK", font=font, fill=255)
        draw.rectangle((10, 40, 118, 60), outline=255, fill=0)
        draw.text((20, 46), "Display OK", font=font, fill=255)

        screen.image(img.convert('1'))
        screen.display()
        return True
    except Exception as e:
        print("  Ошибка 0x{:02X}: {}".format(addr, e))
        return False


def main():
    print("=== Проверка OLED дисплеев (I2C bus {}) ===".format(I2C_BUS))

    results = {}

    # Тест 0x3D (рот)
    print("\n[1/2] Дисплей 0x3D (рот)...")
    results[0x3D] = test_display(0x3D, "MOUTH")
    print("  0x3D: {}".format("OK" if results[0x3D] else "FAIL"))

    time.sleep(0.5)

    # Тест 0x3C (инфо)
    print("\n[2/2] Дисплей 0x3C (инфо)...")
    results[0x3C] = test_display(0x3C, "INFO")
    print("  0x3C: {}".format("OK" if results[0x3C] else "FAIL"))

    # Итог
    print("\n" + "=" * 40)
    ok_count = sum(1 for v in results.values() if v)
    if ok_count == 2:
        print("РЕЗУЛЬТАТ: Оба дисплея работают OK")
        return 0
    elif ok_count == 1:
        failed = [hex(a) for a, v in results.items() if not v]
        print("РЕЗУЛЬТАТ: Частично. Не работает: {}".format(", ".join(failed)))
        return 1
    else:
        print("РЕЗУЛЬТАТ: Оба дисплея не отвечают")
        return 2


if __name__ == "__main__":
    sys.exit(main())
