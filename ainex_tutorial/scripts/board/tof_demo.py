#!/usr/bin/python3
# coding=utf8
import time
from ainex_sdk import VL53L0X

# Create a VL53L0X object
tof = VL53L0X.VL53L0X()

# Start ranging
tof.start_ranging(VL53L0X.VL53L0X_BEST_ACCURACY_MODE)

timing = tof.get_timing()
if (timing < 20000):
    timing = 20000
print ("Timing %d ms" % (timing/1000))

stamp = time.time()
while True:
    distance = tof.get_distance()
    print('\rdistance: %d mm' % distance, end="", flush=True)
    time.sleep(timing/1000000.00)
