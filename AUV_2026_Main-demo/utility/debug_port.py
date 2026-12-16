import subprocess
import time
import sys

print("=== PORT DEBUG SCRIPT ===")
print("1. Checking what is using /dev/ttyACM0 right now:")
res = subprocess.run(['lsof', '/dev/ttyACM0'], capture_output=True, text=True)
print(res.stdout if res.stdout else "No other process found by lsof (or you need sudo).")

print("\n2. Checking dmesg for USB disconnects in the last 10 seconds:")
try:
    res2 = subprocess.run(['dmesg'], capture_output=True, text=True)
    if res2.stdout:
        lines = res2.stdout.split('\n')
        for line in lines[-20:]:
            print(line)
except:
    print("Could not read dmesg.")

print("\n3. If lsof shows 'waypoint_tracker' or 'auv_hw_bridge', you MUST kill them before running read_sensors.py!")
