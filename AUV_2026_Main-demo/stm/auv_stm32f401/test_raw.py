import serial
import time

try:
    ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
    print("Reading...")
    start = time.time()
    count = 0
    while time.time() - start < 1:
        if ser.in_waiting > 0:
            b = ser.read(ser.in_waiting)
            print(b.hex())
            count += len(b)
    print(f"Read {count} bytes total.")
except Exception as e:
    print(e)
