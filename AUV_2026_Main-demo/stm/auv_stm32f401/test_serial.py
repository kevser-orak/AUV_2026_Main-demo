import serial
import struct
import time

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)

start = time.time()
while time.time() - start < 3:
    if ser.in_waiting > 0:
        if ser.read(1) == b'\xAA' and ser.read(1) == b'\xBB':
            payload_len = ser.read(1)[0]
            msg_id = ser.read(1)[0]
            if msg_id == 0x01 and payload_len == 82:
                data = ser.read(82)
                chk = ser.read(1)[0]
                if chk == (sum(data) + 0xAA + 0xBB + 82 + 0x01) & 0xFF:
                    unpacked = struct.unpack('<ffffffffffffffIIIIIIBB', data)
                    print(f"AX: {unpacked[0]:.2f}, AY: {unpacked[1]:.2f}, AZ: {unpacked[2]:.2f}")
                    print(f"GX: {unpacked[3]:.2f}, GY: {unpacked[4]:.2f}, GZ: {unpacked[5]:.2f}")
                    print(f"MAG X: {unpacked[6]:.2f}")
                    break
