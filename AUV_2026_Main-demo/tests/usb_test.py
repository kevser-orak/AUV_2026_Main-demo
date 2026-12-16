import serial
import struct
import time

# STM32 USB CDC Portu (Linux'ta genelde /dev/ttyACM0 veya /dev/ttyUSB0 olur)
PORT = '/dev/ttyACM0'
BAUD = 115200

try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print(f"[{PORT}] Baglanti basarili! Test basliyor...\n")
    
    # Payload: 1 byte Arm(1) + 6 * 4 byte float (Thrusters) = 25 byte
    # Header: 0xAA 0xBB (2 byte) + PayloadLen: 25 + MsgID: 0x10 + Checksum (1)
    
    # Bütün motorlara %10 (0.1) gaz verme komutu
    arm_cmd = 1
    thrusters = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]
    
    payload = struct.pack('<Bffffff', arm_cmd, *thrusters)
    
    # Paketi birlestir
    header = struct.pack('<BBBB', 0xAA, 0xBB, len(payload), 0x10)
    # Checksum hesapla (Header + Payload toplami)
    checksum = (sum(header) + sum(payload)) & 0xFF
    packet = header + payload + struct.pack('<B', checksum)
    
    print("Motorlar 3 saniye boyunca durduruluyor (Arming Sequence)...")
    start_time = time.time()
    
    # Arming sequence: Send arm_cmd=0 for 3 seconds
    payload_arm = struct.pack('<Bffffff', 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    header_arm = struct.pack('<BBBB', 0xAA, 0xBB, len(payload_arm), 0x10)
    checksum_arm = (sum(header_arm) + sum(payload_arm)) & 0xFF
    packet_arm = header_arm + payload_arm + struct.pack('<B', checksum_arm)
    
    while time.time() - start_time < 3:
        ser.write(packet_arm)
        # Flush incoming buffer to keep it clean
        if ser.in_waiting > 100:
            ser.read(ser.in_waiting)
        time.sleep(0.05)
    
    print("Arming tamamlandi! Motorlara %10 guc gonderiliyor (DShot hedefleri 1147)...")
    
    # 5 saniye boyunca komut gonder ve telemetri oku
    start_time = time.time()
    while time.time() - start_time < 5:
        # Komutu gönder
        ser.write(packet)
        
        # Telemetriyi bekle
        if ser.in_waiting > 0:
            if ser.read(1) == b'\xAA' and ser.read(1) == b'\xBB':
                payload_len = ser.read(1)[0]
                msg_id = ser.read(1)[0]
                if msg_id == 0x01: # Telemetri ID
                    data = ser.read(payload_len)
                    rx_chk = ser.read(1)[0]
                    calc_chk = sum(data) & 0xFF
                    
                    if rx_chk == calc_chk:
                        is_armed = data[61]
                        print(f"Telemetri alindi! Armed: {is_armed}")
                    
        time.sleep(0.05) # 20 Hz
        
    print("\nTest bitti, motorlar durduruluyor...")
    # Durdurma komutu (Thrusters = 0.0)
    payload = struct.pack('<Bffffff', 1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    header = struct.pack('<BBBB', 0xAA, 0xBB, len(payload), 0x10)
    checksum = (sum(header) + sum(payload)) & 0xFF
    packet = header + payload + struct.pack('<B', checksum)
    ser.write(packet)
    
    ser.close()

except Exception as e:
    print(f"Hata: {e}")
    print("USB kablosunun takili oldugundan ve port adinin (ACM0 vs) dogru oldugundan emin olun.")
