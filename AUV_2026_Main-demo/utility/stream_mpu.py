#!/usr/bin/env python3
"""
STM32F446 MPU9255 Real-Time Telemetry Monitor
Displays live Accel, Gyro, and Magnetometer in both ROS 2 SI Units (m/s^2, rad/s, uT) and Display Units.
"""

import subprocess
import time
import sys
import os

def kill_existing_stutil():
    try:
        subprocess.run(["killall", "st-util"], capture_output=True)
        time.sleep(0.5)
    except Exception:
        pass

def start_stutil():
    kill_existing_stutil()
    print("ST-LINK GDB Sunucusu (st-util) başlatılıyor...")
    proc = subprocess.Popen(["st-util", "-p", "4242"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    return proc

def main():
    st_proc = start_stutil()
    
    elf_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "../stm/auv_stm32f446/build/auv_stm32f446.elf"))
    
    if not os.path.exists(elf_path):
        print(f"HATA: ELF dosyası bulunamadı: {elf_path}")
        print("Lütfen önce stm/auv_stm32f446 dizininde 'make' çalıştırın.")
        return

    gdb_script = """
import time, sys

print("\\n" + "="*95)
print("              STM32F446 -> ROS 2 BİRİMLERİ İLE CANLI MPU9255 TELEMETRİSİ")
print("="*95)

while True:
    try:
        gdb.execute('monitor halt')
        # ROS 2 SI Units
        ax_ms2 = float(gdb.parse_and_eval('g_accel_ms2[0]'))
        ay_ms2 = float(gdb.parse_and_eval('g_accel_ms2[1]'))
        az_ms2 = float(gdb.parse_and_eval('g_accel_ms2[2]'))
        
        gx_rad = float(gdb.parse_and_eval('g_gyro_rads[0]'))
        gy_rad = float(gdb.parse_and_eval('g_gyro_rads[1]'))
        gz_rad = float(gdb.parse_and_eval('g_gyro_rads[2]'))

        mx_ut = float(gdb.parse_and_eval('g_mag_uT[0]'))
        my_ut = float(gdb.parse_and_eval('g_mag_uT[1]'))
        mz_ut = float(gdb.parse_and_eval('g_mag_uT[2]'))

        cnt = int(gdb.parse_and_eval('g_test_read_count'))
        gdb.execute('monitor resume')
        
        output = f"\\r[#{cnt:5d}] ROS2 IVME(m/s^2):[{ax_ms2:+6.2f},{ay_ms2:+6.2f},{az_ms2:+6.2f}] | JIRO(rad/s):[{gx_rad:+6.3f},{gy_rad:+6.3f},{gz_rad:+6.3f}] | MAG(uT):[{mx_ut:+5.1f},{my_ut:+5.1f},{mz_ut:+5.1f}]"
        sys.stdout.write(output)
        sys.stdout.flush()
        time.sleep(0.15)
    except KeyboardInterrupt:
        break
    except Exception as e:
        time.sleep(0.2)

print("\\nAkış sonlandırıldı.")
"""

    gdb_cmd = [
        "gdb-multiarch",
        elf_path,
        "--batch",
        "-ex", "target extended-remote localhost:4242",
        "-ex", f"python\n{gdb_script}"
    ]

    try:
        subprocess.run(gdb_cmd)
    except KeyboardInterrupt:
        print("\nİşlem kullanıcı tarafından durduruldu.")
    finally:
        kill_existing_stutil()

if __name__ == "__main__":
    main()
