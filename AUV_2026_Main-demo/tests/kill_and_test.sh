#!/bin/bash
echo "ModemManager durduruluyor..."
sudo systemctl stop ModemManager 2>/dev/null
echo "Portu kullanan diger programlar (ROS vs) zorla kapatiliyor..."
sudo fuser -k /dev/ttyACM0 2>/dev/null
sleep 1
echo "read_sensors.py calistiriliyor..."
python3 read_sensors.py
