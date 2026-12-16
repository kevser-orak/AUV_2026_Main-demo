#!/usr/bin/env bash
# Provision a Raspberry Pi Zero 2W (Ubuntu Server 22.04, ROS 2 Humble) to run
# the Mini ROV stack.
#
#   sudo ./setup_pi.sh
#
# Idempotent: safe to re-run. A reboot is required afterwards because the UART
# and I2C changes are firmware-level.

set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this with sudo." >&2
    exit 1
fi

# Ubuntu for Raspberry Pi keeps the firmware config here; Raspberry Pi OS uses
# /boot/ instead. Support both so this script is not silently a no-op.
BOOT_DIR=/boot/firmware
[[ -d $BOOT_DIR ]] || BOOT_DIR=/boot
CONFIG_TXT="$BOOT_DIR/config.txt"
CMDLINE_TXT="$BOOT_DIR/cmdline.txt"

TARGET_USER="${SUDO_USER:-ubuntu}"

echo "==> Using boot directory: $BOOT_DIR"
echo "==> Target user: $TARGET_USER"

# --------------------------------------------------------------------------
# 1. Hand the PL011 UART to the GPIO header
# --------------------------------------------------------------------------
# The Pi has two UARTs. By default the good one (PL011, /dev/ttyAMA0) is wired
# to the Bluetooth chip and the GPIO header only gets the mini-UART, whose baud
# rate drifts with the CPU clock - which corrupts frames the moment the core
# clocks down. `disable-bt` swaps them so GPIO14/15 get the PL011.
echo "==> Configuring UART in $CONFIG_TXT"
add_config_line() {
    local line="$1"
    if ! grep -qxF "$line" "$CONFIG_TXT" 2>/dev/null; then
        echo "$line" >> "$CONFIG_TXT"
        echo "    added: $line"
    else
        echo "    already present: $line"
    fi
}

touch "$CONFIG_TXT"
add_config_line "enable_uart=1"
add_config_line "dtoverlay=disable-bt"
add_config_line "dtparam=i2c_arm=on"
add_config_line "dtparam=i2c_arm_baudrate=400000"

# The serial console would fight the STM32 for the same pins.
if [[ -f $CMDLINE_TXT ]]; then
    echo "==> Removing serial console from $CMDLINE_TXT"
    cp "$CMDLINE_TXT" "$CMDLINE_TXT.bak.$(date +%s)"
    sed -i -E 's/console=(serial0|ttyAMA0|ttyS0),[0-9]+ ?//g' "$CMDLINE_TXT"
fi

echo "==> Disabling the Bluetooth UART service"
systemctl disable --now hciuart 2>/dev/null || echo "    hciuart not present"
systemctl mask serial-getty@ttyAMA0.service 2>/dev/null || true
systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null || true

# --------------------------------------------------------------------------
# 2. I2C for the MPU9250
# --------------------------------------------------------------------------
echo "==> Enabling the i2c-dev module"
if ! grep -qxF "i2c-dev" /etc/modules-load.d/mini_rov.conf 2>/dev/null; then
    echo "i2c-dev" > /etc/modules-load.d/mini_rov.conf
fi
modprobe i2c-dev 2>/dev/null || true

# --------------------------------------------------------------------------
# 3. Permissions
# --------------------------------------------------------------------------
echo "==> Adding $TARGET_USER to dialout and i2c"
usermod -aG dialout,i2c "$TARGET_USER" 2>/dev/null || \
    echo "    could not add groups (do they exist?)"

# --------------------------------------------------------------------------
# 4. Packages
# --------------------------------------------------------------------------
echo "==> Installing runtime dependencies"
apt-get update -qq
apt-get install -y --no-install-recommends \
    i2c-tools \
    gstreamer1.0-tools \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-libcamera \
    libcamera-tools \
    || echo "    some packages unavailable - check names for your Ubuntu image"

# --------------------------------------------------------------------------
# 5. Performance
# --------------------------------------------------------------------------
# On a 512 MB board the control loop must not be swapped out or clocked down.
echo "==> Setting the CPU governor to performance"
if command -v cpufreq-set >/dev/null 2>&1; then
    for cpu in /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor; do
        echo performance > "$cpu" 2>/dev/null || true
    done
fi

echo "==> Reducing swappiness (the Pi Zero 2W has only 512 MB)"
if ! grep -q "^vm.swappiness" /etc/sysctl.d/99-mini_rov.conf 2>/dev/null; then
    echo "vm.swappiness=10" > /etc/sysctl.d/99-mini_rov.conf
fi

cat <<'EOF'

============================================================
Setup complete. REBOOT for the UART and I2C changes to apply.

After rebooting, verify:

  ls -l /dev/ttyAMA0          # the STM32F103 link
  i2cdetect -y 1              # the MPU9250 should appear at 0x68

Then build and run:

  cd ~/AUV_2026_Main/mini_rov/ros2_ws
  colcon build --symlink-install
  source install/setup.bash
  ros2 launch mini_rov_bringup bringup.launch.py

To try it with no hardware attached at all:

  ros2 launch mini_rov_bringup sitl.launch.py
============================================================
EOF
