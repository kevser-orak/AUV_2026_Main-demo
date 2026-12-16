#!/bin/bash
# ============================================================================
# ROS 2 Network Setup for AUV <-> Mini ROV (via 4-wire Ethernet tether)
# ============================================================================
# This script configures the Raspberry Pi's ethernet interface with a static IP
# and sets the ROS_DOMAIN_ID to match the Jetson, enabling automatic DDS
# discovery for motor control topics.
#
# Run this script on the Raspberry Pi at boot, or add it to /etc/rc.local.
# The Jetson should be configured with a matching subnet (192.168.1.x).
#
# Cable: Birtaş kablo bırtflex 5111-PUR-PUR-JB 4x0.75mm²
#        4-wire -> 10/100 Mbps Fast Ethernet (pins 1,2,3,6 of RJ45)
# ============================================================================

# --- Configuration ---
PI_IP="192.168.1.101"
NETMASK="255.255.255.0"
GATEWAY="192.168.1.1"
ETH_INTERFACE="eth0"  # May be 'end0' on newer Pi OS versions

# ROS 2 Domain ID — MUST match the Jetson's ROS_DOMAIN_ID
export ROS_DOMAIN_ID=0

# Use Cyclone DDS for lower overhead on constrained links
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "============================================"
echo " ROS 2 Network Configuration (Mini ROV Pi)"
echo "============================================"
echo " Interface:     ${ETH_INTERFACE}"
echo " IP Address:    ${PI_IP}"
echo " ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}"
echo " DDS:           Cyclone DDS"
echo "============================================"

# Configure the ethernet interface
sudo ip addr flush dev ${ETH_INTERFACE} 2>/dev/null
sudo ip addr add ${PI_IP}/24 dev ${ETH_INTERFACE}
sudo ip link set ${ETH_INTERFACE} up

# Optional: set default gateway if the Jetson acts as a router to the tower
# sudo ip route add default via ${GATEWAY}

echo ""
echo "Network configured. Verifying connectivity to Jetson (192.168.1.100)..."
ping -c 2 -W 2 192.168.1.100

if [ $? -eq 0 ]; then
    echo "[OK] Jetson is reachable. ROS 2 DDS topics should be visible on both sides."
else
    echo "[WARN] Jetson is NOT reachable. Check cable and Jetson IP config."
fi

echo ""
echo "To verify ROS 2 communication, run on the Jetson:"
echo "  ros2 topic list"
echo "And check that /mini_rov/* topics appear after launching mini_rov nodes."
