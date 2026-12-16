#!/bin/bash
# =============================================================================
# Jetson tether network setup — AUV <-> Ground Station <-> Mini ROV
# =============================================================================
# Run on the Jetson once per boot (or install it as a service).
#
#   sudo ./scripts/setup_jetson_network.sh
#
# Topology
#
#   Ground laptop            Jetson (AUV)                 Pi Zero (Mini ROV)
#   192.168.1.50   ──eth──   192.168.1.10 / .1        ──eth── 192.168.1.101
#                            (two NICs, or one switch)
#
# The Jetson forwards between the two segments so the Pi's H.264 stream can go
# straight to the ground laptop without being re-encoded here. If you would
# rather not enable forwarding, set `relay_minirov_video: true` on the comms
# bridge instead and leave IP_FORWARD=0 below.
#
# Cable: Birtaş bırtflex 5111-PUR-PUR-JB 4x0.75mm² — 4 wires, so 10/100 Mbps
# Fast Ethernet (RJ45 pins 1,2,3,6). Plenty for 2x2 Mbps video + telemetry.
# =============================================================================

set -e

# --- Configuration -----------------------------------------------------------
JETSON_IP="${JETSON_IP:-192.168.1.10}"
NETMASK_BITS="${NETMASK_BITS:-24}"
ETH_INTERFACE="${ETH_INTERFACE:-eth0}"      # often enP8p1s0 on Jetson Orin

GCS_IP="${GCS_IP:-192.168.1.50}"
MINIROV_IP="${MINIROV_IP:-192.168.1.101}"

IP_FORWARD="${IP_FORWARD:-1}"               # 0 to disable Pi -> GCS routing

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"  # MUST match the Pi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "============================================"
echo " AUV Jetson Network Configuration"
echo "============================================"
echo " Interface:     ${ETH_INTERFACE}"
echo " Jetson IP:     ${JETSON_IP}/${NETMASK_BITS}"
echo " Ground station:${GCS_IP}"
echo " Mini ROV:      ${MINIROV_IP}"
echo " ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}"
echo " IP forwarding: ${IP_FORWARD}"
echo "============================================"

if [ "$(id -u)" -ne 0 ]; then
    echo "This script needs root. Re-run with sudo."
    exit 1
fi

if ! ip link show "${ETH_INTERFACE}" &>/dev/null; then
    echo "ERROR: interface ${ETH_INTERFACE} does not exist. Available:"
    ip -brief link show | awk '{print "  " $1}'
    echo "Set ETH_INTERFACE=<name> and re-run."
    exit 1
fi

# --- Address -----------------------------------------------------------------
ip addr flush dev "${ETH_INTERFACE}" 2>/dev/null || true
ip addr add "${JETSON_IP}/${NETMASK_BITS}" dev "${ETH_INTERFACE}"
ip link set "${ETH_INTERFACE}" up

# --- Forwarding so the Pi's video reaches the ground directly ----------------
if [ "${IP_FORWARD}" = "1" ]; then
    sysctl -w net.ipv4.ip_forward=1 >/dev/null
    echo "[OK] IPv4 forwarding enabled."
    echo "     Point the Pi's camera_streamer.host at ${GCS_IP} in"
    echo "     mini_rov/ros2_ws/src/mini_rov_bringup/config/mini_rov.yaml"
else
    echo "[--] IPv4 forwarding left disabled."
    echo "     Set relay_minirov_video:=true on the comms bridge instead."
fi

# --- UDP buffers -------------------------------------------------------------
# DDS discovery plus two RTP streams overrun the stock 208 kB defaults and show
# up as sporadic dropped frames that look like a bad cable.
sysctl -w net.core.rmem_max=8388608 >/dev/null
sysctl -w net.core.wmem_max=8388608 >/dev/null
echo "[OK] UDP socket buffers raised to 8 MB."

# --- Reachability ------------------------------------------------------------
echo ""
for target_name in "Ground station:${GCS_IP}" "Mini ROV:${MINIROV_IP}"; do
    name="${target_name%%:*}"
    addr="${target_name##*:}"
    if ping -c 1 -W 2 "${addr}" &>/dev/null; then
        echo "[OK]   ${name} (${addr}) is reachable."
    else
        echo "[WARN] ${name} (${addr}) did NOT respond. Check the cable and its IP."
    fi
done

cat <<EOF

Next:
  ros2 launch auv_core auv_master_launch.py gcs_ip:=${GCS_IP}

On the ground laptop:
  ./gcs/run_gcs.sh ${JETSON_IP}
EOF
