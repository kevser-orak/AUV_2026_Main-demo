#!/usr/bin/env bash
# Install the Mini ROV systemd units so the stack starts at boot and can be
# controlled remotely from the Jetson - no SSH required in normal operation.
#
#   sudo ./install_services.sh
#
# Afterwards:
#   systemctl status mini_rov.service        # the control stack
#   systemctl status mini_rov-agent.service  # the remote activation agent
#   journalctl -u mini_rov -f                # live logs

set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run this with sudo." >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_DIR="$SCRIPT_DIR/../ros2_ws/src/mini_rov_bringup/systemd"
TARGET_USER="${SUDO_USER:-ubuntu}"
WS_DIR="$(cd "$SCRIPT_DIR/../ros2_ws" && pwd)"

if [[ ! -d $UNIT_DIR ]]; then
    echo "Unit files not found at $UNIT_DIR" >&2
    exit 1
fi

echo "==> Target user : $TARGET_USER"
echo "==> Workspace   : $WS_DIR"

if [[ ! -f "$WS_DIR/install/setup.bash" ]]; then
    echo
    echo "WARNING: $WS_DIR/install/setup.bash does not exist."
    echo "         Build the workspace first, or the services will fail to start:"
    echo "           cd $WS_DIR && colcon build --symlink-install"
    echo
fi

# --------------------------------------------------------------------------
# Environment file
# --------------------------------------------------------------------------
# Preserve an existing one - it holds site-specific IPs and the domain ID.
if [[ -f /etc/default/mini_rov ]]; then
    echo "==> /etc/default/mini_rov already exists, leaving it alone"
    echo "    (delete it and re-run if you want the defaults back)"
else
    echo "==> Installing /etc/default/mini_rov"
    install -m 0644 "$UNIT_DIR/mini_rov.env" /etc/default/mini_rov

    # Point the defaults at wherever this checkout actually lives.
    ROS_DISTRO_DETECTED="${ROS_DISTRO:-humble}"
    sed -i "s|^MINI_ROV_WS=.*|MINI_ROV_WS=$WS_DIR|" /etc/default/mini_rov
    sed -i "s|^ROS_DISTRO=.*|ROS_DISTRO=$ROS_DISTRO_DETECTED|" /etc/default/mini_rov
    sed -i "s|^CYCLONEDDS_URI=.*|CYCLONEDDS_URI=file://$WS_DIR/install/mini_rov_bringup/share/mini_rov_bringup/config/cyclonedds.xml|" \
        /etc/default/mini_rov
    echo "    workspace  -> $WS_DIR"
    echo "    ROS distro -> $ROS_DISTRO_DETECTED"
fi

# --------------------------------------------------------------------------
# Units
# --------------------------------------------------------------------------
echo "==> Installing systemd units"
for unit in mini_rov.service mini_rov-agent.service; do
    sed "s|User=ubuntu|User=$TARGET_USER|" "$UNIT_DIR/$unit" > "/etc/systemd/system/$unit"
    chmod 0644 "/etc/systemd/system/$unit"
    echo "    /etc/systemd/system/$unit"
done

# --------------------------------------------------------------------------
# sudoers for the agent
# --------------------------------------------------------------------------
echo "==> Installing the agent's sudoers rule"
SUDOERS_TMP="$(mktemp)"
sed "s|^ubuntu |$TARGET_USER |g" "$UNIT_DIR/mini_rov-agent.sudoers" > "$SUDOERS_TMP"

# Never install a sudoers file without validating it: a malformed one can lock
# every user out of sudo on the whole machine.
if visudo -cf "$SUDOERS_TMP" >/dev/null; then
    install -m 0440 "$SUDOERS_TMP" /etc/sudoers.d/mini_rov-agent
    echo "    /etc/sudoers.d/mini_rov-agent (validated)"
else
    echo "ERROR: generated sudoers file is invalid, refusing to install it." >&2
    rm -f "$SUDOERS_TMP"
    exit 1
fi
rm -f "$SUDOERS_TMP"

# --------------------------------------------------------------------------
# Enable
# --------------------------------------------------------------------------
echo "==> Enabling units"
systemctl daemon-reload
systemctl enable mini_rov.service
systemctl enable mini_rov-agent.service

cat <<EOF

============================================================
Installed.

Start now (or just reboot - both are enabled at boot):

  sudo systemctl start mini_rov-agent.service
  sudo systemctl start mini_rov.service

Check:

  systemctl status mini_rov.service
  journalctl -u mini_rov -f

From the JETSON, with no SSH:

  ros2 topic echo   /mini_rov/agent/status
  ros2 service call /mini_rov/agent/activate std_srvs/srv/SetBool '{data: true}'
  ros2 service call /mini_rov/agent/activate std_srvs/srv/SetBool '{data: false}'
  ros2 service call /mini_rov/agent/restart  std_srvs/srv/Trigger

Edit /etc/default/mini_rov to change ROS_DOMAIN_ID, the DDS config path, or to
pass launch arguments, then restart the service.
============================================================
EOF
