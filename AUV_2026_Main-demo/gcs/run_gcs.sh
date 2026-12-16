#!/bin/bash
# =============================================================================
# Start the Ground Control Station.
#
#   ./run_gcs.sh                      use gcs/config/gcs.yaml as-is
#   ./run_gcs.sh 192.168.1.10         override the Jetson IP for this run
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

MISSING=""
for pkg in PyQt5 pygame yaml; do
    python3 -c "import $pkg" 2>/dev/null || MISSING="$MISSING $pkg"
done

if [ -n "$MISSING" ]; then
    echo "Missing Python packages:$MISSING"
    echo "  pip3 install -r requirements.txt --break-system-packages"
    exit 1
fi

if ! command -v gst-launch-1.0 &>/dev/null; then
    echo "WARNING: gst-launch-1.0 not found — the video panes will stay blank."
    echo "  sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good \\"
    echo "                   gstreamer1.0-plugins-bad gstreamer1.0-libav"
fi

ARGS=()
if [ -n "$1" ]; then
    ARGS+=(--jetson-ip "$1")
fi

# Force X11 backend so GStreamer's ximagesink can embed into the PyQt window XID
export QT_QPA_PLATFORM=xcb

exec python3 -m auv_gcs.gcs_app --config "$SCRIPT_DIR/config/gcs.yaml" "${ARGS[@]}"
