#!/bin/bash
# ============================================================================
# Mini ROV GStreamer Video Stream (Pi Camera -> Jetson/Tower via UDP)
# ============================================================================
# This script runs on the Raspberry Pi and hardware-encodes the Pi Camera 
# feed into a low-bandwidth H.264 stream, sending it directly over UDP.
#
# The video stream is completely separate from ROS 2 to avoid bandwidth
# competition with critical motor control messages on the 100 Mbps tether.
#
# Usage:
#   ./start_video_stream.sh                          # Use defaults
#   ./start_video_stream.sh -i 192.168.1.50 -p 5000  # Custom target
#   ./start_video_stream.sh -w 1280 -h 720 -f 15     # HD at 15fps
#
# To RECEIVE this stream on the Jetson or Tower, run:
#   gst-launch-1.0 udpsrc port=5000 \
#     ! application/x-rtp,encoding-name=H264,payload=96 \
#     ! rtph264depay ! h264parse ! avdec_h264 ! autovideosink
# ============================================================================

# Default configuration
TARGET_IP="${JETSON_IP:-192.168.1.100}"
TARGET_PORT="5000"
WIDTH="640"
HEIGHT="480"
FRAMERATE="30"
BITRATE="2000000"  # 2 Mbps — safe for 100 Mbps tether with headroom for ROS 2

# Parse command-line arguments
while getopts "i:p:w:h:f:b:" opt; do
    case $opt in
        i) TARGET_IP="$OPTARG" ;;
        p) TARGET_PORT="$OPTARG" ;;
        w) WIDTH="$OPTARG" ;;
        h) HEIGHT="$OPTARG" ;;
        f) FRAMERATE="$OPTARG" ;;
        b) BITRATE="$OPTARG" ;;
        *) echo "Usage: $0 [-i ip] [-p port] [-w width] [-h height] [-f fps] [-b bitrate]"; exit 1 ;;
    esac
done

echo "============================================"
echo " Mini ROV Video Stream"
echo "============================================"
echo " Target:     udp://${TARGET_IP}:${TARGET_PORT}"
echo " Resolution: ${WIDTH}x${HEIGHT} @ ${FRAMERATE}fps"
echo " Bitrate:    ${BITRATE} bps"
echo "============================================"
echo ""
echo "Starting GStreamer pipeline..."

# Try libcamerasrc first (Pi Camera Module via libcamera), fall back to v4l2src
if gst-inspect-1.0 libcamerasrc > /dev/null 2>&1; then
    echo "Using libcamerasrc (Pi Camera Module)"
    gst-launch-1.0 -v \
        libcamerasrc ! \
        video/x-raw,width=${WIDTH},height=${HEIGHT},framerate=${FRAMERATE}/1 ! \
        v4l2h264enc extra-controls="controls,video_bitrate=${BITRATE}" ! \
        video/x-h264,level='(string)4' ! \
        rtph264pay config-interval=1 pt=96 ! \
        udpsink host=${TARGET_IP} port=${TARGET_PORT} sync=false
else
    echo "libcamerasrc not found, falling back to v4l2src (/dev/video0)"
    gst-launch-1.0 -v \
        v4l2src device=/dev/video0 ! \
        video/x-raw,width=${WIDTH},height=${HEIGHT},framerate=${FRAMERATE}/1 ! \
        v4l2h264enc extra-controls="controls,video_bitrate=${BITRATE}" ! \
        video/x-h264,level='(string)4' ! \
        rtph264pay config-interval=1 pt=96 ! \
        udpsink host=${TARGET_IP} port=${TARGET_PORT} sync=false
fi
