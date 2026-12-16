#!/bin/bash
# Manual camera stream, for bench testing without bringing up ROS.
#
# In normal operation you do NOT need this: `mini_rov_camera`'s camera_streamer
# node builds the same pipeline, supervises it, and restarts it if it dies.
# Keep this script for quickly proving the camera and encoder work on their own.
#
# Ground station side:
#   gst-launch-1.0 -v udpsrc port=5000 ! application/x-rtp,encoding-name=H264,payload=96 \
#     ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false

set -euo pipefail

HOST="${1:-192.168.1.50}"
PORT="${2:-5000}"
WIDTH="${WIDTH:-640}"
HEIGHT="${HEIGHT:-480}"
FPS="${FPS:-30}"
BITRATE="${BITRATE:-2000000}"

echo "Streaming ${WIDTH}x${HEIGHT}@${FPS} to ${HOST}:${PORT} (${BITRATE} bps)"

# config-interval=1 re-sends SPS/PPS every second so a receiver joining late can
# decode immediately. sync=false/async=false stop a network stall from blocking
# the pipeline - dropping a late frame beats accumulating latency.
exec gst-launch-1.0 -q \
    libcamerasrc \
    ! "video/x-raw,width=${WIDTH},height=${HEIGHT},framerate=${FPS}/1" \
    ! v4l2h264enc extra-controls="controls,video_bitrate=${BITRATE},h264_i_frame_period=${FPS}" \
    ! h264parse config-interval=1 \
    ! rtph264pay pt=96 config-interval=1 \
    ! udpsink host="${HOST}" port="${PORT}" sync=false async=false
