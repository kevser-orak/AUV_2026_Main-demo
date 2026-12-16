#!/usr/bin/env python3
"""
RealSense D435i Camera Node — IMU publisher **and** H.264 video streamer.

Replaces the old `imu_node.py`. Only one process may own a RealSense device, so
the node that publishes the IMU is also the node that streams the colour image;
running two would leave whichever started second unable to open the camera.

The IMU path is unchanged from `imu_node.py` — same topic, same parameters,
same REP-103 axis transform, same start-up gyro bias calibration — because the
state estimator's `/odom` orientation depends on it. Video is strictly
additive: `enable_video: false` gives back exactly the old IMU-only node.

Published Topics:
    /sensor/imu/raw  (sensor_msgs/msg/Imu)  — raw IMU, no orientation estimate

Video:
    Colour frames are handed to a supervised `gst-launch-1.0` child process that
    encodes H.264 and sends RTP over UDP to the ground station — the same
    standard the Mini ROV already uses (see mini_rov_camera/pipeline.py).

    Frames reach the encoder through a bounded queue drained by its own thread.
    If the encoder or the tether falls behind, frames are DROPPED rather than
    blocking — the pyrealsense callback thread also carries the gyro, and
    stalling it to keep a video frame would trade attitude for pixels.
"""

import queue
import os
import shutil
import signal
import subprocess
import threading
import time

import numpy as np
import pyrealsense2 as rs
import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String


VALID_ENCODERS = ('nvv4l2h264enc', 'v4l2h264enc', 'x264enc', 'openh264enc')


def build_video_pipeline(width, height, framerate, bitrate_bps, encoder, host, port):
    """
    Return the `gst-launch-1.0` argv that reads raw BGR on stdin and sends RTP.

    Mirrors the Mini ROV's conventions so both feeds behave identically at the
    ground station: `config-interval=1` re-sends SPS/PPS every second so a
    receiver joining mid-stream decodes immediately, and `sync=false
    async=false` keeps a network hiccup from stalling the pipeline — dropping a
    late frame beats accumulating latency.
    """
    if encoder not in VALID_ENCODERS:
        raise ValueError(f'unknown encoder {encoder!r}, expected one of {VALID_ENCODERS}')

    argv = [
        'gst-launch-1.0', '-q',
        'fdsrc', 'fd=0',
        '!', f'video/x-raw,format=BGR,width={width},height={height},'
             f'framerate={framerate}/1',
        '!', 'videoconvert',
        '!',
    ]

    if encoder == 'nvv4l2h264enc':
        # Jetson hardware encoder. insert-sps-pps matches config-interval=1 on
        # the software path; iframeinterval forces a keyframe once a second.
        argv += [
            'nvvidconv', '!', 'video/x-raw(memory:NVMM),format=NV12',
            '!', 'nvv4l2h264enc',
            f'bitrate={bitrate_bps}',
            'insert-sps-pps=true',
            f'iframeinterval={framerate}',
            'preset-level=1',            # UltraFastPreset — lowest latency
            'maxperf-enable=true',
        ]
    elif encoder == 'v4l2h264enc':
        controls = (
            f'controls,video_bitrate={bitrate_bps},'
            f'h264_i_frame_period={framerate}'
        )
        argv += ['v4l2h264enc', f'extra-controls="{controls}"']
    elif encoder == 'openh264enc':
        # Present on most desktops that lack x264enc. Its bitrate is in bit/s.
        argv += [
            'openh264enc',
            f'bitrate={bitrate_bps}',
            'complexity=low',
            f'gop-size={framerate}',
        ]
    else:
        argv += [
            'x264enc',
            'tune=zerolatency',
            'speed-preset=ultrafast',
            f'bitrate={max(1, bitrate_bps // 1000)}',   # kbit/s here
            f'key-int-max={framerate}',
        ]

    argv += [
        '!', 'h264parse', 'config-interval=1',
        '!', 'rtph264pay', 'pt=96', 'config-interval=1',
        '!', 'udpsink', f'host={host}', f'port={port}', 'sync=false', 'async=false',
    ]
    return argv


def receiver_command(port):
    """The matching ground-station command, for logs and documentation."""
    return (
        f'gst-launch-1.0 -v udpsrc port={port} '
        '! application/x-rtp,encoding-name=H264,payload=96 '
        '! rtph264depay ! h264parse ! avdec_h264 '
        '! videoconvert ! autovideosink sync=false'
    )


class RealSenseCameraNode(Node):
    """Owns the D435i: publishes IMU and streams the colour image."""

    def __init__(self):
        super().__init__('realsense_camera_node')

        # ── IMU parameters (unchanged names — imu_params.yaml still applies) ─
        self.declare_parameter('accel_fps', 250)
        self.declare_parameter('gyro_fps', 400)
        self.declare_parameter('topic_name', '/sensor/imu/raw')
        self.declare_parameter('frame_id', 'camera_imu_optical_frame')
        self.declare_parameter('enable_logging', False)
        self.declare_parameter('log_interval_sec', 5.0)
        self.declare_parameter('calibrate_on_start', True)
        self.declare_parameter('calibration_duration_sec', 2.0)

        # ── Video parameters ─────────────────────────────────────────────
        self.declare_parameter('enable_video', True)
        self.declare_parameter('video_width', 640)
        self.declare_parameter('video_height', 480)
        self.declare_parameter('video_framerate', 30)
        self.declare_parameter('video_bitrate_bps', 2_000_000)
        self.declare_parameter('video_encoder', 'x264enc')
        self.declare_parameter('video_host', '192.168.1.50')
        self.declare_parameter('video_port', 5600)
        self.declare_parameter('video_restart_delay', 3.0)
        self.declare_parameter('video_queue_depth', 3)
        # dry_run builds and reports the pipeline without spawning anything.
        self.declare_parameter('video_dry_run', False)

        accel_fps = self.get_parameter('accel_fps').get_parameter_value().integer_value
        gyro_fps = self.get_parameter('gyro_fps').get_parameter_value().integer_value
        topic_name = self.get_parameter('topic_name').get_parameter_value().string_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.enable_logging = self.get_parameter('enable_logging').get_parameter_value().bool_value
        self.log_interval = self.get_parameter('log_interval_sec').get_parameter_value().double_value
        self.calibrate_on_start = self.get_parameter('calibrate_on_start').get_parameter_value().bool_value
        calibration_duration = self.get_parameter('calibration_duration_sec').get_parameter_value().double_value

        self.calibration_samples = int(calibration_duration * gyro_fps)
        self.calibration_count = 0
        self.gyro_bias_sum = np.zeros(3, dtype=np.float64)
        self.gyro_bias = np.zeros(3, dtype=np.float64)

        if self.calibrate_on_start:
            self.get_logger().info(
                f'Will calibrate IMU for {calibration_duration} seconds '
                f'({self.calibration_samples} samples) upon start.')

        self._video_enabled = self.get_parameter('enable_video').value
        self._video_width = int(self.get_parameter('video_width').value)
        self._video_height = int(self.get_parameter('video_height').value)
        self._video_framerate = int(self.get_parameter('video_framerate').value)
        self._video_dry_run = bool(self.get_parameter('video_dry_run').value)

        # ── Publishers ───────────────────────────────────────────────────
        self.imu_publisher = self.create_publisher(Imu, topic_name, 10)
        self.streaming_pub = self.create_publisher(Bool, '~/streaming', 1)
        self.pipeline_pub = self.create_publisher(String, '~/pipeline', 1)

        # ── Video plumbing ───────────────────────────────────────────────
        self._gst: subprocess.Popen | None = None
        self._frame_queue: queue.Queue = queue.Queue(
            maxsize=max(1, int(self.get_parameter('video_queue_depth').value)))
        self._writer_thread: threading.Thread | None = None
        self._video_running = False
        self._restart_countdown = 0.0
        self._dropped_frames = 0

        # ── RealSense pipeline ───────────────────────────────────────────
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, accel_fps)
        config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, gyro_fps)
        if self._video_enabled:
            config.enable_stream(
                rs.stream.color,
                self._video_width, self._video_height,
                rs.format.bgr8, self._video_framerate)

        try:
            self.profile = self.pipeline.start(config, self._frame_callback)
            device = self.profile.get_device()
            self.get_logger().info(f'Connected to: {device.get_info(rs.camera_info.name)}')
            self.get_logger().info(f'Serial Number: {device.get_info(rs.camera_info.serial_number)}')
            self.get_logger().info(
                f'Firmware Version: {device.get_info(rs.camera_info.firmware_version)}')
            self.get_logger().info(
                f'IMU streaming — Accel: {accel_fps} Hz, Gyro: {gyro_fps} Hz')
            self.get_logger().info(f'Publishing on: {topic_name}')
        except RuntimeError as e:
            self.get_logger().fatal(f'Failed to start RealSense pipeline: {e}')
            self.get_logger().fatal(
                'Make sure the D435i is connected and librealsense2 is installed. '
                'If another process already holds the camera, stop it first — only '
                'one process may open a RealSense device.')
            raise SystemExit(1)

        # ── Internal state ───────────────────────────────────────────────
        self._latest_accel = np.zeros(3, dtype=np.float64)
        self._msg_count = 0
        self._last_log_time = time.monotonic()

        if self._video_enabled:
            self._start_video()
            self.create_timer(1.0, self._video_tick)

        self.get_logger().info(
            'RealSense camera node initialised and running (asynchronous callback).')

    # ══════════════════════════════════════════════════════ RealSense frames

    def _frame_callback(self, frame):
        """Asynchronous callback fired by the pyrealsense2 C++ thread."""
        if frame.is_frameset():
            frameset = frame.as_frameset()
            for i in range(frameset.size()):
                f = frameset[i]
                if f.is_motion_frame():
                    self._process_motion(f.as_motion_frame())
                elif f.is_video_frame():
                    self._process_video(f.as_video_frame())
        elif frame.is_motion_frame():
            self._process_motion(frame.as_motion_frame())
        elif frame.is_video_frame():
            self._process_video(frame.as_video_frame())

    def _process_motion(self, motion):
        """Extract data from a motion frame and publish if it is gyro."""
        data = motion.get_motion_data()
        stream_type = motion.get_profile().stream_type()

        if stream_type == rs.stream.accel:
            # Transform to ROS REP-103 (Forward-Left-Up):
            # Camera Z is Forward (ROS X)
            # Camera X is Right   -> ROS Y is Left (-X)
            # Camera Y is Down    -> ROS Z is Up (-Y)
            self._latest_accel[0] = data.z
            self._latest_accel[1] = -data.x
            self._latest_accel[2] = -data.y

        elif stream_type == rs.stream.gyro:
            # Publish an Imu message for every gyro frame,
            # paired with the latest accel reading.
            self._publish_imu(data, motion.get_timestamp())

    def _process_video(self, video_frame):
        """Hand a colour frame to the encoder, dropping it if we are behind."""
        if not self._video_running:
            return
        try:
            # np.asanyarray gives a view onto librealsense's buffer, which is
            # recycled the moment this callback returns — copy via tobytes().
            self._frame_queue.put_nowait(np.asanyarray(video_frame.get_data()).tobytes())
        except queue.Full:
            self._dropped_frames += 1

    # ─── Publish helper (identical behaviour to the old imu_node) ─────────

    def _publish_imu(self, gyro_data, timestamp_ms: float):
        """Build and publish a sensor_msgs/Imu message."""
        msg = Imu()
        msg.header.frame_id = self.frame_id

        # Convert RealSense timestamp (milliseconds) to ROS Time
        timestamp_sec = timestamp_ms / 1000.0
        sec = int(timestamp_sec)
        nanosec = int((timestamp_sec - sec) * 1e9)
        msg.header.stamp = Time(sec=sec, nanosec=nanosec)

        # Transform RealSense Optical Frame (X: Right, Y: Down, Z: Forward)
        # to AUV ROS Standard FLU Frame (X: Forward, Y: Left, Z: Up)
        gyro_ros = np.array(
            [float(gyro_data.z), float(-gyro_data.x), float(-gyro_data.y)],
            dtype=np.float64)

        if self.calibrate_on_start:
            self.gyro_bias_sum += gyro_ros
            self.calibration_count += 1

            gyro_fps_estimate = self.calibration_samples / self.get_parameter(
                'calibration_duration_sec').get_parameter_value().double_value
            if self.calibration_count % max(int(gyro_fps_estimate), 1) == 0:
                self.get_logger().info(
                    f'Calibrating IMU... ({self.calibration_count}/{self.calibration_samples})')

            if self.calibration_count >= self.calibration_samples:
                self.gyro_bias = self.gyro_bias_sum / self.calibration_samples
                self.calibrate_on_start = False
                self.get_logger().info(
                    f'IMU Calibration Complete. Gyro bias: [{self.gyro_bias[0]:.4f}, '
                    f'{self.gyro_bias[1]:.4f}, {self.gyro_bias[2]:.4f}] rad/s')
            return  # Do not publish during calibration

        msg.angular_velocity.x = gyro_ros[0] - self.gyro_bias[0]
        msg.angular_velocity.y = gyro_ros[1] - self.gyro_bias[1]
        msg.angular_velocity.z = gyro_ros[2] - self.gyro_bias[2]

        msg.linear_acceleration.x = float(self._latest_accel[0])
        msg.linear_acceleration.y = float(self._latest_accel[1])
        msg.linear_acceleration.z = float(self._latest_accel[2])

        # Orientation is NOT estimated — mark as unknown with -1 covariance
        msg.orientation_covariance[0] = -1.0

        self.imu_publisher.publish(msg)
        self._msg_count += 1

        if self.enable_logging:
            now = time.monotonic()
            dt = now - self._last_log_time
            if dt >= self.log_interval:
                rate = self._msg_count / dt
                dropped = self._dropped_frames
                self._dropped_frames = 0
                self.get_logger().info(
                    f'IMU rate: {rate:.1f} Hz | '
                    f'Accel: [{self._latest_accel[0]:+7.3f}, '
                    f'{self._latest_accel[1]:+7.3f}, '
                    f'{self._latest_accel[2]:+7.3f}] m/s² | '
                    f'Gyro: [{msg.angular_velocity.x:+7.4f}, '
                    f'{msg.angular_velocity.y:+7.4f}, '
                    f'{msg.angular_velocity.z:+7.4f}] rad/s'
                    + (f' | dropped video frames: {dropped}' if dropped else '')
                )
                self._msg_count = 0
                self._last_log_time = now

    # ══════════════════════════════════════════════════════════════ video

    def _build_argv(self):
        return build_video_pipeline(
            width=self._video_width,
            height=self._video_height,
            framerate=self._video_framerate,
            bitrate_bps=int(self.get_parameter('video_bitrate_bps').value),
            encoder=str(self.get_parameter('video_encoder').value),
            host=str(self.get_parameter('video_host').value),
            port=int(self.get_parameter('video_port').value),
        )

    def _start_video(self):
        try:
            argv = self._build_argv()
        except ValueError as exc:
            self.get_logger().error(f'Refusing to start video: {exc}')
            self._video_enabled = False
            return

        self.pipeline_pub.publish(String(data=' '.join(argv)))
        self.get_logger().info(f"Video pipeline: {' '.join(argv)}")
        self.get_logger().info(
            f"Ground station: {receiver_command(int(self.get_parameter('video_port').value))}")

        if self._video_dry_run:
            self.get_logger().info('video_dry_run: pipeline not spawned')
            self.streaming_pub.publish(Bool(data=False))
            return

        if shutil.which('gst-launch-1.0') is None:
            self.get_logger().error(
                'gst-launch-1.0 not found. Install gstreamer1.0-tools and '
                'gstreamer1.0-plugins-good. Video disabled; IMU continues.')
            self._video_enabled = False
            return

        try:
            # Own process group so a wedged pipeline can be killed as a unit —
            # gst-launch spawns helpers that would otherwise survive.
            self._gst = subprocess.Popen(
                self._build_argv(),
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                start_new_session=True,
            )
        except OSError as exc:
            self.get_logger().error(f'Failed to spawn GStreamer: {exc}')
            self._gst = None
            self._restart_countdown = float(self.get_parameter('video_restart_delay').value)
            self.streaming_pub.publish(Bool(data=False))
            return

        self._video_running = True
        self._writer_thread = threading.Thread(target=self._writer_loop, daemon=True)
        self._writer_thread.start()

        self.get_logger().info(
            f'Streaming {self._video_width}x{self._video_height}@{self._video_framerate} '
            f"to {self.get_parameter('video_host').value}:"
            f"{self.get_parameter('video_port').value} (pid {self._gst.pid})")
        self.streaming_pub.publish(Bool(data=True))

    def _writer_loop(self):
        """Drain the frame queue into the encoder's stdin."""
        while self._video_running and self._gst is not None:
            try:
                frame = self._frame_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._gst.stdin.write(frame)
            except (BrokenPipeError, ValueError, OSError):
                # The encoder died; _video_tick notices and restarts it.
                break

    def _stop_video(self):
        self._video_running = False
        if self._writer_thread is not None:
            self._writer_thread.join(timeout=1.0)
            self._writer_thread = None

        # Drop anything still queued so a restart begins on a fresh frame.
        while not self._frame_queue.empty():
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                break

        if self._gst is None:
            return

        if self._gst.stdin is not None:
            try:
                self._gst.stdin.close()
            except OSError:
                pass

        if self._gst.poll() is None:
            try:
                os.killpg(os.getpgid(self._gst.pid), signal.SIGINT)
                self._gst.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warning('GStreamer ignored SIGINT, sending SIGKILL')
                try:
                    os.killpg(os.getpgid(self._gst.pid), signal.SIGKILL)
                    self._gst.wait(timeout=2.0)
                except (OSError, subprocess.TimeoutExpired):
                    pass
            except OSError as exc:
                self.get_logger().warning(f'Could not signal GStreamer: {exc}')

        self._gst = None
        self.streaming_pub.publish(Bool(data=False))

    def _video_tick(self):
        """Once a second: notice a dead encoder and bring it back."""
        if not self._video_enabled or self._video_dry_run:
            return

        if self._gst is not None and self._gst.poll() is not None:
            stderr = b''
            if self._gst.stderr is not None:
                try:
                    stderr = self._gst.stderr.read() or b''
                except OSError:
                    pass
            self.get_logger().error(
                f'GStreamer exited with code {self._gst.returncode}: '
                f"{stderr.decode(errors='replace').strip()[:400]}")
            self._stop_video()
            self._restart_countdown = float(self.get_parameter('video_restart_delay').value)

        if self._gst is None and self._restart_countdown > 0.0:
            self._restart_countdown -= 1.0
            if self._restart_countdown <= 0.0:
                self.get_logger().info('Restarting the video pipeline')
                self._start_video()

    # ══════════════════════════════════════════════════════════════ cleanup

    def destroy_node(self):
        self.get_logger().info('Shutting down RealSense pipeline...')
        self._stop_video()
        try:
            self.pipeline.stop()
        except RuntimeError:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
