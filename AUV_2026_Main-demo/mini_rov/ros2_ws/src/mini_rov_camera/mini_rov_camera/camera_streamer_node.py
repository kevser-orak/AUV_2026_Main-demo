#!/usr/bin/env python3
# Copyright 2026 Huma AUV
"""
Supervises the GStreamer process that streams the Pi camera to the ground.

This node deliberately does not touch video frames. It owns a child process and
nothing else, so it can be Python without costing the control loop anything: it
wakes up once a second to check that the pipeline is still alive.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess

from mini_rov_camera.pipeline import (
    build_pipeline,
    PipelineError,
    receiver_command,
    StreamConfig,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class CameraStreamerNode(Node):
    def __init__(self) -> None:
        super().__init__('camera_streamer')

        self._config = StreamConfig(
            host=self.declare_parameter('host', '192.168.1.100').value,
            port=self.declare_parameter('port', 5000).value,
            width=self.declare_parameter('width', 640).value,
            height=self.declare_parameter('height', 480).value,
            framerate=self.declare_parameter('framerate', 30).value,
            bitrate_bps=self.declare_parameter('bitrate_bps', 2_000_000).value,
            source=self.declare_parameter('source', 'libcamerasrc').value,
            device=self.declare_parameter('device', '/dev/video0').value,
            encoder=self.declare_parameter('encoder', 'v4l2h264enc').value,
        )
        self._autostart = self.declare_parameter('autostart', True).value
        self._restart_delay = self.declare_parameter('restart_delay', 3.0).value
        # dry_run builds and reports the pipeline without spawning anything,
        # which is how the integration test checks this node on a machine with
        # no camera and no GStreamer installed.
        self._dry_run = self.declare_parameter('dry_run', False).value

        self._process: subprocess.Popen | None = None
        self._want_streaming = False
        self._restart_countdown = 0.0

        latching = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._streaming_pub = self.create_publisher(Bool, '~/streaming', latching)
        self._pipeline_pub = self.create_publisher(String, '~/pipeline', latching)

        self._enable_srv = self.create_service(SetBool, '~/enable', self._on_enable)

        try:
            argv = build_pipeline(self._config)
        except PipelineError as exc:
            self.get_logger().error(f'Camera configuration is invalid: {exc}')
            self._publish_state()
            return

        self._pipeline_pub.publish(String(data=' '.join(argv)))
        self.get_logger().info(f"Pipeline: {' '.join(argv)}")
        self.get_logger().info(f'Ground station: {receiver_command(self._config.port)}')

        if not self._dry_run and shutil.which('gst-launch-1.0') is None:
            self.get_logger().error(
                'gst-launch-1.0 not found. Install gstreamer1.0-tools '
                '(and gstreamer1.0-plugins-good for rtph264pay).'
            )

        self._timer = self.create_timer(1.0, self._tick)
        if self._autostart:
            self._start()
        else:
            self._publish_state()

    # ------------------------------------------------------------------ #

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if request.data:
            self._start()
            response.message = 'streaming started' if self._is_alive() else 'start failed'
        else:
            self._stop()
            response.message = 'streaming stopped'
        response.success = self._is_alive() == request.data
        return response

    def _is_alive(self) -> bool:
        if self._dry_run:
            return self._want_streaming
        return self._process is not None and self._process.poll() is None

    def _start(self) -> None:
        self._want_streaming = True
        if self._is_alive():
            return

        try:
            argv = build_pipeline(self._config)
        except PipelineError as exc:
            self.get_logger().error(f'Refusing to start: {exc}')
            self._want_streaming = False
            self._publish_state()
            return

        if self._dry_run:
            self.get_logger().info('dry_run: pipeline not spawned')
            self._publish_state()
            return

        try:
            # Own process group so a stuck pipeline can be killed as a unit;
            # gst-launch spawns helpers that would otherwise survive.
            self._process = subprocess.Popen(
                argv,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                start_new_session=True,
            )
        except OSError as exc:
            self.get_logger().error(f'Failed to spawn GStreamer: {exc}')
            self._process = None
            self._restart_countdown = self._restart_delay
        else:
            self.get_logger().info(
                f'Streaming {self._config.width}x{self._config.height}@'
                f'{self._config.framerate} to {self._config.host}:{self._config.port} '
                f'(pid {self._process.pid})'
            )
        self._publish_state()

    def _stop(self) -> None:
        self._want_streaming = False
        self._restart_countdown = 0.0
        if self._process is None:
            self._publish_state()
            return

        if self._process.poll() is None:
            try:
                os.killpg(os.getpgid(self._process.pid), signal.SIGINT)
                self._process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warning('GStreamer ignored SIGINT, sending SIGKILL')
                try:
                    os.killpg(os.getpgid(self._process.pid), signal.SIGKILL)
                    self._process.wait(timeout=2.0)
                except (OSError, subprocess.TimeoutExpired):
                    pass
            except OSError as exc:
                self.get_logger().warning(f'Could not signal GStreamer: {exc}')

        self._process = None
        self.get_logger().info('Streaming stopped')
        self._publish_state()

    def _tick(self) -> None:
        if self._dry_run or not self._want_streaming:
            return

        if self._process is not None and self._process.poll() is not None:
            stderr = b''
            if self._process.stderr is not None:
                try:
                    stderr = self._process.stderr.read() or b''
                except OSError:
                    pass
            self.get_logger().error(
                f'GStreamer exited with code {self._process.returncode}: '
                f"{stderr.decode(errors='replace').strip()[:400]}"
            )
            self._process = None
            self._restart_countdown = self._restart_delay
            self._publish_state()

        if self._process is None and self._restart_countdown > 0.0:
            self._restart_countdown -= 1.0
            if self._restart_countdown <= 0.0:
                self.get_logger().info('Restarting the camera pipeline')
                self._start()

    def _publish_state(self) -> None:
        self._streaming_pub.publish(Bool(data=self._is_alive()))

    def destroy_node(self) -> bool:
        self._stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraStreamerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
