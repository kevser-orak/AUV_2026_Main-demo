# Copyright 2026 Huma AUV
"""
GStreamer pipeline construction for the Mini ROV camera feed.

Kept as pure functions with no ROS or subprocess involvement so the pipeline
can be unit tested without a camera, a GPU, or a running ROS graph.

Why raw GStreamer over UDP instead of ROS image transport: a 640x480 RGB frame
is ~920 kB. At 30 fps that is 27 MB/s of serialisation on a 512 MB Pi Zero 2W
before a single byte reaches the tether. Encoding to H.264 on the VideoCore
hardware block and pushing RTP straight to the ground station costs the ARM
cores almost nothing and lands well under 50 ms glass-to-glass.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class StreamConfig:
    """Everything that shapes the outbound video pipeline."""

    host: str = '192.168.1.100'
    port: int = 5000
    width: int = 640
    height: int = 480
    framerate: int = 30
    bitrate_bps: int = 2_000_000
    source: str = 'libcamerasrc'   # libcamerasrc | v4l2src | videotestsrc
    device: str = '/dev/video0'    # only used when source == v4l2src
    encoder: str = 'v4l2h264enc'   # v4l2h264enc (hardware) | x264enc (software)
    extra_source_args: list[str] = field(default_factory=list)


class PipelineError(ValueError):
    """Raised when a configuration cannot produce a valid pipeline."""


VALID_SOURCES = ('libcamerasrc', 'v4l2src', 'videotestsrc')
VALID_ENCODERS = ('v4l2h264enc', 'x264enc')


def _source_stage(config: StreamConfig) -> list[str]:
    if config.source == 'libcamerasrc':
        stage = ['libcamerasrc']
    elif config.source == 'v4l2src':
        stage = ['v4l2src', f'device={config.device}']
    elif config.source == 'videotestsrc':
        # Used by the hardware-free test environment: a moving pattern that
        # exercises the whole encode/pay/send path with no camera attached.
        stage = ['videotestsrc', 'is-live=true']
    else:
        raise PipelineError(
            f'unknown source {config.source!r}, expected one of {VALID_SOURCES}')
    stage.extend(config.extra_source_args)
    return stage


def _encoder_stage(config: StreamConfig) -> list[str]:
    if config.encoder == 'v4l2h264enc':
        # The VideoCore M2M encoder takes its settings through V4L2 controls
        # rather than GStreamer properties. Forcing an I-frame once per second
        # keeps a late-joining ground station from staring at a grey screen.
        controls = (
            f'controls,video_bitrate={config.bitrate_bps},'
            f'h264_i_frame_period={config.framerate}'
        )
        return ['v4l2h264enc', f'extra-controls="{controls}"']
    if config.encoder == 'x264enc':
        # Software fallback for a desktop test run. bitrate is in kbit/s here.
        return [
            'x264enc',
            'tune=zerolatency',
            'speed-preset=ultrafast',
            f'bitrate={max(1, config.bitrate_bps // 1000)}',
            'key-int-max=' + str(config.framerate),
        ]
    raise PipelineError(
        f'unknown encoder {config.encoder!r}, expected one of {VALID_ENCODERS}')


def validate(config: StreamConfig) -> None:
    """Raise PipelineError if the configuration cannot work."""
    if config.source not in VALID_SOURCES:
        raise PipelineError(
            f'unknown source {config.source!r}, expected one of {VALID_SOURCES}')
    if config.encoder not in VALID_ENCODERS:
        raise PipelineError(
            f'unknown encoder {config.encoder!r}, expected one of {VALID_ENCODERS}')
    if config.width <= 0 or config.height <= 0:
        raise PipelineError(f'invalid resolution {config.width}x{config.height}')
    if config.framerate <= 0:
        raise PipelineError(f'invalid framerate {config.framerate}')
    if not 0 < config.port < 65536:
        raise PipelineError(f'invalid port {config.port}')
    if config.bitrate_bps <= 0:
        raise PipelineError(f'invalid bitrate {config.bitrate_bps}')
    if not config.host:
        raise PipelineError('host must not be empty')


def build_pipeline(config: StreamConfig) -> list[str]:
    """Return the full ``gst-launch-1.0`` argv for this configuration."""
    validate(config)

    argv = ['gst-launch-1.0', '-q']
    argv.extend(_source_stage(config))
    
    if config.source == 'v4l2src':
        caps = f'video/x-raw,width={config.width},height={config.height}'
    else:
        caps = (
            f'video/x-raw,width={config.width},height={config.height},'
            f'framerate={config.framerate}/1'
        )
    argv.extend(['!', caps])
        
    argv.extend(['!', 'videoconvert', '!'])
    argv.extend(_encoder_stage(config))
    argv.extend([
        '!',
        # config-interval=1 re-sends SPS/PPS every second so a receiver that
        # joins mid-stream (or after a tether glitch) can decode immediately
        # instead of waiting for the next keyframe.
        'h264parse', 'config-interval=1',
        '!',
        'rtph264pay', 'pt=96', 'config-interval=1',
        '!',
        # sync=false / async=false keep the sink from stalling the pipeline when
        # the network hiccups: dropping a late frame beats building latency.
        'udpsink', f'host={config.host}', f'port={config.port}',
        'sync=false', 'async=false',
    ])
    return argv


def receiver_command(port: int = 5000) -> str:
    """Build the matching ground-station command, for logs and documentation."""
    return (
        f'gst-launch-1.0 -v udpsrc port={port} '
        '! application/x-rtp,encoding-name=H264,payload=96 '
        '! rtph264depay ! h264parse ! avdec_h264 '
        '! videoconvert ! autovideosink sync=false'
    )
