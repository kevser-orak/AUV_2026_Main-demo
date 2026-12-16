# Copyright 2026 Huma AUV
"""Unit tests for the GStreamer pipeline builder (no camera required)."""

from mini_rov_camera.pipeline import (
    build_pipeline,
    PipelineError,
    receiver_command,
    StreamConfig,
    validate,
)
import pytest


def joined(config: StreamConfig) -> str:
    return ' '.join(build_pipeline(config))


def test_default_pipeline_uses_hardware_encoder_and_libcamera():
    pipeline = joined(StreamConfig())
    assert pipeline.startswith('gst-launch-1.0')
    assert 'libcamerasrc' in pipeline
    assert 'v4l2h264enc' in pipeline
    assert 'rtph264pay' in pipeline
    assert 'udpsink' in pipeline


def test_caps_carry_resolution_and_framerate():
    pipeline = joined(StreamConfig(width=1280, height=720, framerate=25))
    assert 'video/x-raw,width=1280,height=720,framerate=25/1' in pipeline


def test_destination_is_wired_into_udpsink():
    pipeline = joined(StreamConfig(host='10.0.0.5', port=5600))
    assert 'host=10.0.0.5' in pipeline
    assert 'port=5600' in pipeline


def test_hardware_encoder_receives_bitrate_in_bits_per_second():
    pipeline = joined(StreamConfig(encoder='v4l2h264enc', bitrate_bps=3_000_000))
    assert 'video_bitrate=3000000' in pipeline


def test_software_encoder_receives_bitrate_in_kilobits():
    # x264enc takes kbit/s while v4l2h264enc takes bit/s; mixing these up is a
    # 1000x error that silently produces unusable video.
    pipeline = joined(StreamConfig(encoder='x264enc', bitrate_bps=3_000_000))
    assert 'bitrate=3000' in pipeline
    assert 'tune=zerolatency' in pipeline


def test_keyframe_interval_tracks_framerate():
    pipeline = joined(StreamConfig(framerate=30))
    assert 'h264_i_frame_period=30' in pipeline


def test_sps_pps_are_resent_so_late_receivers_can_decode():
    pipeline = joined(StreamConfig())
    assert pipeline.count('config-interval=1') == 2


def test_udpsink_does_not_block_on_network_stalls():
    pipeline = joined(StreamConfig())
    assert 'sync=false' in pipeline
    assert 'async=false' in pipeline


def test_v4l2src_includes_the_device_node():
    pipeline = joined(StreamConfig(source='v4l2src', device='/dev/video2'))
    assert 'v4l2src device=/dev/video2' in pipeline


def test_videotestsrc_needs_no_device():
    pipeline = joined(StreamConfig(source='videotestsrc'))
    assert 'videotestsrc is-live=true' in pipeline
    assert '/dev/video' not in pipeline


def test_extra_source_args_are_appended():
    config = StreamConfig(source='libcamerasrc', extra_source_args=['camera-name=main'])
    assert 'camera-name=main' in joined(config)


@pytest.mark.parametrize(
    'kwargs',
    [
        {'source': 'nosuchsrc'},
        {'encoder': 'nosuchenc'},
        {'width': 0},
        {'height': -1},
        {'framerate': 0},
        {'port': 0},
        {'port': 70000},
        {'bitrate_bps': 0},
        {'host': ''},
    ],
)
def test_invalid_configurations_are_rejected(kwargs):
    with pytest.raises(PipelineError):
        build_pipeline(StreamConfig(**kwargs))


def test_validate_accepts_a_sane_config():
    validate(StreamConfig())


def test_receiver_command_matches_the_sender_port():
    assert 'port=5600' in receiver_command(5600)
    assert 'rtph264depay' in receiver_command()
