"""
Ground Control Station for the AUV 2026 vehicle.

Runs on the ground laptop with nothing but Python, PyQt5, pygame and a system
GStreamer — no ROS installation required.

The wire protocol is NOT duplicated here. It is imported straight out of the
ROS workspace (`ros2_ws/src/auv_comms/auv_comms/protocol.py`), which is pure
standard library for exactly this reason: one definition, two consumers, no
chance of the two ends drifting apart. It is re-exported as
`auv_gcs.protocol` so the rest of the GCS never has to care where it lives.
"""

from __future__ import annotations

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.dirname(os.path.dirname(_HERE))
_COMMS_PKG = os.path.join(_REPO_ROOT, 'ros2_ws', 'src', 'auv_comms')

if os.path.isdir(_COMMS_PKG) and _COMMS_PKG not in sys.path:
    sys.path.insert(0, _COMMS_PKG)

try:
    from auv_comms import protocol  # noqa: E402
except ImportError as exc:  # pragma: no cover - only hit on a broken checkout
    raise ImportError(
        f'Could not import the shared wire protocol from {_COMMS_PKG}. '
        f'Run the GCS from a full checkout of the repository so both ends '
        f'agree on the packet format. Original error: {exc}'
    ) from exc

sys.modules.setdefault(__name__ + '.protocol', protocol)

__all__ = ['protocol']
