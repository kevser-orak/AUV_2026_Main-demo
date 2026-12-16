"""
Embedded H.264/RTP video panes.

Each pane owns a `gst-launch-1.0` child process whose video sink renders into
the Qt widget's native X window via its XID. Frames stay entirely inside
GStreamer — they are never copied into Python, which is what makes two
640x480@30 feeds cost the laptop almost nothing.

── Why Qt is allowed to paint the surface ────────────────────────────────

The tempting optimisation is to take Qt out of the loop entirely
(`WA_PaintOnScreen` + `paintEngine() -> None` + `WA_NoSystemBackground`) so it
can never repaint over a frame. Do not do this here. It assumes GStreamer is
always painting, and on a ground station that assumption is false most of the
time: before the vehicle boots, between runs, and any time the tether is out,
there is no stream at all. With Qt suppressed AND no frames arriving, nothing
clears the window and it shows stale video memory — the desktop behind it, a
terminal, whatever was last there. Garbage on a pilot's screen is far worse
than a flicker.

Note also that the window's global stylesheet carries a blanket
`QWidget { background }` rule which matches this widget too. The surface is
given an objectName so the app stylesheet can pin it with an ID selector;
without that it silently repaints in the panel colour.

── Knowing whether there is actually a signal ────────────────────────────

"The receiver process is alive" is not the same as "video is arriving" —
`udpsrc` waits forever on a port nobody is sending to, perfectly healthy and
perfectly blank. So the pipeline ends in `fpsdisplaysink`, whose per-second
`last-message` line on stdout is parsed for a real rendered-frame count. No
frames for a few seconds and the pane says NO SIGNAL instead of showing an
unexplained black rectangle.

That output must be drained continuously: `-v` fills the OS pipe buffer within
seconds and GStreamer then blocks on write, freezing the feed. The reader
thread exists as much for that as for the parsing.

── Resize ────────────────────────────────────────────────────────────────

xvimagesink and ximagesink select StructureNotify on the window they are given,
so they normally track a resize themselves. What they cannot survive is Qt
destroying and recreating the native window underneath them — the sink is then
drawing into a dead XID, which is the "video detached" symptom. A resize starts
a short settle timer, and when the drag stops we compare the live XID against
the one the sink was handed and restart only if it actually changed.

Anything left over after that is what the REFRESH WINDOW button is for.
"""

from __future__ import annotations

import os
import re
import shutil
import signal
import subprocess
import threading
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QPalette
from PyQt5.QtWidgets import (
    QFrame,
    QLabel,
    QSizePolicy,
    QStackedLayout,
    QVBoxLayout,
    QWidget,
)

BACKDROP = '#0b0f11'

# fpsdisplaysink's periodic report, e.g.
#   ... last-message = rendered: 235, dropped: 0, current: 30.00, average: 30.13
_FPS_RE = re.compile(r'rendered:\s*(\d+).*?current:\s*([\d.]+)')

_fpsdisplaysink_available: bool | None = None


def has_fpsdisplaysink() -> bool:
    """Whether fpsdisplaysink is installed (gst-plugins-bad). Probed once."""
    global _fpsdisplaysink_available
    if _fpsdisplaysink_available is None:
        if shutil.which('gst-inspect-1.0') is None:
            _fpsdisplaysink_available = False
        else:
            try:
                _fpsdisplaysink_available = subprocess.run(
                    ['gst-inspect-1.0', 'fpsdisplaysink'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    timeout=5).returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                _fpsdisplaysink_available = False
    return _fpsdisplaysink_available


def build_receiver_pipeline(port: int, sink: str, xid: int | None = None,
                            latency_ms: int = 50,
                            force_aspect_ratio: bool = True,
                            measure_fps: bool = True) -> list[str]:
    """
    argv for a receiver that depayloads RTP H.264 and renders it.

    `rtpjitterbuffer` with a small latency is the difference between a feed that
    tears on every dropped packet and one that rides it out; `drop-on-latency`
    keeps it from ever building a backlog, which on a piloting feed matters more
    than the occasional missing frame.

    With `measure_fps`, the sink is wrapped in `fpsdisplaysink` and the process
    runs verbose so frame counts reach stdout — that is how the pane knows the
    difference between "no signal" and "black picture".
    """
    # Properties that belong to the real video sink, not to the fps wrapper.
    sink_props = []
    if sink in ('xvimagesink', 'ximagesink'):
        # Letterboxing keeps the picture honest; the bars are also where resize
        # artifacts show up worst, so it is worth being able to turn off.
        sink_props.append(
            f'force-aspect-ratio={"true" if force_aspect_ratio else "false"}')
        if xid is not None:
            sink_props.append(f'window-id={xid}')

    argv = [
        'gst-launch-1.0',
        '-v' if measure_fps else '-q',
        'udpsrc', f'port={port}',
        'caps=application/x-rtp,media=video,encoding-name=H264,payload=96',
        '!', 'rtpjitterbuffer', f'latency={latency_ms}', 'drop-on-latency=true',
        '!', 'rtph264depay',
        '!', 'h264parse',
        '!', 'avdec_h264',
        '!', 'videoconvert',
        '!',
    ]

    if measure_fps:
        # gst-launch parses its argv as a pipeline description, so the quotes
        # around the nested sink survive and its sub-properties bind correctly.
        inner = ' '.join([sink, 'sync=false', *sink_props])
        argv += [
            'fpsdisplaysink',
            f'video-sink="{inner}"',
            'text-overlay=false',
            'sync=false',
        ]
    else:
        argv += [sink, 'sync=false', *sink_props]

    return argv


class VideoSurface(QWidget):
    """
    The native X window GStreamer draws into.

    Deliberately opaque and black-filled rather than paint-suppressed — see the
    module docstring. Do not give this a stylesheet directly: a stylesheet forces
    extra repaints, and a repaint is what competes with the video. The app
    stylesheet pins `#videoSurface` only to outrank its own blanket QWidget rule.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        # Must match the QWidget#videoSurface rule in the app stylesheet.
        self.setObjectName('videoSurface')
        self.setAttribute(Qt.WA_NativeWindow, True)
        # Keep the rest of the UI on Qt's normal compositing path — only this
        # widget needs to be a real X window.
        self.setAttribute(Qt.WA_DontCreateNativeAncestors, True)
        # Tell Qt the whole rect is repainted every time, so it skips erasing
        # the background first. Halves the repaint work over the video.
        self.setAttribute(Qt.WA_OpaquePaintEvent, True)

        palette = self.palette()
        palette.setColor(QPalette.Window, QColor(BACKDROP))
        self.setPalette(palette)
        self.setAutoFillBackground(True)

        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(320, 240)


class VideoPane(QWidget):
    """A titled video surface backed by a supervised GStreamer process."""

    # How long the window must sit still before we check the XID. Long enough
    # not to fire mid-drag, short enough that a real break repairs itself
    # before the pilot reaches for the refresh button.
    SETTLE_MS = 400

    # fpsdisplaysink reports about once a second; allow a couple of misses
    # before declaring the feed dead, so a brief stall is not a flapping panel.
    SIGNAL_TIMEOUT = 3.0

    def __init__(self, title: str, port: int, sink: str = 'ximagesink',
                 latency_ms: int = 50, autostart: bool = True,
                 force_aspect_ratio: bool = True, parent=None):
        super().__init__(parent)
        self.title = title
        self.port = port
        self._sink = sink
        self._latency_ms = latency_ms
        self._force_aspect = force_aspect_ratio
        self._measure_fps = has_fpsdisplaysink()

        self._process: subprocess.Popen | None = None
        # The XID the running pipeline was handed. If the live one diverges,
        # the sink is painting into a window that no longer exists.
        self._attached_xid: int | None = None

        self._reader: threading.Thread | None = None
        self._last_frame_time: float = 0.0
        self._fps: float = 0.0
        self._frames: int = 0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)

        self._label = QLabel(f'{title} — udp:{port}')
        self._label.setObjectName('videoTitle')
        self._label.setAlignment(Qt.AlignCenter)
        layout.addWidget(self._label)

        # Placeholder and surface are stacked: whichever is on top owns the
        # pane. The placeholder is an ordinary Qt widget, so an idle pane is
        # always cleanly painted rather than left to whatever X had there.
        self._frame = QFrame(self)
        self._frame.setObjectName('videoFrame')
        self._frame.setStyleSheet(f'#videoFrame {{ background-color: {BACKDROP}; }}')
        self._frame.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._stack = QStackedLayout(self._frame)
        self._stack.setContentsMargins(0, 0, 0, 0)

        self._placeholder = QLabel()
        self._placeholder.setObjectName('videoPlaceholder')
        self._placeholder.setAlignment(Qt.AlignCenter)
        self._placeholder.setStyleSheet(
            f'#videoPlaceholder {{ background-color: {BACKDROP}; color: #475569; '
            'font-family: monospace; font-size: 12px; }')

        self._surface = VideoSurface(self._frame)

        self._stack.addWidget(self._placeholder)   # index 0
        self._stack.addWidget(self._surface)       # index 1
        self._show_placeholder('STARTING…')

        layout.addWidget(self._frame, 1)

        # Fires once after the window stops changing size.
        self._settle = QTimer(self)
        self._settle.setSingleShot(True)
        self._settle.timeout.connect(self._on_settle)

        self._watchdog = QTimer(self)
        self._watchdog.timeout.connect(self._check)
        self._watchdog.start(1000)

        if autostart:
            # Defer until the widget is realised, or winId() hands back a
            # window that does not exist yet and the sink silently detaches.
            QTimer.singleShot(500, self.start)

    # ------------------------------------------------------------- state --

    @property
    def running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    @property
    def has_signal(self) -> bool:
        """True when frames were actually rendered recently."""
        if not self.running:
            return False
        if not self._measure_fps:
            # No fpsdisplaysink: fall back to process liveness. Less honest,
            # but never worse than the old behaviour.
            return True
        return (time.monotonic() - self._last_frame_time) < self.SIGNAL_TIMEOUT

    @property
    def fps(self) -> float:
        return self._fps if self.has_signal else 0.0

    def _show_placeholder(self, message: str | None = None) -> None:
        self._placeholder.setText(message or f'NO SIGNAL\nudp:{self.port}')
        self._stack.setCurrentIndex(0)

    def _show_surface(self) -> None:
        self._stack.setCurrentIndex(1)

    @property
    def _showing_surface(self) -> bool:
        return self._stack.currentIndex() == 1

    # ----------------------------------------------------------- process --

    def start(self) -> None:
        if self.running:
            return

        if shutil.which('gst-launch-1.0') is None:
            self._label.setText(f'{self.title} — gst-launch-1.0 not installed')
            self._show_placeholder('gst-launch-1.0 NOT INSTALLED\n'
                                   'sudo apt install gstreamer1.0-tools')
            return

        # The surface must be the visible page before its XID is taken: a
        # hidden widget's native window is not mapped, and a sink handed an
        # unmapped window renders nowhere.
        self._show_surface()

        xid = int(self._surface.winId())
        argv = build_receiver_pipeline(
            self.port, self._sink, xid, self._latency_ms,
            self._force_aspect, self._measure_fps)

        try:
            self._process = subprocess.Popen(
                argv,
                stdout=subprocess.PIPE if self._measure_fps else subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            self._process = None
            self._attached_xid = None
            self._label.setText(f'{self.title} — failed to start: {exc}')
            self._show_placeholder(f'RECEIVER FAILED\n{exc}')
            return

        self._attached_xid = xid
        self._last_frame_time = 0.0
        self._fps = 0.0
        self._label.setText(f'{self.title} — udp:{self.port}')

        if self._measure_fps:
            self._reader = threading.Thread(
                target=self._read_fps, args=(self._process,), daemon=True)
            self._reader.start()
        # Until frames actually arrive, say so rather than showing a black box.
        self._show_placeholder(f'WAITING FOR SIGNAL\nudp:{self.port}')

    def _read_fps(self, process: subprocess.Popen) -> None:
        """
        Drain the child's stdout, picking out rendered-frame reports.

        Draining is not optional: `-v` fills the pipe buffer in seconds and
        GStreamer would block on write, stalling the feed.
        """
        stream = process.stdout
        if stream is None:
            return
        try:
            for line in stream:
                if 'rendered:' not in line:
                    continue
                match = _FPS_RE.search(line)
                if not match:
                    continue
                frames = int(match.group(1))
                # Only a rising frame count means live video; fpsdisplaysink
                # keeps reporting the same total when the source goes away.
                if frames > self._frames:
                    self._frames = frames
                    self._fps = float(match.group(2))
                    self._last_frame_time = time.monotonic()
        except (OSError, ValueError):
            pass
        finally:
            try:
                stream.close()
            except OSError:
                pass

    def stop(self) -> None:
        self._attached_xid = None
        self._last_frame_time = 0.0
        self._fps = 0.0
        self._frames = 0

        if self._process is None:
            self._show_placeholder()
            return

        if self._process.poll() is None:
            try:
                os.killpg(os.getpgid(self._process.pid), signal.SIGINT)
                self._process.wait(timeout=2.0)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(os.getpgid(self._process.pid), signal.SIGKILL)
                except OSError:
                    pass
        self._process = None
        self._reader = None
        # Swap the placeholder back in so the freed window is never left
        # showing whatever the sink last put in it.
        self._show_placeholder()

    def restart(self) -> None:
        """Tear the receiver down and bring it back against the current XID."""
        self._label.setText(f'{self.title} — restarting…')
        self.stop()
        # Let the X server finish tearing the old client's drawable down before
        # a new one claims the window, or the new sink can inherit a stale one.
        QTimer.singleShot(150, self.start)

    def redraw(self) -> None:
        """Force a clean repaint of the pane without disturbing the stream."""
        self._frame.update()
        self._surface.update()
        self._placeholder.update()

    # ---------------------------------------------------------- resizing --

    def resizeEvent(self, event):  # noqa: N802 - Qt naming
        super().resizeEvent(event)
        # Do not act mid-drag: every restart is a visible blip, and a drag
        # emits dozens of these. Wait for the window to hold still.
        self._settle.start(self.SETTLE_MS)

    def _on_settle(self) -> None:
        """
        The window stopped moving. Repair the feed only if it is actually broken.

        The sink tracks an ordinary resize by itself, so in the common case
        there is nothing to do but repaint — restarting on every resize would
        trade one visual glitch for another.
        """
        if not self.running:
            self.redraw()
            return

        live_xid = int(self._surface.winId())
        if self._attached_xid is not None and live_xid != self._attached_xid:
            # Qt recreated the native window; the sink is painting into a
            # window that no longer exists. This is the "video detached" bug.
            self.restart()
        else:
            self.redraw()

    # --------------------------------------------------------- watchdog --

    def _check(self) -> None:
        # 1. Receiver died — usually the sender went away. Bring it back.
        if self._process is not None and self._process.poll() is not None:
            self._process = None
            self._attached_xid = None
            self._label.setText(f'{self.title} — reconnecting…')
            self._show_placeholder(f'RECONNECTING\nudp:{self.port}')
            self.start()
            return

        if not self.running:
            return

        # 2. Alive but nothing arriving: say NO SIGNAL rather than show a
        #    black rectangle the pilot has to interpret.
        if not self.has_signal:
            if self._showing_surface:
                self._show_placeholder(f'NO SIGNAL\nudp:{self.port}')
                self._label.setText(f'{self.title} — udp:{self.port} · no signal')
            return

        # 3. Signal is back. The surface was hidden, so its native window was
        #    unmapped and the sink has been drawing nowhere — show it again and
        #    re-attach against the freshly mapped window.
        if not self._showing_surface:
            self._show_surface()
            self.restart()
            return

        self._label.setText(f'{self.title} — udp:{self.port} · {self._fps:.0f} fps')

    def closeEvent(self, event):  # noqa: N802 - Qt naming
        self._settle.stop()
        self._watchdog.stop()
        self.stop()
        super().closeEvent(event)
