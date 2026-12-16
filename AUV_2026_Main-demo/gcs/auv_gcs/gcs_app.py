#!/usr/bin/env python3
"""
Ground Control Station — main window.

Threading: the socket work lives in Link's own thread; this file runs entirely
on the Qt thread and only ever reads Link's cached state. One 50 Hz timer polls
the joystick and keyboard and sends exactly one CONTROL packet.

    python3 -m auv_gcs.gcs_app --config ../config/gcs.yaml
"""

from __future__ import annotations

import argparse
import os
import sys
import webbrowser

# Allow `python3 auv_gcs/gcs_app.py` as well as `-m auv_gcs.gcs_app`.
if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QKeySequence
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QShortcut,
    QStatusBar,
    QVBoxLayout,
    QWidget,
)

from auv_gcs import protocol
from auv_gcs.joystick import Joystick
from auv_gcs.keyboard import HELP_TEXT, KeyboardPilot
from auv_gcs.link import Link
from auv_gcs.map_panel import MissionMapPanel
from auv_gcs.protocol import Button, ControlPacket, MODE_AUTO, MODE_MANUAL, MODE_NAMES
from auv_gcs.video import VideoPane

try:
    import yaml
except ImportError:
    yaml = None


DEFAULT_CONFIG = {
    'link': {
        'jetson_ip': '192.168.1.10',
        'control_port': protocol.DEFAULT_CONTROL_PORT,
        'telemetry_port': protocol.DEFAULT_TELEMETRY_PORT,
        'send_rate_hz': 50,
        'telemetry_timeout': 1.0,
    },
    'video': {
        'sink': 'ximagesink',
        'latency_ms': 50,
        'auv_port': 5600,
        'minirov_port': 5000,
        'force_aspect_ratio': True,
    },
    'joystick': {
        'deadzone': 0.12,
        'gain': 1.0,
        'axes': {
            'surge': {'index': 1, 'invert': True},
            'sway': {'index': 0, 'invert': False},
            'heave': {'index': 4, 'invert': True},
            'yaw': {'index': 3, 'invert': False},
        },
        'buttons': {
            'arm': 0, 'disarm': 1, 'toggle_mode': 2, 'recenter': 3,
            'deadman': 4, 'boost': 5,
            'clear_estop': 6, 'release_minirov': 7,
        },
        'pad_prefix': 'PAD',
        'labels': {
            'arm': 'A', 'disarm': 'B', 'toggle_mode': 'X',
            'deadman': 'L1', 'boost': 'R1',
            'clear_estop': 'SELECT', 'release_minirov': 'START',
            'estop': 'R1+B',
        },
    },
    'minirov': {'gain': 0.5, 'gain_step': 0.1},
}


def _merge(base: dict, override: dict) -> dict:
    """Recursive dict merge so a partial YAML only overrides what it names."""
    out = dict(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = value
    return out


def load_config(path: str | None) -> dict:
    if not path:
        return DEFAULT_CONFIG
    if yaml is None:
        print('PyYAML is not installed; using built-in defaults.', file=sys.stderr)
        return DEFAULT_CONFIG
    try:
        with open(path, 'r') as fh:
            return _merge(DEFAULT_CONFIG, yaml.safe_load(fh) or {})
    except OSError as exc:
        print(f'Could not read {path}: {exc}. Using built-in defaults.', file=sys.stderr)
        return DEFAULT_CONFIG


# ---------------------------------------------------------------------------
#  Telemetry readouts
# ---------------------------------------------------------------------------

class Readout(QWidget):
    """A label/value pair that can colour itself by state."""

    def __init__(self, caption: str, initial: str = '—', parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 4, 6, 4)
        layout.setSpacing(1)

        self._caption = QLabel(caption)
        self._caption.setObjectName('caption')

        self._value = QLabel(initial)
        self._value.setObjectName('value')
        font = QFont()
        font.setPointSize(15)
        font.setBold(True)
        self._value.setFont(font)

        layout.addWidget(self._caption)
        layout.addWidget(self._value)

    def set(self, text: str, colour: str | None = None) -> None:
        self._value.setText(text)
        self._value.setStyleSheet(f'color: {colour};' if colour else '')


# ---------------------------------------------------------------------------
#  Main window
# ---------------------------------------------------------------------------

class GcsWindow(QMainWindow):

    OK = '#4ade80'
    WARN = '#fbbf24'
    BAD = '#f87171'
    IDLE = '#94a3b8'

    def __init__(self, config: dict):
        super().__init__()
        self.cfg = config
        self.setWindowTitle('AUV 2026 — Ground Control Station')
        self.resize(1440, 900)

        link_cfg = self.cfg['link']
        self.link = Link(
            jetson_ip=link_cfg['jetson_ip'],
            control_port=int(link_cfg['control_port']),
            telemetry_port=int(link_cfg['telemetry_port']),
            telemetry_timeout=float(link_cfg['telemetry_timeout']),
        )

        self.joystick = Joystick(self.cfg['joystick'])
        self.keyboard = KeyboardPilot(
            gain=float(self.cfg['minirov']['gain']),
            gain_step=float(self.cfg['minirov']['gain_step']),
        )

        self.mode = MODE_AUTO
        self.armed = False
        self.estop = False
        self._ping_divider = 0

        self._build_ui()
        self._apply_style()

        rate = max(1, int(link_cfg['send_rate_hz']))
        self._tx_timer = QTimer(self)
        self._tx_timer.timeout.connect(self._tick)
        self._tx_timer.start(int(1000 / rate))

        QShortcut(QKeySequence('F1'), self, self._open_manual)
        QShortcut(QKeySequence('F5'), self, self._refresh_window)

        self.setFocusPolicy(Qt.StrongFocus)
        self.setFocus()

    # ------------------------------------------------------------- badges

    def _badge(self, action: str) -> str:
        label = self.cfg['joystick'].get('labels', {}).get(action)
        return f'  [{self._pad_prefix()}{label}]' if label else ''

    def _pad_prefix(self) -> str:
        prefix = self.cfg['joystick'].get('pad_prefix', 'PAD')
        return f'{prefix} ' if prefix else ''

    def _estop_badge(self) -> str:
        chord = self.cfg['joystick'].get('labels', {}).get('estop')
        return f'{self._pad_prefix()}{chord} · Space' if chord else 'Space'

    # ------------------------------------------------------------------ UI

    def _build_ui(self) -> None:
        central = QWidget()
        root = QHBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # ---- Left column: Main AUV camera + Map/Grid/Telemetry/Detection panel ----
        video_cfg = self.cfg['video']
        left_col = QVBoxLayout()
        left_col.setSpacing(8)

        aspect = bool(video_cfg.get('force_aspect_ratio', True))
        self.auv_video = VideoPane(
            'MAIN AUV — RealSense', int(video_cfg['auv_port']),
            sink=video_cfg['sink'], latency_ms=int(video_cfg['latency_ms']),
            force_aspect_ratio=aspect)
        self.mission_map = MissionMapPanel()

        left_col.addWidget(self.auv_video, 1)
        left_col.addWidget(self.mission_map, 2)
        root.addLayout(left_col, 3)

        # ---- Right column: telemetry / control ----
        side = QVBoxLayout()
        side.setSpacing(8)
        side.addWidget(self._build_status_box())
        side.addWidget(self._build_telemetry_box())
        side.addWidget(self._build_control_box())
        side.addStretch(1)

        side_widget = QWidget()
        side_widget.setLayout(side)
        side_widget.setFixedWidth(420)
        root.addWidget(side_widget, 1)

        self.setCentralWidget(central)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.status.showMessage(HELP_TEXT)

    def _build_status_box(self) -> QGroupBox:
        box = QGroupBox('LINK & MODE')
        grid = QGridLayout(box)
        grid.setSpacing(4)

        self.r_link = Readout('LINK', 'OFFLINE')
        self.r_mode = Readout('MODE', 'AUTO')
        self.r_armed = Readout('ARM', 'DISARMED')
        self.r_state = Readout('MISSION STATE', 'UNKNOWN')
        self.r_source = Readout('ACTIVE SOURCE', '—')
        self.r_quality = Readout('LOSS / RTT', '—')

        grid.addWidget(self.r_link, 0, 0)
        grid.addWidget(self.r_mode, 0, 1)
        grid.addWidget(self.r_armed, 0, 2)
        grid.addWidget(self.r_state, 1, 0, 1, 2)
        grid.addWidget(self.r_source, 1, 2)
        grid.addWidget(self.r_quality, 2, 0, 1, 3)
        return box

    def _build_telemetry_box(self) -> QGroupBox:
        box = QGroupBox('VEHICLE')
        grid = QGridLayout(box)
        grid.setSpacing(4)

        self.r_roll = Readout('ROLL', '0.0°')
        self.r_pitch = Readout('PITCH', '0.0°')
        self.r_yaw = Readout('YAW', '0.0°')
        self.r_depth = Readout('DEPTH', '0.00 m')
        self.r_temp = Readout('WATER', '0.0 °C')
        self.r_volt = Readout('BATTERY', '0.0 V')
        self.r_current = Readout('CURRENT', '0.0 A')
        self.r_line = Readout('LINE CMD', '—')
        self.r_thrust = Readout('THRUSTERS', '—')

        grid.addWidget(self.r_roll, 0, 0)
        grid.addWidget(self.r_pitch, 0, 1)
        grid.addWidget(self.r_yaw, 0, 2)
        grid.addWidget(self.r_depth, 1, 0)
        grid.addWidget(self.r_temp, 1, 1)
        grid.addWidget(self.r_volt, 1, 2)
        grid.addWidget(self.r_current, 2, 0)
        grid.addWidget(self.r_line, 2, 1, 1, 2)
        grid.addWidget(self.r_thrust, 3, 0, 1, 3)
        return box

    def _build_control_box(self) -> QGroupBox:
        box = QGroupBox('CONTROL')
        layout = QVBoxLayout(box)
        layout.setSpacing(6)

        row = QHBoxLayout()
        self.btn_mode = QPushButton(f'SWITCH TO MANUAL{self._badge("toggle_mode")}')
        self.btn_mode.setMinimumHeight(40)
        self.btn_mode.clicked.connect(self._toggle_mode)
        row.addWidget(self.btn_mode)

        self.btn_arm = QPushButton(f'ARM{self._badge("arm")}')
        self.btn_arm.setMinimumHeight(40)
        self.btn_arm.clicked.connect(self._toggle_arm)
        row.addWidget(self.btn_arm)
        layout.addLayout(row)

        self.btn_estop = QPushButton(
            f'EMERGENCY STOP  [{self._estop_badge()}]')
        self.btn_estop.setObjectName('estop')
        self.btn_estop.setMinimumHeight(56)
        self.btn_estop.clicked.connect(self._toggle_estop)
        layout.addWidget(self.btn_estop)

        utility = QHBoxLayout()
        self.btn_refresh = QPushButton('↻  REFRESH WINDOW  [F5]')
        self.btn_refresh.setObjectName('utility')
        self.btn_refresh.setMinimumHeight(32)
        self.btn_refresh.setToolTip(
            'Repaint the whole window and restart the video receiver.')
        self.btn_refresh.clicked.connect(self._refresh_window)
        utility.addWidget(self.btn_refresh)

        self.btn_manual = QPushButton('?  USER MANUAL  [F1]')
        self.btn_manual.setObjectName('utility')
        self.btn_manual.setMinimumHeight(32)
        self.btn_manual.setToolTip('Open the AUV 2026 Field Manual in your browser.')
        self.btn_manual.clicked.connect(self._open_manual)
        utility.addWidget(self.btn_manual)
        layout.addLayout(utility)

        self.lbl_joystick = QLabel('Joystick: —')
        self.lbl_joystick.setObjectName('caption')
        self.lbl_joystick.setWordWrap(True)
        layout.addWidget(self.lbl_joystick)

        hint = QLabel(HELP_TEXT)
        hint.setObjectName('caption')
        hint.setWordWrap(True)
        hint.setFrameShape(QFrame.NoFrame)
        layout.addWidget(hint)
        return box

    def _apply_style(self) -> None:
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #0f172a; color: #e2e8f0; }
            QGroupBox {
                border: 1px solid #1e293b; border-radius: 6px;
                margin-top: 10px; padding-top: 8px; font-weight: bold;
                color: #94a3b8;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QLabel#caption { color: #64748b; font-size: 10px; font-weight: normal; }
            QLabel#value   { color: #e2e8f0; }
            QLabel#videoTitle {
                color: #94a3b8; font-size: 11px; font-weight: bold;
                background: #1e293b; padding: 3px; border-radius: 3px;
            }
            QWidget#videoSurface { background-color: #0b0f11; }
            QPushButton {
                background: #1e293b; color: #e2e8f0; border: 1px solid #334155;
                border-radius: 5px; padding: 6px; font-weight: bold;
            }
            QPushButton:hover:enabled { background: #334155; }
            QPushButton:disabled { color: #475569; border-color: #1e293b; }
            QPushButton#estop {
                background: #7f1d1d; border-color: #b91c1c; color: #fee2e2;
                font-size: 15px;
            }
            QPushButton#estop:hover { background: #991b1b; }
            QPushButton#utility {
                background: transparent; border-color: #334155;
                color: #94a3b8; font-weight: normal; font-size: 11px;
            }
            QPushButton#utility:hover { background: #1e293b; color: #e2e8f0; }
            QStatusBar { color: #64748b; }
        """)

    # ------------------------------------------------------------ main tick

    def _tick(self) -> None:
        js = self.joystick.poll()
        rov = self.keyboard.poll()

        if js['toggle_mode']:
            self._toggle_mode()
        if js['estop'] and not self.estop:
            self._set_estop(True)
        if js['clear_estop'] and self.estop:
            self._set_estop(False)

        if js['buttons'] & Button.ARM:
            self.armed = True
        elif js['buttons'] & Button.DISARM:
            self.armed = False

        packet = ControlPacket(
            mode=self.mode,
            armed=self.armed,
            surge=js['surge'], sway=js['sway'],
            heave=js['heave'], yaw=js['yaw'],
            rov_surge=rov['surge'],
            rov_heave=rov['heave'], rov_yaw=rov['yaw'],
            buttons=js['buttons'] | rov['buttons'],
        )
        self.link.send_control(packet)

        self._ping_divider += 1
        if self._ping_divider >= max(1, int(self.cfg['link']['send_rate_hz'])):
            self._ping_divider = 0
            self.link.send_ping()

        self._refresh(js)

        for message in self.keyboard.drain_messages():
            self.status.showMessage(message, 3000)

    def _refresh(self, js: dict) -> None:
        tlm = self.link.telemetry
        online = self.link.connected

        self.r_link.set('ONLINE' if online else 'OFFLINE',
                        self.OK if online else self.BAD)
        self.r_mode.set(MODE_NAMES[self.mode],
                        self.WARN if self.mode == MODE_MANUAL else self.OK)
        self.r_armed.set('ARMED' if tlm.armed else 'DISARMED',
                         self.BAD if tlm.armed else self.IDLE)

        state = tlm.mission_state if online else 'NO LINK'
        state_colour = {
            'PIPE_DETECTED': self.WARN,
            'MANUAL_OVERRIDE': self.WARN,
            'STOP': self.BAD,
            'SEARCHING_LINE': self.WARN,
        }.get(state, self.OK if online else self.BAD)
        self.r_state.set(state, state_colour)
        self.r_source.set(tlm.active_source or '—')

        if online:
            self.r_quality.set(
                f'{tlm.uplink_loss_pct:.0f}% up / '
                f'{self.link.downlink_loss_pct:.0f}% down · '
                f'{self.link.rtt_ms:.0f} ms',
                self.OK if self.link.downlink_loss_pct < 5.0 else self.WARN)
        else:
            self.r_quality.set('—', self.BAD)

        self.r_roll.set(f'{tlm.roll:+.1f}°')
        self.r_pitch.set(f'{tlm.pitch:+.1f}°')
        self.r_yaw.set(f'{tlm.yaw:+.1f}°')
        self.r_depth.set(f'{tlm.depth:.2f} m')
        self.r_temp.set(f'{tlm.water_temp:.1f} °C')

        voltage_colour = self.OK if tlm.voltage >= 14.0 else (
            self.WARN if tlm.voltage >= 13.0 else self.BAD)
        self.r_volt.set(f'{tlm.voltage:.1f} V',
                        voltage_colour if tlm.voltage > 0.0 else self.IDLE)
        self.r_current.set(f'{tlm.current:.1f} A')
        self.r_line.set(tlm.line_command or '—')

        if tlm.thrusters:
            self.r_thrust.set(' '.join(f'{v:+.2f}' for v in tlm.thrusters))
        else:
            self.r_thrust.set('—')

        mode_badge = self._badge('toggle_mode')
        self.btn_mode.setText(
            f'SWITCH TO AUTO{mode_badge}' if self.mode == MODE_MANUAL
            else f'SWITCH TO MANUAL{mode_badge}')
        self.btn_arm.setText(
            f'DISARM{self._badge("disarm")}' if self.armed
            else f'ARM{self._badge("arm")}')
        self.btn_estop.setText(
            f'CLEAR EMERGENCY STOP{self._badge("clear_estop")}' if self.estop
            else f'EMERGENCY STOP  [{self._estop_badge()}]')

        if js['connected']:
            held = js['buttons'] & Button.DEADMAN
            deadman = 'HELD' if held else 'released'
            label = self.cfg['joystick'].get('labels', {}).get('deadman', 'dead-man')
            self.lbl_joystick.setText(
                f'Joystick: {self.joystick.name} · {label} dead-man {deadman}')
        else:
            self.lbl_joystick.setText(
                f'Joystick: {self.joystick.error or "not connected"}')

    # ------------------------------------------------------------- actions

    def _toggle_mode(self) -> None:
        self.mode = MODE_MANUAL if self.mode == MODE_AUTO else MODE_AUTO
        self.link.send_mode(self.mode)
        self.status.showMessage(f'Mode → {MODE_NAMES[self.mode]}', 3000)

    def _toggle_arm(self) -> None:
        self.armed = not self.armed
        self.status.showMessage('ARM requested' if self.armed else 'DISARM requested', 3000)

    def _toggle_estop(self) -> None:
        self._set_estop(not self.estop)

    def _set_estop(self, latched: bool) -> None:
        self.estop = latched
        self.link.send_estop(latched)
        if latched:
            self.armed = False
            self.status.showMessage('EMERGENCY STOP SENT', 0)
        else:
            self.status.showMessage('Emergency stop cleared', 3000)

    def _refresh_window(self) -> None:
        for widget in self.findChildren(QWidget):
            widget.update()
        self.update()
        self.auv_video.restart()
        self.mission_map.refresh()
        QApplication.processEvents()
        self.status.showMessage('Window refreshed · video receiver restarting…', 4000)
        self.setFocus()

    def _open_manual(self) -> None:
        manual = os.path.normpath(os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            '..', '..', 'docs', 'manual.html'))

        if not os.path.isfile(manual):
            QMessageBox.warning(
                self, 'Manual not found',
                f'Expected the manual at:\n\n{manual}\n\n'
                'It ships with the repository at docs/manual.html — check that '
                'this checkout is complete.')
            self.setFocus()
            return

        try:
            opened = webbrowser.open(f'file://{manual}')
        except Exception as exc:  # noqa: BLE001
            opened = False
            self.status.showMessage(f'Could not open the manual: {exc}', 6000)

        if opened:
            self.status.showMessage('Field manual opened in your browser', 4000)
        else:
            QMessageBox.information(
                self, 'Open the manual',
                f'No browser could be launched. Open this file yourself:\n\n{manual}')

        self.setFocus()

    # -------------------------------------------------------------- events

    def keyPressEvent(self, event):  # noqa: N802
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key_Space:
            self._toggle_estop()
            return
        text = event.text()
        if text:
            self.keyboard.press(text)

    def keyReleaseEvent(self, event):  # noqa: N802
        if event.isAutoRepeat():
            return
        text = event.text()
        if text:
            self.keyboard.release(text)

    def focusOutEvent(self, event):  # noqa: N802
        self.keyboard.release_all()
        super().focusOutEvent(event)

    def closeEvent(self, event):  # noqa: N802
        self._tx_timer.stop()
        self.auv_video.stop()
        self.mission_map.stop()
        self.joystick.close()
        self.link.close()
        super().closeEvent(event)


def main() -> int:
    parser = argparse.ArgumentParser(description='AUV 2026 Ground Control Station')
    default_config = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config', 'gcs.yaml')
    parser.add_argument('--config', default=default_config,
                        help='path to gcs.yaml')
    parser.add_argument('--jetson-ip', default=None,
                        help='override the Jetson address from the config')
    args = parser.parse_args()

    config = load_config(args.config if os.path.exists(args.config) else None)
    if args.jetson_ip:
        config['link']['jetson_ip'] = args.jetson_ip

    app = QApplication(sys.argv)
    window = GcsWindow(config)
    window.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())