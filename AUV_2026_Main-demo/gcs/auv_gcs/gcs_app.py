#!/usr/bin/env python3
"""
Ground Control Station — main window (TEKNOFEST 2027 İleri Kategori).

Layout:
- Main (left/center): Full-height MissionMapPanel (Zoom/Pan, GPS/Metre, 4x4m squares, timer, event log, target snapshot)
- Sidebar (right): 16:9 Live Camera + Link/Mode + Vehicle Telemetry (incl. Altitude) + Safety/Competition Controls

    python3 -m auv_gcs.gcs_app --config ../config/gcs.yaml
    python3 -m auv_gcs.gcs_app --competition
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

DEFAULT_STATUS_MSG = (
    'Hazır — Kare 1, Kare 2 ve Varış koordinatlarını girip "Görevi Başlat" '
    'butonuna basın  |  Acil Durdur: Space  |  Yenile: F5  |  Kılavuz: F1'
)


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
        with open(path, 'r', encoding='utf-8') as fh:
            return _merge(DEFAULT_CONFIG, yaml.safe_load(fh) or {})
    except OSError as exc:
        print(f'Could not read {path}: {exc}. Using built-in defaults.', file=sys.stderr)
        return DEFAULT_CONFIG


# ---------------------------------------------------------------------------
#  Telemetry readouts
# ---------------------------------------------------------------------------

class Readout(QWidget):
    """A compact label/value pair that can colour itself by state."""

    def __init__(self, caption: str, initial: str = '—', parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(1)

        self._caption = QLabel(caption)
        self._caption.setObjectName('caption')

        self._value = QLabel(initial)
        self._value.setObjectName('value')
        font = QFont()
        font.setPointSize(12)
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

    def __init__(self, config: dict, competition_mode: bool = False):
        super().__init__()
        self.cfg = config
        self.setWindowTitle('HÜMA AUV — Komuta Kontrol Yazılımı (TEKNOFEST 2027)')
        self.resize(1460, 880)

        link_cfg = self.cfg['link']
        self.link = Link(
            jetson_ip=link_cfg['jetson_ip'],
            control_port=int(link_cfg['control_port']),
            telemetry_port=int(link_cfg['telemetry_port']),
            telemetry_timeout=float(link_cfg['telemetry_timeout']),
        )

        self.joystick = Joystick(self.cfg['joystick'])

        self.mode = MODE_AUTO
        self.armed = False
        self.estop = False
        self.competition_mode = False
        self._ping_divider = 0
        self._last_det_id = 0
        self._prev_surfaced = False

        self._build_ui()
        self._apply_style()

        if competition_mode:
            self.btn_comp_mode.setChecked(True)
            self._set_competition_mode(True)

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

        # ---- Main area (left/center): full-height Map, Timer, Event Log, Target Snapshot ----
        self.mission_map = MissionMapPanel()
        self.mission_map.mission_start_requested.connect(self._on_mission_start_requested)
        self.mission_map.mission_cancel_requested.connect(self._on_mission_cancel_requested)
        root.addWidget(self.mission_map, 1)

        # ---- Right sidebar: 16:9 Live Camera + Telemetry + Controls ----
        video_cfg = self.cfg['video']
        aspect = bool(video_cfg.get('force_aspect_ratio', True))

        side = QVBoxLayout()
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(6)

        cam_box = QGroupBox('CANLI KAMERA')
        cam_layout = QVBoxLayout(cam_box)
        cam_layout.setContentsMargins(6, 6, 6, 6)
        self.auv_video = VideoPane(
            'MAIN AUV — RealSense',
            int(video_cfg['auv_port']),
            sink=video_cfg['sink'],
            latency_ms=int(video_cfg['latency_ms']),
            force_aspect_ratio=aspect,
        )
        self.auv_video.setMinimumHeight(200)
        self.auv_video.setMaximumHeight(235)
        cam_layout.addWidget(self.auv_video)
        side.addWidget(cam_box)

        side.addWidget(self._build_status_box())
        side.addWidget(self._build_telemetry_box())
        side.addWidget(self._build_control_box())
        side.addStretch(1)

        side_widget = QWidget()
        side_widget.setLayout(side)
        side_widget.setFixedWidth(410)
        root.addWidget(side_widget)

        self.setCentralWidget(central)

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.status.showMessage(DEFAULT_STATUS_MSG)

    def _build_status_box(self) -> QGroupBox:
        box = QGroupBox('BAĞLANTI && MOD')
        grid = QGridLayout(box)
        grid.setContentsMargins(6, 6, 6, 6)
        grid.setSpacing(3)

        self.r_link = Readout('BAĞLANTI', 'OFFLINE')
        self.r_mode = Readout('MOD', 'AUTO')
        self.r_armed = Readout('ARM', 'DISARMED')
        self.r_state = Readout('ARAÇ DURUMU', 'NO LINK')
        self.r_source = Readout('KAYNAK', '—')
        self.r_quality = Readout('KAYIP / RTT', '—')

        grid.addWidget(self.r_link, 0, 0)
        grid.addWidget(self.r_mode, 0, 1)
        grid.addWidget(self.r_armed, 0, 2)
        grid.addWidget(self.r_state, 1, 0, 1, 2)
        grid.addWidget(self.r_source, 1, 2)
        grid.addWidget(self.r_quality, 2, 0, 1, 3)
        return box

    def _build_telemetry_box(self) -> QGroupBox:
        box = QGroupBox('ARAÇ TELEMETRİSİ')
        grid = QGridLayout(box)
        grid.setContentsMargins(6, 6, 6, 6)
        grid.setSpacing(3)

        self.r_roll = Readout('ROLL', '+0.0°')
        self.r_pitch = Readout('PITCH', '+0.0°')
        self.r_yaw = Readout('YAW (KERTERİZ)', '+0.0°')
        self.r_depth = Readout('DERİNLİK', '0.00 m')
        self.r_altitude = Readout('İRTİFA (DİP)', '0.00 m')
        self.r_volt = Readout('BATARYA', '0.0 V')
        self.r_temp = Readout('SU SICAKLIĞI', '0.0 °C')
        self.r_current = Readout('AKIM', '0.0 A')
        self.r_thrust = Readout('MOTORLAR', '—')

        grid.addWidget(self.r_roll, 0, 0)
        grid.addWidget(self.r_pitch, 0, 1)
        grid.addWidget(self.r_yaw, 0, 2)
        grid.addWidget(self.r_depth, 1, 0)
        grid.addWidget(self.r_altitude, 1, 1)
        grid.addWidget(self.r_volt, 1, 2)
        grid.addWidget(self.r_temp, 2, 0)
        grid.addWidget(self.r_current, 2, 1)
        grid.addWidget(self.r_thrust, 2, 2)
        return box

    def _build_control_box(self) -> QGroupBox:
        box = QGroupBox('GÜVENLİK && KONTROL')
        layout = QVBoxLayout(box)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(5)

        self.btn_comp_mode = QPushButton('YARIŞMA MODU: KAPALI (Test Araçları Açık)')
        self.btn_comp_mode.setObjectName('compMode')
        self.btn_comp_mode.setCheckable(True)
        self.btn_comp_mode.setMinimumHeight(32)
        self.btn_comp_mode.clicked.connect(self._set_competition_mode)
        layout.addWidget(self.btn_comp_mode)

        row = QHBoxLayout()
        self.btn_mode = QPushButton(f'MANUEL MODA GEÇ{self._badge("toggle_mode")}')
        self.btn_mode.setMinimumHeight(34)
        self.btn_mode.clicked.connect(self._toggle_mode)
        row.addWidget(self.btn_mode)

        self.btn_arm = QPushButton(f'ARM{self._badge("arm")}')
        self.btn_arm.setMinimumHeight(34)
        self.btn_arm.clicked.connect(self._toggle_arm)
        row.addWidget(self.btn_arm)
        layout.addLayout(row)

        self.btn_estop = QPushButton(f'ACİL DURDUR  [{self._estop_badge()}]')
        self.btn_estop.setObjectName('estop')
        self.btn_estop.setMinimumHeight(46)
        self.btn_estop.clicked.connect(self._toggle_estop)
        layout.addWidget(self.btn_estop)

        utility = QHBoxLayout()
        self.btn_refresh = QPushButton('↻  YENİLE  [F5]')
        self.btn_refresh.setObjectName('utility')
        self.btn_refresh.setMinimumHeight(28)
        self.btn_refresh.setToolTip('Pencereyi yenile ve kamera alıcısını yeniden başlat.')
        self.btn_refresh.clicked.connect(self._refresh_window)
        utility.addWidget(self.btn_refresh)

        self.btn_manual = QPushButton('?  KILAVUZ  [F1]')
        self.btn_manual.setObjectName('utility')
        self.btn_manual.setMinimumHeight(28)
        self.btn_manual.setToolTip('Saha kılavuzunu tarayıcıda aç.')
        self.btn_manual.clicked.connect(self._open_manual)
        utility.addWidget(self.btn_manual)
        layout.addLayout(utility)

        self.lbl_joystick = QLabel('Joystick: —')
        self.lbl_joystick.setObjectName('caption')
        self.lbl_joystick.setWordWrap(True)
        layout.addWidget(self.lbl_joystick)
        return box

    def _apply_style(self) -> None:
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #0f172a; color: #e2e8f0; }
            QGroupBox {
                border: 1px solid #1e293b; border-radius: 6px;
                margin-top: 9px; padding-top: 6px; font-weight: bold;
                color: #94a3b8; font-size: 11px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QLabel#caption { color: #64748b; font-size: 9px; font-weight: normal; }
            QLabel#value   { color: #e2e8f0; }
            QLabel#videoTitle {
                color: #94a3b8; font-size: 10px; font-weight: bold;
                background: #1e293b; padding: 3px; border-radius: 3px;
            }
            QWidget#videoSurface { background-color: #0b0f11; }
            QPushButton {
                background: #1e293b; color: #e2e8f0; border: 1px solid #334155;
                border-radius: 5px; padding: 5px; font-weight: bold; font-size: 11px;
            }
            QPushButton:hover:enabled { background: #334155; }
            QPushButton:disabled { color: #475569; border-color: #1e293b; }
            QPushButton#compMode {
                background: #1e293b; border-color: #475569; color: #cbd5e1;
            }
            QPushButton#compMode:checked {
                background: #064e3b; border-color: #10b981; color: #a7f3d0;
            }
            QPushButton#estop {
                background: #7f1d1d; border-color: #b91c1c; color: #fee2e2;
                font-size: 14px;
            }
            QPushButton#estop:hover { background: #991b1b; }
            QPushButton#utility {
                background: transparent; border-color: #334155;
                color: #94a3b8; font-weight: normal; font-size: 11px;
            }
            QPushButton#utility:hover { background: #1e293b; color: #e2e8f0; }
            QStatusBar { color: #94a3b8; font-size: 11px; }
        """)

    # ------------------------------------------------- competition & mission

    def _is_mission_active(self) -> bool:
        return bool(getattr(self.mission_map, '_mission_active', False))

    def _set_competition_mode(self, enabled: bool) -> None:
        self.competition_mode = bool(enabled)
        self.mission_map.set_competition_mode(self.competition_mode)
        if self.competition_mode:
            self.btn_comp_mode.setText('YARIŞMA MODU: AÇIK (Manuel & Simülasyon Kilitli)')
            if self.mode != MODE_AUTO:
                self.mode = MODE_AUTO
                self.link.send_mode(MODE_AUTO)
            self.status.showMessage(
                'Yarışma Modu AÇIK — Test araçları gizlendi, yalnızca otonom mod aktif.', 5000
            )
        else:
            self.btn_comp_mode.setText('YARIŞMA MODU: KAPALI (Test Araçları Açık)')
            self.status.showMessage(
                'Yarışma Modu KAPALI — Masaüstü/havuz test araçları görünür.', 4000
            )

    def _on_mission_start_requested(self, waypoints: dict, coord_mode: str) -> None:
        self._last_det_id = 0
        self._prev_surfaced = False
        if self.mode != MODE_AUTO:
            self.mode = MODE_AUTO
            self.link.send_mode(MODE_AUTO)
        self.link.send_mission_start(waypoints, coord_mode=coord_mode)
        mode_lbl = 'GPS' if coord_mode == 'gps' else 'Yerel Metre'
        self.status.showMessage(
            f"Otonom görev ({mode_lbl}) Jetson'a gönderildi — Kontrol hattı kilitli.", 5000
        )

    def _on_mission_cancel_requested(self) -> None:
        self.link.send_mission_cancel()
        self.status.showMessage('Görev iptal komutu gönderildi.', 4000)

    # ------------------------------------------------------------ main tick

    def _tick(self) -> None:
        js = self.joystick.poll()
        manual_locked = self.competition_mode or self._is_mission_active()

        if js['estop'] and not self.estop:
            self._set_estop(True)
        if js['clear_estop'] and self.estop:
            self._set_estop(False)

        if manual_locked:
            if self.mode != MODE_AUTO:
                self.mode = MODE_AUTO
                self.link.send_mode(MODE_AUTO)
            surge = sway = heave = yaw = 0.0
            buttons = 0
        else:
            if js['toggle_mode']:
                self._toggle_mode()
            if js['buttons'] & Button.ARM:
                self.armed = True
            elif js['buttons'] & Button.DISARM:
                self.armed = False
            surge = js['surge']
            sway = js['sway']
            heave = js['heave']
            yaw = js['yaw']
            buttons = js['buttons']

        # Otonom görev aktifken araca kontrol paketi gönderme (şartname kuralı)
        if not self._is_mission_active():
            packet = ControlPacket(
                mode=self.mode,
                armed=self.armed,
                surge=surge,
                sway=sway,
                heave=heave,
                yaw=yaw,
                rov_surge=0.0,
                rov_heave=0.0,
                rov_yaw=0.0,
                buttons=buttons,
            )
            self.link.send_control(packet)

        self._ping_divider += 1
        if self._ping_divider >= max(1, int(self.cfg['link']['send_rate_hz'])):
            self._ping_divider = 0
            self.link.send_ping()

        self._refresh(js)

    def _refresh(self, js: dict) -> None:
        tlm = self.link.telemetry
        online = self.link.connected
        manual_locked = self.competition_mode or self._is_mission_active()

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

        altitude_m = float(getattr(tlm, 'altitude', 0.0))
        self.r_roll.set(f'{tlm.roll:+.1f}°')
        self.r_pitch.set(f'{tlm.pitch:+.1f}°')
        self.r_yaw.set(f'{tlm.yaw:+.1f}°')
        self.r_depth.set(f'{tlm.depth:.2f} m')
        self.r_altitude.set(f'{altitude_m:.2f} m')
        self.r_temp.set(f'{tlm.water_temp:.1f} °C')

        voltage_colour = self.OK if tlm.voltage >= 14.0 else (
            self.WARN if tlm.voltage >= 13.0 else self.BAD)
        self.r_volt.set(f'{tlm.voltage:.1f} V',
                        voltage_colour if tlm.voltage > 0.0 else self.IDLE)
        self.r_current.set(f'{tlm.current:.1f} A')

        if tlm.thrusters:
            self.r_thrust.set(' '.join(f'{v:+.1f}' for v in tlm.thrusters[:4]))
        else:
            self.r_thrust.set('—')

        # Feed real telemetry, GPS fix, surfacing, and vision detections into MissionMapPanel
        if online:
            lat = float(getattr(tlm, 'lat', 0.0))
            lon = float(getattr(tlm, 'lon', 0.0))
            gps_fix = bool(getattr(tlm, 'gps_fix', False))
            pose_valid = bool(getattr(tlm, 'pose_valid', False))

            if gps_fix:
                self.mission_map.update_live_gps(lat, lon)

            if pose_valid:
                self.mission_map.update_live_telemetry(
                    float(tlm.x),
                    float(tlm.y),
                    float(tlm.yaw),
                    depth_m=float(tlm.depth),
                    altitude_m=altitude_m,
                )
            elif gps_fix:
                self.mission_map.update_live_telemetry_from_gps(
                    lat,
                    lon,
                    float(tlm.yaw),
                    depth_m=float(tlm.depth),
                    altitude_m=altitude_m,
                )

            surfaced = bool(getattr(tlm, 'surfaced', False))
            if surfaced and not self._prev_surfaced and self._is_mission_active():
                self.mission_map.mark_surfaced()
            self._prev_surfaced = surfaced

            det_id = int(getattr(tlm, 'det_id', 0))
            if det_id > 0 and det_id != self._last_det_id:
                self._last_det_id = det_id
                raw_bbox = getattr(tlm, 'det_bbox', [])
                bbox = (
                    (int(raw_bbox[0]), int(raw_bbox[1]), int(raw_bbox[2]), int(raw_bbox[3]))
                    if len(raw_bbox) >= 4
                    else None
                )
                self.mission_map.register_detection(
                    label=str(getattr(tlm, 'det_label', '') or 'Hedef Obje'),
                    confidence=float(getattr(tlm, 'det_conf', 0.0)),
                    x=float(getattr(tlm, 'det_x', tlm.x)),
                    y=float(getattr(tlm, 'det_y', tlm.y)),
                    bbox=bbox,
                )

        mode_badge = self._badge('toggle_mode')
        self.btn_mode.setEnabled(not manual_locked)
        self.btn_mode.setText(
            f'OTONOM MODA GEÇ{mode_badge}' if self.mode == MODE_MANUAL
            else f'MANUEL MODA GEÇ{mode_badge}'
        )
        self.btn_arm.setText(
            f'DISARM{self._badge("disarm")}' if self.armed
            else f'ARM{self._badge("arm")}'
        )
        self.btn_estop.setText(
            f'ACİL DURDURU KALDIR{self._badge("clear_estop")}' if self.estop
            else f'ACİL DURDUR  [{self._estop_badge()}]'
        )

        if js['connected']:
            held = js['buttons'] & Button.DEADMAN
            deadman = 'BASILI' if held else 'serbest'
            label = self.cfg['joystick'].get('labels', {}).get('deadman', 'dead-man')
            self.lbl_joystick.setText(
                f'Joystick: {self.joystick.name} · {label} {deadman}'
            )
        else:
            self.lbl_joystick.setText(
                f'Joystick: {self.joystick.error or "bağlı değil"}'
            )

    # ------------------------------------------------------------- actions

    def _toggle_mode(self) -> None:
        if self.competition_mode or self._is_mission_active():
            self.status.showMessage(
                'Yarışma modunda veya aktif görevde manuel moda geçilemez.', 3000
            )
            return
        self.mode = MODE_MANUAL if self.mode == MODE_AUTO else MODE_AUTO
        self.link.send_mode(self.mode)
        self.status.showMessage(f'Mod → {MODE_NAMES[self.mode]}', 3000)

    def _toggle_arm(self) -> None:
        self.armed = not self.armed
        self.status.showMessage(
            'ARM komutu gönderildi' if self.armed else 'DISARM komutu gönderildi', 3000
        )

    def _toggle_estop(self) -> None:
        self._set_estop(not self.estop)

    def _set_estop(self, latched: bool) -> None:
        self.estop = latched
        self.link.send_estop(latched)
        if latched:
            self.armed = False
            if self._is_mission_active():
                self.mission_map._on_cancel_mission()
            self.status.showMessage('ACİL DURDUR (E-STOP) GÖNDERİLDİ', 0)
        else:
            self.status.showMessage('Acil durdurma kaldırıldı.', 3000)

    def _refresh_window(self) -> None:
        for widget in self.findChildren(QWidget):
            widget.update()
        self.update()
        self.auv_video.restart()
        self.mission_map.refresh()
        QApplication.processEvents()
        self.status.showMessage('Pencere yenilendi · kamera alıcısı yeniden başlatılıyor…', 4000)
        self.setFocus()

    def _open_manual(self) -> None:
        manual = os.path.normpath(os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            '..', '..', 'docs', 'manual.html'))

        if not os.path.isfile(manual):
            QMessageBox.warning(
                self, 'Kılavuz bulunamadı',
                f'Beklenen kılavuz yolu:\n\n{manual}\n\n'
                'docs/manual.html dosyasının projede mevcut olduğunu kontrol edin.')
            self.setFocus()
            return

        try:
            opened = webbrowser.open(f'file://{manual}')
        except Exception as exc:  # noqa: BLE001
            opened = False
            self.status.showMessage(f'Kılavuz açılamadı: {exc}', 6000)

        if opened:
            self.status.showMessage('Saha kılavuzu tarayıcıda açıldı.', 4000)
        else:
            QMessageBox.information(
                self, 'Kılavuzu aç',
                f'Tarayıcı başlatılamadı. Dosyayı elle açın:\n\n{manual}')

        self.setFocus()

    # -------------------------------------------------------------- events

    def keyPressEvent(self, event):  # noqa: N802
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key_Space:
            self._toggle_estop()
            return
        super().keyPressEvent(event)

    def closeEvent(self, event):  # noqa: N802
        self._tx_timer.stop()
        self.auv_video.stop()
        self.mission_map.stop()
        self.joystick.close()
        self.link.close()
        super().closeEvent(event)


def main() -> int:
    parser = argparse.ArgumentParser(description='HÜMA AUV — TEKNOFEST 2027 GCS')
    default_config = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config', 'gcs.yaml')
    parser.add_argument('--config', default=default_config,
                        help='path to gcs.yaml')
    parser.add_argument('--jetson-ip', default=None,
                        help='override the Jetson address from the config')
    parser.add_argument('--competition', action='store_true',
                        help='start directly in locked competition mode (no manual/test UI)')
    args = parser.parse_args()

    config = load_config(args.config if os.path.exists(args.config) else None)
    if args.jetson_ip:
        config['link']['jetson_ip'] = args.jetson_ip

    app = QApplication(sys.argv)
    window = GcsWindow(config, competition_mode=args.competition)
    window.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())