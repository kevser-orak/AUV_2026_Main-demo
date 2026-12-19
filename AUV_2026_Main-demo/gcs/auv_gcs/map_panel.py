#!/usr/bin/env python3
"""
PyQt5 2D Grid Map, Waypoints (4x4m Kare 1 & Kare 2, 4m Varis),
Mission Start/Cancel, 10:00 Mission Timer, Distance Ruler,
Zone Entry Alerts, and Object Detection Panel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from PyQt5.QtCore import QElapsedTimer, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


@dataclass
class DetectedObject:
    obj_id: int
    label: str
    confidence: float
    x: float  # meters in arena
    y: float  # meters in arena


class GridMapCanvas(QWidget):
    """2D meter-scale arena canvas with 4x4m squares, 4m arrival circle, ruler, track, and detections."""

    SQUARE_HALF_M = 2.0      # 4m x 4m square around center point
    ARRIVAL_RADIUS_M = 4.0   # 4m acceptance radius for Varis

    point_clicked = pyqtSignal(float, float)
    ruler_measured = pyqtSignal(float, float, float, float, float)

    def __init__(self, arena_size_m: float = 20.0, parent=None):
        super().__init__(parent)
        self.arena_size_m = arena_size_m
        self.min_x = -arena_size_m / 2.0
        self.max_x = arena_size_m / 2.0
        self.min_y = -arena_size_m / 2.0
        self.max_y = arena_size_m / 2.0

        self.setMinimumSize(420, 260)
        self.setObjectName('mapCanvas')

        # Waypoints: center coordinates for 'Kare 1', 'Kare 2', 'Varis'
        self.waypoints: Dict[str, Optional[Tuple[float, float]]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }

        # Vehicle state (meters, yaw in degrees)
        self.auv_x: float = -6.0
        self.auv_y: float = -6.0
        self.auv_yaw: float = 45.0
        self.trail: List[Tuple[float, float]] = [(self.auv_x, self.auv_y)]
        self.trail_locked: bool = False
        self.final_point: Optional[Tuple[float, float]] = None

        # Distance ruler state
        self.ruler_active: bool = False
        self.ruler_points: List[Tuple[float, float]] = []
        self.last_distance_m: Optional[float] = None

        # Detected objects
        self.detections: List[DetectedObject] = []
        self.selected_detection_id: Optional[int] = None

    # --- Coordinate helpers ---

    def _plot_rect(self):
        pad = 28
        w = max(10, self.width() - 2 * pad)
        h = max(10, self.height() - 2 * pad)
        side = min(w, h)
        left = (self.width() - side) / 2.0
        top = (self.height() - side) / 2.0
        return left, top, side

    def world_to_screen(self, x: float, y: float) -> QPointF:
        left, top, side = self._plot_rect()
        nx = (x - self.min_x) / (self.max_x - self.min_x)
        ny = (y - self.min_y) / (self.max_y - self.min_y)
        sx = left + nx * side
        sy = top + (1.0 - ny) * side
        return QPointF(sx, sy)

    def screen_to_world(self, sx: float, sy: float) -> Optional[Tuple[float, float]]:
        left, top, side = self._plot_rect()
        if side <= 0:
            return None
        nx = (sx - left) / side
        ny = 1.0 - (sy - top) / side
        if not (0.0 <= nx <= 1.0 and 0.0 <= ny <= 1.0):
            return None
        wx = self.min_x + nx * (self.max_x - self.min_x)
        wy = self.min_y + ny * (self.max_y - self.min_y)
        return (round(wx, 2), round(wy, 2))

    # --- State updates ---

    def set_waypoint(self, name: str, x: float, y: float) -> None:
        if name in self.waypoints:
            self.waypoints[name] = (x, y)
            self.update()

    def clear_waypoints(self) -> None:
        for k in self.waypoints:
            self.waypoints[k] = None
        self.update()

    def set_ruler_enabled(self, enabled: bool) -> None:
        self.ruler_active = enabled
        self.ruler_points.clear()
        self.update()

    def clear_trail(self) -> None:
        self.trail_locked = False
        self.final_point = None
        self.trail = [(self.auv_x, self.auv_y)]
        self.update()

    def lock_final_point(self) -> None:
        """Freeze trail at the arrival point and highlight the final point."""
        self.trail_locked = True
        self.final_point = (self.auv_x, self.auv_y)
        if not self.trail or self.trail[-1] != self.final_point:
            self.trail.append(self.final_point)
        self.update()

    def unlock_trail(self) -> None:
        self.trail_locked = False
        self.final_point = None
        self.update()

    def update_auv_pose(self, x: float, y: float, yaw_deg: float) -> None:
        self.auv_x = x
        self.auv_y = y
        self.auv_yaw = yaw_deg
        if not self.trail_locked:
            if not self.trail:
                self.trail.append((x, y))
            else:
                last_x, last_y = self.trail[-1]
                if math.hypot(x - last_x, y - last_y) >= 0.15:
                    self.trail.append((x, y))
                    if len(self.trail) > 600:
                        self.trail.pop(0)
        self.update()

    def set_detections(
        self, items: List[DetectedObject], selected_id: Optional[int] = None
    ) -> None:
        self.detections = items
        self.selected_detection_id = selected_id
        self.update()

    # --- Mouse events ---

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() != Qt.LeftButton:
            return
        world = self.screen_to_world(event.pos().x(), event.pos().y())
        if world is None:
            return
        wx, wy = world

        if self.ruler_active:
            if len(self.ruler_points) >= 2:
                self.ruler_points.clear()
            self.ruler_points.append((wx, wy))
            if len(self.ruler_points) == 2:
                (x1, y1), (x2, y2) = self.ruler_points
                dist = math.hypot(x2 - x1, y2 - y1)
                self.last_distance_m = dist
                self.ruler_measured.emit(x1, y1, x2, y2, dist)
            self.update()
        else:
            self.point_clicked.emit(wx, wy)

    # --- Painting ---

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        left, top, side = self._plot_rect()
        plot_rect = QRectF(left, top, side, side)

        painter.fillRect(self.rect(), QColor('#0b1120'))
        painter.fillRect(plot_rect, QColor('#0f172a'))

        # Grid lines (2m step)
        step_m = 2.0
        painter.setFont(QFont('Sans', 8))
        x_val = math.ceil(self.min_x / step_m) * step_m
        while x_val <= self.max_x + 1e-6:
            p1 = self.world_to_screen(x_val, self.min_y)
            p2 = self.world_to_screen(x_val, self.max_y)
            is_axis = abs(x_val) < 1e-6
            painter.setPen(QPen(QColor('#334155' if is_axis else '#1e293b'), 1.2 if is_axis else 0.8))
            painter.drawLine(p1, p2)
            painter.setPen(QColor('#64748b'))
            painter.drawText(int(p1.x()) - 10, int(top + side + 14), f'{x_val:.0f}m')
            x_val += step_m

        y_val = math.ceil(self.min_y / step_m) * step_m
        while y_val <= self.max_y + 1e-6:
            p1 = self.world_to_screen(self.min_x, y_val)
            p2 = self.world_to_screen(self.max_x, y_val)
            is_axis = abs(y_val) < 1e-6
            painter.setPen(QPen(QColor('#334155' if is_axis else '#1e293b'), 1.2 if is_axis else 0.8))
            painter.drawLine(p1, p2)
            painter.setPen(QColor('#64748b'))
            painter.drawText(4, int(p1.y()) + 4, f'{y_val:.0f}m')
            y_val += step_m

        # Clip zones & trail to plot area
        painter.save()
        painter.setClipRect(plot_rect)

        ordered_names = ['Kare 1', 'Kare 2', 'Varis']
        wp_colors = {
            'Kare 1': QColor('#fbbf24'),
            'Kare 2': QColor('#a78bfa'),
            'Varis': QColor('#34d399'),
        }
        px_per_m = side / (self.max_x - self.min_x)

        # Draw 4x4m squares (Kare 1 & Kare 2) and 4m radius circle (Varis)
        for name in ordered_names:
            pt = self.waypoints[name]
            if pt is None:
                continue
            wx, wy = pt
            sp = self.world_to_screen(wx, wy)
            col = wp_colors[name]

            if name in ('Kare 1', 'Kare 2'):
                h = self.SQUARE_HALF_M
                tl = self.world_to_screen(wx - h, wy + h)
                br = self.world_to_screen(wx + h, wy - h)
                sq_rect = QRectF(tl, br)

                # 4x4m shaded area + dashed border
                painter.setPen(QPen(col, 1.6, Qt.DashLine))
                painter.setBrush(QColor(col.red(), col.green(), col.blue(), 28))
                painter.drawRect(sq_rect)

                # Corner buoys (4 corners)
                painter.setPen(QPen(QColor('#0f172a'), 1.0))
                painter.setBrush(QColor('#f97316'))
                for cx, cy in (
                    (wx - h, wy + h),
                    (wx + h, wy + h),
                    (wx + h, wy - h),
                    (wx - h, wy - h),
                ):
                    painter.drawEllipse(self.world_to_screen(cx, cy), 3.5, 3.5)

                # Center point crosshair + dot
                painter.setPen(QPen(col, 1.2))
                painter.drawLine(QPointF(sp.x() - 6, sp.y()), QPointF(sp.x() + 6, sp.y()))
                painter.drawLine(QPointF(sp.x(), sp.y() - 6), QPointF(sp.x(), sp.y() + 6))
                painter.setPen(QPen(QColor('#0f172a'), 1.2))
                painter.setBrush(col)
                painter.drawEllipse(sp, 4.0, 4.0)
            else:
                # Varis: 4m acceptance radius circle
                radius_px = self.ARRIVAL_RADIUS_M * px_per_m
                painter.setPen(QPen(col, 1.6, Qt.DashLine))
                painter.setBrush(QColor(col.red(), col.green(), col.blue(), 22))
                painter.drawEllipse(sp, radius_px, radius_px)

                painter.setPen(QPen(QColor('#0f172a'), 1.5))
                painter.setBrush(col)
                painter.drawEllipse(sp, 5.5, 5.5)

        # Planned route connecting Kare 1 -> Kare 2 -> Varis
        route_pts = [
            self.world_to_screen(*self.waypoints[n])
            for n in ordered_names
            if self.waypoints[n] is not None
        ]
        if len(route_pts) >= 2:
            painter.setPen(QPen(QColor('#38bdf8'), 1.8, Qt.DashLine))
            for i in range(len(route_pts) - 1):
                painter.drawLine(route_pts[i], route_pts[i + 1])

        # Live trail
        if len(self.trail) >= 2:
            painter.setPen(QPen(QColor('#22d3ee'), 2.0))
            for i in range(len(self.trail) - 1):
                p1 = self.world_to_screen(*self.trail[i])
                p2 = self.world_to_screen(*self.trail[i + 1])
                painter.drawLine(p1, p2)

        # Locked final arrival point marker
        if self.final_point is not None:
            fsp = self.world_to_screen(*self.final_point)
            painter.setPen(QPen(QColor('#facc15'), 2.2))
            painter.setBrush(QColor('#ef4444'))
            painter.drawEllipse(fsp, 7.0, 7.0)

        painter.restore()

        # Plot border
        painter.setPen(QPen(QColor('#475569'), 1.5))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(plot_rect)

        # Waypoint labels (drawn above clip so text is always readable)
        for name in ordered_names:
            pt = self.waypoints[name]
            if pt is None:
                continue
            wx, wy = pt
            col = wp_colors[name]
            painter.setPen(col)
            if name in ('Kare 1', 'Kare 2'):
                tl = self.world_to_screen(wx - self.SQUARE_HALF_M, wy + self.SQUARE_HALF_M)
                painter.drawText(int(tl.x()) + 2, int(tl.y()) - 5, f'{name} ({wx:.1f}, {wy:.1f}) [4x4m]')
            else:
                sp = self.world_to_screen(wx, wy)
                painter.drawText(int(sp.x()) + 8, int(sp.y()) - 6, f'Varış ({wx:.1f}, {wy:.1f}) [r=4m]')

        if self.final_point is not None:
            fsp = self.world_to_screen(*self.final_point)
            painter.setPen(QColor('#fef08a'))
            painter.drawText(int(fsp.x()) + 10, int(fsp.y()) + 14, 'SON NOKTA')

        # Detected objects
        for det in self.detections:
            sp = self.world_to_screen(det.x, det.y)
            is_sel = det.obj_id == self.selected_detection_id
            col = QColor('#f43f5e') if is_sel else QColor('#fb7185')
            r = 8.0 if is_sel else 6.0

            diamond = QPolygonF([
                QPointF(sp.x(), sp.y() - r),
                QPointF(sp.x() + r, sp.y()),
                QPointF(sp.x(), sp.y() + r),
                QPointF(sp.x() - r, sp.y()),
            ])
            painter.setPen(QPen(QColor('#fff1f2'), 1.5 if is_sel else 1.0))
            painter.setBrush(col)
            painter.drawPolygon(diamond)
            painter.setPen(QColor('#fda4af'))
            painter.drawText(int(sp.x()) + 9, int(sp.y()) + 4, f'#{det.obj_id} {det.label}')

        # AUV heading triangle
        auv_sp = self.world_to_screen(self.auv_x, self.auv_y)
        rad = math.radians(self.auv_yaw)
        fx = math.cos(rad)
        fy = -math.sin(rad)
        lx = -fy
        ly = fx

        nose = QPointF(auv_sp.x() + fx * 11.0, auv_sp.y() + fy * 11.0)
        left_wing = QPointF(auv_sp.x() - fx * 7.0 + lx * 7.0, auv_sp.y() - fy * 7.0 + ly * 7.0)
        right_wing = QPointF(auv_sp.x() - fx * 7.0 - lx * 7.0, auv_sp.y() - fy * 7.0 - ly * 7.0)

        painter.setPen(QPen(QColor('#ecfdf5'), 1.5))
        painter.setBrush(QColor('#10b981'))
        painter.drawPolygon(QPolygonF([nose, left_wing, right_wing]))

        # Distance ruler overlay
        if self.ruler_points:
            for idx, (rx, ry) in enumerate(self.ruler_points):
                rsp = self.world_to_screen(rx, ry)
                painter.setPen(QPen(QColor('#facc15'), 1.5))
                painter.setBrush(QColor('#fde047'))
                painter.drawEllipse(rsp, 5.0, 5.0)
                painter.drawText(int(rsp.x()) + 7, int(rsp.y()) - 5, f'P{idx + 1}')

            if len(self.ruler_points) == 2:
                p1 = self.world_to_screen(*self.ruler_points[0])
                p2 = self.world_to_screen(*self.ruler_points[1])
                painter.setPen(QPen(QColor('#facc15'), 2.0, Qt.SolidLine))
                painter.drawLine(p1, p2)
                if self.last_distance_m is not None:
                    mid_x = (p1.x() + p2.x()) / 2.0
                    mid_y = (p1.y() + p2.y()) / 2.0
                    painter.setPen(QColor('#fef08a'))
                    painter.drawText(int(mid_x) + 6, int(mid_y) - 6, f'{self.last_distance_m:.2f} m')

        painter.end()


class MissionMapPanel(QGroupBox):
    """
    2D Grid Map + Mission Control:
    - 4x4m squares from center points (Kare 1, Kare 2) + 4m radius Varis
    - Mission Start / Cancel buttons + 10:00 mission timer
    - Idle startup (no auto-simulation, no figure-eight fallback)
    - Distance ruler, live telemetry summary, zone entry alerts, object detection area
    """

    ROUTE_ORDER = ('Kare 1', 'Kare 2', 'Varis')
    MISSION_DURATION_SEC = 600  # 10 minutes
    DT_SEC = 0.12
    SPEED_MPS = 2.0
    SIM_WAYPOINT_TOL_M = 0.35

    mission_start_requested = pyqtSignal(dict)
    mission_cancel_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__('SAHA HARİTASI (GRID), SEYİR, KARE BİLDİRİMİ && OBJE TESPİTİ', parent)
        self._sim_t = 0.0
        self._route_index = 0
        self._mission_active = False
        self._active_zone: Optional[str] = None
        self._det_counter = 0
        self._detections: List[DetectedObject] = []

        self._mission_elapsed = QElapsedTimer()
        self._elapsed_sec = 0

        self._build_ui()

        # Mission clock timer (updates 00:00 / 10:00 display)
        self._clock_timer = QTimer(self)
        self._clock_timer.timeout.connect(self._on_clock_tick)

        # Optional desktop test simulation timer (OFF by default)
        self._sim_timer = QTimer(self)
        self._sim_timer.timeout.connect(self._step_simulation)

    def _build_ui(self) -> None:
        outer_layout = QVBoxLayout(self)
        outer_layout.setSpacing(6)

        # --- Top Mission Control & Timer Bar ---
        top_bar = QHBoxLayout()
        top_bar.setSpacing(8)

        self.lbl_mission_status = QLabel('DURUM: BEKLEMEDE')
        self.lbl_mission_status.setStyleSheet(
            'background: #1e293b; color: #cbd5e1; padding: 5px 10px; '
            'border-radius: 4px; font-weight: bold; font-size: 11px;'
        )

        self.lbl_timer = QLabel('GÖREV SÜRESİ: 00:00 / 10:00')
        self.lbl_timer.setStyleSheet(
            'background: #0f172a; color: #38bdf8; border: 1px solid #334155; '
            'padding: 5px 10px; border-radius: 4px; font-weight: bold; '
            'font-family: Consolas, monospace; font-size: 12px;'
        )

        self.btn_start_mission = QPushButton('Görevi Başlat')
        self.btn_start_mission.setStyleSheet(
            'QPushButton { background: #15803d; color: #ffffff; font-weight: bold; '
            'padding: 6px 14px; border-radius: 4px; } '
            'QPushButton:hover { background: #16a34a; } '
            'QPushButton:disabled { background: #1e293b; color: #64748b; }'
        )
        self.btn_start_mission.clicked.connect(self._on_start_mission)

        self.btn_cancel_mission = QPushButton('Görevi İptal Et')
        self.btn_cancel_mission.setEnabled(False)
        self.btn_cancel_mission.setStyleSheet(
            'QPushButton { background: #b91c1c; color: #ffffff; font-weight: bold; '
            'padding: 6px 14px; border-radius: 4px; } '
            'QPushButton:hover { background: #dc2626; } '
            'QPushButton:disabled { background: #1e293b; color: #64748b; }'
        )
        self.btn_cancel_mission.clicked.connect(self._on_cancel_mission)

        top_bar.addWidget(self.lbl_mission_status)
        top_bar.addWidget(self.lbl_timer)
        top_bar.addStretch(1)
        top_bar.addWidget(self.btn_start_mission)
        top_bar.addWidget(self.btn_cancel_mission)
        outer_layout.addLayout(top_bar)

        # --- Main Content (Map Left + Info Right) ---
        main_layout = QHBoxLayout()
        main_layout.setSpacing(8)

        left_col = QVBoxLayout()
        left_col.setSpacing(4)

        self.canvas = GridMapCanvas(arena_size_m=20.0)
        self.canvas.point_clicked.connect(self._on_canvas_clicked)
        self.canvas.ruler_measured.connect(self._on_ruler_measured)
        left_col.addWidget(self.canvas, 1)

        # Waypoint input row (Kare 1 center, Kare 2 center, Varis)
        wp_row = QHBoxLayout()
        self.cmb_target = QComboBox()
        self.cmb_target.addItems(list(self.ROUTE_ORDER))

        self.spin_x = QDoubleSpinBox()
        self.spin_x.setRange(-10.0, 10.0)
        self.spin_x.setSingleStep(0.5)
        self.spin_x.setPrefix('X: ')
        self.spin_x.setSuffix(' m')

        self.spin_y = QDoubleSpinBox()
        self.spin_y.setRange(-10.0, 10.0)
        self.spin_y.setSingleStep(0.5)
        self.spin_y.setPrefix('Y: ')
        self.spin_y.setSuffix(' m')

        self.btn_add_wp = QPushButton('Ekle')
        self.btn_add_wp.clicked.connect(self._on_add_waypoint_clicked)

        self.btn_clear_wp = QPushButton('Rota Temizle')
        self.btn_clear_wp.clicked.connect(self._on_clear_waypoints)

        wp_row.addWidget(self.cmb_target)
        wp_row.addWidget(self.spin_x)
        wp_row.addWidget(self.spin_y)
        wp_row.addWidget(self.btn_add_wp)
        wp_row.addWidget(self.btn_clear_wp)
        left_col.addLayout(wp_row)

        # Ruler & desktop test mode row
        tool_row = QHBoxLayout()
        self.btn_ruler = QPushButton('Mesafe Cetveli: Kapalı')
        self.btn_ruler.setCheckable(True)
        self.btn_ruler.clicked.connect(self._on_toggle_ruler)

        self.lbl_ruler = QLabel('Mesafe: — m')
        self.lbl_ruler.setStyleSheet('color: #fde047; font-weight: bold;')

        self.btn_sim = QPushButton('Test Sim: Kapalı')
        self.btn_sim.setCheckable(True)
        self.btn_sim.setChecked(False)
        self.btn_sim.clicked.connect(self._on_toggle_sim)

        self.btn_clear_trail = QPushButton('İzi Temizle')
        self.btn_clear_trail.clicked.connect(self._on_clear_trail)

        tool_row.addWidget(self.btn_ruler)
        tool_row.addWidget(self.lbl_ruler)
        tool_row.addStretch(1)
        tool_row.addWidget(self.btn_sim)
        tool_row.addWidget(self.btn_clear_trail)
        left_col.addLayout(tool_row)

        main_layout.addLayout(left_col, 3)

        # Right column: Telemetry, Zone Entry Alert, Object Detection
        right_col = QVBoxLayout()
        right_col.setSpacing(6)

        tlm_box = QGroupBox('CANLI TELEMETRİ (SEYİR && YÖN)')
        tlm_layout = QVBoxLayout(tlm_box)
        tlm_layout.setSpacing(2)
        self.lbl_pos = QLabel('Konum: X = -6.00 m, Y = -6.00 m')
        self.lbl_heading = QLabel('Yön (Yaw/Heading): +45.0°')
        self.lbl_alt_depth = QLabel('Derinlik: 0.00 m | Dip Yüksekliği: 0.00 m')
        self.lbl_trail = QLabel('Geçen Yol İzi: 1 nokta (0.00 m)')
        for lbl in (self.lbl_pos, self.lbl_heading, self.lbl_alt_depth, self.lbl_trail):
            lbl.setStyleSheet('font-size: 11px; color: #e2e8f0;')
            tlm_layout.addWidget(lbl)
        right_col.addWidget(tlm_box)

        alert_box = QGroupBox('KARE GİRİŞ BİLDİRİMİ')
        alert_layout = QVBoxLayout(alert_box)
        self.lbl_zone_alert = QLabel('Koordinatları girip "Görevi Başlat" butonuna basın.')
        self.lbl_zone_alert.setWordWrap(True)
        self.lbl_zone_alert.setStyleSheet(
            'background: #1e293b; color: #94a3b8; padding: 6px; '
            'border-radius: 4px; font-weight: bold; font-size: 11px;'
        )
        alert_layout.addWidget(self.lbl_zone_alert)
        right_col.addWidget(alert_box)

        det_box = QGroupBox('OBJE TESPİT ALANI')
        det_layout = QVBoxLayout(det_box)
        det_layout.setSpacing(4)

        self.lst_detections = QListWidget()
        self.lst_detections.setMaximumHeight(82)
        self.lst_detections.setStyleSheet('font-size: 11px; background: #0f172a;')
        self.lst_detections.currentRowChanged.connect(self._on_detection_selected)
        det_layout.addWidget(self.lst_detections)

        btn_det = QPushButton('+ Örnek Obje Tespiti Ekle (Test)')
        btn_det.clicked.connect(self._on_add_sample_detection)
        det_layout.addWidget(btn_det)

        right_col.addWidget(det_box, 1)

        right_widget = QWidget()
        right_widget.setLayout(right_col)
        right_widget.setFixedWidth(250)
        main_layout.addWidget(right_widget)

        outer_layout.addLayout(main_layout, 1)

    # --- Helpers ---

    @staticmethod
    def _format_mmss(total_sec: int) -> str:
        total_sec = max(0, int(total_sec))
        return f'{total_sec // 60:02d}:{total_sec % 60:02d}'

    def _current_timestamp(self) -> str:
        return self._format_mmss(self._elapsed_sec)

    def _set_mission_status(self, text: str, bg: str, fg: str) -> None:
        self.lbl_mission_status.setText(text)
        self.lbl_mission_status.setStyleSheet(
            f'background: {bg}; color: {fg}; padding: 5px 10px; '
            'border-radius: 4px; font-weight: bold; font-size: 11px;'
        )

    def _set_waypoint_controls_enabled(self, enabled: bool) -> None:
        for w in (self.cmb_target, self.spin_x, self.spin_y, self.btn_add_wp, self.btn_clear_wp):
            w.setEnabled(enabled)

    def _active_route_points(self) -> List[Tuple[str, float, float]]:
        pts: List[Tuple[str, float, float]] = []
        for name in self.ROUTE_ORDER:
            coord = self.canvas.waypoints.get(name)
            if coord is not None:
                pts.append((name, coord[0], coord[1]))
        return pts

    # --- Mission Start / Cancel / Clock ---

    def _on_start_mission(self) -> None:
        route_pts = self._active_route_points()
        if not route_pts:
            self._set_zone_alert(
                'Görev başlatılamadı: Önce en az bir hedef koordinatı (Kare 1 / Kare 2 / Varış) ekleyin.',
                neutral=True,
            )
            return

        self._mission_active = True
        self._route_index = 0
        self._active_zone = None
        self._sim_t = 0.0
        self._elapsed_sec = 0

        self.canvas.unlock_trail()
        self.canvas.clear_trail()

        self._mission_elapsed.start()
        self._clock_timer.start(250)
        self._update_timer_label()

        self._set_waypoint_controls_enabled(False)
        self.btn_start_mission.setEnabled(False)
        self.btn_cancel_mission.setEnabled(True)
        self._set_mission_status('DURUM: OTONOM GÖREV AKTİF', '#065f46', '#a7f3d0')
        self._set_zone_alert('00:00 — Görev başlatıldı. Hedeflere intikal bekleniyor.', neutral=True)

        self.mission_start_requested.emit(dict(self.canvas.waypoints))

        if self.btn_sim.isChecked():
            self._sim_timer.start(int(self.DT_SEC * 1000))

    def _on_cancel_mission(self) -> None:
        if not self._mission_active:
            return
        self._mission_active = False
        self._clock_timer.stop()
        self._sim_timer.stop()

        self._set_waypoint_controls_enabled(True)
        self.btn_start_mission.setEnabled(True)
        self.btn_cancel_mission.setEnabled(False)
        self._set_mission_status('DURUM: GÖREV İPTAL EDİLDİ', '#7f1d1d', '#fecaca')
        self._set_zone_alert(
            f'{self._current_timestamp()} — Görev operatör/hakem tarafından iptal edildi.',
            neutral=True,
        )
        self.mission_cancel_requested.emit()

    def _finish_mission(self, reason: str) -> None:
        self._mission_active = False
        self._clock_timer.stop()
        self._sim_timer.stop()
        self.canvas.lock_final_point()

        self._set_waypoint_controls_enabled(True)
        self.btn_start_mission.setEnabled(True)
        self.btn_cancel_mission.setEnabled(False)
        self._set_mission_status('DURUM: GÖREV TAMAMLANDI', '#1e3a8a', '#bfdbfe')
        self._set_zone_alert(f'{self._current_timestamp()} — {reason}', neutral=False)

    def _on_clock_tick(self) -> None:
        if not self._mission_active:
            return
        self._elapsed_sec = int(self._mission_elapsed.elapsed() // 1000)
        if self._elapsed_sec >= self.MISSION_DURATION_SEC:
            self._elapsed_sec = self.MISSION_DURATION_SEC
            self._update_timer_label()
            self._finish_mission('10:00 görev süresi doldu! Son iz noktası kilitlendi.')
            return
        self._update_timer_label()

    def _update_timer_label(self) -> None:
        cur = self._format_mmss(self._elapsed_sec)
        tot = self._format_mmss(self.MISSION_DURATION_SEC)
        self.lbl_timer.setText(f'GÖREV SÜRESİ: {cur} / {tot}')
        if self._elapsed_sec >= self.MISSION_DURATION_SEC - 60:
            color = '#f87171'
        elif self._mission_active:
            color = '#4ade80'
        else:
            color = '#38bdf8'
        self.lbl_timer.setStyleSheet(
            f'background: #0f172a; color: {color}; border: 1px solid #334155; '
            'padding: 5px 10px; border-radius: 4px; font-weight: bold; '
            'font-family: Consolas, monospace; font-size: 12px;'
        )

    # --- Public hook for real telemetry ---

    def update_live_telemetry(
        self, x: float, y: float, yaw_deg: float, depth_m: float = 0.0, altitude_m: float = 0.0
    ) -> None:
        """Feed real AUV telemetry here; automatically stops desktop test simulation."""
        if self._sim_timer.isActive():
            self._sim_timer.stop()
            self.btn_sim.setChecked(False)
            self.btn_sim.setText('Test Sim: Kapalı')
        self.canvas.update_auv_pose(x, y, yaw_deg)
        self._update_telemetry_labels(depth_m=depth_m, altitude_m=altitude_m)
        if self._mission_active:
            self._check_zone_entry(x, y)

    # --- UI Handlers ---

    def _on_canvas_clicked(self, wx: float, wy: float) -> None:
        if self._mission_active:
            return
        target = self.cmb_target.currentText()
        self.spin_x.setValue(wx)
        self.spin_y.setValue(wy)
        self.canvas.set_waypoint(target, wx, wy)
        self._advance_target_combo()

    def _on_add_waypoint_clicked(self) -> None:
        if self._mission_active:
            return
        target = self.cmb_target.currentText()
        wx = float(self.spin_x.value())
        wy = float(self.spin_y.value())
        self.canvas.set_waypoint(target, wx, wy)
        self._advance_target_combo()

    def _advance_target_combo(self) -> None:
        idx = self.cmb_target.currentIndex()
        if idx + 1 < self.cmb_target.count():
            self.cmb_target.setCurrentIndex(idx + 1)

    def _on_clear_waypoints(self) -> None:
        if self._mission_active:
            return
        self.canvas.clear_waypoints()
        self.cmb_target.setCurrentIndex(0)
        self._active_zone = None
        self._set_zone_alert('Rota temizlendi. Kare 1 / Kare 2 / Varış koordinatı bekleniyor.', neutral=True)

    def _on_toggle_ruler(self, checked: bool) -> None:
        self.canvas.set_ruler_enabled(checked)
        if checked:
            self.btn_ruler.setText('Mesafe Cetveli: Açık (2 Nokta Seç)')
            self.lbl_ruler.setText('Mesafe: 1. noktayı tıkla...')
        else:
            self.btn_ruler.setText('Mesafe Cetveli: Kapalı')

    def _on_ruler_measured(self, x1: float, y1: float, x2: float, y2: float, dist: float) -> None:
        self.lbl_ruler.setText(f'Mesafe: {dist:.2f} m')

    def _on_toggle_sim(self, checked: bool) -> None:
        if checked:
            self.btn_sim.setText('Test Sim: Açık')
            if self._mission_active:
                self._sim_timer.start(int(self.DT_SEC * 1000))
        else:
            self.btn_sim.setText('Test Sim: Kapalı')
            self._sim_timer.stop()

    def _on_clear_trail(self) -> None:
        self.canvas.clear_trail()
        self._update_telemetry_labels(depth_m=0.0, altitude_m=0.0)

    def _refresh_detection_list(self) -> None:
        self.lst_detections.clear()
        for det in self._detections:
            self.lst_detections.addItem(
                f'#{det.obj_id} {det.label} ({det.confidence*100:.0f}%) @ ({det.x:.1f}, {det.y:.1f})m'
            )
        sel_id = self._detections[0].obj_id if self._detections else None
        if self._detections and self.lst_detections.currentRow() < 0:
            self.lst_detections.setCurrentRow(0)
        self.canvas.set_detections(self._detections, sel_id)

    def _on_detection_selected(self, row: int) -> None:
        if 0 <= row < len(self._detections):
            sel = self._detections[row]
            self.canvas.set_detections(self._detections, sel.obj_id)
        else:
            self.canvas.set_detections(self._detections, None)

    def _on_add_sample_detection(self) -> None:
        self._det_counter += 1
        angle = self._det_counter * 1.15
        nx = round(5.5 * math.cos(angle), 1)
        ny = round(5.5 * math.sin(angle), 1)
        labels = ['Hedef Obje', 'Şamandıra', 'Boru / Pipe']
        lbl = labels[(self._det_counter - 1) % len(labels)]
        self._detections.append(
            DetectedObject(self._det_counter, lbl, 0.89, nx, ny)
        )
        self._refresh_detection_list()
        self.lst_detections.setCurrentRow(len(self._detections) - 1)

    def _set_zone_alert(self, text: str, neutral: bool = False) -> None:
        self.lbl_zone_alert.setText(text)
        if neutral:
            self.lbl_zone_alert.setStyleSheet(
                'background: #1e293b; color: #94a3b8; padding: 6px; '
                'border-radius: 4px; font-weight: bold; font-size: 11px;'
            )
        else:
            self.lbl_zone_alert.setStyleSheet(
                'background: #064e3b; border: 1px solid #10b981; color: #a7f3d0; '
                'padding: 6px; border-radius: 4px; font-weight: bold; font-size: 11px;'
            )

    def _is_inside_zone(self, name: str, x: float, y: float, wx: float, wy: float) -> bool:
        if name in ('Kare 1', 'Kare 2'):
            h = GridMapCanvas.SQUARE_HALF_M
            return abs(x - wx) <= h and abs(y - wy) <= h
        return math.hypot(x - wx, y - wy) <= GridMapCanvas.ARRIVAL_RADIUS_M

    def _check_zone_entry(self, x: float, y: float) -> None:
        entered_now: Optional[str] = None
        for name in self.ROUTE_ORDER:
            pt = self.canvas.waypoints.get(name)
            if pt is not None and self._is_inside_zone(name, x, y, pt[0], pt[1]):
                entered_now = name
                break

        ts = self._current_timestamp()
        if entered_now and entered_now != self._active_zone:
            self._active_zone = entered_now
            self._set_zone_alert(
                f'{ts} — GİRİŞ YAPILDI: {entered_now} bölgesine girildi! ({x:.1f}m, {y:.1f}m)',
                neutral=False,
            )
        elif not entered_now and self._active_zone is not None:
            prev = self._active_zone
            self._active_zone = None
            self._set_zone_alert(f'{ts} — {prev} bölgesinden çıkıldı. Seyir sürüyor.', neutral=True)

    def _trail_length_m(self) -> float:
        pts = self.canvas.trail
        total = 0.0
        for i in range(len(pts) - 1):
            total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        return total

    def _update_telemetry_labels(self, depth_m: float, altitude_m: float) -> None:
        x = self.canvas.auv_x
        y = self.canvas.auv_y
        yaw = self.canvas.auv_yaw
        n_pts = len(self.canvas.trail)
        dist_m = self._trail_length_m()

        self.lbl_pos.setText(f'Konum: X = {x:+.2f} m, Y = {y:+.2f} m')
        self.lbl_heading.setText(f'Yön (Yaw/Heading): {yaw:+.1f}°')
        self.lbl_alt_depth.setText(f'Derinlik: {depth_m:.2f} m | Dip Yüksekliği: {altitude_m:.2f} m')
        self.lbl_trail.setText(f'Geçen Yol İzi: {n_pts} nokta ({dist_m:.2f} m)')

    def _step_simulation(self) -> None:
        if not self._mission_active:
            self._sim_timer.stop()
            return

        route_pts = self._active_route_points()
        if not route_pts:
            self._sim_timer.stop()
            return

        self._sim_t += self.DT_SEC
        depth_m = 1.25 + 0.20 * math.sin(self._sim_t * 0.5)
        altitude_m = max(0.30, 3.00 - depth_m)

        x = self.canvas.auv_x
        y = self.canvas.auv_y
        yaw_deg = self.canvas.auv_yaw

        if self._route_index >= len(route_pts):
            self._route_index = len(route_pts) - 1
        target_name, tx, ty = route_pts[self._route_index]

        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        if dist > 1e-4:
            yaw_deg = math.degrees(math.atan2(dy, dx))

        step_dist = self.SPEED_MPS * self.DT_SEC
        if dist <= max(step_dist, self.SIM_WAYPOINT_TOL_M):
            x, y = tx, ty
            self.canvas.update_auv_pose(x, y, yaw_deg)
            self._update_telemetry_labels(depth_m=depth_m, altitude_m=altitude_m)
            self._check_zone_entry(x, y)

            if self._route_index + 1 < len(route_pts):
                self._route_index += 1
            else:
                self._finish_mission(
                    f'{target_name} hedefine ulaşıldı! Son iz noktası kilitlendi.'
                )
            return

        x += (dx / dist) * step_dist
        y += (dy / dist) * step_dist
        self.canvas.update_auv_pose(x, y, yaw_deg)
        self._update_telemetry_labels(depth_m=depth_m, altitude_m=altitude_m)
        self._check_zone_entry(x, y)

    def refresh(self) -> None:
        self.canvas.update()
        self.update()

    def stop(self) -> None:
        self._clock_timer.stop()
        self._sim_timer.stop()