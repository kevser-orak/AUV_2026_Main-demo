#!/usr/bin/env python3
"""
PyQt5 2D Grid Map, Waypoints (Kare 1, Kare 2, Varis), Distance Ruler,
Simulated Live Track, Zone Entry Alerts, and Object Detection Panel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from PyQt5.QtCore import QPointF, Qt, QTimer, pyqtSignal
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
    """2D meter-scale arena canvas with waypoints, ruler, live track, and detections."""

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

        # Waypoints: 'Kare 1', 'Kare 2', 'Varis'
        self.waypoints: Dict[str, Optional[Tuple[float, float]]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }

        # Live vehicle state (meters, yaw in degrees)
        self.auv_x: float = -6.0
        self.auv_y: float = -5.0
        self.auv_yaw: float = 25.0
        self.trail: List[Tuple[float, float]] = [(self.auv_x, self.auv_y)]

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
        self.trail = [(self.auv_x, self.auv_y)]
        self.update()

    def update_auv_pose(self, x: float, y: float, yaw_deg: float) -> None:
        self.auv_x = x
        self.auv_y = y
        self.auv_yaw = yaw_deg
        if not self.trail:
            self.trail.append((x, y))
        else:
            last_x, last_y = self.trail[-1]
            if math.hypot(x - last_x, y - last_y) >= 0.15:
                self.trail.append((x, y))
                if len(self.trail) > 400:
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

        painter.fillRect(self.rect(), QColor('#0b1120'))
        painter.fillRect(int(left), int(top), int(side), int(side), QColor('#0f172a'))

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

        painter.setPen(QPen(QColor('#475569'), 1.5))
        painter.drawRect(int(left), int(top), int(side), int(side))

        # Route connecting Kare 1 -> Kare 2 -> Varis
        ordered_names = ['Kare 1', 'Kare 2', 'Varis']
        route_pts = [
            self.world_to_screen(*self.waypoints[n])
            for n in ordered_names
            if self.waypoints[n] is not None
        ]
        if len(route_pts) >= 2:
            painter.setPen(QPen(QColor('#38bdf8'), 2.0, Qt.DashLine))
            for i in range(len(route_pts) - 1):
                painter.drawLine(route_pts[i], route_pts[i + 1])

        # Waypoint markers + zone radius (1.5 m)
        wp_colors = {
            'Kare 1': QColor('#fbbf24'),
            'Kare 2': QColor('#a78bfa'),
            'Varis': QColor('#34d399'),
        }
        zone_radius_m = 1.5
        px_per_m = side / (self.max_x - self.min_x)
        zone_px = zone_radius_m * px_per_m

        for name in ordered_names:
            pt = self.waypoints[name]
            if pt is None:
                continue
            wx, wy = pt
            sp = self.world_to_screen(wx, wy)
            col = wp_colors[name]

            painter.setPen(QPen(col, 1.0, Qt.DotLine))
            painter.setBrush(QColor(col.red(), col.green(), col.blue(), 25))
            painter.drawEllipse(sp, zone_px, zone_px)

            painter.setPen(QPen(QColor('#0f172a'), 1.5))
            painter.setBrush(col)
            painter.drawEllipse(sp, 6.0, 6.0)

            painter.setPen(col)
            painter.drawText(int(sp.x()) + 8, int(sp.y()) - 6, f'{name} ({wx:.1f}, {wy:.1f})')

        # Live trail
        if len(self.trail) >= 2:
            painter.setPen(QPen(QColor('#22d3ee'), 2.0))
            for i in range(len(self.trail) - 1):
                p1 = self.world_to_screen(*self.trail[i])
                p2 = self.world_to_screen(*self.trail[i + 1])
                painter.drawLine(p1, p2)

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
    Replaces the Mini ROV pane with:
    - Interactive 2D Grid Map (waypoints: Kare 1, Kare 2, Varis; meter ruler; live simulated track)
    - Live Telemetry summary (position, trail count/length, altitude/depth, yaw/heading)
    - Zone Entry Alert box (Kare 1 / Kare 2 / Varis)
    - Object Detection area (list + map marker)
    """

    ROUTE_ORDER = ('Kare 1', 'Kare 2', 'Varis')
    DT_SEC = 0.12
    SPEED_MPS = 2.2
    ARRIVAL_RADIUS_M = 0.6

    def __init__(self, parent=None):
        super().__init__('SAHA HARİTASI (GRID), SEYİR, KARE BİLDİRİMİ & OBJE TESPİTİ', parent)
        self._sim_t = 0.0
        self._route_index = 0
        self._route_finished = False
        self._active_zone: Optional[str] = None
        self._zone_radius_m = 1.5
        self._det_counter = 0

        self._init_detections()
        self._build_ui()

        self._sim_timer = QTimer(self)
        self._sim_timer.timeout.connect(self._step_simulation)
        self._sim_timer.start(int(self.DT_SEC * 1000))

    def _init_detections(self) -> None:
        self._detections: List[DetectedObject] = [
            DetectedObject(1, 'Boru / Pipe', 0.92, 3.5, 2.0),
            DetectedObject(2, 'Kapı / Gate', 0.87, -2.0, 4.5),
        ]
        self._det_counter = 2

    def _build_ui(self) -> None:
        main_layout = QHBoxLayout(self)
        main_layout.setSpacing(8)

        # Left: Grid map + waypoint/ruler/sim controls
        left_col = QVBoxLayout()
        left_col.setSpacing(4)

        self.canvas = GridMapCanvas(arena_size_m=20.0)
        self.canvas.point_clicked.connect(self._on_canvas_clicked)
        self.canvas.ruler_measured.connect(self._on_ruler_measured)
        left_col.addWidget(self.canvas, 1)

        # Waypoint input row (Kare 1, Kare 2, Varis)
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

        # Ruler & simulation row
        tool_row = QHBoxLayout()
        self.btn_ruler = QPushButton('Mesafe Cetveli: Kapalı')
        self.btn_ruler.setCheckable(True)
        self.btn_ruler.clicked.connect(self._on_toggle_ruler)

        self.lbl_ruler = QLabel('Mesafe: — m')
        self.lbl_ruler.setStyleSheet('color: #fde047; font-weight: bold;')

        self.btn_sim = QPushButton('Simülasyon: Açık')
        self.btn_sim.setCheckable(True)
        self.btn_sim.setChecked(True)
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

        # Right: Live Telemetry, Zone Entry Alert Box, Object Detection Area
        right_col = QVBoxLayout()
        right_col.setSpacing(6)

        tlm_box = QGroupBox('CANLI TELEMETRİ (SEYİR & YÖN)')
        tlm_layout = QVBoxLayout(tlm_box)
        tlm_layout.setSpacing(2)
        self.lbl_pos = QLabel('Konum: X = -6.00 m, Y = -5.00 m')
        self.lbl_heading = QLabel('Yön (Yaw/Heading): +25.0°')
        self.lbl_alt_depth = QLabel('Derinlik: 1.20 m | Dip Yüksekliği: 1.80 m')
        self.lbl_trail = QLabel('Geçen Yol İzi: 1 nokta (0.00 m)')
        for lbl in (self.lbl_pos, self.lbl_heading, self.lbl_alt_depth, self.lbl_trail):
            lbl.setStyleSheet('font-size: 11px; color: #e2e8f0;')
            tlm_layout.addWidget(lbl)
        right_col.addWidget(tlm_box)

        alert_box = QGroupBox('KARE GİRİŞ BİLDİRİMİ')
        alert_layout = QVBoxLayout(alert_box)
        self.lbl_zone_alert = QLabel('Henüz Kare 1 / Kare 2 / Varış bölgesine girilmedi.')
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

        btn_det = QPushButton('+ Örnek Obje Tespiti Ekle')
        btn_det.clicked.connect(self._on_add_sample_detection)
        det_layout.addWidget(btn_det)

        right_col.addWidget(det_box, 1)

        right_widget = QWidget()
        right_widget.setLayout(right_col)
        right_widget.setFixedWidth(250)
        main_layout.addWidget(right_widget)

        self._refresh_detection_list()

    # --- Route helpers ---

    def _active_route_points(self) -> List[Tuple[str, float, float]]:
        pts: List[Tuple[str, float, float]] = []
        for name in self.ROUTE_ORDER:
            coord = self.canvas.waypoints.get(name)
            if coord is not None:
                pts.append((name, coord[0], coord[1]))
        return pts

    def _reset_route_progress(self) -> None:
        self._route_index = 0
        self._route_finished = False

    # --- Handlers ---

    def _on_canvas_clicked(self, wx: float, wy: float) -> None:
        target = self.cmb_target.currentText()
        self.spin_x.setValue(wx)
        self.spin_y.setValue(wy)
        self.canvas.set_waypoint(target, wx, wy)
        self._reset_route_progress()
        self._advance_target_combo()

    def _on_add_waypoint_clicked(self) -> None:
        target = self.cmb_target.currentText()
        wx = float(self.spin_x.value())
        wy = float(self.spin_y.value())
        self.canvas.set_waypoint(target, wx, wy)
        self._reset_route_progress()
        self._advance_target_combo()

    def _advance_target_combo(self) -> None:
        idx = self.cmb_target.currentIndex()
        if idx + 1 < self.cmb_target.count():
            self.cmb_target.setCurrentIndex(idx + 1)

    def _on_clear_waypoints(self) -> None:
        self.canvas.clear_waypoints()
        self.cmb_target.setCurrentIndex(0)
        self._reset_route_progress()
        self._active_zone = None
        self._set_zone_alert('Rota temizlendi. Kare 1 / Kare 2 / Varış bekleniyor.', neutral=True)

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
            self.btn_sim.setText('Simülasyon: Açık')
            self._sim_timer.start(int(self.DT_SEC * 1000))
        else:
            self.btn_sim.setText('Simülasyon: Durdu')
            self._sim_timer.stop()

    def _on_clear_trail(self) -> None:
        self.canvas.clear_trail()
        self._update_telemetry_labels(depth_m=1.2, altitude_m=1.8)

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
        nx = round(6.5 * math.cos(angle), 1)
        ny = round(6.5 * math.sin(angle), 1)
        labels = ['Boru / Pipe', 'Hedef / Target', 'Şamandıra / Buoy']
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

    def _check_zone_entry(self, x: float, y: float) -> None:
        entered_now: Optional[str] = None
        for name in self.ROUTE_ORDER:
            pt = self.canvas.waypoints.get(name)
            if pt is not None:
                wx, wy = pt
                if math.hypot(x - wx, y - wy) <= self._zone_radius_m:
                    entered_now = name
                    break

        if entered_now and entered_now != self._active_zone:
            self._active_zone = entered_now
            self._set_zone_alert(
                f'GİRİŞ YAPILDI: {entered_now} bölgesine ulaşıldı! (Konum: {x:.1f}m, {y:.1f}m)',
                neutral=False,
            )
        elif not entered_now and self._active_zone is not None:
            prev = self._active_zone
            self._active_zone = None
            self._set_zone_alert(f'{prev} bölgesinden çıkıldı. Seyir sürüyor.', neutral=True)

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
        self._sim_t += self.DT_SEC
        depth_m = 1.25 + 0.25 * math.sin(self._sim_t * 0.5)
        altitude_m = max(0.20, 3.00 - depth_m)

        route_pts = self._active_route_points()
        x = self.canvas.auv_x
        y = self.canvas.auv_y
        yaw_deg = self.canvas.auv_yaw

        if route_pts:
            if self._route_finished:
                # Hold position at final point ('Varis') without looping
                target_name, tx, ty = route_pts[-1]
                x, y = tx, ty
            else:
                if self._route_index >= len(route_pts):
                    self._route_index = len(route_pts) - 1
                target_name, tx, ty = route_pts[self._route_index]
                dx = tx - x
                dy = ty - y
                dist = math.hypot(dx, dy)
                if dist > 1e-4:
                    yaw_deg = math.degrees(math.atan2(dy, dx))
                step_dist = self.SPEED_MPS * self.DT_SEC
                if dist <= max(step_dist, self.ARRIVAL_RADIUS_M):
                    x, y = tx, ty
                    if self._route_index + 1 < len(route_pts):
                        self._route_index += 1
                    else:
                        self._route_finished = True
                else:
                    x += (dx / dist) * step_dist
                    y += (dy / dist) * step_dist
        else:
            # Fallback figure-eight when no waypoints are defined
            x = 6.5 * math.sin(self._sim_t * 0.6)
            y = 5.5 * math.sin(self._sim_t * 1.2)
            dx = 6.5 * 0.6 * math.cos(self._sim_t * 0.6)
            dy = 5.5 * 1.2 * math.cos(self._sim_t * 1.2)
            yaw_deg = math.degrees(math.atan2(dy, dx))

        self.canvas.update_auv_pose(x, y, yaw_deg)
        self._update_telemetry_labels(depth_m=depth_m, altitude_m=altitude_m)
        self._check_zone_entry(x, y)

    def refresh(self) -> None:
        self.canvas.update()
        self.update()

    def stop(self) -> None:
        self._sim_timer.stop()