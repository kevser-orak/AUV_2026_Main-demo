#!/usr/bin/env python3
"""
PyQt5 2D Grid Map (Zoom/Pan/Auto-Fit), WGS84 GPS <-> Local Metre conversion,
Waypoints (4x4m Kare 1 & Kare 2, 4m Varis), Mission Start/Cancel,
10:00 Mission Timer, Distance Ruler, Persistent Event Log & Mission Status (+5 Bonus),
and Isolated Target Detection Snapshot Panel (+5 Bonus).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from PyQt5.QtCore import QElapsedTimer, QPoint, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QLinearGradient, QPainter, QPen, QPixmap, QPolygonF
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

METERS_PER_DEG_LAT = 111_320.0


def gps_to_local(
    lat: float, lon: float, origin_lat: float, origin_lon: float
) -> Tuple[float, float]:
    """Convert WGS84 (lat, lon) to local East (+X) / North (+Y) meters relative to origin."""
    cos_lat = max(1e-6, math.cos(math.radians(origin_lat)))
    x = (lon - origin_lon) * METERS_PER_DEG_LAT * cos_lat
    y = (lat - origin_lat) * METERS_PER_DEG_LAT
    return (round(x, 2), round(y, 2))


def local_to_gps(
    x: float, y: float, origin_lat: float, origin_lon: float
) -> Tuple[float, float]:
    """Convert local East (+X) / North (+Y) meters back to WGS84 (lat, lon)."""
    cos_lat = max(1e-6, math.cos(math.radians(origin_lat)))
    lat = origin_lat + (y / METERS_PER_DEG_LAT)
    lon = origin_lon + (x / (METERS_PER_DEG_LAT * cos_lat))
    return (lat, lon)


@dataclass
class DetectedObject:
    obj_id: int
    label: str
    confidence: float
    x: float  # meters in arena (East)
    y: float  # meters in arena (North)
    timestamp: str = '00:00'
    zone: str = 'Kare Dışı'
    snapshot: Optional[QPixmap] = None


class GridMapCanvas(QWidget):
    """Dynamic 2D meter-scale arena canvas with Zoom/Pan, 4x4m squares, 4m arrival circle, ruler, track, and detections."""

    SQUARE_HALF_M = 2.0      # 4m x 4m square around center point
    ARRIVAL_RADIUS_M = 4.0   # 4m acceptance radius for Varis
    MIN_SPAN_M = 12.0
    MAX_SPAN_M = 500.0

    point_clicked = pyqtSignal(float, float)
    ruler_measured = pyqtSignal(float, float, float, float, float)
    view_changed = pyqtSignal(float)

    def __init__(self, initial_span_m: float = 60.0, parent=None):
        super().__init__(parent)
        self.view_cx: float = 0.0
        self.view_cy: float = 0.0
        self.view_span_m: float = max(self.MIN_SPAN_M, min(self.MAX_SPAN_M, initial_span_m))

        self._panning: bool = False
        self._pan_last_pos: Optional[QPoint] = None

        self.setMinimumSize(400, 260)
        self.setObjectName('mapCanvas')
        self.setToolTip(
            'Sol tık: Nokta ekle / cetvel  |  Fare tekerleği: Yakınlaştır  |  Sağ tık sürükle: Kaydır'
        )

        # Waypoints: center coordinates in local meters for 'Kare 1', 'Kare 2', 'Varis'
        self.waypoints: Dict[str, Optional[Tuple[float, float]]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }

        # Vehicle state (meters, yaw in degrees; starts at local origin 0, 0)
        self.auv_x: float = 0.0
        self.auv_y: float = 0.0
        self.auv_yaw: float = 90.0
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

    # --- Viewport & coordinate helpers ---

    @property
    def min_x(self) -> float:
        return self.view_cx - self.view_span_m / 2.0

    @property
    def max_x(self) -> float:
        return self.view_cx + self.view_span_m / 2.0

    @property
    def min_y(self) -> float:
        return self.view_cy - self.view_span_m / 2.0

    @property
    def max_y(self) -> float:
        return self.view_cy + self.view_span_m / 2.0

    def _plot_rect(self) -> Tuple[float, float, float]:
        pad_left = 38
        pad_right = 18
        pad_top = 18
        pad_bottom = 26
        w = max(10, self.width() - pad_left - pad_right)
        h = max(10, self.height() - pad_top - pad_bottom)
        side = min(w, h)
        left = pad_left + (w - side) / 2.0
        top = pad_top + (h - side) / 2.0
        return left, top, side

    def world_to_screen(self, x: float, y: float) -> QPointF:
        left, top, side = self._plot_rect()
        nx = (x - self.min_x) / self.view_span_m
        ny = (y - self.min_y) / self.view_span_m
        sx = left + nx * side
        sy = top + (1.0 - ny) * side
        return QPointF(sx, sy)

    def screen_to_world(self, sx: float, sy: float, require_inside: bool = True) -> Optional[Tuple[float, float]]:
        left, top, side = self._plot_rect()
        if side <= 0:
            return None
        nx = (sx - left) / side
        ny = 1.0 - (sy - top) / side
        if require_inside and not (0.0 <= nx <= 1.0 and 0.0 <= ny <= 1.0):
            return None
        wx = self.min_x + nx * self.view_span_m
        wy = self.min_y + ny * self.view_span_m
        return (round(wx, 2), round(wy, 2))

    def is_point_comfortably_visible(self, x: float, y: float, margin_ratio: float = 0.12) -> bool:
        m = self.view_span_m * margin_ratio
        return (
            self.min_x + m <= x <= self.max_x - m
            and self.min_y + m <= y <= self.max_y - m
        )

    def zoom_by(self, factor: float, anchor_screen: Optional[QPointF] = None) -> None:
        new_span = max(self.MIN_SPAN_M, min(self.MAX_SPAN_M, self.view_span_m * factor))
        if abs(new_span - self.view_span_m) < 1e-6:
            return

        if anchor_screen is not None:
            left, top, side = self._plot_rect()
            if side > 0:
                nx = (anchor_screen.x() - left) / side
                ny = 1.0 - (anchor_screen.y() - top) / side
                wx = self.min_x + nx * self.view_span_m
                wy = self.min_y + ny * self.view_span_m
                self.view_cx = wx + new_span * (0.5 - nx)
                self.view_cy = wy + new_span * (0.5 - ny)

        self.view_span_m = new_span
        self.view_changed.emit(self.view_span_m)
        self.update()

    def fit_to_content(self) -> None:
        """Center and scale the viewport so the AUV, all waypoints, trail, and detections fit cleanly."""
        xs: List[float] = [self.auv_x]
        ys: List[float] = [self.auv_y]

        for name, pt in self.waypoints.items():
            if pt is None:
                continue
            wx, wy = pt
            pad = self.ARRIVAL_RADIUS_M if name == 'Varis' else self.SQUARE_HALF_M
            xs.extend([wx - pad, wx + pad])
            ys.extend([wy - pad, wy + pad])

        for tx, ty in self.trail:
            xs.append(tx)
            ys.append(ty)

        for det in self.detections:
            xs.append(det.x)
            ys.append(det.y)

        if len(xs) <= 1:
            self.view_cx = self.auv_x
            self.view_cy = self.auv_y
            self.view_span_m = 60.0
        else:
            lo_x, hi_x = min(xs), max(xs)
            lo_y, hi_y = min(ys), max(ys)
            self.view_cx = (lo_x + hi_x) / 2.0
            self.view_cy = (lo_y + hi_y) / 2.0
            raw_span = max(hi_x - lo_x, hi_y - lo_y) * 1.28 + 6.0
            self.view_span_m = max(30.0, min(self.MAX_SPAN_M, raw_span))

        self.view_changed.emit(self.view_span_m)
        self.update()

    @staticmethod
    def _nice_grid_step(span_m: float) -> float:
        target = span_m / 9.0
        for step in (1.0, 2.0, 5.0, 10.0, 20.0, 25.0, 50.0, 100.0):
            if step >= target:
                return step
        return 100.0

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
        self.last_distance_m = None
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
                    if len(self.trail) > 2000:
                        self.trail.pop(0)
        self.update()

    def set_detections(
        self, items: List[DetectedObject], selected_id: Optional[int] = None
    ) -> None:
        self.detections = items
        self.selected_detection_id = selected_id
        self.update()

    # --- Mouse & wheel events ---

    def wheelEvent(self, event) -> None:  # noqa: N802
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 0.85 if delta > 0 else (1.0 / 0.85)
        self.zoom_by(factor, anchor_screen=QPointF(event.pos()))

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._panning = True
            self._pan_last_pos = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
            return

        if event.button() != Qt.LeftButton:
            return
        world = self.screen_to_world(event.pos().x(), event.pos().y(), require_inside=True)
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

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._panning and self._pan_last_pos is not None:
            _, _, side = self._plot_rect()
            if side > 0:
                dx_px = event.pos().x() - self._pan_last_pos.x()
                dy_px = event.pos().y() - self._pan_last_pos.y()
                m_per_px = self.view_span_m / side
                self.view_cx -= dx_px * m_per_px
                self.view_cy += dy_px * m_per_px
                self._pan_last_pos = event.pos()
                self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if self._panning and event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._panning = False
            self._pan_last_pos = None
            self.unsetCursor()

    # --- Painting ---

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        left, top, side = self._plot_rect()
        plot_rect = QRectF(left, top, side, side)

        painter.fillRect(self.rect(), QColor('#0b1120'))
        painter.fillRect(plot_rect, QColor('#0f172a'))

        # Dynamic grid lines
        step_m = self._nice_grid_step(self.view_span_m)
        painter.setFont(QFont('Sans', 8))

        x_val = math.ceil(self.min_x / step_m) * step_m
        while x_val <= self.max_x + 1e-6:
            p1 = self.world_to_screen(x_val, self.min_y)
            p2 = self.world_to_screen(x_val, self.max_y)
            is_axis = abs(x_val) < 1e-6
            painter.setPen(QPen(QColor('#334155' if is_axis else '#1e293b'), 1.3 if is_axis else 0.8))
            painter.drawLine(p1, p2)
            painter.setPen(QColor('#64748b'))
            painter.drawText(int(p1.x()) - 14, int(top + side + 15), f'{x_val:.0f}m')
            x_val += step_m

        y_val = math.ceil(self.min_y / step_m) * step_m
        while y_val <= self.max_y + 1e-6:
            p1 = self.world_to_screen(self.min_x, y_val)
            p2 = self.world_to_screen(self.max_x, y_val)
            is_axis = abs(y_val) < 1e-6
            painter.setPen(QPen(QColor('#334155' if is_axis else '#1e293b'), 1.3 if is_axis else 0.8))
            painter.drawLine(p1, p2)
            painter.setPen(QColor('#64748b'))
            painter.drawText(3, int(p1.y()) + 4, f'{y_val:.0f}m')
            y_val += step_m

        # Clip zones, route, trail, detections, AUV, and ruler to plot area
        painter.save()
        painter.setClipRect(plot_rect)

        # Origin (0,0) reference cross
        orig_sp = self.world_to_screen(0.0, 0.0)
        painter.setPen(QPen(QColor('#475569'), 1.2))
        painter.drawLine(QPointF(orig_sp.x() - 6, orig_sp.y()), QPointF(orig_sp.x() + 6, orig_sp.y()))
        painter.drawLine(QPointF(orig_sp.x(), orig_sp.y() - 6), QPointF(orig_sp.x(), orig_sp.y() + 6))

        ordered_names = ['Kare 1', 'Kare 2', 'Varis']
        wp_colors = {
            'Kare 1': QColor('#fbbf24'),
            'Kare 2': QColor('#a78bfa'),
            'Varis': QColor('#34d399'),
        }
        px_per_m = side / self.view_span_m

        # 4x4m squares (Kare 1 & Kare 2) and 4m radius circle (Varis)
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

                painter.setPen(QPen(col, 1.6, Qt.DashLine))
                painter.setBrush(QColor(col.red(), col.green(), col.blue(), 32))
                painter.drawRect(sq_rect)

                # Corner buoys
                buoy_r = max(2.2, min(3.8, px_per_m * 0.25))
                painter.setPen(QPen(QColor('#0f172a'), 0.9))
                painter.setBrush(QColor('#f97316'))
                for cx, cy in (
                    (wx - h, wy + h),
                    (wx + h, wy + h),
                    (wx + h, wy - h),
                    (wx - h, wy - h),
                ):
                    painter.drawEllipse(self.world_to_screen(cx, cy), buoy_r, buoy_r)

                # Center point
                painter.setPen(QPen(QColor('#0f172a'), 1.1))
                painter.setBrush(col)
                painter.drawEllipse(sp, 3.5, 3.5)

                painter.setPen(col)
                painter.drawText(
                    int(tl.x()) + 2,
                    int(tl.y()) - 5,
                    f'{name} ({wx:.1f}, {wy:.1f}) [4x4m]',
                )
            else:
                radius_px = self.ARRIVAL_RADIUS_M * px_per_m
                painter.setPen(QPen(col, 1.6, Qt.DashLine))
                painter.setBrush(QColor(col.red(), col.green(), col.blue(), 24))
                painter.drawEllipse(sp, radius_px, radius_px)

                painter.setPen(QPen(QColor('#0f172a'), 1.3))
                painter.setBrush(col)
                painter.drawEllipse(sp, 4.8, 4.8)

                painter.setPen(col)
                painter.drawText(
                    int(sp.x()) + 8,
                    int(sp.y()) - 6,
                    f'Varış ({wx:.1f}, {wy:.1f}) [r=4m]',
                )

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
            painter.drawEllipse(fsp, 6.5, 6.5)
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
            painter.drawText(
                int(sp.x()) + 9,
                int(sp.y()) + 4,
                f'#{det.obj_id} {det.label} ({det.zone}) {det.timestamp}',
            )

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

        # North indicator + scale badge inside top-right corner of plot
        badge_rect = QRectF(left + side - 118, top + 6, 112, 20)
        painter.fillRect(badge_rect, QColor(15, 23, 42, 200))
        painter.setPen(QColor('#94a3b8'))
        painter.setFont(QFont('Consolas', 8, QFont.Bold))
        painter.drawText(
            badge_rect,
            Qt.AlignCenter,
            f'K ↑  {self.view_span_m:.0f}×{self.view_span_m:.0f} m',
        )

        painter.restore()

        # Plot border
        painter.setPen(QPen(QColor('#475569'), 1.5))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(plot_rect)

        painter.end()


class MissionMapPanel(QGroupBox):
    """
    2D Dynamic Grid Map + GPS/Local Coordinate Support + Mission Control:
    - Zoom/Pan/Auto-Fit viewport (12m - 500m, starts at 60x60m)
    - WGS84 GPS (Lat/Lon) <-> Local East/North Metre conversion
    - 4x4m squares from center points (Kare 1, Kare 2) + 4m radius Varis
    - Mission Start / Cancel buttons + 10:00 mission timer
    - Persistent Mission Status + Timestamped Event Log (+5 Kare Giris Bildirimi Bonus)
    - Isolated Target Detection Snapshot with overlaid timestamp/coords/square (+5 Tespit Kaydi Bonus)
    """

    ROUTE_ORDER = ('Kare 1', 'Kare 2', 'Varis')
    MISSION_DURATION_SEC = 600  # 10 minutes
    DT_SEC = 0.12
    BASE_SPEED_MPS = 0.50       # Realistic underwater AUV cruise speed
    SIM_WAYPOINT_TOL_M = 0.35

    mission_start_requested = pyqtSignal(dict, str)  # (waypoints, coord_mode: 'local'|'gps')
    mission_cancel_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__('SAHA HARİTASI (GRID), SEYİR, KARE BİLDİRİMİ && OBJE TESPİTİ', parent)
        self._sim_t = 0.0
        self._sim_speed_mult = 1.0
        self._route_index = 0
        self._mission_active = False
        self._competition_mode = False
        self._active_zone: Optional[str] = None
        self._det_counter = 0
        self._detections: List[DetectedObject] = []

        # Coordinate mode & GPS origin
        self._coord_mode: str = 'local'  # 'local' or 'gps'
        self._origin_lat: float = 40.765000
        self._origin_lon: float = 29.431000
        self._live_gps: Optional[Tuple[float, float]] = None
        self._gps_waypoints: Dict[str, Optional[Tuple[float, float]]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }

        self._visited_zones: Dict[str, Optional[str]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }
        self._surfaced_zones: Dict[str, Optional[str]] = {
            'Kare 1': None,
            'Kare 2': None,
            'Varis': None,
        }
        self._first_detection_summary: Optional[str] = None

        self._mission_elapsed = QElapsedTimer()
        self._elapsed_sec = 0

        self._build_ui()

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

        # --- Main Content (Map Left + Dual Info Panel Right) ---
        main_layout = QHBoxLayout()
        main_layout.setSpacing(8)

        left_col = QVBoxLayout()
        left_col.setSpacing(4)

        self.canvas = GridMapCanvas(initial_span_m=60.0)
        self.canvas.point_clicked.connect(self._on_canvas_clicked)
        self.canvas.ruler_measured.connect(self._on_ruler_measured)
        left_col.addWidget(self.canvas, 1)

        # Row 1: Coordinate mode selector + Zoom/Fit controls
        view_row = QHBoxLayout()
        view_row.setSpacing(4)

        self.cmb_coord_mode = QComboBox()
        self.cmb_coord_mode.addItem('Metre (X, Y)', 'local')
        self.cmb_coord_mode.addItem('GPS (Enlem, Boylam)', 'gps')
        self.cmb_coord_mode.currentIndexChanged.connect(self._on_coord_mode_changed)

        self.btn_zoom_in = QPushButton('+')
        self.btn_zoom_in.setFixedWidth(28)
        self.btn_zoom_in.setToolTip('Yakınlaştır')
        self.btn_zoom_in.clicked.connect(lambda: self.canvas.zoom_by(0.8))

        self.btn_zoom_out = QPushButton('-')
        self.btn_zoom_out.setFixedWidth(28)
        self.btn_zoom_out.setToolTip('Uzaklaştır')
        self.btn_zoom_out.clicked.connect(lambda: self.canvas.zoom_by(1.25))

        self.btn_fit = QPushButton('Sığdır')
        self.btn_fit.setToolTip('Haritayı rota ve araca göre otomatik ölçekle')
        self.btn_fit.clicked.connect(self.canvas.fit_to_content)

        self.btn_sim = QPushButton('Test Sim: Kapalı')
        self.btn_sim.setCheckable(True)
        self.btn_sim.setChecked(False)
        self.btn_sim.clicked.connect(self._on_toggle_sim)

        self.btn_sim_speed = QPushButton('0.5 m/s')
        self.btn_sim_speed.setToolTip('Masaüstü test simülasyon hızı (1x = 0.5 m/s, 4x = 2.0 m/s)')
        self.btn_sim_speed.clicked.connect(self._on_cycle_sim_speed)

        view_row.addWidget(self.cmb_coord_mode)
        view_row.addWidget(self.btn_zoom_in)
        view_row.addWidget(self.btn_zoom_out)
        view_row.addWidget(self.btn_fit)
        view_row.addStretch(1)
        view_row.addWidget(self.btn_sim)
        view_row.addWidget(self.btn_sim_speed)
        left_col.addLayout(view_row)

        # Row 2 (GPS only): Reference origin (0, 0) in WGS84
        self.gps_origin_widget = QWidget()
        orig_row = QHBoxLayout(self.gps_origin_widget)
        orig_row.setContentsMargins(0, 0, 0, 0)
        orig_row.setSpacing(4)

        lbl_orig = QLabel('Orijin (0,0):')
        lbl_orig.setStyleSheet('font-size: 10px; color: #94a3b8;')

        self.spin_orig_lat = QDoubleSpinBox()
        self.spin_orig_lat.setDecimals(6)
        self.spin_orig_lat.setRange(-90.0, 90.0)
        self.spin_orig_lat.setSingleStep(0.0001)
        self.spin_orig_lat.setPrefix('Enl: ')
        self.spin_orig_lat.setValue(self._origin_lat)
        self.spin_orig_lat.valueChanged.connect(self._on_origin_changed)

        self.spin_orig_lon = QDoubleSpinBox()
        self.spin_orig_lon.setDecimals(6)
        self.spin_orig_lon.setRange(-180.0, 180.0)
        self.spin_orig_lon.setSingleStep(0.0001)
        self.spin_orig_lon.setPrefix('Boy: ')
        self.spin_orig_lon.setValue(self._origin_lon)
        self.spin_orig_lon.valueChanged.connect(self._on_origin_changed)

        self.btn_orig_from_auv = QPushButton('Araçtan Al')
        self.btn_orig_from_auv.setToolTip('Aracın canlı GPS kilidini harita orijini (0,0) yap')
        self.btn_orig_from_auv.clicked.connect(self._on_set_origin_from_auv)

        orig_row.addWidget(lbl_orig)
        orig_row.addWidget(self.spin_orig_lat, 1)
        orig_row.addWidget(self.spin_orig_lon, 1)
        orig_row.addWidget(self.btn_orig_from_auv)
        self.gps_origin_widget.setVisible(False)
        left_col.addWidget(self.gps_origin_widget)

        # Row 3: Waypoint input row
        wp_row = QHBoxLayout()
        wp_row.setSpacing(4)
        self.cmb_target = QComboBox()
        self.cmb_target.addItem('Kare 1', 'Kare 1')
        self.cmb_target.addItem('Kare 2', 'Kare 2')
        self.cmb_target.addItem('Varış', 'Varis')

        self.spin_a = QDoubleSpinBox()
        self.spin_b = QDoubleSpinBox()
        self._configure_coord_spinboxes('local')

        self.btn_add_wp = QPushButton('Ekle')
        self.btn_add_wp.clicked.connect(self._on_add_waypoint_clicked)

        self.btn_clear_wp = QPushButton('Rota Temizle')
        self.btn_clear_wp.clicked.connect(self._on_clear_waypoints)

        wp_row.addWidget(self.cmb_target)
        wp_row.addWidget(self.spin_a, 1)
        wp_row.addWidget(self.spin_b, 1)
        wp_row.addWidget(self.btn_add_wp)
        wp_row.addWidget(self.btn_clear_wp)
        left_col.addLayout(wp_row)

        # Row 4: Ruler & Clear Trail
        tool_row = QHBoxLayout()
        tool_row.setSpacing(4)
        self.btn_ruler = QPushButton('Mesafe Cetveli: Kapalı')
        self.btn_ruler.setCheckable(True)
        self.btn_ruler.clicked.connect(self._on_toggle_ruler)

        self.lbl_ruler = QLabel('Mesafe: — m')
        self.lbl_ruler.setStyleSheet('color: #fde047; font-weight: bold;')

        self.btn_clear_trail = QPushButton('İzi Temizle')
        self.btn_clear_trail.clicked.connect(self._on_clear_trail)

        tool_row.addWidget(self.btn_ruler)
        tool_row.addWidget(self.lbl_ruler)
        tool_row.addStretch(1)
        tool_row.addWidget(self.btn_clear_trail)
        left_col.addLayout(tool_row)

        main_layout.addLayout(left_col, 3)

        # --- Right Panel: Alert Banner on top + 2 sub-columns below ---
        right_root = QVBoxLayout()
        right_root.setContentsMargins(0, 0, 0, 0)
        right_root.setSpacing(6)

        self.lbl_zone_alert = QLabel('Koordinatları girip "Görevi Başlat" butonuna basın.')
        self.lbl_zone_alert.setWordWrap(True)
        self.lbl_zone_alert.setStyleSheet(
            'background: #1e293b; color: #94a3b8; padding: 6px 8px; '
            'border-radius: 4px; font-weight: bold; font-size: 11px;'
        )
        right_root.addWidget(self.lbl_zone_alert)

        right_cols = QHBoxLayout()
        right_cols.setSpacing(6)

        # Sub-column 1: Telemetry + Mission Status + Event Log
        info_left = QVBoxLayout()
        info_left.setSpacing(6)

        tlm_box = QGroupBox('CANLI TELEMETRİ')
        tlm_layout = QVBoxLayout(tlm_box)
        tlm_layout.setContentsMargins(6, 6, 6, 6)
        tlm_layout.setSpacing(2)
        self.lbl_pos = QLabel('X: +0.00 m | Y: +0.00 m')
        self.lbl_gps = QLabel('GPS: Bekleniyor')
        self.lbl_heading = QLabel('Yön: +90.0° | İz: 0.00 m')
        self.lbl_alt_depth = QLabel('Derinlik: 0.00 m | İrtifa: 0.00 m')
        for lbl in (self.lbl_pos, self.lbl_gps, self.lbl_heading, self.lbl_alt_depth):
            lbl.setStyleSheet('font-size: 11px; color: #e2e8f0;')
            tlm_layout.addWidget(lbl)
        self.lbl_gps.setStyleSheet('font-size: 10px; color: #94a3b8; font-family: Consolas, monospace;')
        info_left.addWidget(tlm_box)

        status_box = QGroupBox('GÖREV DURUMU')
        status_layout = QVBoxLayout(status_box)
        status_layout.setContentsMargins(6, 6, 6, 6)
        status_layout.setSpacing(2)
        self.lbl_st_k1 = QLabel('○ Kare 1: Bekleniyor')
        self.lbl_st_k2 = QLabel('○ Kare 2: Bekleniyor')
        self.lbl_st_det = QLabel('○ Obje Tespit: Bekleniyor')
        self.lbl_st_varis = QLabel('○ Varış: Bekleniyor')
        for lbl in (self.lbl_st_k1, self.lbl_st_k2, self.lbl_st_det, self.lbl_st_varis):
            lbl.setStyleSheet('font-size: 11px; color: #94a3b8;')
            status_layout.addWidget(lbl)
        info_left.addWidget(status_box)

        log_box = QGroupBox('OLAY KAYDI')
        log_layout = QVBoxLayout(log_box)
        log_layout.setContentsMargins(6, 6, 6, 6)
        self.lst_event_log = QListWidget()
        self.lst_event_log.setWordWrap(True)
        self.lst_event_log.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.lst_event_log.setStyleSheet(
            'font-size: 10px; font-family: Consolas, monospace; '
            'background: #0f172a; color: #cbd5e1;'
        )
        log_layout.addWidget(self.lst_event_log)
        info_left.addWidget(log_box, 1)

        right_cols.addLayout(info_left, 1)

        # Sub-column 2: Isolated Target Detection Snapshot + Metadata + History
        info_right = QVBoxLayout()
        info_right.setSpacing(6)

        det_box = QGroupBox('HEDEF TESPİT KAYDI')
        det_layout = QVBoxLayout(det_box)
        det_layout.setContentsMargins(6, 6, 6, 6)
        det_layout.setSpacing(5)

        self.lbl_det_badge = QLabel('TESPİT BEKLENİYOR')
        self.lbl_det_badge.setAlignment(Qt.AlignCenter)
        self.lbl_det_badge.setStyleSheet(
            'background: #1e293b; color: #94a3b8; padding: 3px 6px; '
            'border-radius: 3px; font-weight: bold; font-size: 10px;'
        )
        det_layout.addWidget(self.lbl_det_badge)

        self.lbl_snapshot = QLabel('Obje tespit edildiğinde\nçerçeveli kare burada görünür')
        self.lbl_snapshot.setFixedSize(202, 126)
        self.lbl_snapshot.setAlignment(Qt.AlignCenter)
        self.lbl_snapshot.setStyleSheet(
            'background: #020617; color: #64748b; border: 1px solid #334155; '
            'border-radius: 4px; font-size: 10px;'
        )
        det_layout.addWidget(self.lbl_snapshot, 0, Qt.AlignHCenter)

        self.lbl_det_meta = QLabel('Alan: — | Zaman: —\nKonum: — | Güven: —')
        self.lbl_det_meta.setStyleSheet(
            'background: #0f172a; color: #cbd5e1; padding: 4px 6px; '
            'border-radius: 3px; font-size: 10px; font-family: Consolas, monospace;'
        )
        det_layout.addWidget(self.lbl_det_meta)

        self.lst_detections = QListWidget()
        self.lst_detections.setStyleSheet(
            'font-size: 10px; background: #0f172a; color: #f8fafc;'
        )
        self.lst_detections.currentRowChanged.connect(self._on_detection_selected)
        det_layout.addWidget(self.lst_detections, 1)

        self.btn_det = QPushButton('+ Test Tespiti Ekle')
        self.btn_det.clicked.connect(self._on_add_sample_detection)
        det_layout.addWidget(self.btn_det)

        info_right.addWidget(det_box, 1)
        right_cols.addLayout(info_right, 1)

        right_root.addLayout(right_cols, 1)

        right_widget = QWidget()
        right_widget.setLayout(right_root)
        right_widget.setFixedWidth(440)
        main_layout.addWidget(right_widget)

        outer_layout.addLayout(main_layout, 1)

    # --- Coordinate mode & origin helpers ---

    def _configure_coord_spinboxes(self, mode: str) -> None:
        self.spin_a.blockSignals(True)
        self.spin_b.blockSignals(True)
        if mode == 'gps':
            self.spin_a.setDecimals(6)
            self.spin_a.setRange(-90.0, 90.0)
            self.spin_a.setSingleStep(0.00005)
            self.spin_a.setPrefix('Enl: ')
            self.spin_a.setSuffix('°')
            self.spin_a.setValue(self._origin_lat)

            self.spin_b.setDecimals(6)
            self.spin_b.setRange(-180.0, 180.0)
            self.spin_b.setSingleStep(0.00005)
            self.spin_b.setPrefix('Boy: ')
            self.spin_b.setSuffix('°')
            self.spin_b.setValue(self._origin_lon)
        else:
            self.spin_a.setDecimals(2)
            self.spin_a.setRange(-500.0, 500.0)
            self.spin_a.setSingleStep(1.0)
            self.spin_a.setPrefix('X: ')
            self.spin_a.setSuffix(' m')
            self.spin_a.setValue(0.0)

            self.spin_b.setDecimals(2)
            self.spin_b.setRange(-500.0, 500.0)
            self.spin_b.setSingleStep(1.0)
            self.spin_b.setPrefix('Y: ')
            self.spin_b.setSuffix(' m')
            self.spin_b.setValue(0.0)
        self.spin_a.blockSignals(False)
        self.spin_b.blockSignals(False)

    def _on_coord_mode_changed(self, _index: int) -> None:
        mode = str(self.cmb_coord_mode.currentData() or 'local')
        self._coord_mode = mode
        is_gps = mode == 'gps'
        self.gps_origin_widget.setVisible(is_gps)
        self._configure_coord_spinboxes(mode)
        if is_gps:
            # Ensure existing local waypoints have matching GPS counterparts
            for name, pt in self.canvas.waypoints.items():
                if pt is not None and self._gps_waypoints.get(name) is None:
                    self._gps_waypoints[name] = local_to_gps(
                        pt[0], pt[1], self._origin_lat, self._origin_lon
                    )
        self._update_telemetry_labels(depth_m=0.0, altitude_m=0.0)

    def _on_origin_changed(self) -> None:
        if self._mission_active:
            return
        self._origin_lat = float(self.spin_orig_lat.value())
        self._origin_lon = float(self.spin_orig_lon.value())
        # Re-project stored GPS waypoints onto the updated local origin
        any_reprojected = False
        for name, gpt in self._gps_waypoints.items():
            if gpt is not None:
                wx, wy = gps_to_local(gpt[0], gpt[1], self._origin_lat, self._origin_lon)
                self.canvas.set_waypoint(name, wx, wy)
                any_reprojected = True
        if any_reprojected:
            self.canvas.fit_to_content()

    def _on_set_origin_from_auv(self) -> None:
        if self._mission_active:
            return
        if self._live_gps is None:
            self._set_zone_alert(
                'Araçtan geçerli GPS kilidi henüz alınmadı; orijini elle girebilirsiniz.',
                neutral=True,
            )
            return
        lat, lon = self._live_gps
        self.spin_orig_lat.blockSignals(True)
        self.spin_orig_lon.blockSignals(True)
        self.spin_orig_lat.setValue(lat)
        self.spin_orig_lon.setValue(lon)
        self.spin_orig_lat.blockSignals(False)
        self.spin_orig_lon.blockSignals(False)
        self._on_origin_changed()
        self._set_zone_alert(
            f'Orijin (0,0) araç GPS konumuna ayarlandı: {lat:.6f}°, {lon:.6f}°',
            neutral=True,
        )

    # --- Helpers ---

    @staticmethod
    def _format_mmss(total_sec: int) -> str:
        total_sec = max(0, int(total_sec))
        return f'{total_sec // 60:02d}:{total_sec % 60:02d}'

    @staticmethod
    def _display_name(zone_key: str) -> str:
        return 'Varış' if zone_key == 'Varis' else zone_key

    @staticmethod
    def _entry_phrase(zone_key: str) -> str:
        if zone_key == 'Kare 1':
            return "Kare 1'e girildi"
        if zone_key == 'Kare 2':
            return "Kare 2'ye girildi"
        return 'Varış bölgesine girildi'

    @staticmethod
    def _exit_phrase(zone_key: str) -> str:
        if zone_key == 'Kare 1':
            return "Kare 1'den çıkıldı"
        if zone_key == 'Kare 2':
            return "Kare 2'den çıkıldı"
        return 'Varış bölgesinden çıkıldı'

    def _current_timestamp(self) -> str:
        return self._format_mmss(self._elapsed_sec)

    def _append_event(self, message: str, timestamp: Optional[str] = None) -> None:
        ts = self._current_timestamp() if timestamp is None else timestamp
        self.lst_event_log.addItem(f'{ts}  {message}')
        self.lst_event_log.scrollToBottom()

    def _update_mission_checklist(self) -> None:
        def _style(done: bool) -> str:
            return (
                'font-size: 11px; color: #4ade80; font-weight: bold;'
                if done
                else 'font-size: 11px; color: #94a3b8;'
            )

        for key, lbl in (('Kare 1', self.lbl_st_k1), ('Kare 2', self.lbl_st_k2)):
            surf_t = self._surfaced_zones[key]
            vis_t = self._visited_zones[key]
            if surf_t:
                lbl.setText(f'✓ {key}: Yüzeye çıkış ({surf_t})')
                lbl.setStyleSheet(_style(True))
            elif vis_t:
                lbl.setText(f'✓ {key}: Girildi ({vis_t})')
                lbl.setStyleSheet(_style(True))
            else:
                lbl.setText(f'○ {key}: Bekleniyor')
                lbl.setStyleSheet(_style(False))

        if self._first_detection_summary:
            self.lbl_st_det.setText(f'✓ {self._first_detection_summary}')
            self.lbl_st_det.setStyleSheet(_style(True))
        else:
            self.lbl_st_det.setText('○ Obje Tespit: Bekleniyor')
            self.lbl_st_det.setStyleSheet(_style(False))

        var_t = self._surfaced_zones['Varis'] or self._visited_zones['Varis']
        if var_t:
            self.lbl_st_varis.setText(f'✓ Varış: Ulaşıldı ({var_t})')
            self.lbl_st_varis.setStyleSheet(_style(True))
        else:
            self.lbl_st_varis.setText('○ Varış: Bekleniyor')
            self.lbl_st_varis.setStyleSheet(_style(False))

    def _reset_detection_panel(self) -> None:
        self._detections.clear()
        self._det_counter = 0
        self._first_detection_summary = None
        self.lst_detections.clear()
        self.canvas.set_detections([], None)
        self.lbl_det_badge.setText('TESPİT BEKLENİYOR')
        self.lbl_det_badge.setStyleSheet(
            'background: #1e293b; color: #94a3b8; padding: 3px 6px; '
            'border-radius: 3px; font-weight: bold; font-size: 10px;'
        )
        self.lbl_snapshot.setPixmap(QPixmap())
        self.lbl_snapshot.setText('Obje tespit edildiğinde\nçerçeveli kare burada görünür')
        self.lbl_det_meta.setText('Alan: — | Zaman: —\nKonum: — | Güven: —')

    def _set_mission_status(self, text: str, bg: str, fg: str) -> None:
        self.lbl_mission_status.setText(text)
        self.lbl_mission_status.setStyleSheet(
            f'background: {bg}; color: {fg}; padding: 5px 10px; '
            'border-radius: 4px; font-weight: bold; font-size: 11px;'
        )

    def _set_waypoint_controls_enabled(self, enabled: bool) -> None:
        for w in (
            self.cmb_coord_mode,
            self.spin_orig_lat,
            self.spin_orig_lon,
            self.btn_orig_from_auv,
            self.cmb_target,
            self.spin_a,
            self.spin_b,
            self.btn_add_wp,
            self.btn_clear_wp,
        ):
            w.setEnabled(enabled)

    def _active_route_points(self) -> List[Tuple[str, float, float]]:
        pts: List[Tuple[str, float, float]] = []
        for name in self.ROUTE_ORDER:
            coord = self.canvas.waypoints.get(name)
            if coord is not None:
                pts.append((name, coord[0], coord[1]))
        return pts

    def _detect_square_name(self, x: float, y: float) -> str:
        h = GridMapCanvas.SQUARE_HALF_M
        for name in ('Kare 1', 'Kare 2'):
            pt = self.canvas.waypoints.get(name)
            if pt is not None and abs(x - pt[0]) <= h and abs(y - pt[1]) <= h:
                return name
        return 'Kare Dışı'

    def _create_annotated_snapshot(
        self,
        label: str,
        confidence: float,
        x: float,
        y: float,
        timestamp: str,
        zone: str,
        frame_pixmap: Optional[QPixmap] = None,
        bbox: Optional[Tuple[int, int, int, int]] = None,
    ) -> QPixmap:
        """Render target frame with bounding box + overlaid timestamp/coords/square (+5 bonus)."""
        if frame_pixmap is not None and not frame_pixmap.isNull():
            pix = frame_pixmap.copy()
        elif self._competition_mode:
            # Never draw synthetic imagery in competition mode
            pix = QPixmap(320, 200)
            pix.fill(QColor('#020617'))
            p_txt = QPainter(pix)
            p_txt.setPen(QColor('#94a3b8'))
            p_txt.setFont(QFont('Sans', 9, QFont.Bold))
            p_txt.drawText(
                QRectF(8, 20, 304, 140),
                Qt.AlignCenter | Qt.TextWordWrap,
                'KAMERA KARESİ BEKLENİYOR\n(Gerçek tespit telemetrisi alındı)',
            )
            p_txt.end()
        else:
            # Desktop test preview frame (only outside competition mode)
            pix = QPixmap(320, 200)
            p_bg = QPainter(pix)
            p_bg.setRenderHint(QPainter.Antialiasing)
            grad = QLinearGradient(0, 0, 0, 200)
            grad.setColorAt(0.0, QColor('#0e3a4c'))
            grad.setColorAt(0.72, QColor('#134e5e'))
            grad.setColorAt(1.0, QColor('#3f3a2c'))
            p_bg.fillRect(0, 0, 320, 200, grad)

            hex_pts = QPolygonF([
                QPointF(160, 72),
                QPointF(186, 86),
                QPointF(186, 114),
                QPointF(160, 128),
                QPointF(134, 114),
                QPointF(134, 86),
            ])
            p_bg.setPen(QPen(QColor('#fed7aa'), 1.5))
            p_bg.setBrush(QColor('#ea580c'))
            p_bg.drawPolygon(hex_pts)
            p_bg.end()
            bbox = (122, 62, 198, 138)

        painter = QPainter(pix)
        painter.setRenderHint(QPainter.Antialiasing)
        w, h = pix.width(), pix.height()

        if bbox is not None:
            x1, y1, x2, y2 = bbox
            painter.setPen(QPen(QColor('#22c55e'), 2.5))
            painter.setBrush(Qt.NoBrush)
            painter.drawRect(QRectF(x1, y1, x2 - x1, y2 - y1))

            tag_rect = QRectF(x1, max(2, y1 - 20), max(115, x2 - x1), 18)
            painter.fillRect(tag_rect, QColor('#16a34a'))
            painter.setPen(QColor('#ffffff'))
            painter.setFont(QFont('Sans', 8, QFont.Bold))
            painter.drawText(
                tag_rect.adjusted(4, 0, -2, 0),
                Qt.AlignVCenter | Qt.AlignLeft,
                f'{label} {confidence * 100:.0f}%',
            )

        bar_h = 26
        bar_rect = QRectF(0, h - bar_h, w, bar_h)
        painter.fillRect(bar_rect, QColor(2, 6, 23, 215))
        painter.setPen(QColor('#fde047'))
        painter.setFont(QFont('Consolas', 8, QFont.Bold))
        painter.drawText(
            bar_rect.adjusted(6, 0, -6, 0),
            Qt.AlignVCenter | Qt.AlignLeft,
            f'{timestamp} | ({x:+.1f}, {y:+.1f})m | {zone.upper()}',
        )
        painter.end()
        return pix

    def _show_detection_details(self, det: DetectedObject) -> None:
        self.lbl_det_badge.setText(f'TESPİT EDİLDİ — {det.zone.upper()}')
        self.lbl_det_badge.setStyleSheet(
            'background: #991b1b; color: #fee2e2; padding: 3px 6px; '
            'border-radius: 3px; font-weight: bold; font-size: 10px;'
        )
        if det.snapshot is not None:
            scaled = det.snapshot.scaled(
                self.lbl_snapshot.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.lbl_snapshot.setPixmap(scaled)
        self.lbl_det_meta.setText(
            f'Alan: {det.zone} | Zaman: {det.timestamp}\n'
            f'Konum: ({det.x:+.1f}, {det.y:+.1f})m | Güven: %{det.confidence * 100:.0f}'
        )

    # --- Public Hooks (Competition Mode, Live Telemetry, GPS, Surfacing, Vision) ---

    def set_competition_mode(self, enabled: bool) -> None:
        self._competition_mode = bool(enabled)
        if self._competition_mode:
            if self.btn_sim.isChecked():
                self.btn_sim.setChecked(False)
                self._on_toggle_sim(False)
            self.btn_sim.setVisible(False)
            self.btn_sim_speed.setVisible(False)
            self.btn_det.setVisible(False)
        else:
            self.btn_sim.setVisible(True)
            self.btn_sim_speed.setVisible(True)
            self.btn_det.setVisible(True)

    def update_live_gps(self, lat: float, lon: float) -> None:
        """Store latest valid WGS84 GPS fix from the vehicle."""
        self._live_gps = (lat, lon)
        self.lbl_gps.setText(f'GPS: {lat:.6f}°, {lon:.6f}°')
        self.lbl_gps.setStyleSheet('font-size: 10px; color: #38bdf8; font-family: Consolas, monospace;')

    def update_live_telemetry_from_gps(
        self,
        lat: float,
        lon: float,
        yaw_deg: float,
        depth_m: float = 0.0,
        altitude_m: float = 0.0,
    ) -> None:
        """Project live surface GPS fix into local meters relative to current origin."""
        self.update_live_gps(lat, lon)
        x, y = gps_to_local(lat, lon, self._origin_lat, self._origin_lon)
        self.update_live_telemetry(x, y, yaw_deg, depth_m=depth_m, altitude_m=altitude_m)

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

    def mark_surfaced(self, zone_key: Optional[str] = None) -> None:
        """Record a surfacing event; locks final point if surfacing inside Varış after visiting squares."""
        target_zone = zone_key or self._active_zone
        if not target_zone or target_zone not in self._surfaced_zones:
            return
        if self._surfaced_zones[target_zone] is not None:
            return
        ts = self._current_timestamp()
        self._surfaced_zones[target_zone] = ts
        disp = self._display_name(target_zone)
        self._append_event(f'{disp} — yüzeye çıkış', timestamp=ts)
        self._update_mission_checklist()

        if target_zone == 'Varis' and self._mission_active:
            has_squares = any(self.canvas.waypoints.get(k) is not None for k in ('Kare 1', 'Kare 2'))
            visited_any = any(self._visited_zones[k] is not None for k in ('Kare 1', 'Kare 2'))
            if (not has_squares) or visited_any:
                self._finish_mission('Varış bölgesinde yüzeye çıkıldı! Son iz noktası kilitlendi.')

    def register_detection(
        self,
        label: str,
        confidence: float,
        x: float,
        y: float,
        frame_pixmap: Optional[QPixmap] = None,
        bbox: Optional[Tuple[int, int, int, int]] = None,
    ) -> None:
        """Register an automatic vision detection with frozen snapshot, timestamp, and square."""
        self._det_counter += 1
        ts = self._current_timestamp()
        zone = self._detect_square_name(x, y)
        snapshot = self._create_annotated_snapshot(
            label=label,
            confidence=confidence,
            x=x,
            y=y,
            timestamp=ts,
            zone=zone,
            frame_pixmap=frame_pixmap,
            bbox=bbox,
        )
        det = DetectedObject(
            obj_id=self._det_counter,
            label=label,
            confidence=confidence,
            x=x,
            y=y,
            timestamp=ts,
            zone=zone,
            snapshot=snapshot,
        )
        self._detections.append(det)
        if self._first_detection_summary is None:
            self._first_detection_summary = f'Obje ({zone}) {ts}'

        self._append_event(
            f'Obje tespit: {label} ({zone}) ({x:.1f}, {y:.1f})m',
            timestamp=ts,
        )
        self._update_mission_checklist()
        self._refresh_detection_list(select_last=True)

    # --- Mission Start / Cancel / Clock ---

    def _build_outbound_waypoints(self) -> Dict[str, Optional[Tuple[float, float]]]:
        if self._coord_mode == 'gps':
            out: Dict[str, Optional[Tuple[float, float]]] = {}
            for name in self.ROUTE_ORDER:
                pt = self.canvas.waypoints.get(name)
                if pt is None:
                    out[name] = None
                else:
                    out[name] = self._gps_waypoints.get(name) or local_to_gps(
                        pt[0], pt[1], self._origin_lat, self._origin_lon
                    )
            return out
        return dict(self.canvas.waypoints)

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
        self._visited_zones = {'Kare 1': None, 'Kare 2': None, 'Varis': None}
        self._surfaced_zones = {'Kare 1': None, 'Kare 2': None, 'Varis': None}

        self.lst_event_log.clear()
        self._reset_detection_panel()
        self._update_mission_checklist()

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
        self._append_event('Görev başlatıldı', timestamp='00:00')

        self.mission_start_requested.emit(self._build_outbound_waypoints(), self._coord_mode)

        if self.btn_sim.isChecked() and not self._competition_mode:
            self._sim_timer.start(int(self.DT_SEC * 1000))

    def _on_cancel_mission(self) -> None:
        if not self._mission_active:
            return
        self._mission_active = False
        self._clock_timer.stop()
        self._sim_timer.stop()

        ts = self._current_timestamp()
        self._set_waypoint_controls_enabled(True)
        self.btn_start_mission.setEnabled(True)
        self.btn_cancel_mission.setEnabled(False)
        self._set_mission_status('DURUM: GÖREV İPTAL EDİLDİ', '#7f1d1d', '#fecaca')
        self._set_zone_alert(f'{ts} — Görev operatör/hakem tarafından iptal edildi.', neutral=True)
        self._append_event('Görev iptal edildi', timestamp=ts)
        self.mission_cancel_requested.emit()

    def _finish_mission(self, reason: str) -> None:
        self._mission_active = False
        self._clock_timer.stop()
        self._sim_timer.stop()
        self.canvas.lock_final_point()

        ts = self._current_timestamp()
        self._set_waypoint_controls_enabled(True)
        self.btn_start_mission.setEnabled(True)
        self.btn_cancel_mission.setEnabled(False)
        self._set_mission_status('DURUM: GÖREV TAMAMLANDI', '#1e3a8a', '#bfdbfe')
        self._set_zone_alert(f'{ts} — {reason}', neutral=False)
        self._append_event(reason, timestamp=ts)
        self._update_mission_checklist()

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

    # --- UI Handlers ---

    def _current_target_key(self) -> str:
        data = self.cmb_target.currentData()
        return str(data) if data else 'Kare 1'

    def _on_canvas_clicked(self, wx: float, wy: float) -> None:
        if self._mission_active:
            return
        target = self._current_target_key()
        if self._coord_mode == 'gps':
            lat, lon = local_to_gps(wx, wy, self._origin_lat, self._origin_lon)
            self._gps_waypoints[target] = (lat, lon)
            self.spin_a.setValue(lat)
            self.spin_b.setValue(lon)
        else:
            self._gps_waypoints[target] = None
            self.spin_a.setValue(wx)
            self.spin_b.setValue(wy)

        self.canvas.set_waypoint(target, wx, wy)
        self._advance_target_combo()

    def _on_add_waypoint_clicked(self) -> None:
        if self._mission_active:
            return
        target = self._current_target_key()
        val_a = float(self.spin_a.value())
        val_b = float(self.spin_b.value())

        if self._coord_mode == 'gps':
            lat, lon = val_a, val_b
            self._gps_waypoints[target] = (lat, lon)
            wx, wy = gps_to_local(lat, lon, self._origin_lat, self._origin_lon)
        else:
            self._gps_waypoints[target] = None
            wx, wy = val_a, val_b

        self.canvas.set_waypoint(target, wx, wy)
        if not self.canvas.is_point_comfortably_visible(wx, wy):
            self.canvas.fit_to_content()
        self._advance_target_combo()

    def _advance_target_combo(self) -> None:
        idx = self.cmb_target.currentIndex()
        if idx + 1 < self.cmb_target.count():
            self.cmb_target.setCurrentIndex(idx + 1)

    def _on_clear_waypoints(self) -> None:
        if self._mission_active:
            return
        self.canvas.clear_waypoints()
        for k in self._gps_waypoints:
            self._gps_waypoints[k] = None
        self.cmb_target.setCurrentIndex(0)
        self._active_zone = None
        self._set_zone_alert('Rota temizlendi. Kare 1 / Kare 2 / Varış koordinatı bekleniyor.', neutral=True)

    def _on_toggle_ruler(self, checked: bool) -> None:
        self.canvas.set_ruler_enabled(checked)
        if checked:
            self.btn_ruler.setText('Mesafe Cetveli: Açık (2 Nokta)')
            self.lbl_ruler.setText('Mesafe: 1. noktayı tıkla...')
        else:
            self.btn_ruler.setText('Mesafe Cetveli: Kapalı')
            self.lbl_ruler.setText('Mesafe: — m')

    def _on_ruler_measured(self, x1: float, y1: float, x2: float, y2: float, dist: float) -> None:
        self.lbl_ruler.setText(f'Mesafe: {dist:.2f} m')

    def _on_toggle_sim(self, checked: bool) -> None:
        if self._competition_mode:
            checked = False
            self.btn_sim.setChecked(False)
        if checked:
            self.btn_sim.setText('Test Sim: Açık')
            if self._mission_active:
                self._sim_timer.start(int(self.DT_SEC * 1000))
        else:
            self.btn_sim.setText('Test Sim: Kapalı')
            self._sim_timer.stop()

    def _on_cycle_sim_speed(self) -> None:
        if self._sim_speed_mult < 2.0:
            self._sim_speed_mult = 4.0
            self.btn_sim_speed.setText('2.0 m/s (4x)')
        else:
            self._sim_speed_mult = 1.0
            self.btn_sim_speed.setText('0.5 m/s')

    def _on_clear_trail(self) -> None:
        self.canvas.clear_trail()
        self._update_telemetry_labels(depth_m=0.0, altitude_m=0.0)

    def _refresh_detection_list(self, select_last: bool = False) -> None:
        self.lst_detections.blockSignals(True)
        self.lst_detections.clear()
        for det in self._detections:
            self.lst_detections.addItem(
                f'#{det.obj_id} {det.label} ({det.zone}) {det.timestamp}'
            )
        self.lst_detections.blockSignals(False)

        if not self._detections:
            self.canvas.set_detections([], None)
            return

        row = len(self._detections) - 1 if select_last else max(0, self.lst_detections.currentRow())
        self.lst_detections.setCurrentRow(row)
        sel = self._detections[row]
        self.canvas.set_detections(self._detections, sel.obj_id)
        self._show_detection_details(sel)

    def _on_detection_selected(self, row: int) -> None:
        if 0 <= row < len(self._detections):
            sel = self._detections[row]
            self.canvas.set_detections(self._detections, sel.obj_id)
            self._show_detection_details(sel)
        else:
            self.canvas.set_detections(self._detections, None)

    def _on_add_sample_detection(self) -> None:
        if self._competition_mode:
            return
        base = self.canvas.waypoints.get('Kare 2') or self.canvas.waypoints.get('Kare 1')
        if base is not None:
            angle = (self._det_counter + 1) * 1.3
            nx = round(base[0] + 0.8 * math.cos(angle), 1)
            ny = round(base[1] + 0.8 * math.sin(angle), 1)
        else:
            nx = round(self.canvas.auv_x, 1)
            ny = round(self.canvas.auv_y, 1)

        self.register_detection(
            label='Hedef Obje',
            confidence=0.91,
            x=nx,
            y=ny,
        )

    def _set_zone_alert(self, text: str, neutral: bool = False) -> None:
        self.lbl_zone_alert.setText(text)
        if neutral:
            self.lbl_zone_alert.setStyleSheet(
                'background: #1e293b; color: #94a3b8; padding: 6px 8px; '
                'border-radius: 4px; font-weight: bold; font-size: 11px;'
            )
        else:
            self.lbl_zone_alert.setStyleSheet(
                'background: #064e3b; border: 1px solid #10b981; color: #a7f3d0; '
                'padding: 6px 8px; border-radius: 4px; font-weight: bold; font-size: 11px;'
            )

    def _is_inside_zone(self, name: str, x: float, y: float, wx: float, wy: float) -> bool:
        if name in ('Kare 1', 'Kare 2'):
            h = GridMapCanvas.SQUARE_HALF_M
            return abs(x - wx) <= h and abs(y - wy) <= h
        return math.hypot(x - wx, y - wy) <= GridMapCanvas.ARRIVAL_RADIUS_M

    def _check_zone_entry(self, x: float, y: float) -> None:
        entered_now: Optional[str] = None
        has_squares = any(self.canvas.waypoints.get(k) is not None for k in ('Kare 1', 'Kare 2'))
        visited_any_square = any(self._visited_zones[k] is not None for k in ('Kare 1', 'Kare 2'))

        for name in self.ROUTE_ORDER:
            if name == 'Varis' and has_squares and not visited_any_square:
                continue
            pt = self.canvas.waypoints.get(name)
            if pt is not None and self._is_inside_zone(name, x, y, pt[0], pt[1]):
                entered_now = name
                break

        ts = self._current_timestamp()
        if entered_now and entered_now != self._active_zone:
            self._active_zone = entered_now
            phrase = self._entry_phrase(entered_now)
            self._set_zone_alert(
                f'{ts} — {phrase}! ({x:.1f}m, {y:.1f}m)',
                neutral=False,
            )
            self._append_event(f'{phrase} ({x:.1f}, {y:.1f})m', timestamp=ts)
            if self._visited_zones[entered_now] is None:
                self._visited_zones[entered_now] = ts
                self._update_mission_checklist()
        elif not entered_now and self._active_zone is not None:
            prev = self._active_zone
            self._active_zone = None
            exit_msg = self._exit_phrase(prev)
            self._set_zone_alert(f'{ts} — {exit_msg}. Seyir sürüyor.', neutral=True)
            self._append_event(exit_msg, timestamp=ts)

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
        dist_m = self._trail_length_m()

        self.lbl_pos.setText(f'X: {x:+.2f} m | Y: {y:+.2f} m')
        if self._live_gps is None and self._coord_mode == 'gps':
            lat, lon = local_to_gps(x, y, self._origin_lat, self._origin_lon)
            self.lbl_gps.setText(f'Tahm. GPS: {lat:.6f}°, {lon:.6f}°')
        elif self._live_gps is None:
            self.lbl_gps.setText('GPS: Yerel mod (metre)')
        self.lbl_heading.setText(f'Yön: {yaw:+.1f}° | İz: {dist_m:.2f} m')
        self.lbl_alt_depth.setText(f'Derinlik: {depth_m:.2f} m | İrtifa: {altitude_m:.2f} m')

    def _step_simulation(self) -> None:
        if not self._mission_active or self._competition_mode:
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

        speed_mps = self.BASE_SPEED_MPS * self._sim_speed_mult
        step_dist = speed_mps * self.DT_SEC
        if dist <= max(step_dist, self.SIM_WAYPOINT_TOL_M):
            x, y = tx, ty
            self.canvas.update_auv_pose(x, y, yaw_deg)
            self._update_telemetry_labels(depth_m=depth_m, altitude_m=altitude_m)
            self._check_zone_entry(x, y)

            if self._route_index + 1 < len(route_pts):
                self._route_index += 1
            else:
                disp = self._display_name(target_name)
                self._finish_mission(
                    f'{disp} hedefine ulaşıldı! Son iz noktası kilitlendi.'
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