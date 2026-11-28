"""F1 Championship Edition — Interactive Track .tbf Viewer & Tier-1 Editor (PySide6).

  python -I tools/tbf_editor.py [<USRDIR | track.tbf | track.wad>] [--track <name>]

Milestone 1 (Viewer & Inspector):
  - Loads directly from <track>.wad (following runtime VFS precedence), loose .tbf, or a USRDIR folder
  - Hardware-smooth QGraphicsView 2D XZ track map with zoom/pan, scale bar, speed legend, hover readout
  - Toggleable layers: Sec 1 collision mesh (4 surface groups), Sec 3 splines (racing line, pitline,
    pitstop1..11, ingarage1..22), Sec 4 events, Sec 5 trackside positions, Sec 6a AI speed heatmap,
    Sec 6b AI gates (BE + decoded LE-bug), Sec 6c pit lane speeds, Sec 7 sectors & corner zones,
    Sec 8 track corridor ribbon
  - Synced 1D telemetry strip: AI center/left/right speeds, implied lateral G, elevation Y,
    corridor widths, sight distance, corner bands, and live crosshair sync to the 2D map

Milestone 2 (Tier-1 Interactive Editing + Undo/Redo):
  - Sec 6a AI Speeds: edit center/left/right speeds (km/h or m/s), start/end indices, live 3D Menger
    curvature & lateral G, batch corner scaling, and curvature-floor baker (also bakes Jerez's 0 m/s)
  - Sec 6c Pit Lane: edit pit-lane speed segments + inspect Sec 7 pitstop/ingarage metrics
  - Sec 7 Config: edit Sector 1/2/SF indices, track_param_149c, and 20 named corner zones
  - Sec 5 Positions: filter lists, edit X/Y/Z/Yaw, interactive drag-to-move on map, snap Y to track,
    add/duplicate/delete markers
  - Sec 8b Corridor: inspect & adjust left/right track-edge widths over any meter range
  - Lossless bit-exact Save .tbf, Mod-Pack Export (runtime/mods.cpp VFS-correct path), and JSON I/O
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import struct
import sys
from pathlib import Path
from typing import Any

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt, Signal

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))
import tbf  # noqa: E402
import wad  # noqa: E402

DEFAULT_USRDIRS = (
    Path(r"E:\Games\Formula One Championship Edition\PS3_GAME\USRDIR"),
)

DARK_QSS = """
QMainWindow, QWidget {
    background-color: #0e1117;
    color: #dce2ec;
    font-family: "Segoe UI", sans-serif;
    font-size: 9pt;
}
QMenuBar, QToolBar {
    background-color: #141923;
    border-bottom: 1px solid #262e3d;
    spacing: 4px;
    padding: 2px 4px;
}
QMenuBar::item:selected, QMenu::item:selected {
    background-color: #1f6feb;
    color: #ffffff;
}
QMenu {
    background-color: #161b22;
    border: 1px solid #303846;
}
QDockWidget::title {
    background-color: #161b22;
    padding: 5px 8px;
    font-weight: 600;
    border-bottom: 1px solid #262e3d;
}
QTabWidget::pane {
    border: 1px solid #262e3d;
    background-color: #121720;
}
QTabBar::tab {
    background-color: #161b22;
    color: #9aa4b2;
    padding: 6px 10px;
    border: 1px solid #262e3d;
    border-bottom: none;
    margin-right: 2px;
}
QTabBar::tab:selected {
    background-color: #1e2633;
    color: #ffffff;
    border-top: 2px solid #00d4ff;
}
QTableWidget, QListWidget {
    background-color: #0f141c;
    alternate-background-color: #141a24;
    gridline-color: #222936;
    border: 1px solid #262e3d;
    selection-background-color: #1f4b82;
    selection-color: #ffffff;
}
QHeaderView::section {
    background-color: #18202c;
    color: #b7c2d0;
    padding: 4px 6px;
    border: none;
    border-right: 1px solid #262e3d;
    border-bottom: 1px solid #262e3d;
    font-weight: 600;
}
QPushButton {
    background-color: #1f2836;
    color: #e6edf3;
    border: 1px solid #323d4f;
    border-radius: 4px;
    padding: 4px 10px;
}
QPushButton:hover { background-color: #293548; border-color: #4b5d78; }
QPushButton:pressed { background-color: #18202c; }
QPushButton:checked { background-color: #1f6feb; border-color: #58a6ff; color: #ffffff; }
QPushButton:disabled { color: #5b6575; background-color: #141923; }
QSpinBox, QDoubleSpinBox, QComboBox, QLineEdit {
    background-color: #0d1219;
    color: #e6edf3;
    border: 1px solid #303846;
    border-radius: 3px;
    padding: 2px 5px;
}
QGroupBox {
    border: 1px solid #262e3d;
    border-radius: 4px;
    margin-top: 8px;
    padding-top: 8px;
    font-weight: 600;
    color: #9dc7ff;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 8px;
    padding: 0 4px;
}
QStatusBar {
    background-color: #141923;
    border-top: 1px solid #262e3d;
    color: #b0bac9;
}
QSplitter::handle {
    background-color: #202736;
}
"""

# Turbo-inspired 7-stop LUT (50..320 km/h)
_SPEED_STOPS = (
    (0.00, (48, 18, 59)),
    (0.18, (65, 105, 225)),
    (0.36, (30, 195, 220)),
    (0.54, (80, 225, 110)),
    (0.72, (250, 215, 45)),
    (0.88, (245, 110, 30)),
    (1.00, (190, 25, 30)),
)


def speed_to_qcolor(kph: float, vmin: float = 50.0, vmax: float = 320.0) -> QtGui.QColor:
    if kph <= 0.5:
        return QtGui.QColor(115, 65, 140)  # unbaked (e.g. Jerez)
    t = max(0.0, min(1.0, (kph - vmin) / max(1.0, vmax - vmin)))
    for i in range(len(_SPEED_STOPS) - 1):
        t0, c0 = _SPEED_STOPS[i]
        t1, c1 = _SPEED_STOPS[i + 1]
        if t <= t1:
            u = (t - t0) / max(1e-9, t1 - t0)
            r = int(c0[0] + (c1[0] - c0[0]) * u)
            g = int(c0[1] + (c1[1] - c0[1]) * u)
            b = int(c0[2] + (c1[2] - c0[2]) * u)
            return QtGui.QColor(r, g, b)
    return QtGui.QColor(190, 25, 30)


POS_COLORS: dict[str, tuple[str, str]] = {
    "grid": ("#ffeb3b", "square"),
    "pits": ("#ff9100", "triangle"),
    "garage": ("#ff7043", "square"),
    "marshal": ("#76ff03", "circle"),
    "startlights": ("#ffffff", "diamond"),
    "podiummarker": ("#e040fb", "diamond"),
    "audio_mic": ("#40c4ff", "circle"),
    "audio_swoosh": ("#80d8ff", "circle"),
}


def pos_style(name: str) -> tuple[QtGui.QColor, str]:
    col, shape = POS_COLORS.get(name, ("#ffca28", "circle"))
    return QtGui.QColor(col), shape


# ---------------------------------------------------------------------------
# Undo Commands (Lossless, Reversible Tier-1 Mutations)
# ---------------------------------------------------------------------------

class EditAISpeedsCommand(QtGui.QUndoCommand):
    def __init__(self, editor: "TbfEditorWindow", new_speeds: list[tbf.AISpeedSeg], label: str = "Edit AI Speeds"):
        super().__init__(label)
        self.editor = editor
        self.old_speeds = copy.deepcopy(editor.tbf.ai_speeds)
        self.new_speeds = copy.deepcopy(new_speeds)

    def redo(self):
        self.editor.tbf.ai_speeds = copy.deepcopy(self.new_speeds)
        self.editor.on_data_mutated("ai_speeds")

    def undo(self):
        self.editor.tbf.ai_speeds = copy.deepcopy(self.old_speeds)
        self.editor.on_data_mutated("ai_speeds")


class EditPitSpeedsCommand(QtGui.QUndoCommand):
    def __init__(self, editor: "TbfEditorWindow", new_pits: list[tbf.PitSpeedSeg], label: str = "Edit Pit Speeds"):
        super().__init__(label)
        self.editor = editor
        self.old_pits = copy.deepcopy(editor.tbf.pit_speeds)
        self.new_pits = copy.deepcopy(new_pits)

    def redo(self):
        self.editor.tbf.pit_speeds = copy.deepcopy(self.new_pits)
        self.editor.on_data_mutated("pit_speeds")

    def undo(self):
        self.editor.tbf.pit_speeds = copy.deepcopy(self.old_pits)
        self.editor.on_data_mutated("pit_speeds")


class EditConfigCommand(QtGui.QUndoCommand):
    def __init__(self, editor: "TbfEditorWindow", new_raw: bytes, label: str = "Edit Track Config"):
        super().__init__(label)
        self.editor = editor
        self.old_raw = bytes(editor.tbf.config.raw)
        self.new_raw = bytes(new_raw)

    def redo(self):
        self.editor.tbf.config.raw[:] = self.new_raw
        self.editor.on_data_mutated("config")

    def undo(self):
        self.editor.tbf.config.raw[:] = self.old_raw
        self.editor.on_data_mutated("config")


class EditPositionListCommand(QtGui.QUndoCommand):
    def __init__(
        self,
        editor: "TbfEditorWindow",
        list_name: str,
        new_pts: list[tuple[float, float, float, float]],
        label: str = "Edit Positions",
    ):
        super().__init__(label)
        self.editor = editor
        self.list_name = list_name
        pl = editor.tbf.positions_by_name(list_name)
        assert pl is not None
        self.old_pts = pl.points()
        self.new_pts = list(new_pts)

    def redo(self):
        pl = self.editor.tbf.positions_by_name(self.list_name)
        if pl is not None:
            pl.set_points(self.new_pts)
        self.editor.on_data_mutated("positions")

    def undo(self):
        pl = self.editor.tbf.positions_by_name(self.list_name)
        if pl is not None:
            pl.set_points(self.old_pts)
        self.editor.on_data_mutated("positions")


class EditCorridorCommand(QtGui.QUndoCommand):
    def __init__(self, editor: "TbfEditorWindow", new_raw: bytes, label: str = "Edit Corridor Widths"):
        super().__init__(label)
        self.editor = editor
        self.old_raw = bytes(editor.tbf.profile.corridor_raw)
        self.new_raw = bytes(new_raw)

    def redo(self):
        self.editor.tbf.profile.corridor_raw = self.new_raw
        self.editor.on_data_mutated("corridor")

    def undo(self):
        self.editor.tbf.profile.corridor_raw = self.old_raw
        self.editor.on_data_mutated("corridor")


# ---------------------------------------------------------------------------
# Interactive QGraphicsScene Items
# ---------------------------------------------------------------------------

class AISegmentItem(QtWidgets.QGraphicsPathItem):
    """Clickable Sec 6a AI speed segment polyline on the 2D track map."""

    def __init__(self, seg_idx: int, path: QtGui.QPainterPath, color: QtGui.QColor, tooltip: str, on_click):
        super().__init__(path)
        self.seg_idx = seg_idx
        self._base_color = color
        self._selected = False
        self._hovered = False
        self._on_click = on_click
        self.setAcceptHoverEvents(True)
        self.setToolTip(tooltip)
        self.setZValue(40)
        self._update_pen()

    def shape(self) -> QtGui.QPainterPath:
        stroker = QtGui.QPainterPathStroker()
        stroker.setWidth(10.0)
        return stroker.createStroke(self.path())

    def set_selected_state(self, sel: bool):
        self._selected = sel
        self.setZValue(55 if sel else 40)
        self._update_pen()

    def set_base_color(self, color: QtGui.QColor, tooltip: str):
        self._base_color = color
        self.setToolTip(tooltip)
        self._update_pen()

    def _update_pen(self):
        if self._selected:
            pen = QtGui.QPen(QtGui.QColor("#ffffff"), 5.5)
        elif self._hovered:
            pen = QtGui.QPen(self._base_color.lighter(135), 4.5)
        else:
            pen = QtGui.QPen(self._base_color, 3.0)
        pen.setCosmetic(True)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        self.setPen(pen)

    def hoverEnterEvent(self, event):
        self._hovered = True
        self._update_pen()
        super().hoverEnterEvent(event)

    def hoverLeaveEvent(self, event):
        self._hovered = False
        self._update_pen()
        super().hoverLeaveEvent(event)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._on_click(self.seg_idx)
            event.accept()
            return
        super().mousePressEvent(event)


class PitSegmentItem(QtWidgets.QGraphicsPathItem):
    """Clickable Sec 6c pit-lane speed segment polyline."""

    def __init__(self, seg_idx: int, path: QtGui.QPainterPath, tooltip: str, on_click):
        super().__init__(path)
        self.seg_idx = seg_idx
        self._selected = False
        self._on_click = on_click
        self.setToolTip(tooltip)
        self.setZValue(44)
        self._update_pen()

    def shape(self) -> QtGui.QPainterPath:
        stroker = QtGui.QPainterPathStroker()
        stroker.setWidth(8.0)
        return stroker.createStroke(self.path())

    def set_selected_state(self, sel: bool):
        self._selected = sel
        self.setZValue(56 if sel else 44)
        self._update_pen()

    def _update_pen(self):
        pen = QtGui.QPen(QtGui.QColor("#ffea00" if self._selected else "#ff4081"), 4.2 if self._selected else 2.2)
        pen.setCosmetic(True)
        self.setPen(pen)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._on_click(self.seg_idx)
            event.accept()
            return
        super().mousePressEvent(event)


class PositionMarkerItem(QtWidgets.QGraphicsItem):
    """Interactive Sec 5 trackside marker with heading arrow and optional drag-to-move."""

    def __init__(
        self,
        list_name: str,
        index: int,
        x: float,
        y: float,
        z: float,
        yaw: float,
        color: QtGui.QColor,
        shape: str,
        on_select,
        on_moved,
    ):
        super().__init__()
        self.list_name = list_name
        self.index = index
        self.orig_y = y
        self.yaw = yaw
        self.color = color
        self.shape_kind = shape
        self._selected = False
        self._on_select = on_select
        self._on_moved = on_moved
        self._drag_start_pos: QtCore.QPointF | None = None

        self.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
        self.setPos(x, -z)
        self.setZValue(60)
        self.setToolTip(f"{list_name}[{index}]\nX={x:.2f}, Y={y:.2f}, Z={z:.2f}, Yaw={math.degrees(yaw):.1f}°")

    def set_draggable(self, enabled: bool):
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, enabled)
        self.setCursor(Qt.OpenHandCursor if enabled else Qt.PointingHandCursor)

    def set_selected_state(self, sel: bool):
        self._selected = sel
        self.setZValue(75 if sel else 60)
        self.update()

    def boundingRect(self) -> QtCore.QRectF:
        return QtCore.QRectF(-14, -14, 28, 28)

    def paint(self, painter: QtGui.QPainter, option, widget=None):
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        r = 6.0 if self._selected else 4.2
        outline = QtGui.QColor("#ffffff") if self._selected else QtGui.QColor("#0a0d12")
        painter.setPen(QtGui.QPen(outline, 1.8 if self._selected else 1.0))
        painter.setBrush(self.color)

        if self.shape_kind == "square":
            painter.drawRect(QtCore.QRectF(-r, -r, 2 * r, 2 * r))
        elif self.shape_kind == "triangle":
            poly = QtGui.QPolygonF([QtCore.QPointF(0, -r * 1.25), QtCore.QPointF(r * 1.1, r), QtCore.QPointF(-r * 1.1, r)])
            painter.drawPolygon(poly)
        elif self.shape_kind == "diamond":
            poly = QtGui.QPolygonF([
                QtCore.QPointF(0, -r * 1.3), QtCore.QPointF(r * 1.3, 0),
                QtCore.QPointF(0, r * 1.3), QtCore.QPointF(-r * 1.3, 0),
            ])
            painter.drawPolygon(poly)
        else:
            painter.drawEllipse(QtCore.QPointF(0, 0), r, r)

        # Heading tick in XZ plane (scene_x = +x, scene_y = -z)
        ax = math.sin(self.yaw) * (r + 5.5)
        ay = -math.cos(self.yaw) * (r + 5.5)
        painter.setPen(QtGui.QPen(QtGui.QColor("#ffffff") if self._selected else self.color.lighter(130), 1.4))
        painter.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(ax, ay))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._drag_start_pos = self.pos()
            self._on_select(self.list_name, self.index)
            if self.flags() & QtWidgets.QGraphicsItem.ItemIsMovable:
                super().mousePressEvent(event)
                return
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        if self._drag_start_pos is not None and (self.flags() & QtWidgets.QGraphicsItem.ItemIsMovable):
            new_p = self.pos()
            if (new_p - self._drag_start_pos).manhattanLength() > 0.05:
                self._on_moved(self.list_name, self.index, new_p.x(), -new_p.y())
            self._drag_start_pos = None


# ---------------------------------------------------------------------------
# 2D Interactive Track Map View
# ---------------------------------------------------------------------------

class TrackMapView(QtWidgets.QGraphicsView):
    """Smooth pan/zoom 2D XZ track viewport with HUD scale bar & speed legend."""

    hoveredMeterChanged = Signal(int, float, float)  # meter_idx, world_x, world_z

    def __init__(self, parent=None):
        super().__init__(parent)
        self.scene_obj = QtWidgets.QGraphicsScene(self)
        self.setScene(self.scene_obj)
        self.setRenderHints(QtGui.QPainter.Antialiasing | QtGui.QPainter.SmoothPixmapTransform)
        self.setViewportUpdateMode(QtWidgets.QGraphicsView.SmartViewportUpdate)
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QtWidgets.QGraphicsView.AnchorViewCenter)
        self.setBackgroundBrush(QtGui.QColor("#0e131b"))
        self.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.setMouseTracking(True)

        self._panning = False
        self._pan_start = QtCore.QPoint()
        self._rl_pts: list[tuple[float, float, float, float]] = []
        self._scrub_item: QtWidgets.QGraphicsEllipseItem | None = None
        self._range_highlight: QtWidgets.QGraphicsPathItem | None = None
        self._show_speed_legend = True

    def set_racing_line_cache(self, pts: list[tuple[float, float, float, float]]):
        self._rl_pts = pts

    def set_scrub_meter(self, meter_idx: int):
        if not self._rl_pts or meter_idx < 0 or meter_idx >= len(self._rl_pts):
            if self._scrub_item:
                self._scrub_item.setVisible(False)
            return
        x, _y, z, _w = self._rl_pts[meter_idx]
        if self._scrub_item is None:
            self._scrub_item = self.scene_obj.addEllipse(-6, -6, 12, 12)
            self._scrub_item.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
            self._scrub_item.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 2.0))
            self._scrub_item.setBrush(QtGui.QColor(0, 229, 255, 190))
            self._scrub_item.setZValue(90)
        self._scrub_item.setPos(x, -z)
        self._scrub_item.setVisible(True)

    def highlight_meter_range(self, start_idx: int, end_idx: int, color: str = "#00e5ff"):
        if self._range_highlight is not None:
            self.scene_obj.removeItem(self._range_highlight)
            self._range_highlight = None
        if not self._rl_pts or start_idx < 0 or end_idx < 0:
            return
        n = len(self._rl_pts)
        slen = (end_idx - start_idx) % n or n
        path = QtGui.QPainterPath()
        x0, _, z0, _ = self._rl_pts[start_idx % n]
        path.moveTo(x0, -z0)
        for k in range(1, slen + 1):
            x, _, z, _ = self._rl_pts[(start_idx + k) % n]
            path.lineTo(x, -z)
        pen = QtGui.QPen(QtGui.QColor(color), 6.0)
        pen.setCosmetic(True)
        pen.setCapStyle(Qt.RoundCap)
        self._range_highlight = self.scene_obj.addPath(path, pen)
        self._range_highlight.setZValue(52)

    def fit_track(self):
        rect = self.scene_obj.itemsBoundingRect()
        if rect.isValid() and rect.width() > 0:
            margin = max(rect.width(), rect.height()) * 0.06
            self.fitInView(rect.adjusted(-margin, -margin, margin, margin), Qt.KeepAspectRatio)

    def wheelEvent(self, event: QtGui.QWheelEvent):
        factor = 1.18 if event.angleDelta().y() > 0 else 1.0 / 1.18
        self.scale(factor, factor)

    def mousePressEvent(self, event: QtGui.QMouseEvent):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = True
            self._pan_start = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QtGui.QMouseEvent):
        if self._panning:
            delta = event.pos() - self._pan_start
            self._pan_start = event.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)
        if self._rl_pts:
            sp = self.mapToScene(event.pos())
            wx, wz = sp.x(), -sp.y()
            # Coarse + fine nearest racing-line meter search
            n = len(self._rl_pts)
            step = max(1, n // 400)
            best_i = 0
            best_d2 = float("inf")
            for i in range(0, n, step):
                px, _, pz, _ = self._rl_pts[i]
                d2 = (px - wx) ** 2 + (pz - wz) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_i = i
            for off in range(-step, step + 1):
                i = (best_i + off) % n
                px, _, pz, _ = self._rl_pts[i]
                d2 = (px - wx) ** 2 + (pz - wz) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_i = i
            self.hoveredMeterChanged.emit(best_i, wx, wz)

    def mouseReleaseEvent(self, event: QtGui.QMouseEvent):
        if self._panning and event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = False
            self.setCursor(Qt.ArrowCursor)
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def drawForeground(self, painter: QtGui.QPainter, rect: QtCore.QRectF):
        """Draw crisp HUD scale bar and AI speed colorbar in viewport coordinates."""
        painter.save()
        painter.resetTransform()
        vw, vh = self.viewport().width(), self.viewport().height()

        # Scale bar (bottom-left)
        px_per_m = abs(self.transform().m11())
        if px_per_m > 1e-4:
            target_px = 110.0
            raw_m = target_px / px_per_m
            nice = 10.0 ** math.floor(math.log10(max(1e-3, raw_m)))
            for mul in (1, 2, 5, 10):
                if nice * mul >= raw_m * 0.7:
                    bar_m = nice * mul
                    break
            else:
                bar_m = nice * 10
            bar_px = bar_m * px_per_m
            bx, by = 18, vh - 24
            painter.fillRect(QtCore.QRectF(bx - 8, by - 20, bar_px + 16, 30), QtGui.QColor(14, 17, 23, 195))
            painter.setPen(QtGui.QPen(QtGui.QColor("#dce2ec"), 2.0))
            painter.drawLine(QtCore.QPointF(bx, by), QtCore.QPointF(bx + bar_px, by))
            painter.drawLine(QtCore.QPointF(bx, by - 4), QtCore.QPointF(bx, by + 4))
            painter.drawLine(QtCore.QPointF(bx + bar_px, by - 4), QtCore.QPointF(bx + bar_px, by + 4))
            lbl = f"{bar_m:.0f} m" if bar_m >= 1 else f"{bar_m:.2f} m"
            painter.drawText(QtCore.QRectF(bx, by - 18, bar_px, 16), Qt.AlignCenter, lbl)

        # Speed heatmap legend (bottom-right)
        if self._show_speed_legend and vw > 360:
            lw, lh = 170, 10
            lx, ly = vw - lw - 20, vh - 32
            painter.fillRect(QtCore.QRectF(lx - 10, ly - 18, lw + 20, 40), QtGui.QColor(14, 17, 23, 195))
            grad = QtGui.QLinearGradient(lx, ly, lx + lw, ly)
            for t, (r, g, b) in _SPEED_STOPS:
                grad.setColorAt(t, QtGui.QColor(r, g, b))
            painter.fillRect(QtCore.QRectF(lx, ly, lw, lh), grad)
            painter.setPen(QtGui.QColor("#b7c2d0"))
            f = painter.font()
            f.setPointSize(7)
            painter.setFont(f)
            painter.drawText(QtCore.QRectF(lx, ly - 15, lw, 14), Qt.AlignCenter, "Sec 6a AI Target Speed (km/h)")
            painter.drawText(QtCore.QRectF(lx, ly + lh + 1, 40, 12), Qt.AlignLeft, "50")
            painter.drawText(QtCore.QRectF(lx + lw / 2 - 20, ly + lh + 1, 40, 12), Qt.AlignCenter, "185")
            painter.drawText(QtCore.QRectF(lx + lw - 40, ly + lh + 1, 40, 12), Qt.AlignRight, "320")
        painter.restore()


# ---------------------------------------------------------------------------
# Synced 1D Telemetry Strip Widget
# ---------------------------------------------------------------------------

class TelemetryStripWidget(QtWidgets.QWidget):
    """Fast QPainter 1D lap telemetry plot synced with the 2D track map."""

    meterHovered = Signal(int)
    segmentClicked = Signal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(148)
        self.setMaximumHeight(210)
        self.setMouseTracking(True)

        self._tbf: tbf.TbfFile | None = None
        self._mode = "ai_speed"  # ai_speed | elevation | corridor | lateral_g
        self._use_kph = True
        self._n_pts = 0
        self._spd_c: list[float] = []
        self._spd_l: list[float] = []
        self._spd_r: list[float] = []
        self._seg_of_meter: list[int] = []
        self._elev: list[float] = []
        self._curv: list[float] = []
        self._lat_g: list[float] = []
        self._corridor: list[tuple[float, float, float]] = []
        self._sight: list[tuple[int, int, int]] = []
        self._selected_seg = -1
        self._hover_meter = -1
        self._margin_l, self._margin_r, self._margin_t, self._margin_b = 48, 16, 22, 22

    def set_mode(self, mode: str):
        self._mode = mode
        self.update()

    def set_use_kph(self, use_kph: bool):
        self._use_kph = use_kph
        self.update()

    def set_selected_segment(self, idx: int):
        self._selected_seg = idx
        self.update()

    def set_hover_meter(self, m: int):
        if m != self._hover_meter:
            self._hover_meter = m
            self.update()

    def load_tbf(self, f: tbf.TbfFile, curv: list[float]):
        self._tbf = f
        self._curv = curv
        rl = f.spline_by_name("actualracingline")
        self._n_pts = rl.num_points if rl else 0
        self._elev = [p[1] for p in rl.points()] if rl else []
        self._corridor = f.profile.corridor_widths()
        self._sight = f.profile.sight_distances()
        self.refresh_speeds()

    def refresh_speeds(self):
        if self._tbf is None or self._n_pts <= 0:
            return
        n = self._n_pts
        self._spd_c = [0.0] * n
        self._spd_l = [0.0] * n
        self._spd_r = [0.0] * n
        self._seg_of_meter = [-1] * n
        self._lat_g = [0.0] * n
        for si, seg in enumerate(self._tbf.ai_speeds):
            slen = (seg.end_idx - seg.start_idx) % n or n
            for k in range(slen):
                m = (seg.start_idx + k) % n
                self._spd_c[m] = seg.speed_center
                self._spd_l[m] = seg.speed_left
                self._spd_r[m] = seg.speed_right
                self._seg_of_meter[m] = si
                if m < len(self._curv):
                    self._lat_g[m] = min(7.0, (seg.speed_center * seg.speed_center * self._curv[m]) / 9.81)
        self.update()

    def refresh_corridor(self):
        if self._tbf is not None:
            self._corridor = self._tbf.profile.corridor_widths()
            self.update()

    def _x_to_meter(self, x: float) -> int:
        if self._n_pts <= 0:
            return -1
        pw = max(1.0, self.width() - self._margin_l - self._margin_r)
        t = (x - self._margin_l) / pw
        if t < 0.0 or t > 1.0:
            return -1
        return min(self._n_pts - 1, max(0, int(t * (self._n_pts - 1))))

    def _meter_to_x(self, m: int) -> float:
        pw = max(1.0, self.width() - self._margin_l - self._margin_r)
        return self._margin_l + (m / max(1, self._n_pts - 1)) * pw

    def mouseMoveEvent(self, event: QtGui.QMouseEvent):
        m = self._x_to_meter(event.position().x())
        self._hover_meter = m
        self.meterHovered.emit(m)
        self.update()

    def leaveEvent(self, event):
        self._hover_meter = -1
        self.meterHovered.emit(-1)
        self.update()

    def mousePressEvent(self, event: QtGui.QMouseEvent):
        if event.button() == Qt.LeftButton:
            m = self._x_to_meter(event.position().x())
            if 0 <= m < len(self._seg_of_meter) and self._seg_of_meter[m] >= 0:
                self.segmentClicked.emit(self._seg_of_meter[m])

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing, True)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor("#11161f"))

        if self._tbf is None or self._n_pts <= 1:
            p.setPen(QtGui.QColor("#788394"))
            p.drawText(self.rect(), Qt.AlignCenter, "Open a track .tbf or USRDIR to view telemetry")
            return

        ml, mr, mt, mb = self._margin_l, self._margin_r, self._margin_t, self._margin_b
        pw = max(1.0, w - ml - mr)
        ph = max(1.0, h - mt - mb)
        plot = QtCore.QRectF(ml, mt, pw, ph)
        p.fillRect(plot, QtGui.QColor("#0d1219"))

        # Corner zone background bands (Sec 7)
        for cs, ce in self._tbf.config.active_corner_ranges():
            x0, x1 = self._meter_to_x(cs), self._meter_to_x(ce)
            if x1 >= x0:
                p.fillRect(QtCore.QRectF(x0, mt, max(1.0, x1 - x0), ph), QtGui.QColor(255, 255, 255, 14))

        # Selected AI segment highlight band
        if 0 <= self._selected_seg < len(self._tbf.ai_speeds):
            seg = self._tbf.ai_speeds[self._selected_seg]
            s, e = seg.start_idx, seg.end_idx
            if e >= s:
                x0, x1 = self._meter_to_x(s), self._meter_to_x(e)
                p.fillRect(QtCore.QRectF(x0, mt, max(2.0, x1 - x0), ph), QtGui.QColor(0, 212, 255, 48))
            else:
                x0, x1 = self._meter_to_x(s), self._meter_to_x(self._n_pts - 1)
                p.fillRect(QtCore.QRectF(x0, mt, max(2.0, x1 - x0), ph), QtGui.QColor(0, 212, 255, 48))
                x2, x3 = self._meter_to_x(0), self._meter_to_x(e)
                p.fillRect(QtCore.QRectF(x2, mt, max(2.0, x3 - x2), ph), QtGui.QColor(0, 212, 255, 48))

        # Sector split vertical markers
        s1, s2, _ = self._tbf.config.sector_indices
        p.setPen(QtGui.QPen(QtGui.QColor("#38a169"), 1.0, Qt.DashLine))
        for lbl, idx in (("S1", s1), ("S2", s2)):
            if 0 < idx < self._n_pts:
                sx = self._meter_to_x(idx)
                p.drawLine(QtCore.QPointF(sx, mt), QtCore.QPointF(sx, mt + ph))
                p.drawText(QtCore.QPointF(sx + 3, mt + 11), lbl)

        def draw_series(vals: list[float], ymin: float, ymax: float, color: str, width: float = 1.4):
            if not vals:
                return
            span = max(1e-6, ymax - ymin)
            step = max(1, len(vals) // max(1, int(pw)))
            path = QtGui.QPainterPath()
            first = True
            for i in range(0, len(vals), step):
                vx = self._meter_to_x(i)
                vy = mt + ph - ((vals[i] - ymin) / span) * ph
                vy = max(mt, min(mt + ph, vy))
                if first:
                    path.moveTo(vx, vy)
                    first = False
                else:
                    path.lineTo(vx, vy)
            p.setPen(QtGui.QPen(QtGui.QColor(color), width))
            p.drawPath(path)

        # Horizontal gridlines & curves by mode
        if self._mode == "ai_speed":
            scale = 3.6 if self._use_kph else 1.0
            unit = "km/h" if self._use_kph else "m/s"
            ymax = 360.0 if self._use_kph else 100.0
            ymin = 0.0
            title = f"Sec 6a AI Speeds ({unit})  —  Yellow: Center | Cyan: Left | Coral: Right   (Click to select segment)"
            draw_series([v * scale for v in self._spd_l], ymin, ymax, "#4fc3f7", 1.0)
            draw_series([v * scale for v in self._spd_r], ymin, ymax, "#ff8a65", 1.0)
            draw_series([v * scale for v in self._spd_c], ymin, ymax, "#ffd54f", 1.8)
            yticks = [0, 90, 180, 270, 360] if self._use_kph else [0, 25, 50, 75, 100]
        elif self._mode == "lateral_g":
            ymin, ymax = 0.0, 6.0
            title = "Implied Lateral Acceleration (G) from Sec 6a Speed × 3D Menger Curvature (k85)"
            draw_series(self._lat_g, ymin, ymax, "#ff6e40", 1.6)
            yticks = [0, 1.5, 3.0, 4.5, 6.0]
        elif self._mode == "elevation":
            lo = min(self._elev) if self._elev else 0.0
            hi = max(self._elev) if self._elev else 10.0
            pad = max(1.0, (hi - lo) * 0.1)
            ymin, ymax = lo - pad, hi + pad
            title = f"Sec 3 actualracingline Elevation Y (m)  —  Range: {hi - lo:.2f} m"
            draw_series(self._elev, ymin, ymax, "#4db6ac", 1.7)
            yticks = [round(lo, 1), round((lo + hi) / 2, 1), round(hi, 1)]
        else:  # corridor
            l_vals = [c[0] for c in self._corridor]
            r_vals = [c[1] for c in self._corridor]
            ymin = min(r_vals, default=-10.0) - 1.0
            ymax = max(l_vals, default=10.0) + 1.0
            title = "Sec 8b Per-Meter Corridor Width (m)  —  Blue: Left (+m) / Right (-m) | Purple: Sight dist"
            # Zero line
            zy = mt + ph - ((0.0 - ymin) / max(1e-6, ymax - ymin)) * ph
            p.setPen(QtGui.QPen(QtGui.QColor("#3a4558"), 1.0, Qt.DashLine))
            p.drawLine(QtCore.QPointF(ml, zy), QtCore.QPointF(ml + pw, zy))
            draw_series(l_vals, ymin, ymax, "#64b5f6", 1.5)
            draw_series(r_vals, ymin, ymax, "#42a5f5", 1.5)
            # Sight distance normalized into plot height
            if self._sight:
                s_vals = [s[0] for s in self._sight]
                s_max = max(1.0, max(s_vals))
                draw_series([ymin + (sv / s_max) * (ymax - ymin) for sv in s_vals], ymin, ymax, "#ba68c8", 1.0)
            yticks = [round(ymin, 1), 0.0, round(ymax, 1)]

        # Y axis ticks & title
        f = p.font()
        f.setPointSize(7)
        p.setFont(f)
        for yv in yticks:
            yy = mt + ph - ((yv - ymin) / max(1e-6, ymax - ymin)) * ph
            p.setPen(QtGui.QColor("#232b38"))
            p.drawLine(QtCore.QPointF(ml, yy), QtCore.QPointF(ml + pw, yy))
            p.setPen(QtGui.QColor("#8c98a9"))
            p.drawText(QtCore.QRectF(2, yy - 7, ml - 6, 14), Qt.AlignRight | Qt.AlignVCenter, f"{yv:g}")

        # X axis distance ticks
        step_m = 500 if self._n_pts > 2500 else 250
        for xm in range(0, self._n_pts, step_m):
            xx = self._meter_to_x(xm)
            p.setPen(QtGui.QColor("#8c98a9"))
            p.drawText(QtCore.QRectF(xx - 20, mt + ph + 2, 42, 16), Qt.AlignCenter, f"{xm}m")

        # Title bar
        p.setPen(QtGui.QColor("#dce2ec"))
        p.drawText(QtCore.QRectF(ml, 2, pw, 18), Qt.AlignLeft | Qt.AlignVCenter, title)
        p.setPen(QtGui.QColor("#2c3545"))
        p.drawRect(plot)

        # Hover cursor line & live readout
        if 0 <= self._hover_meter < self._n_pts:
            hx = self._meter_to_x(self._hover_meter)
            p.setPen(QtGui.QPen(QtGui.QColor("#00e5ff"), 1.2))
            p.drawLine(QtCore.QPointF(hx, mt), QtCore.QPointF(hx, mt + ph))
            si = self._seg_of_meter[self._hover_meter] if self._hover_meter < len(self._seg_of_meter) else -1
            sc = self._spd_c[self._hover_meter] * (3.6 if self._use_kph else 1.0)
            unit = "km/h" if self._use_kph else "m/s"
            cw = self._corridor[self._hover_meter] if self._hover_meter < len(self._corridor) else (0, 0, 0)
            info = f" {self._hover_meter}m | Seg #{si} | {sc:.1f} {unit} | W={cw[0]-cw[1]:.1f}m "
            tw = p.fontMetrics().horizontalAdvance(info) + 6
            tx = min(ml + pw - tw - 2, max(ml + 2, hx + 6))
            p.fillRect(QtCore.QRectF(tx, mt + 2, tw, 15), QtGui.QColor(14, 17, 23, 220))
            p.setPen(QtGui.QColor("#00e5ff"))
            p.drawText(QtCore.QRectF(tx, mt + 2, tw, 15), Qt.AlignCenter, info)


# ---------------------------------------------------------------------------
# Main Window
# ---------------------------------------------------------------------------

class TbfEditorWindow(QtWidgets.QMainWindow):
    def __init__(self, initial_path: Path | None = None, initial_track: str | None = None):
        super().__init__()
        self.setWindowTitle("F1 CE Track .tbf Editor")
        self.resize(1540, 920)

        self.usrdir: Path | None = None
        self.current_track: str = ""
        self.current_source: str = "loose"  # "wad" | "loose"
        self.current_file_path: Path | None = None
        self.tbf: tbf.TbfFile | None = None
        self._curv: list[float] = []
        self._use_kph: bool = True
        self._syncing = False

        self.undo_stack = QtGui.QUndoStack(self)
        self.undo_stack.cleanChanged.connect(self._update_window_title)

        # Scene item registries
        self._layer_groups: dict[str, list[QtWidgets.QGraphicsItem]] = {}
        self._ai_items: list[AISegmentItem] = []
        self._pit_items: list[PitSegmentItem] = []
        self._pos_items: dict[tuple[str, int], PositionMarkerItem] = {}
        self._selected_ai_seg: int = -1
        self._selected_pit_seg: int = -1
        self._selected_pos_key: tuple[str, int] | None = None

        self._build_ui()
        self._build_menus()

        # Startup path discovery
        self._startup_load(initial_path, initial_track)

    # ------------------------------------------------------------------ UI Construction
    def _build_ui(self):
        # Central widget: vertical splitter (2D Map top, 1D Telemetry Strip bottom)
        center = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(center)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(0)

        self.map_view = TrackMapView()
        self.map_view.hoveredMeterChanged.connect(self._on_map_hovered)

        # Telemetry header bar + strip
        tele_box = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(tele_box)
        tl.setContentsMargins(4, 2, 4, 4)
        tl.setSpacing(2)
        tbar = QtWidgets.QHBoxLayout()
        tbar.addWidget(QtWidgets.QLabel("<b>Telemetry Strip:</b>"))
        self.tele_mode_combo = QtWidgets.QComboBox()
        self.tele_mode_combo.addItem("AI Target Speeds (Sec 6a)", "ai_speed")
        self.tele_mode_combo.addItem("Implied Lateral G (3D Menger)", "lateral_g")
        self.tele_mode_combo.addItem("Elevation Y (Sec 3)", "elevation")
        self.tele_mode_combo.addItem("Corridor Width & Sight Dist (Sec 8)", "corridor")
        self.tele_mode_combo.currentIndexChanged.connect(
            lambda: self.telemetry.set_mode(self.tele_mode_combo.currentData())
        )
        tbar.addWidget(self.tele_mode_combo)
        self.lbl_track_meta = QtWidgets.QLabel("")
        self.lbl_track_meta.setStyleSheet("color: #9aa4b2;")
        self.lbl_track_meta.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.lbl_track_meta.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        tbar.addWidget(self.lbl_track_meta, 1)
        tl.addLayout(tbar)

        self.telemetry = TelemetryStripWidget()
        self.telemetry.meterHovered.connect(self.map_view.set_scrub_meter)
        self.telemetry.segmentClicked.connect(self.select_ai_segment)
        tl.addWidget(self.telemetry)

        vsplit = QtWidgets.QSplitter(Qt.Vertical)
        vsplit.addWidget(self.map_view)
        vsplit.addWidget(tele_box)
        vsplit.setStretchFactor(0, 4)
        vsplit.setStretchFactor(1, 1)
        cl.addWidget(vsplit)
        self.setCentralWidget(center)

        # Left Dock: Tracks + Layer Visibility
        left_dock = QtWidgets.QDockWidget("Tracks && Layers", self)
        left_dock.setAllowedAreas(Qt.LeftDockWidgetArea | Qt.RightDockWidgetArea)
        left_w = QtWidgets.QWidget()
        ll = QtWidgets.QVBoxLayout(left_w)
        ll.setContentsMargins(6, 6, 6, 6)
        ll.setSpacing(6)

        usr_row = QtWidgets.QHBoxLayout()
        self.btn_open_usr = QtWidgets.QPushButton("USRDIR...")
        self.btn_open_usr.clicked.connect(self.action_open_usrdir)
        self.btn_open_file = QtWidgets.QPushButton("Open .tbf/.wad...")
        self.btn_open_file.clicked.connect(self.action_open_file)
        usr_row.addWidget(self.btn_open_usr)
        usr_row.addWidget(self.btn_open_file)
        ll.addLayout(usr_row)

        self.track_list = QtWidgets.QListWidget()
        self.track_list.setMaximumHeight(260)
        self.track_list.itemClicked.connect(self._on_track_list_clicked)
        ll.addWidget(self.track_list)

        layer_grp = QtWidgets.QGroupBox("Map Layers")
        gl = QtWidgets.QVBoxLayout(layer_grp)
        gl.setSpacing(3)
        self.layer_checks: dict[str, QtWidgets.QCheckBox] = {}
        layer_defs = [
            ("mesh_asphalt", "Sec 1: Asphalt (0x01–0x02)", True),
            ("mesh_kerb_pit", "Sec 1: Kerbs / Pit / Apron", True),
            ("mesh_runoff", "Sec 1: Grass / Gravel / Runoff", True),
            ("mesh_walls", "Sec 1: Barriers / Special", True),
            ("corridor", "Sec 8b: Track Corridor Edges", True),
            ("ai_speeds", "Sec 6a: AI Speed Heatmap", True),
            ("ai_gates", "Sec 6b: AI Gates (BE + LE-bug)", False),
            ("pit_speeds", "Sec 6c: Pit Speed Segments", True),
            ("pit_splines", "Sec 3: Pitstop && Garage Splines", False),
            ("sectors", "Sec 7: Sectors && Corner Zones", True),
            ("events", "Sec 4: Spline Event Triggers", False),
            ("positions_core", "Sec 5: Core (Grid/Pits/Marshal)", True),
            ("positions_props", "Sec 5: Props && Audio Markers", False),
        ]
        for key, title, default_on in layer_defs:
            cb = QtWidgets.QCheckBox(title)
            cb.setChecked(default_on)
            cb.toggled.connect(lambda checked, k=key: self._set_layer_visible(k, checked))
            self.layer_checks[key] = cb
            gl.addWidget(cb)

        preset_row = QtWidgets.QHBoxLayout()
        b_all = QtWidgets.QPushButton("All")
        b_all.clicked.connect(lambda: self._apply_layer_preset("all"))
        b_ai = QtWidgets.QPushButton("AI Focus")
        b_ai.clicked.connect(lambda: self._apply_layer_preset("ai"))
        b_pos = QtWidgets.QPushButton("Positions")
        b_pos.clicked.connect(lambda: self._apply_layer_preset("pos"))
        preset_row.addWidget(b_all)
        preset_row.addWidget(b_ai)
        preset_row.addWidget(b_pos)
        gl.addLayout(preset_row)
        ll.addWidget(layer_grp)
        ll.addStretch(1)

        left_dock.setWidget(left_w)
        left_dock.setMinimumWidth(235)
        left_dock.setMaximumWidth(275)
        self.addDockWidget(Qt.LeftDockWidgetArea, left_dock)

        # Right Dock: Tabbed Tier-1 Inspector & Editor
        right_dock = QtWidgets.QDockWidget("Tier-1 Inspector && Editor", self)
        right_dock.setAllowedAreas(Qt.LeftDockWidgetArea | Qt.RightDockWidgetArea)
        self.tabs = QtWidgets.QTabWidget()
        self._build_tab_ai()
        self._build_tab_pit()
        self._build_tab_config()
        self._build_tab_positions()
        self._build_tab_corridor()
        right_dock.setWidget(self.tabs)
        right_dock.setMinimumWidth(430)
        right_dock.setMaximumWidth(490)
        self.addDockWidget(Qt.RightDockWidgetArea, right_dock)

        # Toolbar
        tb = self.addToolBar("Main")
        tb.setMovable(False)
        self.act_fit = tb.addAction("Fit View (F)")
        self.act_fit.setShortcut("F")
        self.act_fit.triggered.connect(self.map_view.fit_track)

        tb.addSeparator()
        self.act_undo = self.undo_stack.createUndoAction(self, "Undo")
        self.act_undo.setShortcut(QtGui.QKeySequence.Undo)
        self.act_redo = self.undo_stack.createRedoAction(self, "Redo")
        self.act_redo.setShortcut(QtGui.QKeySequence.Redo)
        tb.addAction(self.act_undo)
        tb.addAction(self.act_redo)

        tb.addSeparator()
        self.btn_units = QtWidgets.QPushButton("Units: km/h")
        self.btn_units.setCheckable(True)
        self.btn_units.setChecked(True)
        self.btn_units.toggled.connect(self._toggle_units)
        tb.addWidget(self.btn_units)

        tb.addSeparator()
        self.btn_save = QtWidgets.QPushButton("Save .tbf As...")
        self.btn_save.clicked.connect(self.action_save_tbf_as)
        tb.addWidget(self.btn_save)
        self.btn_export_mod = QtWidgets.QPushButton("Export to Mod Pack...")
        self.btn_export_mod.clicked.connect(self.action_export_mod_pack)
        tb.addWidget(self.btn_export_mod)

        # Status bar
        self.status_bar = self.statusBar()
        self.lbl_status_coord = QtWidgets.QLabel("Ready")
        self.status_bar.addPermanentWidget(self.lbl_status_coord)

    def _build_menus(self):
        mb = self.menuBar()
        fm = mb.addMenu("&File")
        fm.addAction("Open Game USRDIR...", self.action_open_usrdir)
        fm.addAction("Open .tbf or <track>.wad...", self.action_open_file)
        fm.addSeparator()
        fm.addAction("Save .tbf As...", self.action_save_tbf_as, QtGui.QKeySequence.SaveAs)
        fm.addAction("Export to Mod Pack (MODS/<pack>)...", self.action_export_mod_pack)
        fm.addSeparator()
        fm.addAction("Export Editable JSON...", self.action_export_json)
        fm.addAction("Import Editable JSON...", self.action_import_json)
        fm.addSeparator()
        fm.addAction("Verify Bit-Exact Round-Trip", self.action_verify_roundtrip)
        fm.addSeparator()
        fm.addAction("Quit", self.close, QtGui.QKeySequence.Quit)

        em = mb.addMenu("&Edit")
        em.addAction(self.act_undo)
        em.addAction(self.act_redo)

        vm = mb.addMenu("&View")
        vm.addAction(self.act_fit)

    # ------------------------------------------------------------------ Tab 1: AI Speeds (Sec 6a)
    def _build_tab_ai(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setSpacing(6)

        note = QtWidgets.QLabel(
            "Tip: Set F1CE_AI_PACE=0 (Original) when testing custom .tbf AI speeds so runtime "
            "pace balancing in hle_ai.cpp does not multiply on top of your edits."
        )
        note.setWordWrap(True)
        note.setStyleSheet("background-color: #182334; border: 1px solid #2b4568; padding: 5px; border-radius: 4px; color: #9dc7ff;")
        lay.addWidget(note)

        self.ai_table = QtWidgets.QTableWidget(0, 7)
        self.ai_table.setHorizontalHeaderLabels(["#", "Start..End", "Len", "Center", "Left", "Right", "Lat G"])
        self.ai_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.ai_table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.ai_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.ai_table.setAlternatingRowColors(True)
        self.ai_table.verticalHeader().setVisible(False)
        self.ai_table.horizontalHeader().setStretchLastSection(True)
        self.ai_table.itemSelectionChanged.connect(self._on_ai_table_selected)
        lay.addWidget(self.ai_table, 3)

        # Selected segment editor
        ed_grp = QtWidgets.QGroupBox("Selected AI Segment")
        grid = QtWidgets.QGridLayout(ed_grp)
        self.lbl_ai_sel = QtWidgets.QLabel("None selected")
        grid.addWidget(self.lbl_ai_sel, 0, 0, 1, 4)

        self.sp_ai_c = QtWidgets.QDoubleSpinBox()
        self.sp_ai_l = QtWidgets.QDoubleSpinBox()
        self.sp_ai_r = QtWidgets.QDoubleSpinBox()
        for sp in (self.sp_ai_c, self.sp_ai_l, self.sp_ai_r):
            sp.setRange(0.0, 400.0)
            sp.setDecimals(2)
            sp.setSingleStep(1.0)
        grid.addWidget(QtWidgets.QLabel("Center:"), 1, 0); grid.addWidget(self.sp_ai_c, 1, 1)
        grid.addWidget(QtWidgets.QLabel("Left:"), 1, 2); grid.addWidget(self.sp_ai_l, 1, 3)
        grid.addWidget(QtWidgets.QLabel("Right:"), 2, 0); grid.addWidget(self.sp_ai_r, 2, 1)

        self.cb_ai_proportional = QtWidgets.QCheckBox("Keep L/R ratio")
        self.cb_ai_proportional.setChecked(True)
        grid.addWidget(self.cb_ai_proportional, 2, 2, 1, 2)

        self.sp_ai_start = QtWidgets.QSpinBox(); self.sp_ai_start.setRange(0, 20000)
        self.sp_ai_end = QtWidgets.QSpinBox(); self.sp_ai_end.setRange(0, 20000)
        grid.addWidget(QtWidgets.QLabel("Start m:"), 3, 0); grid.addWidget(self.sp_ai_start, 3, 1)
        grid.addWidget(QtWidgets.QLabel("End m:"), 3, 2); grid.addWidget(self.sp_ai_end, 3, 3)

        btn_apply_seg = QtWidgets.QPushButton("Apply Segment Edit")
        btn_apply_seg.clicked.connect(self._apply_ai_segment_edit)
        grid.addWidget(btn_apply_seg, 4, 0, 1, 4)
        lay.addWidget(ed_grp)

        # Batch AI tools
        batch_grp = QtWidgets.QGroupBox("Batch AI Tuning && Curvature Baker")
        bl = QtWidgets.QGridLayout(batch_grp)
        self.sp_scale_pct = QtWidgets.QDoubleSpinBox()
        self.sp_scale_pct.setRange(-40.0, 40.0)
        self.sp_scale_pct.setValue(3.0)
        self.sp_scale_pct.setSuffix(" %")
        self.sp_scale_cap = QtWidgets.QDoubleSpinBox()
        self.sp_scale_cap.setRange(50.0, 360.0)
        self.sp_scale_cap.setValue(302.0)
        self.sp_scale_cap.setSuffix(" km/h")
        btn_scale = QtWidgets.QPushButton("Scale Corners (< cap)")
        btn_scale.clicked.connect(self._batch_scale_ai)
        bl.addWidget(QtWidgets.QLabel("Delta:"), 0, 0); bl.addWidget(self.sp_scale_pct, 0, 1)
        bl.addWidget(QtWidgets.QLabel("Below:"), 0, 2); bl.addWidget(self.sp_scale_cap, 0, 3)
        bl.addWidget(btn_scale, 1, 0, 1, 4)

        self.sp_g_slow = QtWidgets.QDoubleSpinBox(); self.sp_g_slow.setRange(1.5, 5.5); self.sp_g_slow.setValue(3.20); self.sp_g_slow.setSuffix(" G")
        self.sp_g_fast = QtWidgets.QDoubleSpinBox(); self.sp_g_fast.setRange(1.5, 6.0); self.sp_g_fast.setValue(3.65); self.sp_g_fast.setSuffix(" G")
        btn_floor = QtWidgets.QPushButton("Lift Under-Baked Corners (Floor)")
        btn_floor.clicked.connect(lambda: self._batch_bake_curvature(floor_only=True))
        btn_bake = QtWidgets.QPushButton("Full Bake from Curvature (incl. Jerez)")
        btn_bake.clicked.connect(lambda: self._batch_bake_curvature(floor_only=False))
        bl.addWidget(QtWidgets.QLabel("Slow G:"), 2, 0); bl.addWidget(self.sp_g_slow, 2, 1)
        bl.addWidget(QtWidgets.QLabel("Fast G:"), 2, 2); bl.addWidget(self.sp_g_fast, 2, 3)
        bl.addWidget(btn_floor, 3, 0, 1, 2)
        bl.addWidget(btn_bake, 3, 2, 1, 2)
        lay.addWidget(batch_grp)

        self.tabs.addTab(w, "AI Speeds")

    # ------------------------------------------------------------------ Tab 2: Pit Lane (Sec 6c + Sec 7)
    def _build_tab_pit(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        self.pit_table = QtWidgets.QTableWidget(0, 5)
        self.pit_table.setHorizontalHeaderLabels(["#", "Start", "End", "Len (m)", "Speed"])
        self.pit_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.pit_table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.pit_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.pit_table.setAlternatingRowColors(True)
        self.pit_table.verticalHeader().setVisible(False)
        self.pit_table.horizontalHeader().setStretchLastSection(True)
        self.pit_table.itemSelectionChanged.connect(self._on_pit_table_selected)
        lay.addWidget(self.pit_table, 2)

        pg = QtWidgets.QGroupBox("Selected Pit Segment (Sec 6c)")
        pl = QtWidgets.QGridLayout(pg)
        self.sp_pit_speed = QtWidgets.QDoubleSpinBox(); self.sp_pit_speed.setRange(1.0, 360.0); self.sp_pit_speed.setDecimals(2)
        self.sp_pit_start = QtWidgets.QSpinBox(); self.sp_pit_start.setRange(0, 10000)
        self.sp_pit_end = QtWidgets.QSpinBox(); self.sp_pit_end.setRange(0, 10000)
        self.sp_pit_len = QtWidgets.QDoubleSpinBox(); self.sp_pit_len.setRange(0.0, 10000.0); self.sp_pit_len.setDecimals(2)
        pl.addWidget(QtWidgets.QLabel("Speed:"), 0, 0); pl.addWidget(self.sp_pit_speed, 0, 1)
        pl.addWidget(QtWidgets.QLabel("Length m:"), 0, 2); pl.addWidget(self.sp_pit_len, 0, 3)
        pl.addWidget(QtWidgets.QLabel("Start idx:"), 1, 0); pl.addWidget(self.sp_pit_start, 1, 1)
        pl.addWidget(QtWidgets.QLabel("End idx:"), 1, 2); pl.addWidget(self.sp_pit_end, 1, 3)
        b_pit = QtWidgets.QPushButton("Apply Pit Segment Edit")
        b_pit.clicked.connect(self._apply_pit_segment_edit)
        pl.addWidget(b_pit, 2, 0, 1, 4)
        lay.addWidget(pg)

        lay.addWidget(QtWidgets.QLabel("<b>Sec 7 Pitstop1..11 Metrics (read-only reference):</b>"))
        self.pitstop_ref_table = QtWidgets.QTableWidget(0, 4)
        self.pitstop_ref_table.setHorizontalHeaderLabels(["Spline", "Speed", "Length (f32)", "Len (u32)"])
        self.pitstop_ref_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.pitstop_ref_table.verticalHeader().setVisible(False)
        self.pitstop_ref_table.horizontalHeader().setStretchLastSection(True)
        lay.addWidget(self.pitstop_ref_table, 2)

        self.tabs.addTab(w, "Pit Lane")

    # ------------------------------------------------------------------ Tab 3: Sectors & Corners (Sec 7)
    def _build_tab_config(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        sg = QtWidgets.QGroupBox("Sector Splits && Scalars (Sec 7 +0x1490..+0x149F)")
        sl = QtWidgets.QGridLayout(sg)
        self.sp_sec1 = QtWidgets.QSpinBox(); self.sp_sec1.setRange(0, 20000)
        self.sp_sec2 = QtWidgets.QSpinBox(); self.sp_sec2.setRange(0, 20000)
        self.sp_sec3 = QtWidgets.QSpinBox(); self.sp_sec3.setRange(0, 20000)
        self.sp_param149c = QtWidgets.QDoubleSpinBox(); self.sp_param149c.setRange(0.0, 500.0); self.sp_param149c.setDecimals(2)
        sl.addWidget(QtWidgets.QLabel("Sector 1 (m):"), 0, 0); sl.addWidget(self.sp_sec1, 0, 1)
        sl.addWidget(QtWidgets.QLabel("Sector 2 (m):"), 0, 2); sl.addWidget(self.sp_sec2, 0, 3)
        sl.addWidget(QtWidgets.QLabel("Start/Finish (m):"), 1, 0); sl.addWidget(self.sp_sec3, 1, 1)
        sl.addWidget(QtWidgets.QLabel("param_149c:"), 1, 2); sl.addWidget(self.sp_param149c, 1, 3)
        b_cfg = QtWidgets.QPushButton("Apply Sector / Scalar Changes")
        b_cfg.clicked.connect(self._apply_sector_config_edit)
        sl.addWidget(b_cfg, 2, 0, 1, 4)
        lay.addWidget(sg)

        cg = QtWidgets.QGroupBox("Named Corner Zones (Sec 7 +0x1754, 20 slots, read by 0x1D5A04)")
        cl = QtWidgets.QVBoxLayout(cg)
        self.corner_table = QtWidgets.QTableWidget(20, 4)
        self.corner_table.setHorizontalHeaderLabels(["Slot", "Start (m)", "End (m)", "Length (m)"])
        self.corner_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.corner_table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.corner_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.corner_table.setAlternatingRowColors(True)
        self.corner_table.verticalHeader().setVisible(False)
        self.corner_table.horizontalHeader().setStretchLastSection(True)
        self.corner_table.itemSelectionChanged.connect(self._on_corner_selected)
        cl.addWidget(self.corner_table)

        crow = QtWidgets.QHBoxLayout()
        self.sp_c_start = QtWidgets.QSpinBox(); self.sp_c_start.setRange(-2, 20000)
        self.sp_c_end = QtWidgets.QSpinBox(); self.sp_c_end.setRange(-2, 20000)
        b_c_set = QtWidgets.QPushButton("Set Slot")
        b_c_set.clicked.connect(self._apply_corner_slot_edit)
        b_c_clr = QtWidgets.QPushButton("Clear (-2)")
        b_c_clr.clicked.connect(self._clear_corner_slot)
        crow.addWidget(QtWidgets.QLabel("Start:")); crow.addWidget(self.sp_c_start)
        crow.addWidget(QtWidgets.QLabel("End:")); crow.addWidget(self.sp_c_end)
        crow.addWidget(b_c_set)
        crow.addWidget(b_c_clr)
        cl.addLayout(crow)
        lay.addWidget(cg, 1)

        self.tabs.addTab(w, "Sectors && Corners")

    # ------------------------------------------------------------------ Tab 4: Positions (Sec 5)
    def _build_tab_positions(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("List:"))
        self.pos_list_combo = QtWidgets.QComboBox()
        self.pos_list_combo.currentIndexChanged.connect(self._populate_positions_table)
        top.addWidget(self.pos_list_combo, 1)
        self.cb_pos_drag = QtWidgets.QCheckBox("Drag on Map")
        self.cb_pos_drag.toggled.connect(self._set_positions_draggable)
        top.addWidget(self.cb_pos_drag)
        lay.addLayout(top)

        self.pos_table = QtWidgets.QTableWidget(0, 5)
        self.pos_table.setHorizontalHeaderLabels(["#", "X (m)", "Y (m)", "Z (m)", "Yaw (°)"])
        self.pos_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.pos_table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.pos_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.pos_table.setAlternatingRowColors(True)
        self.pos_table.verticalHeader().setVisible(False)
        self.pos_table.horizontalHeader().setStretchLastSection(True)
        self.pos_table.itemSelectionChanged.connect(self._on_pos_table_selected)
        lay.addWidget(self.pos_table, 1)

        pg = QtWidgets.QGroupBox("Selected Marker")
        pl = QtWidgets.QGridLayout(pg)
        self.sp_px = QtWidgets.QDoubleSpinBox(); self.sp_py = QtWidgets.QDoubleSpinBox()
        self.sp_pz = QtWidgets.QDoubleSpinBox(); self.sp_pyaw = QtWidgets.QDoubleSpinBox()
        for sp in (self.sp_px, self.sp_py, self.sp_pz):
            sp.setRange(-10000.0, 10000.0); sp.setDecimals(3); sp.setSingleStep(0.5)
        self.sp_pyaw.setRange(-360.0, 360.0); self.sp_pyaw.setDecimals(2); self.sp_pyaw.setSuffix("°")
        pl.addWidget(QtWidgets.QLabel("X:"), 0, 0); pl.addWidget(self.sp_px, 0, 1)
        pl.addWidget(QtWidgets.QLabel("Y (elev):"), 0, 2); pl.addWidget(self.sp_py, 0, 3)
        pl.addWidget(QtWidgets.QLabel("Z:"), 1, 0); pl.addWidget(self.sp_pz, 1, 1)
        pl.addWidget(QtWidgets.QLabel("Yaw:"), 1, 2); pl.addWidget(self.sp_pyaw, 1, 3)

        brow = QtWidgets.QHBoxLayout()
        b_apply = QtWidgets.QPushButton("Apply")
        b_apply.clicked.connect(self._apply_pos_edit)
        b_snap = QtWidgets.QPushButton("Snap Y")
        b_snap.setToolTip("Set Y elevation to nearest racing-line / mesh vertex height")
        b_snap.clicked.connect(self._snap_pos_y)
        b_dup = QtWidgets.QPushButton("Duplicate")
        b_dup.clicked.connect(self._duplicate_pos)
        b_del = QtWidgets.QPushButton("Delete")
        b_del.clicked.connect(self._delete_pos)
        for b in (b_apply, b_snap, b_dup, b_del):
            brow.addWidget(b)
        pl.addLayout(brow, 2, 0, 1, 4)
        lay.addWidget(pg)

        self.tabs.addTab(w, "Positions")

    # ------------------------------------------------------------------ Tab 5: Corridor (Sec 8b)
    def _build_tab_corridor(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        self.lbl_corridor_stats = QtWidgets.QLabel("No track loaded")
        self.lbl_corridor_stats.setWordWrap(True)
        lay.addWidget(self.lbl_corridor_stats)

        rg = QtWidgets.QGroupBox("Adjust Corridor Widths Over Meter Range (Sec 8b)")
        rl = QtWidgets.QGridLayout(rg)
        self.sp_cw_start = QtWidgets.QSpinBox(); self.sp_cw_start.setRange(0, 20000)
        self.sp_cw_end = QtWidgets.QSpinBox(); self.sp_cw_end.setRange(0, 20000)
        b_use_ai = QtWidgets.QPushButton("Use Selected AI Segment")
        b_use_ai.clicked.connect(self._corridor_use_selected_ai)
        b_preview = QtWidgets.QPushButton("Highlight Range on Map")
        b_preview.clicked.connect(lambda: self.map_view.highlight_meter_range(self.sp_cw_start.value(), self.sp_cw_end.value(), "#64b5f6"))

        rl.addWidget(QtWidgets.QLabel("Start m:"), 0, 0); rl.addWidget(self.sp_cw_start, 0, 1)
        rl.addWidget(QtWidgets.QLabel("End m:"), 0, 2); rl.addWidget(self.sp_cw_end, 0, 3)
        rl.addWidget(b_use_ai, 1, 0, 1, 2)
        rl.addWidget(b_preview, 1, 2, 1, 2)

        self.sp_cw_dleft = QtWidgets.QDoubleSpinBox(); self.sp_cw_dleft.setRange(-15.0, 15.0); self.sp_cw_dleft.setValue(0.5); self.sp_cw_dleft.setSuffix(" m")
        self.sp_cw_dright = QtWidgets.QDoubleSpinBox(); self.sp_cw_dright.setRange(-15.0, 15.0); self.sp_cw_dright.setValue(0.5); self.sp_cw_dright.setSuffix(" m")
        rl.addWidget(QtWidgets.QLabel("Δ Left (+widen):"), 2, 0); rl.addWidget(self.sp_cw_dleft, 2, 1)
        rl.addWidget(QtWidgets.QLabel("Δ Right (+widen):"), 2, 2); rl.addWidget(self.sp_cw_dright, 2, 3)

        b_add = QtWidgets.QPushButton("Apply Additive Margin Delta")
        b_add.clicked.connect(self._apply_corridor_delta)
        rl.addWidget(b_add, 3, 0, 1, 4)

        self.sp_cw_scale = QtWidgets.QDoubleSpinBox(); self.sp_cw_scale.setRange(0.25, 3.0); self.sp_cw_scale.setValue(1.10); self.sp_cw_scale.setSingleStep(0.05); self.sp_cw_scale.setSuffix(" x")
        b_scl = QtWidgets.QPushButton("Scale Range Width")
        b_scl.clicked.connect(self._apply_corridor_scale)
        rl.addWidget(QtWidgets.QLabel("Width Factor:"), 4, 0); rl.addWidget(self.sp_cw_scale, 4, 1)
        rl.addWidget(b_scl, 4, 2, 1, 2)
        lay.addWidget(rg)

        self.corridor_sample_table = QtWidgets.QTableWidget(0, 4)
        self.corridor_sample_table.setHorizontalHeaderLabels(["Meter", "Left (+m)", "Right (-m)", "Total (m)"])
        self.corridor_sample_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.corridor_sample_table.setAlternatingRowColors(True)
        self.corridor_sample_table.verticalHeader().setVisible(False)
        self.corridor_sample_table.horizontalHeader().setStretchLastSection(True)
        lay.addWidget(self.corridor_sample_table, 1)

        self.tabs.addTab(w, "Corridor")

    # ------------------------------------------------------------------ Loading & Startup
    def _startup_load(self, initial_path: Path | None, initial_track: str | None):
        if initial_path is not None:
            p = initial_path
            if p.is_dir():
                self.load_usrdir(p, select_track=initial_track)
                return
            if p.is_file():
                self.open_path(p)
                return
        for cand in DEFAULT_USRDIRS:
            if cand.is_dir():
                self.load_usrdir(cand, select_track=initial_track or "monaco")
                return

    def load_usrdir(self, usrdir: Path, select_track: str | None = None):
        tracks = tbf.list_usrdir_tracks(usrdir)
        if not tracks:
            QtWidgets.QMessageBox.warning(self, "No Tracks Found", f"No track .wad or .tbf files found in:\n{usrdir}")
            return
        self.usrdir = usrdir
        self.track_list.clear()
        target_row = 0
        for i, (name, src) in enumerate(tracks):
            tag = "WAD" if src == "wad" else "loose"
            it = QtWidgets.QListWidgetItem(f"{name.title():14s} [{tag}]")
            it.setData(Qt.UserRole, (name, src))
            self.track_list.addItem(it)
            if select_track and name.lower() == select_track.lower():
                target_row = i
        self.track_list.setCurrentRow(target_row)
        tr_name, _ = tracks[target_row]
        self.load_track_from_usrdir(tr_name)

    def load_track_from_usrdir(self, track: str):
        if not self.usrdir or not self._confirm_discard():
            return
        f, src, rel = tbf.load_track_from_usrdir(self.usrdir, track)
        self.current_track = track.lower()
        self.current_source = src
        self.current_file_path = None if src == "wad" else (self.usrdir / rel)
        for row in range(self.track_list.count()):
            data = self.track_list.item(row).data(Qt.UserRole)
            if data and data[0] == self.current_track:
                self.track_list.setCurrentRow(row)
                break
        self._set_loaded_tbf(f)

    def open_path(self, path: Path):
        if not self._confirm_discard():
            return
        if path.suffix.lower() == ".wad":
            w = wad.Wad(path)
            tr = path.stem.lower()
            data = w.get(f"tracks/{tr}/{tr}.tbf")
            if data is None:
                QtWidgets.QMessageBox.warning(self, "No .tbf in WAD", f"tracks/{tr}/{tr}.tbf not found in {path.name}")
                return
            self.current_track = tr
            self.current_source = "wad"
            self.current_file_path = None
            self._set_loaded_tbf(tbf.TbfFile.parse(data))
        else:
            f = tbf.TbfFile.from_file(path)
            self.current_track = path.stem.lower()
            self.current_source = "loose"
            self.current_file_path = path
            self._set_loaded_tbf(f)

    def _set_loaded_tbf(self, f: tbf.TbfFile):
        self.tbf = f
        self.undo_stack.clear()
        self._selected_ai_seg = -1
        self._selected_pit_seg = -1
        self._selected_pos_key = None
        self._curv = tbf.racing_line_curvatures(f)

        self._rebuild_scene()
        self.telemetry.load_tbf(f, self._curv)
        self._refresh_all_tabs()
        self.map_view.fit_track()
        self._update_window_title()

        s = f.summary()
        self.lbl_track_meta.setText(
            f"{self.current_track.title()} [{self.current_source}]  |  "
            f"{s['splines']['actualracingline_m']} m  |  {s['mesh']['tris']:,} tris  |  "
            f"{s['ai']['speed_segs']} AI segs  |  {s['size_bytes']:,} B"
        )
        if f.ai_speeds:
            self.select_ai_segment(0)

    def _update_window_title(self):
        dirty = "*" if not self.undo_stack.isClean() else ""
        tr = f"{self.current_track.title()} [{self.current_source}]" if self.current_track else "No Track"
        self.setWindowTitle(f"F1 CE Track .tbf Editor — {tr}{dirty}")

    def _confirm_discard(self) -> bool:
        if self.tbf is None or self.undo_stack.isClean():
            return True
        res = QtWidgets.QMessageBox.question(
            self, "Unsaved Changes",
            f"Discard unsaved edits to {self.current_track}.tbf?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        return res == QtWidgets.QMessageBox.Yes

    # ------------------------------------------------------------------ Scene Construction
    def _add_to_layer(self, layer: str, item: QtWidgets.QGraphicsItem):
        self._layer_groups.setdefault(layer, []).append(item)
        cb = self.layer_checks.get(layer)
        if cb is not None:
            item.setVisible(cb.isChecked())

    def _set_layer_visible(self, layer: str, visible: bool):
        for it in self._layer_groups.get(layer, ()):
            it.setVisible(visible)

    def _apply_layer_preset(self, preset: str):
        if preset == "all":
            for cb in self.layer_checks.values():
                cb.setChecked(True)
        elif preset == "ai":
            on = {"mesh_asphalt", "mesh_kerb_pit", "corridor", "ai_speeds", "sectors"}
            for k, cb in self.layer_checks.items():
                cb.setChecked(k in on)
        elif preset == "pos":
            on = {"mesh_asphalt", "mesh_kerb_pit", "mesh_runoff", "pit_speeds", "positions_core", "positions_props"}
            for k, cb in self.layer_checks.items():
                cb.setChecked(k in on)

    def _rebuild_scene(self):
        self.map_view.scene_obj.clear()
        self.map_view._scrub_item = None
        self.map_view._range_highlight = None
        self._layer_groups.clear()
        self._ai_items.clear()
        self._pit_items.clear()
        self._pos_items.clear()

        if self.tbf is None:
            return
        f = self.tbf
        sc = self.map_view.scene_obj

        # 1. Sec 1 Collision Mesh — batch triangles into 4 cached QPainterPaths (60 FPS even on 19k tris!)
        verts = [struct.unpack_from(">4f", f.mesh.verts_raw, i * 16) for i in range(f.mesh.num_verts)]
        paths = {
            "mesh_asphalt": QtGui.QPainterPath(),
            "mesh_kerb_pit": QtGui.QPainterPath(),
            "mesh_runoff": QtGui.QPainterPath(),
            "mesh_walls": QtGui.QPainterPath(),
        }
        for v0, v1, v2, _n, _a0, _a1, _a2, _fl, surf in f.mesh.iter_tris():
            if surf in (0x01, 0x02):
                key = "mesh_asphalt"
            elif surf in (0x03, 0x04, 0x05, 0x07, 0x08, 0x0A):
                key = "mesh_kerb_pit"
            elif surf in (0x11, 0x12, 0x13, 0x19, 0x1A, 0x1B):
                key = "mesh_runoff"
            else:
                key = "mesh_walls"
            p = paths[key]
            x0, _, z0, _ = verts[v0]
            x1, _, z1, _ = verts[v1]
            x2, _, z2, _ = verts[v2]
            p.moveTo(x0, -z0)
            p.lineTo(x1, -z1)
            p.lineTo(x2, -z2)
            p.closeSubpath()

        mesh_style = [
            ("mesh_runoff", QtGui.QColor(35, 62, 48, 165), 1),
            ("mesh_walls", QtGui.QColor(84, 52, 56, 175), 2),
            ("mesh_asphalt", QtGui.QColor(58, 67, 82, 235), 3),
            ("mesh_kerb_pit", QtGui.QColor(178, 126, 44, 225), 4),
        ]
        no_pen = QtGui.QPen(Qt.NoPen)
        for key, brush_col, zval in mesh_style:
            item = sc.addPath(paths[key], no_pen, QtGui.QBrush(brush_col))
            item.setZValue(zval)
            self._add_to_layer(key, item)

        # 2. Sec 3 Racing line & auxiliary splines
        rl_spline = f.spline_by_name("actualracingline")
        rl_pts = rl_spline.points() if rl_spline else []
        self.map_view.set_racing_line_cache(rl_pts)

        # Pitstop & ingarage splines
        aux_pen = QtGui.QPen(QtGui.QColor(255, 160, 210, 145), 1.3)
        aux_pen.setCosmetic(True)
        for sp in f.splines:
            if sp.name in ("actualracingline", "pitline"):
                continue
            pts = sp.points()
            if len(pts) < 2:
                continue
            pp = QtGui.QPainterPath()
            pp.moveTo(pts[0][0], -pts[0][2])
            for x, _, z, _ in pts[1:]:
                pp.lineTo(x, -z)
            it = sc.addPath(pp, aux_pen)
            it.setZValue(30)
            self._add_to_layer("pit_splines", it)

        # 3. Sec 8b Corridor Ribbon
        self._build_corridor_layer(rl_pts)

        # 4. Sec 6b AI Gates (BE white, LE-bug decoded red)
        pen_be = QtGui.QPen(QtGui.QColor(255, 255, 255, 110), 1.0)
        pen_be.setCosmetic(True)
        pen_le = QtGui.QPen(QtGui.QColor(255, 82, 82, 165), 1.2)
        pen_le.setCosmetic(True)
        for gi, g in enumerate(f.ai_gates):
            p0, p1 = g.p0, g.p1
            it = sc.addLine(p0[0], -p0[2], p1[0], -p1[2], pen_le if g.is_endian_swapped_bug else pen_be)
            it.setZValue(32)
            it.setToolTip(f"Sec 6b Gate #{gi} ({'LE-bug decoded' if g.is_endian_swapped_bug else 'BE'})\nlat=[{g.lat_min:.2f}, {g.lat_max:.2f}] m")
            self._add_to_layer("ai_gates", it)

        # 5. Sec 6a AI Speed Segments (interactive!)
        self._build_ai_speed_layer(rl_pts)

        # 6. Sec 6c Pit Lane Speed Segments (interactive!)
        self._build_pit_speed_layer()

        # 7. Sec 7 Sectors & Corner Zones
        self._build_sectors_and_corners_layer(rl_pts)

        # 8. Sec 4 Spline Events
        self._build_events_layer(rl_pts)

        # 9. Sec 5 Trackside Positions
        self._build_positions_layer()

    def _build_corridor_layer(self, rl_pts: list[tuple[float, float, float, float]]):
        for it in self._layer_groups.pop("corridor", []):
            self.map_view.scene_obj.removeItem(it)
        if not self.tbf or len(rl_pts) < 4:
            return
        widths = self.tbf.profile.corridor_widths()
        n = min(len(rl_pts), len(widths))
        left_p = QtGui.QPainterPath()
        right_p = QtGui.QPainterPath()
        for i in range(n):
            x_prev, _, z_prev, _ = rl_pts[(i - 1) % n]
            x_next, _, z_next, _ = rl_pts[(i + 1) % n]
            dx, dz = x_next - x_prev, z_next - z_prev
            ln = math.hypot(dx, dz) + 1e-9
            nx, nz = -dz / ln, dx / ln
            cx, _, cz, _ = rl_pts[i]
            wl, wr, _ = widths[i]
            lx, lz = cx + nx * wl, cz + nz * wl
            rx, rz = cx + nx * wr, cz + nz * wr
            if i == 0:
                left_p.moveTo(lx, -lz)
                right_p.moveTo(rx, -rz)
            else:
                left_p.lineTo(lx, -lz)
                right_p.lineTo(rx, -rz)
        left_p.closeSubpath()
        right_p.closeSubpath()
        pen = QtGui.QPen(QtGui.QColor(100, 181, 246, 170), 1.3)
        pen.setCosmetic(True)
        for path in (left_p, right_p):
            it = self.map_view.scene_obj.addPath(path, pen)
            it.setZValue(25)
            self._add_to_layer("corridor", it)

    def _build_ai_speed_layer(self, rl_pts: list[tuple[float, float, float, float]]):
        for it in self._layer_groups.pop("ai_speeds", []):
            self.map_view.scene_obj.removeItem(it)
        self._ai_items.clear()
        if not self.tbf or not rl_pts:
            return
        n = len(rl_pts)
        for i, seg in enumerate(self.tbf.ai_speeds):
            slen = (seg.end_idx - seg.start_idx) % n or n
            path = QtGui.QPainterPath()
            x0, _, z0, _ = rl_pts[seg.start_idx % n]
            path.moveTo(x0, -z0)
            for k in range(1, slen + 1):
                x, _, z, _ = rl_pts[(seg.start_idx + k) % n]
                path.lineTo(x, -z)
            kph = seg.speed_center * 3.6
            _, lat_g = tbf.segment_curvature_g(n, self._curv, seg)
            tip = (
                f"AI Segment #{i}  ({seg.start_idx}..{seg.end_idx} m, len {slen} m)\n"
                f"Center: {kph:.1f} km/h ({seg.speed_center:.2f} m/s)  |  Lat G: {lat_g:.2f} G\n"
                f"Left: {seg.speed_left * 3.6:.1f} km/h  |  Right: {seg.speed_right * 3.6:.1f} km/h"
            )
            item = AISegmentItem(i, path, speed_to_qcolor(kph), tip, self.select_ai_segment)
            if i == self._selected_ai_seg:
                item.set_selected_state(True)
            self.map_view.scene_obj.addItem(item)
            self._ai_items.append(item)
            self._add_to_layer("ai_speeds", item)

    def _build_pit_speed_layer(self):
        for it in self._layer_groups.pop("pit_speeds", []):
            self.map_view.scene_obj.removeItem(it)
        self._pit_items.clear()
        if not self.tbf:
            return
        pl = self.tbf.spline_by_name("pitline")
        if pl is None or pl.num_points < 2:
            return
        pts = pl.points()
        n = len(pts)
        for i, seg in enumerate(self.tbf.pit_speeds):
            s = max(0, min(n - 1, seg.start_idx))
            e = max(0, min(n - 1, seg.end_idx))
            if e <= s:
                continue
            path = QtGui.QPainterPath()
            path.moveTo(pts[s][0], -pts[s][2])
            for k in range(s + 1, e + 1):
                path.lineTo(pts[k][0], -pts[k][2])
            tip = f"Pit Segment #{i} ({s}..{e} m)\nSpeed: {seg.speed * 3.6:.1f} km/h ({seg.speed:.2f} m/s)"
            item = PitSegmentItem(i, path, tip, self.select_pit_segment)
            if i == self._selected_pit_seg:
                item.set_selected_state(True)
            self.map_view.scene_obj.addItem(item)
            self._pit_items.append(item)
            self._add_to_layer("pit_speeds", item)

    def _build_sectors_and_corners_layer(self, rl_pts: list[tuple[float, float, float, float]]):
        for it in self._layer_groups.pop("sectors", []):
            self.map_view.scene_obj.removeItem(it)
        if not self.tbf or not rl_pts:
            return
        sc = self.map_view.scene_obj
        n = len(rl_pts)
        s1, s2, s3 = self.tbf.config.sector_indices
        for lbl, idx, col in (("S/F", s3 % n, "#ffffff"), ("S1", s1 % n, "#00e676"), ("S2", s2 % n, "#ffea00")):
            x, _, z, _ = rl_pts[idx]
            dot = sc.addEllipse(-6, -6, 12, 12, QtGui.QPen(QtGui.QColor("#000000"), 1.5), QtGui.QBrush(QtGui.QColor(col)))
            dot.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
            dot.setPos(x, -z)
            dot.setZValue(70)
            self._add_to_layer("sectors", dot)

            txt = sc.addSimpleText(f"{lbl} ({idx}m)")
            txt.setBrush(QtGui.QBrush(QtGui.QColor(col)))
            txt.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
            txt.setPos(x, -z)
            txt.setTransform(QtGui.QTransform.fromTranslate(9, -8))
            txt.setZValue(71)
            self._add_to_layer("sectors", txt)

        for ci, (cs, ce) in enumerate(self.tbf.config.active_corner_ranges(), 1):
            mid = ((cs + ce) // 2) % n
            x, _, z, _ = rl_pts[mid]
            txt = sc.addSimpleText(f"C{ci}")
            txt.setBrush(QtGui.QBrush(QtGui.QColor("#ffd54f")))
            f = txt.font()
            f.setPointSize(7)
            f.setBold(True)
            txt.setFont(f)
            txt.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
            txt.setPos(x, -z)
            txt.setTransform(QtGui.QTransform.fromTranslate(5, -12))
            txt.setZValue(68)
            self._add_to_layer("sectors", txt)

    def _build_events_layer(self, rl_pts: list[tuple[float, float, float, float]]):
        for it in self._layer_groups.pop("events", []):
            self.map_view.scene_obj.removeItem(it)
        if not self.tbf:
            return
        sc = self.map_view.scene_obj
        pl = self.tbf.spline_by_name("pitline")
        pl_pts = pl.points() if pl else []
        for emap in self.tbf.event_maps:
            pts = rl_pts if emap.name == "actualracingline" else pl_pts
            if not pts:
                continue
            for entry in emap.entries:
                if not (0 <= entry.spline_idx < len(pts)):
                    continue
                x, _, z, _ = pts[entry.spline_idx]
                evs = entry.events()
                labels = [tbf.EVENT_LABELS.get((b3, b2), f"cat{b3}:code{b2}") for _, _, b2, b3 in evs]
                dot = sc.addRect(-3, -3, 6, 6, QtGui.QPen(QtGui.QColor("#111"), 1.0), QtGui.QBrush(QtGui.QColor("#ce93d8")))
                dot.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations, True)
                dot.setPos(x, -z)
                dot.setZValue(50)
                dot.setToolTip(f"Sec 4 Event ({emap.name} @ {entry.spline_idx}m):\n" + "\n".join(labels))
                self._add_to_layer("events", dot)

    def _build_positions_layer(self):
        for layer in ("positions_core", "positions_props"):
            for it in self._layer_groups.pop(layer, []):
                self.map_view.scene_obj.removeItem(it)
        self._pos_items.clear()
        if not self.tbf:
            return
        core_names = {"grid", "pits", "garage", "marshal", "startlights", "podiummarker"}
        drag_on = self.cb_pos_drag.isChecked()
        for plist in self.tbf.positions:
            col, shape = pos_style(plist.name)
            layer = "positions_core" if plist.name in core_names else "positions_props"
            for idx, (x, y, z, yaw) in enumerate(plist.points()):
                item = PositionMarkerItem(
                    plist.name, idx, x, y, z, yaw, col, shape,
                    on_select=self.select_position_marker,
                    on_moved=self._on_position_dragged,
                )
                item.set_draggable(drag_on)
                if self._selected_pos_key == (plist.name, idx):
                    item.set_selected_state(True)
                self.map_view.scene_obj.addItem(item)
                self._pos_items[(plist.name, idx)] = item
                self._add_to_layer(layer, item)

    # ------------------------------------------------------------------ Tab Population & Sync
    def _refresh_all_tabs(self):
        self._populate_ai_table()
        self._populate_pit_tab()
        self._populate_config_tab()
        self._populate_positions_combo()
        self._populate_corridor_tab()

    def on_data_mutated(self, kind: str):
        if not self.tbf:
            return
        rl = self.tbf.spline_by_name("actualracingline")
        rl_pts = rl.points() if rl else []
        if kind == "ai_speeds":
            self._build_ai_speed_layer(rl_pts)
            self.telemetry.refresh_speeds()
            self._populate_ai_table()
        elif kind == "pit_speeds":
            self._build_pit_speed_layer()
            self._populate_pit_tab()
        elif kind == "config":
            self._build_sectors_and_corners_layer(rl_pts)
            self.telemetry.update()
            self._populate_config_tab()
        elif kind == "positions":
            self._build_positions_layer()
            self._populate_positions_table()
        elif kind == "corridor":
            self._build_corridor_layer(rl_pts)
            self.telemetry.refresh_corridor()
            self._populate_corridor_tab()
        self._update_window_title()

    def _toggle_units(self, checked: bool):
        self._use_kph = checked
        self.btn_units.setText("Units: km/h" if checked else "Units: m/s")
        self.telemetry.set_use_kph(checked)
        self._populate_ai_table()
        self._populate_pit_tab()

    def _populate_ai_table(self):
        if not self.tbf:
            return
        self._syncing = True
        scale = 3.6 if self._use_kph else 1.0
        unit = "km/h" if self._use_kph else "m/s"
        self.ai_table.setHorizontalHeaderLabels(["#", "Start..End", "Len", f"Ctr ({unit})", "Left", "Right", "Lat G"])
        n_pts = self.tbf.spline_by_name("actualracingline").num_points
        self.ai_table.setRowCount(len(self.tbf.ai_speeds))
        for i, seg in enumerate(self.tbf.ai_speeds):
            slen = (seg.end_idx - seg.start_idx) % n_pts or n_pts
            _, lat_g = tbf.segment_curvature_g(n_pts, self._curv, seg)
            vals = [
                str(i),
                f"{seg.start_idx}..{seg.end_idx}",
                str(slen),
                f"{seg.speed_center * scale:.1f}",
                f"{seg.speed_left * scale:.1f}",
                f"{seg.speed_right * scale:.1f}",
                f"{lat_g:.2f}" if lat_g > 0.05 else "—",
            ]
            for c, txt in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter if c != 1 else Qt.AlignCenter)
                self.ai_table.setItem(i, c, it)
        self.ai_table.resizeColumnsToContents()
        if 0 <= self._selected_ai_seg < len(self.tbf.ai_speeds):
            self.ai_table.selectRow(self._selected_ai_seg)
            self._load_ai_form(self._selected_ai_seg)
        self._syncing = False

    def _load_ai_form(self, idx: int):
        if not self.tbf or not (0 <= idx < len(self.tbf.ai_speeds)):
            return
        seg = self.tbf.ai_speeds[idx]
        n_pts = self.tbf.spline_by_name("actualracingline").num_points
        k85, lat_g = tbf.segment_curvature_g(n_pts, self._curv, seg)
        scale = 3.6 if self._use_kph else 1.0
        unit = "km/h" if self._use_kph else "m/s"
        radius = (1.0 / k85) if k85 > 1e-4 else float("inf")
        r_txt = f"R={radius:.0f}m" if radius < 2000 else "Straight"
        self.lbl_ai_sel.setText(
            f"<b>Seg #{idx}</b> ({seg.start_idx}..{seg.end_idx} m)  |  {r_txt}  |  <b>{lat_g:.2f} G</b>  ({unit})"
        )
        self.sp_ai_c.setValue(seg.speed_center * scale)
        self.sp_ai_l.setValue(seg.speed_left * scale)
        self.sp_ai_r.setValue(seg.speed_right * scale)
        self.sp_ai_start.setValue(seg.start_idx)
        self.sp_ai_end.setValue(seg.end_idx)

    def select_ai_segment(self, idx: int):
        if not self.tbf or not (0 <= idx < len(self.tbf.ai_speeds)):
            return
        if 0 <= self._selected_ai_seg < len(self._ai_items):
            self._ai_items[self._selected_ai_seg].set_selected_state(False)
        self._selected_ai_seg = idx
        if 0 <= idx < len(self._ai_items):
            self._ai_items[idx].set_selected_state(True)
        self.telemetry.set_selected_segment(idx)
        if not self._syncing:
            self._syncing = True
            self.ai_table.selectRow(idx)
            self.ai_table.scrollToItem(self.ai_table.item(idx, 0))
            self._syncing = False
        self._load_ai_form(idx)

    def _on_ai_table_selected(self):
        if self._syncing:
            return
        rows = self.ai_table.selectionModel().selectedRows()
        if rows:
            self.select_ai_segment(rows[0].row())

    def _apply_ai_segment_edit(self):
        if not self.tbf or not (0 <= self._selected_ai_seg < len(self.tbf.ai_speeds)):
            return
        scale = 3.6 if self._use_kph else 1.0
        idx = self._selected_ai_seg
        old = self.tbf.ai_speeds[idx]
        new_c = self.sp_ai_c.value() / scale
        if self.cb_ai_proportional.isChecked() and old.speed_center > 0.5 and abs(new_c - old.speed_center) > 1e-4:
            ratio = new_c / old.speed_center
            new_l = old.speed_left * ratio
            new_r = old.speed_right * ratio
        else:
            new_l = self.sp_ai_l.value() / scale
            new_r = self.sp_ai_r.value() / scale
        new_list = copy.deepcopy(self.tbf.ai_speeds)
        new_list[idx] = tbf.AISpeedSeg(
            speed_center=new_c, speed_right=new_r, speed_left=new_l,
            len_right=old.len_right, len_left=old.len_left, len_center=old.len_center,
            start_idx=self.sp_ai_start.value(), end_idx=self.sp_ai_end.value(),
        )
        self.undo_stack.push(EditAISpeedsCommand(self, new_list, f"Edit AI Seg #{idx}"))

    def _batch_scale_ai(self):
        if not self.tbf:
            return
        mult = 1.0 + self.sp_scale_pct.value() / 100.0
        cap_mps = self.sp_scale_cap.value() / 3.6
        new_list = copy.deepcopy(self.tbf.ai_speeds)
        changed = 0
        for s in new_list:
            if 1.0 <= s.speed_center < cap_mps:
                s.speed_center = max(5.0, min(98.0, s.speed_center * mult))
                s.speed_left = max(5.0, min(98.0, s.speed_left * mult))
                s.speed_right = max(5.0, min(98.0, s.speed_right * mult))
                changed += 1
        if changed:
            self.undo_stack.push(EditAISpeedsCommand(self, new_list, f"Scale {changed} AI Corners ({self.sp_scale_pct.value():+.1f}%)"))

    def _batch_bake_curvature(self, floor_only: bool):
        if not self.tbf:
            return
        baked = tbf.bake_curvature_speeds(
            self.tbf,
            g_slow=self.sp_g_slow.value(),
            g_fast=self.sp_g_fast.value(),
            floor_only=floor_only,
        )
        lbl = "Lift Under-Baked AI Corners" if floor_only else "Bake AI Speeds from Curvature"
        self.undo_stack.push(EditAISpeedsCommand(self, baked, lbl))

    # ------------------------------------------------------------------ Pit Lane Tab
    def _populate_pit_tab(self):
        if not self.tbf:
            return
        self._syncing = True
        scale = 3.6 if self._use_kph else 1.0
        unit = "km/h" if self._use_kph else "m/s"
        self.pit_table.setHorizontalHeaderLabels(["#", "Start", "End", "Len (m)", f"Speed ({unit})"])
        self.pit_table.setRowCount(len(self.tbf.pit_speeds))
        for i, p in enumerate(self.tbf.pit_speeds):
            for c, txt in enumerate([str(i), str(p.start_idx), str(p.end_idx), f"{p.length:.1f}", f"{p.speed * scale:.1f}"]):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.pit_table.setItem(i, c, it)
        self.pit_table.resizeColumnsToContents()

        # Pitstop1..11 reference
        metrics = self.tbf.config.pitstop_metrics
        self.pitstop_ref_table.setRowCount(len(metrics))
        for i, (spd, flen, ulen) in enumerate(metrics):
            for c, txt in enumerate([f"pitstop{i+1}", f"{spd:.2f}", f"{flen:.1f}", str(ulen)]):
                self.pitstop_ref_table.setItem(i, c, QtWidgets.QTableWidgetItem(txt))
        self.pitstop_ref_table.resizeColumnsToContents()
        self._syncing = False

    def select_pit_segment(self, idx: int):
        if not self.tbf or not (0 <= idx < len(self.tbf.pit_speeds)):
            return
        if 0 <= self._selected_pit_seg < len(self._pit_items):
            self._pit_items[self._selected_pit_seg].set_selected_state(False)
        self._selected_pit_seg = idx
        if 0 <= idx < len(self._pit_items):
            self._pit_items[idx].set_selected_state(True)
        seg = self.tbf.pit_speeds[idx]
        scale = 3.6 if self._use_kph else 1.0
        self.sp_pit_speed.setValue(seg.speed * scale)
        self.sp_pit_start.setValue(seg.start_idx)
        self.sp_pit_end.setValue(seg.end_idx)
        self.sp_pit_len.setValue(seg.length)
        if not self._syncing:
            self._syncing = True
            self.pit_table.selectRow(idx)
            self._syncing = False

    def _on_pit_table_selected(self):
        if self._syncing:
            return
        rows = self.pit_table.selectionModel().selectedRows()
        if rows:
            self.select_pit_segment(rows[0].row())

    def _apply_pit_segment_edit(self):
        if not self.tbf or not (0 <= self._selected_pit_seg < len(self.tbf.pit_speeds)):
            return
        scale = 3.6 if self._use_kph else 1.0
        idx = self._selected_pit_seg
        new_list = copy.deepcopy(self.tbf.pit_speeds)
        new_list[idx] = tbf.PitSpeedSeg(
            speed=self.sp_pit_speed.value() / scale,
            length=self.sp_pit_len.value(),
            start_idx=self.sp_pit_start.value(),
            end_idx=self.sp_pit_end.value(),
        )
        self.undo_stack.push(EditPitSpeedsCommand(self, new_list, f"Edit Pit Seg #{idx}"))

    # ------------------------------------------------------------------ Config / Sectors / Corners Tab
    def _populate_config_tab(self):
        if not self.tbf:
            return
        self._syncing = True
        s1, s2, s3 = self.tbf.config.sector_indices
        self.sp_sec1.setValue(s1)
        self.sp_sec2.setValue(s2)
        self.sp_sec3.setValue(s3)
        self.sp_param149c.setValue(self.tbf.config.track_param_149c)

        ranges = self.tbf.config.corner_ranges
        for i, (cs, ce) in enumerate(ranges):
            active = cs >= 0 and ce >= 0
            vals = [f"C{i+1}", str(cs) if active else "—", str(ce) if active else "—", str(ce - cs) if active else "—"]
            for c, txt in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignCenter)
                self.corner_table.setItem(i, c, it)
        self.corner_table.resizeColumnsToContents()
        self._syncing = False

    def _apply_sector_config_edit(self):
        if not self.tbf:
            return
        cfg = tbf.TrackConfigBlock(bytearray(self.tbf.config.raw))
        cfg.sector_indices = (self.sp_sec1.value(), self.sp_sec2.value(), self.sp_sec3.value())
        cfg.track_param_149c = self.sp_param149c.value()
        self.undo_stack.push(EditConfigCommand(self, cfg.to_bytes(), "Edit Sectors & Config"))

    def _on_corner_selected(self):
        if self._syncing or not self.tbf:
            return
        rows = self.corner_table.selectionModel().selectedRows()
        if not rows:
            return
        slot = rows[0].row()
        cs, ce = self.tbf.config.corner_ranges[slot]
        self.sp_c_start.setValue(cs)
        self.sp_c_end.setValue(ce)
        if cs >= 0 and ce >= 0:
            self.map_view.highlight_meter_range(cs, ce, "#ffd54f")

    def _apply_corner_slot_edit(self):
        if not self.tbf:
            return
        rows = self.corner_table.selectionModel().selectedRows()
        if not rows:
            return
        slot = rows[0].row()
        cfg = tbf.TrackConfigBlock(bytearray(self.tbf.config.raw))
        ranges = cfg.corner_ranges
        ranges[slot] = (self.sp_c_start.value(), self.sp_c_end.value())
        cfg.corner_ranges = ranges
        self.undo_stack.push(EditConfigCommand(self, cfg.to_bytes(), f"Edit Corner Zone C{slot+1}"))

    def _clear_corner_slot(self):
        self.sp_c_start.setValue(-2)
        self.sp_c_end.setValue(-2)
        self._apply_corner_slot_edit()

    # ------------------------------------------------------------------ Positions Tab (Sec 5)
    def _populate_positions_combo(self):
        self._syncing = True
        self.pos_list_combo.clear()
        if self.tbf:
            for pl in self.tbf.positions:
                self.pos_list_combo.addItem(f"{pl.name} ({pl.num_points})", pl.name)
        self._syncing = False
        self._populate_positions_table()

    def _populate_positions_table(self):
        self.pos_table.setRowCount(0)
        if not self.tbf or self.pos_list_combo.count() == 0:
            return
        name = self.pos_list_combo.currentData()
        pl = self.tbf.positions_by_name(name)
        if pl is None:
            return
        self._syncing = True
        pts = pl.points()
        self.pos_table.setRowCount(len(pts))
        for i, (x, y, z, yaw) in enumerate(pts):
            for c, txt in enumerate([str(i), f"{x:.2f}", f"{y:.2f}", f"{z:.2f}", f"{math.degrees(yaw):.1f}°"]):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.pos_table.setItem(i, c, it)
        self.pos_table.resizeColumnsToContents()
        self._syncing = False

    def _set_positions_draggable(self, enabled: bool):
        for it in self._pos_items.values():
            it.set_draggable(enabled)

    def select_position_marker(self, list_name: str, index: int):
        if not self.tbf:
            return
        if self._selected_pos_key and self._selected_pos_key in self._pos_items:
            self._pos_items[self._selected_pos_key].set_selected_state(False)
        self._selected_pos_key = (list_name, index)
        if self._selected_pos_key in self._pos_items:
            self._pos_items[self._selected_pos_key].set_selected_state(True)

        # Ensure combo matches list_name
        ci = self.pos_list_combo.findData(list_name)
        if ci >= 0 and self.pos_list_combo.currentIndex() != ci:
            self.pos_list_combo.setCurrentIndex(ci)
        if not self._syncing and 0 <= index < self.pos_table.rowCount():
            self._syncing = True
            self.pos_table.selectRow(index)
            self.pos_table.scrollToItem(self.pos_table.item(index, 0))
            self._syncing = False

        pl = self.tbf.positions_by_name(list_name)
        if pl and 0 <= index < pl.num_points:
            x, y, z, yaw = pl.points()[index]
            self.sp_px.setValue(x)
            self.sp_py.setValue(y)
            self.sp_pz.setValue(z)
            self.sp_pyaw.setValue(math.degrees(yaw))

    def _on_pos_table_selected(self):
        if self._syncing:
            return
        rows = self.pos_table.selectionModel().selectedRows()
        name = self.pos_list_combo.currentData()
        if rows and name:
            self.select_position_marker(name, rows[0].row())

    def _on_position_dragged(self, list_name: str, index: int, new_x: float, new_z: float):
        if not self.tbf:
            return
        pl = self.tbf.positions_by_name(list_name)
        if pl is None or not (0 <= index < pl.num_points):
            return
        pts = pl.points()
        _, y, _, yaw = pts[index]
        pts[index] = (new_x, y, new_z, yaw)
        self.undo_stack.push(EditPositionListCommand(self, list_name, pts, f"Move {list_name}[{index}]"))
        self.select_position_marker(list_name, index)

    def _apply_pos_edit(self):
        if not self.tbf or not self._selected_pos_key:
            return
        list_name, index = self._selected_pos_key
        pl = self.tbf.positions_by_name(list_name)
        if pl is None or not (0 <= index < pl.num_points):
            return
        pts = pl.points()
        pts[index] = (self.sp_px.value(), self.sp_py.value(), self.sp_pz.value(), math.radians(self.sp_pyaw.value()))
        self.undo_stack.push(EditPositionListCommand(self, list_name, pts, f"Edit {list_name}[{index}]"))
        self.select_position_marker(list_name, index)

    def _snap_pos_y(self):
        if not self.tbf or not self._selected_pos_key:
            return
        px, pz = self.sp_px.value(), self.sp_pz.value()
        best_y, best_d2 = self.sp_py.value(), float("inf")
        for x, y, z, _ in self.tbf.mesh.iter_verts():
            d2 = (x - px) ** 2 + (z - pz) ** 2
            if d2 < best_d2:
                best_d2, best_y = d2, y
        self.sp_py.setValue(best_y)
        self._apply_pos_edit()

    def _duplicate_pos(self):
        if not self.tbf or not self._selected_pos_key:
            return
        list_name, index = self._selected_pos_key
        pl = self.tbf.positions_by_name(list_name)
        if pl is None or not (0 <= index < pl.num_points):
            return
        pts = pl.points()
        x, y, z, yaw = pts[index]
        pts.append((x + 2.0, y, z + 2.0, yaw))
        self.undo_stack.push(EditPositionListCommand(self, list_name, pts, f"Duplicate {list_name}[{index}]"))
        self.select_position_marker(list_name, len(pts) - 1)

    def _delete_pos(self):
        if not self.tbf or not self._selected_pos_key:
            return
        list_name, index = self._selected_pos_key
        pl = self.tbf.positions_by_name(list_name)
        if pl is None or not (0 <= index < pl.num_points):
            return
        pts = pl.points()
        del pts[index]
        self._selected_pos_key = None
        self.undo_stack.push(EditPositionListCommand(self, list_name, pts, f"Delete {list_name}[{index}]"))

    # ------------------------------------------------------------------ Corridor Tab (Sec 8b)
    def _populate_corridor_tab(self):
        if not self.tbf:
            return
        widths = self.tbf.profile.corridor_widths()
        tot = [w[0] - w[1] for w in widths]
        if tot:
            self.lbl_corridor_stats.setText(
                f"<b>{len(widths)} m</b> profile  |  Width min <b>{min(tot):.2f} m</b>, "
                f"median <b>{sorted(tot)[len(tot)//2]:.2f} m</b>, max <b>{max(tot):.2f} m</b>"
            )
        self.sp_cw_start.setMaximum(max(0, len(widths) - 1))
        self.sp_cw_end.setMaximum(max(0, len(widths) - 1))
        step = max(1, len(widths) // 120)
        sample_idx = list(range(0, len(widths), step))
        self.corridor_sample_table.setRowCount(len(sample_idx))
        for r, m in enumerate(sample_idx):
            wl, wr, _ = widths[m]
            for c, txt in enumerate([str(m), f"{wl:+.2f}", f"{wr:+.2f}", f"{wl - wr:.2f}"]):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.corridor_sample_table.setItem(r, c, it)
        self.corridor_sample_table.resizeColumnsToContents()

    def _corridor_use_selected_ai(self):
        if self.tbf and 0 <= self._selected_ai_seg < len(self.tbf.ai_speeds):
            seg = self.tbf.ai_speeds[self._selected_ai_seg]
            self.sp_cw_start.setValue(seg.start_idx)
            self.sp_cw_end.setValue(seg.end_idx)
            self.map_view.highlight_meter_range(seg.start_idx, seg.end_idx, "#64b5f6")

    def _corridor_range_indices(self) -> list[int]:
        if not self.tbf:
            return []
        n = self.tbf.profile.count
        s, e = self.sp_cw_start.value() % n, self.sp_cw_end.value() % n
        slen = (e - s) % n or n
        return [(s + k) % n for k in range(slen + 1)]

    def _apply_corridor_delta(self):
        if not self.tbf:
            return
        rows = self.tbf.profile.corridor_widths()
        dl = self.sp_cw_dleft.value()
        dr = self.sp_cw_dright.value()
        for m in self._corridor_range_indices():
            wl, wr, z = rows[m]
            rows[m] = (max(0.2, wl + dl), min(-0.2, wr - dr), z)
        new_raw = b"".join(struct.pack(">3f", *r) for r in rows)
        self.undo_stack.push(EditCorridorCommand(self, new_raw, f"Adjust Corridor {self.sp_cw_start.value()}..{self.sp_cw_end.value()}m"))

    def _apply_corridor_scale(self):
        if not self.tbf:
            return
        rows = self.tbf.profile.corridor_widths()
        fac = self.sp_cw_scale.value()
        for m in self._corridor_range_indices():
            wl, wr, z = rows[m]
            rows[m] = (max(0.2, wl * fac), min(-0.2, wr * fac), z)
        new_raw = b"".join(struct.pack(">3f", *r) for r in rows)
        self.undo_stack.push(EditCorridorCommand(self, new_raw, f"Scale Corridor {fac:.2f}x"))

    # ------------------------------------------------------------------ Actions & Events
    def _on_track_list_clicked(self, item: QtWidgets.QListWidgetItem):
        name, _ = item.data(Qt.UserRole)
        if name != self.current_track:
            self.load_track_from_usrdir(name)

    def _on_map_hovered(self, meter_idx: int, wx: float, wz: float):
        self.telemetry.set_hover_meter(meter_idx)
        self.lbl_status_coord.setText(f"X={wx:8.2f} m   Z={wz:8.2f} m   |   Nearest racing-line meter: {meter_idx} m")

    def action_open_usrdir(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Select Game PS3_GAME/USRDIR Folder", str(self.usrdir or ""))
        if d:
            self.load_usrdir(Path(d))

    def action_open_file(self):
        f, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open Track .tbf or <track>.wad", str(self.usrdir or ""),
            "Track Files (*.tbf *.wad);;All Files (*)",
        )
        if f:
            self.open_path(Path(f))

    def action_save_tbf_as(self):
        if not self.tbf:
            return
        default_name = f"{self.current_track or 'track'}.tbf"
        dst, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save .tbf As", default_name, "Track Binary (*.tbf)")
        if dst:
            raw = self.tbf.to_bytes()
            Path(dst).write_bytes(raw)
            self.undo_stack.setClean()
            self.status_bar.showMessage(f"Saved {len(raw):,} bytes -> {dst}", 5000)

    def action_export_mod_pack(self):
        if not self.tbf:
            return
        pack = QtWidgets.QFileDialog.getExistingDirectory(self, "Select Mod Pack Folder (MODS/<pack>)")
        if not pack:
            return
        dst = tbf.export_to_mod_pack(self.tbf, Path(pack), self.current_track or "track", self.current_source)
        self.undo_stack.setClean()
        QtWidgets.QMessageBox.information(
            self, "Exported to Mod Pack",
            f"Wrote {dst.stat().st_size:,} bytes to:\n{dst}\n\n"
            f"Loaded automatically by runtime/mods.cpp when F1CE_MOD_PACK={Path(pack).name}.",
        )

    def action_export_json(self):
        if not self.tbf:
            return
        dst, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export Editable JSON", f"{self.current_track or 'track'}_tbf.json", "JSON (*.json)"
        )
        if dst:
            Path(dst).write_text(json.dumps(tbf.export_editable_json(self.tbf), indent=2) + "\n", encoding="utf-8")
            self.status_bar.showMessage(f"Exported JSON -> {dst}", 5000)

    def action_import_json(self):
        if not self.tbf:
            return
        src, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Import Editable JSON", "", "JSON (*.json)")
        if not src:
            return
        try:
            doc = json.loads(Path(src).read_text(encoding="utf-8"))
            snap = tbf.TbfFile.parse(self.tbf.to_bytes())
            tbf.apply_editable_json(snap, doc)
            self.undo_stack.beginMacro(f"Import {Path(src).name}")
            self.undo_stack.push(EditAISpeedsCommand(self, snap.ai_speeds, "Import AI Speeds"))
            self.undo_stack.push(EditPitSpeedsCommand(self, snap.pit_speeds, "Import Pit Speeds"))
            self.undo_stack.push(EditConfigCommand(self, snap.config.to_bytes(), "Import Config"))
            self.undo_stack.push(EditCorridorCommand(self, snap.profile.corridor_raw, "Import Corridor"))
            for pl in snap.positions:
                if self.tbf.positions_by_name(pl.name) is not None:
                    self.undo_stack.push(EditPositionListCommand(self, pl.name, pl.points(), f"Import {pl.name}"))
            self.undo_stack.endMacro()
            self.status_bar.showMessage(f"Imported JSON <- {src}", 5000)
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self, "JSON Import Error", str(exc))

    def action_verify_roundtrip(self):
        if not self.tbf:
            return
        b1 = self.tbf.to_bytes()
        reparsed = tbf.TbfFile.parse(b1)
        b2 = reparsed.to_bytes()
        h1 = hashlib.sha256(b1).hexdigest()[:16]
        h2 = hashlib.sha256(b2).hexdigest()[:16]
        ok = (b1 == b2)
        QtWidgets.QMessageBox.information(
            self, "Round-Trip Verification",
            f"{'PASS — 100% bit-exact!' if ok else 'FAIL!'}\n"
            f"Size: {len(b1):,} bytes\nSHA-256: {h1} == {h2}",
        )

    def closeEvent(self, event: QtGui.QCloseEvent):
        if self._confirm_discard():
            event.accept()
        else:
            event.ignore()


def main(argv: list[str]) -> int:
    initial_path: Path | None = None
    initial_track: str | None = None
    i = 0
    while i < len(argv):
        if argv[i] == "--track" and i + 1 < len(argv):
            initial_track = argv[i + 1]
            i += 2
        else:
            initial_path = Path(argv[i])
            i += 1

    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("F1 CE Track .tbf Editor")
    app.setStyleSheet(DARK_QSS)
    win = TbfEditorWindow(initial_path=initial_path, initial_track=initial_track)
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
