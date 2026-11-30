#!/usr/bin/env python3
"""
PX4-ROS2 멀티드론 GCS - 통합 자율제어 시스템
실행: python3 gcs.py
의존성: pip3 install PyQt5
"""

import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

try:
    from PyQt5.QtCore import QObject, Qt, QTimer, pyqtSignal
    from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPen
    from PyQt5.QtWidgets import (
        QAbstractItemView, QApplication, QComboBox, QDoubleSpinBox,
        QFrame, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMainWindow,
        QScrollArea, QSizePolicy, QSpinBox, QSplitter, QStatusBar,
        QTableWidget, QTableWidgetItem, QTabWidget, QTextEdit, QVBoxLayout,
        QWidget, QPushButton, QGridLayout,
    )
except ImportError:
    print("PyQt5가 설치되어 있지 않습니다.")
    print("설치: pip3 install PyQt5")
    sys.exit(1)

# ── 경로 ──────────────────────────────────────────────────────────────────────
PROJECT_DIR  = Path(__file__).parent
LAUNCH_PY    = PROJECT_DIR / "launch.py"
MONITOR_PY   = PROJECT_DIR / "scripts" / "drone_monitor.py"
WS_SETUP     = Path.home() / "ws_px4_ros2/install/setup.bash"
COMMAND_FILE = PROJECT_DIR / "gcs_command.json"   # GCS → offboard 커맨드 파일

# ── 다크 테마 ─────────────────────────────────────────────────────────────────
STYLE = """
QMainWindow, QWidget {
    background-color: #1c2333;
    color: #dce4f0;
    font-size: 28px;
}
QGroupBox {
    border: 1px solid #364a6a;
    border-radius: 6px;
    margin-top: 21px;
    padding: 15px 9px 9px 9px;
    font-weight: bold;
    color: #7aaedd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
}
QLabel { color: #c8d4e8; }
QSpinBox, QDoubleSpinBox, QComboBox {
    background-color: #243044;
    border: 1px solid #364a6a;
    border-radius: 4px;
    padding: 6px 12px;
    color: #dce4f8;
    min-height: 48px;
}
QSpinBox::up-button, QSpinBox::down-button,
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
    background-color: #2e4060;
    border: none;
    width: 18px;
}
QComboBox::drop-down { border: none; width: 22px; }
QComboBox QAbstractItemView {
    background-color: #243044;
    selection-background-color: #3a6aaa;
    color: #dce4f8;
    border: 1px solid #364a6a;
}
QPushButton {
    border-radius: 5px;
    padding: 12px 27px;
    font-weight: bold;
    font-size: 28px;
    min-height: 63px;
}
QPushButton#btnStart {
    background-color: #1a6e38;
    color: #ccffcc;
    border: 1px solid #2aaa5a;
}
QPushButton#btnStart:hover  { background-color: #228844; }
QPushButton#btnStart:disabled { background-color: #1a3028; color: #507050; }
QPushButton#btnStop {
    background-color: #6e1a1a;
    color: #ffcccc;
    border: 1px solid #cc3333;
}
QPushButton#btnStop:hover  { background-color: #992222; }
QPushButton#btnStop:disabled { background-color: #301a1a; color: #705050; }
QPushButton#btnReturn {
    background-color: #1a3a6e;
    color: #cce0ff;
    border: 1px solid #3366cc;
    font-size: 27px;
    min-height: 57px;
}
QPushButton#btnReturn:hover { background-color: #1e4a8e; }
QPushButton#btnEmergency {
    background-color: #6e1a1a;
    color: #ff8888;
    border: 2px solid #ff4444;
    font-size: 27px;
    min-height: 57px;
}
QPushButton#btnEmergency:hover { background-color: #992222; }
QTableWidget {
    background-color: #16202e;
    gridline-color: #2a3a56;
    border: 1px solid #364a6a;
    border-radius: 4px;
    selection-background-color: #2a4a7a;
}
QTableWidget::item { padding: 5px 8px; color: #ccd8f0; }
QHeaderView::section {
    background-color: #1a2e52;
    color: #88aad8;
    padding: 9px 12px;
    border: none;
    border-right: 1px solid #2a3a56;
    border-bottom: 1px solid #364a6a;
    font-weight: bold;
    font-size: 27px;
}
QTextEdit {
    background-color: #0d1420;
    color: #7acc88;
    border: 1px solid #2a3a56;
    border-radius: 4px;
    font-family: monospace;
    font-size: 25px;
}
QTabWidget::pane {
    border: 1px solid #364a6a;
    border-radius: 4px;
    background-color: #16202e;
}
QTabBar::tab {
    background-color: #243044;
    color: #88aacc;
    padding: 8px 22px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
    margin-right: 2px;
}
QTabBar::tab:selected {
    background-color: #16202e;
    color: #dce8ff;
    border-bottom: 2px solid #5a8aca;
}
QScrollBar:vertical {
    background: #1c2333;
    width: 10px;
    border-radius: 5px;
}
QScrollBar::handle:vertical {
    background: #364a6a;
    border-radius: 5px;
    min-height: 20px;
}
QSplitter::handle { background-color: #364a6a; }
QStatusBar {
    background-color: #0d1420;
    color: #7a9acc;
    border-top: 1px solid #2a3a56;
    font-size: 25px;
}
QStatusBar QLabel { color: #7a9acc; }
QPushButton#btnSearch {
    background-color: #1a4a6e;
    color: #cceeff;
    border: 1px solid #3388cc;
    font-size: 27px;
    min-height: 57px;
}
QPushButton#btnSearch:hover { background-color: #1e5a8e; }
QPushButton#btnSearch:disabled { background-color: #1a2a3a; color: #506070; }
QPushButton#btnSearchStop {
    background-color: #4a3a1a;
    color: #ffeedd;
    border: 1px solid #cc8833;
    font-size: 27px;
    min-height: 57px;
}
QPushButton#btnSearchStop:hover { background-color: #6a4a1a; }
QPushButton#btnSearchStop:disabled { background-color: #2a2a1a; color: #706050; }
"""


# ── 상태 항목 위젯 ─────────────────────────────────────────────────────────────
class StatusItem(QWidget):
    def __init__(self, text: str, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(4, 3, 4, 3)
        lay.setSpacing(8)
        self._icon = QLabel("○")
        self._icon.setFixedWidth(33)
        self._icon.setAlignment(Qt.AlignCenter)
        self._icon.setFont(QFont("", 30))
        self._text = QLabel(text)
        self._text.setWordWrap(True)
        self._text.setFont(QFont("", 27))
        lay.addWidget(self._icon)
        lay.addWidget(self._text, 1)
        self._set("○", "#555566")

    def _set(self, icon: str, color: str, text: str = None):
        self._icon.setText(icon)
        self._icon.setStyleSheet(f"color:{color}; font-size:31px; font-weight:bold;")
        if text:
            self._text.setText(text)

    def pending(self, text=None): self._set("○", "#556070", text)
    def running(self, text=None): self._set("●", "#ffaa00", text)
    def ok(self, text=None):      self._set("✓", "#22cc66", text)
    def error(self, text=None):   self._set("✗", "#ff4444", text)


# ── 2D 지도 위젯 ──────────────────────────────────────────────────────────────
class MapWidget(QWidget):
    DRONE_COLORS = ["#44aaff", "#44ffaa", "#ffaa44", "#ff44aa",
                    "#aaff44", "#aa44ff", "#44ffff", "#ffff44"]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(420)
        self.drones: dict        = {}   # {id: {"x","y","z","armed","nav_state"}}
        self.people: list        = []   # [(x, y)]  Gazebo ENU
        self.orbit_radius        = 20.0
        self.search_target: tuple | None = None  # (nx, ny) NED — None이면 원점
        self.setStyleSheet("background-color:#0a1320;")
        # ── 줌 / 패닝 ──────────────────────────────────────────────────────────
        self._zoom: float        = 1.0
        self._pan_x: float       = 0.0
        self._pan_y: float       = 0.0
        self._drag_start         = None
        self._drag_pan           = (0.0, 0.0)
        self._last_base_scale: float = 1.0
        self.setMouseTracking(True)

    def update_data(self, drones: dict, people: list, orbit_radius: float):
        self.drones = drones
        self.people = people
        self.orbit_radius = orbit_radius
        self.update()

    def update_search_target(self, target: tuple | None):
        """target: (nx, ny) NED 좌표 또는 None(원점 복귀)"""
        self.search_target = target
        self.update()

    def wheelEvent(self, event):
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        new_zoom = max(0.1, min(30.0, self._zoom * factor))
        # 커서 위치 기준 줌 (커서 아래 월드 좌표 고정)
        mx = event.pos().x()
        my = event.pos().y()
        w, h = self.width(), self.height()
        cx_a = w / 2 + self._pan_x
        cy_a = h / 2 + self._pan_y
        bs = self._last_base_scale
        if bs > 0:
            cur_scale = bs * self._zoom
            world_ny  = (mx - cx_a) / cur_scale
            world_nx  = -(my - cy_a) / cur_scale
            new_scale = bs * new_zoom
            self._pan_x = mx - w / 2 - world_ny * new_scale
            self._pan_y = my - h / 2 + world_nx * new_scale
        self._zoom = new_zoom
        self.update()

    def mousePressEvent(self, event):
        from PyQt5.QtCore import Qt as _Qt
        if event.button() == _Qt.LeftButton:
            self._drag_start = event.pos()
            self._drag_pan   = (self._pan_x, self._pan_y)
            self.setCursor(_Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        from PyQt5.QtCore import Qt as _Qt
        if self._drag_start is not None:
            dx = event.pos().x() - self._drag_start.x()
            dy = event.pos().y() - self._drag_start.y()
            self._pan_x = self._drag_pan[0] + dx
            self._pan_y = self._drag_pan[1] + dy
            self.update()

    def mouseReleaseEvent(self, event):
        from PyQt5.QtCore import Qt as _Qt
        if event.button() == _Qt.LeftButton:
            self._drag_start = None
            self.setCursor(_Qt.ArrowCursor)

    def mouseDoubleClickEvent(self, event):
        """더블클릭으로 줌/패닝 초기화"""
        self._zoom  = 1.0
        self._pan_x = 0.0
        self._pan_y = 0.0
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()

        # 스케일: 탐색 목표가 있으면 원점↔목표 거리까지 포함
        if self.search_target:
            tx, ty = self.search_target
            dist = math.sqrt(tx * tx + ty * ty)
            view_r = max(self.orbit_radius + 10, dist + self.orbit_radius + 20)
        else:
            view_r = self.orbit_radius + 10
        base_scale = min(w, h) / (view_r * 2) * 0.88
        self._last_base_scale = base_scale
        scale = base_scale * self._zoom

        # 패닝 적용된 중심
        cx = int(w / 2 + self._pan_x)
        cy = int(h / 2 + self._pan_y)

        def to_screen(nx, ny):
            # NED → screen (x=North=up, y=East=right)
            return int(cx + ny * scale), int(cy - nx * scale)

        # 배경
        p.fillRect(0, 0, w, h, QColor("#0a1320"))

        # 그리드 (10m 간격)
        p.setPen(QPen(QColor("#1a2840"), 1, Qt.DotLine))
        step = int(10 * scale)
        if step > 8:
            for i in range(-40, 41):
                px2 = int(cx + i * step)
                py2 = int(cy + i * step)
                p.drawLine(px2, 0, px2, h)
                p.drawLine(0, py2, w, py2)

        # 원점 크로스헤어
        p.setPen(QPen(QColor("#3a5a8a"), 1))
        p.drawLine(cx - 14, cy, cx + 14, cy)
        p.drawLine(cx, cy - 14, cx, cy + 14)

        # 홈 궤도 원 (연한 파선)
        r_px = int(self.orbit_radius * scale)
        p.setPen(QPen(QColor("#2a4a7a"), 1, Qt.DashLine))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(cx - r_px, cy - r_px, r_px * 2, r_px * 2)

        # ── 탐색 목표 ──────────────────────────────────────────────────────────
        if self.search_target:
            tx, ty = self.search_target
            tsx, tsy = to_screen(tx, ty)

            # 목표까지 이동 화살표 (원점 → 목표)
            p.setPen(QPen(QColor("#55aaff66"), 1, Qt.DashLine))
            p.drawLine(cx, cy, tsx, tsy)

            # 탐색 궤도 원 (밝은 실선)
            tr_px = int(self.orbit_radius * scale)
            p.setPen(QPen(QColor("#44aaff"), 2, Qt.SolidLine))
            p.setBrush(QBrush(QColor("#44aaff18")))
            p.drawEllipse(tsx - tr_px, tsy - tr_px, tr_px * 2, tr_px * 2)

            # 목표 마커 (십자 + 다이아몬드)
            s = 10
            p.setPen(QPen(QColor("#ffee44"), 2))
            p.setBrush(QBrush(QColor("#ffee4444")))
            from PyQt5.QtGui import QPolygon
            from PyQt5.QtCore import QPoint
            diamond = QPolygon([
                QPoint(tsx,     tsy - s),
                QPoint(tsx + s, tsy),
                QPoint(tsx,     tsy + s),
                QPoint(tsx - s, tsy),
            ])
            p.drawPolygon(diamond)
            p.setPen(QPen(QColor("#ffee44"), 1))
            p.drawLine(tsx - s - 4, tsy, tsx + s + 4, tsy)
            p.drawLine(tsx, tsy - s - 4, tsx, tsy + s + 4)

            # 목표 좌표 텍스트
            p.setFont(QFont("", 16))
            p.setPen(QPen(QColor("#ffee88"), 1))
            p.drawText(tsx + s + 4, tsy - 4, f"목표 ({tx:.0f}, {ty:.0f})")

        # 감지된 사람 위치 (NED 좌표: nx=North, ny=East)
        from PyQt5.QtGui import QPolygon
        from PyQt5.QtCore import QPoint
        for nx, ny in self.people:
            sx, sy = to_screen(nx, ny)
            # 외곽 경고 원
            p.setPen(QPen(QColor("#ff3333"), 1, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(sx - 12, sy - 12, 24, 24)
            # 빨간 다이아몬드 마커
            p.setPen(QPen(QColor("#ff3333"), 2))
            p.setBrush(QBrush(QColor("#ff333388")))
            pts = [(-6, 0), (0, -7), (6, 0), (0, 7)]
            poly = QPolygon([QPoint(sx + dx, sy + dy) for dx, dy in pts])
            p.drawPolygon(poly)
            # "!" 텍스트
            p.setPen(QPen(QColor("#ffcccc"), 1))
            p.setFont(QFont("", 14, QFont.Bold))
            p.drawText(sx + 10, sy + 5, "!")

        # 드론
        font = QFont("", 19)
        font.setBold(True)
        p.setFont(font)
        for idx, (did, state) in enumerate(sorted(self.drones.items())):
            sx, sy = to_screen(state.get("x", 0), state.get("y", 0))
            color = QColor(self.DRONE_COLORS[idx % len(self.DRONE_COLORS)])
            armed = state.get("armed", False)
            p.setPen(QPen(color, 2))
            p.setBrush(QBrush(color if armed else Qt.NoBrush))
            p.drawEllipse(sx - 7, sy - 7, 14, 14)
            p.setPen(QPen(QColor("#ffffff"), 1))
            p.drawText(sx + 10, sy + 4, did.replace("drone_", "D").replace("px4_", "D"))

        # 범례
        p.setPen(QPen(QColor("#778899"), 1))
        p.setFont(QFont("", 19))
        n_detected = len(self.people)
        legend = (f"탐색반경 {self.orbit_radius:.0f}m  |  1격자=10m  |  "
                  f"감지 인원 {n_detected}명  |  "
                  f"줌 {self._zoom:.1f}×  (휠:줌 / 드래그:이동 / 더블클릭:초기화)")
        if self.search_target:
            tx, ty = self.search_target
            legend += f"  |  목표 N{tx:.0f} E{ty:.0f}"
        p.drawText(8, h - 8, legend)


# ── 서브프로세스 로그 워커 ────────────────────────────────────────────────────
from PyQt5.QtCore import QThread

class SubprocWorker(QThread):
    line_received = pyqtSignal(str, str)  # (source, line)

    def __init__(self, source: str, proc: subprocess.Popen):
        super().__init__()
        self._source = source
        self._proc   = proc
        self._stop   = False

    def run(self):
        try:
            for line in self._proc.stdout:
                if self._stop:
                    break
                self.line_received.emit(self._source, line.rstrip())
        except Exception:
            pass

    def stop(self):
        self._stop = True
        self.quit()
        self.wait(500)


# ── 메인 GCS 윈도우 ───────────────────────────────────────────────────────────
class GCSMainWindow(QMainWindow):

    # ── 초기화 ────────────────────────────────────────────────────────────────
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PX4-ROS2 GCS — 통합 자율제어 시스템")
        self.resize(1900, 1200)

        self._launch_proc:  subprocess.Popen | None = None
        self._monitor_proc: subprocess.Popen | None = None
        self._workers: list = []
        self._people_positions: list = []  # Gazebo ENU
        self._system_state  = "idle"  # idle/starting/running/moving/searching/landing/done
        self._total_drones  = 2
        self._search_target: tuple | None = None  # (nx, ny) NED

        self._build_ui()
        self._init_table()

        # 주기적 상태 표시줄 갱신
        self._stat_timer = QTimer(self)
        self._stat_timer.timeout.connect(self._refresh_statusbar)
        self._stat_timer.start(1000)

    # ── UI 구성 ───────────────────────────────────────────────────────────────
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # 좌측 패널 (설정)
        left = self._build_left()
        left.setFixedWidth(480)
        root.addWidget(left)

        # 우측 패널 (상태 + 테이블 + 로그)
        right = self._build_right()
        root.addWidget(right, 1)

        # 상태 표시줄
        self.statusBar().showMessage("시스템: 대기 중")

    def _build_left(self) -> QWidget:
        w   = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        # ── 설정 그룹 ───────────────────────────────────────────────────────
        grp_cfg = QGroupBox("시스템 설정")
        grid = QGridLayout(grp_cfg)
        grid.setVerticalSpacing(6)
        grid.setHorizontalSpacing(8)

        def row(label, widget, r):
            lbl = QLabel(label)
            lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            grid.addWidget(lbl, r, 0)
            grid.addWidget(widget, r, 1)

        # 드론 수 (추가 대수)
        self.sp_drones = QSpinBox()
        self.sp_drones.setRange(0, 9)
        self.sp_drones.setValue(1)
        self.sp_drones.setToolTip("카메라 드론(drone_0) 외 추가 드론 수")
        self.sp_drones.valueChanged.connect(self._on_drones_changed)
        row("추가 드론 수:", self.sp_drones, 0)

        self._lbl_total = QLabel("(총 2대)")
        self._lbl_total.setStyleSheet("color:#88aacc; font-size:26px;")
        grid.addWidget(self._lbl_total, 1, 0, 1, 2, Qt.AlignCenter)

        # 대형 종류
        self.cb_formation = QComboBox()
        self.cb_formation.addItems(["v", "line", "diamond", "circle"])
        row("대형 종류:", self.cb_formation, 2)

        # 드론 간격
        self.sp_spacing = QDoubleSpinBox()
        self.sp_spacing.setRange(1.0, 20.0)
        self.sp_spacing.setValue(3.0)
        self.sp_spacing.setSingleStep(0.5)
        self.sp_spacing.setSuffix(" m")
        row("드론 간격:", self.sp_spacing, 3)

        # 이륙 고도 (양수로 입력, NED 변환)
        self.sp_altitude = QDoubleSpinBox()
        self.sp_altitude.setRange(1.0, 50.0)
        self.sp_altitude.setValue(10.0)
        self.sp_altitude.setSingleStep(1.0)
        self.sp_altitude.setSuffix(" m")
        self.sp_altitude.setToolTip("지면 기준 이륙 고도 (NED 음수 자동 변환)")
        row("이륙 고도:", self.sp_altitude, 4)

        # 궤도 반지름
        self.sp_radius = QDoubleSpinBox()
        self.sp_radius.setRange(5.0, 100.0)
        self.sp_radius.setValue(10.0)
        self.sp_radius.setSingleStep(5.0)
        self.sp_radius.setSuffix(" m")
        row("궤도 반지름:", self.sp_radius, 5)

        # 탐색 이동 속도
        self.sp_drone_speed = QDoubleSpinBox()
        self.sp_drone_speed.setRange(0.5, 20.0)
        self.sp_drone_speed.setValue(3.0)
        self.sp_drone_speed.setSingleStep(0.5)
        self.sp_drone_speed.setSuffix(" m/s")
        self.sp_drone_speed.setToolTip("탐색 목표로 이동하는 속도 (궤도 순환 주기 자동 계산)")
        row("탐색 이동 속도:", self.sp_drone_speed, 6)

        # 대형 형성 속도
        self.sp_form_speed = QDoubleSpinBox()
        self.sp_form_speed.setRange(0.5, 10.0)
        self.sp_form_speed.setValue(2.0)
        self.sp_form_speed.setSingleStep(0.5)
        self.sp_form_speed.setSuffix(" m/s")
        self.sp_form_speed.setToolTip("V/Line 등 대형 형성 시 팔로워 이동 속도")
        row("대형 형성 속도:", self.sp_form_speed, 7)

        # 홈 복귀 속도
        self.sp_return_speed = QDoubleSpinBox()
        self.sp_return_speed.setRange(0.5, 20.0)
        self.sp_return_speed.setValue(3.0)
        self.sp_return_speed.setSingleStep(0.5)
        self.sp_return_speed.setSuffix(" m/s")
        self.sp_return_speed.setToolTip("홈 복귀(착륙) 시 이동 속도")
        row("홈 복귀 속도:", self.sp_return_speed, 8)

        # 사람 수
        self.sp_people = QSpinBox()
        self.sp_people.setRange(0, 20)
        self.sp_people.setValue(0)
        row("사람 수:", self.sp_people, 9)

        # World
        self.cb_world = QComboBox()
        self.cb_world.addItems(["empty", "forest", "yosemite", "warehouse"])
        row("World:", self.cb_world, 10)

        lay.addWidget(grp_cfg)

        # ── 시작/종지 버튼 ──────────────────────────────────────────────────
        grp_ctrl = QGroupBox("제어")
        vb = QVBoxLayout(grp_ctrl)
        vb.setSpacing(6)

        self.btn_start = QPushButton("시스템 시작")
        self.btn_start.setObjectName("btnStart")
        self.btn_start.clicked.connect(self.start_system)

        self.btn_stop = QPushButton("시스템 종지")
        self.btn_stop.setObjectName("btnStop")
        self.btn_stop.clicked.connect(self.stop_system)
        self.btn_stop.setEnabled(False)

        vb.addWidget(self.btn_start)
        vb.addWidget(self.btn_stop)
        lay.addWidget(grp_ctrl)

        # ── 탐색 임무 ────────────────────────────────────────────────────────
        grp_search = QGroupBox("탐색 임무")
        g_search = QGridLayout(grp_search)
        g_search.setVerticalSpacing(6)
        g_search.setHorizontalSpacing(8)

        def srow(label, widget, r):
            lbl = QLabel(label)
            lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            g_search.addWidget(lbl, r, 0)
            g_search.addWidget(widget, r, 1)

        # 목표 North (X)
        self.sp_search_x = QDoubleSpinBox()
        self.sp_search_x.setRange(-500.0, 500.0)
        self.sp_search_x.setValue(10.0)
        self.sp_search_x.setSingleStep(5.0)
        self.sp_search_x.setSuffix(" m")
        self.sp_search_x.setToolTip("목표 North 좌표 (NED, 미터)")
        srow("목표 North:", self.sp_search_x, 0)

        # 목표 East (Y)
        self.sp_search_y = QDoubleSpinBox()
        self.sp_search_y.setRange(-500.0, 500.0)
        self.sp_search_y.setValue(10.0)
        self.sp_search_y.setSingleStep(5.0)
        self.sp_search_y.setSuffix(" m")
        self.sp_search_y.setToolTip("목표 East 좌표 (NED, 미터)")
        srow("목표 East:", self.sp_search_y, 1)

        # 탐색 시작 버튼
        self.btn_search_start = QPushButton("탐색 시작")
        self.btn_search_start.setObjectName("btnSearch")
        self.btn_search_start.setEnabled(False)
        self.btn_search_start.clicked.connect(self._on_search_start)
        g_search.addWidget(self.btn_search_start, 2, 0, 1, 2)

        # 탐색 중지 (홈 궤도 복귀)
        self.btn_search_stop = QPushButton("홈 복귀 및 착륙")
        self.btn_search_stop.setObjectName("btnSearchStop")
        self.btn_search_stop.setEnabled(False)
        self.btn_search_stop.clicked.connect(self._on_search_stop)
        g_search.addWidget(self.btn_search_stop, 3, 0, 1, 2)

        lay.addWidget(grp_search)

        lay.addStretch()
        return w

    def _build_right(self) -> QWidget:
        w   = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        lay.addWidget(self._build_status_panel())

        tabs = QTabWidget()
        tabs.addTab(self._build_drone_tab(), "드론 상태 테이블")
        tabs.addTab(self._build_map_tab(),   "2D 지도")
        lay.addWidget(tabs, 3)

        lay.addWidget(self._build_log_panel(), 2)
        return w

    def _build_status_panel(self) -> QGroupBox:
        grp = QGroupBox("시스템 시작 상태")
        vlay = QVBoxLayout(grp)
        vlay.setSpacing(4)

        self._status_items = []
        labels = [
            "Gazebo 서버 + 클라이언트 실행 완료",
            "World 파일 로드 완료",
            "Docker 컨테이너 시작 완료",
            "드론 ARM + Offboard 모드 활성화",
            "이륙 완료 — 탐색 명령 대기 중",
        ]
        for lbl in labels:
            item = StatusItem(lbl)
            self._status_items.append(item)
            vlay.addWidget(item)

        # 상태 배너
        self._banner = QLabel("대기 중")
        self._banner.setAlignment(Qt.AlignCenter)
        self._banner.setFixedHeight(48)
        self._banner.setFont(QFont("", 28, QFont.Bold))
        self._set_banner("idle")
        vlay.addWidget(self._banner)
        return grp

    def _build_drone_tab(self) -> QWidget:
        w   = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(4, 4, 4, 4)

        self.drone_table = QTableWidget(0, 8)
        self.drone_table.setHorizontalHeaderLabels(
            ["ID", "역할", "상태", "X (m)", "Y (m)", "Z (m)", "배터리 (%)", "임무"]
        )
        self.drone_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.drone_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.drone_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.drone_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.drone_table.verticalHeader().setVisible(False)
        lay.addWidget(self.drone_table)

        # 요약 표시줄
        self._lbl_summary = QLabel("전체: 0 / 활성: 0 / 궤도: 0")
        self._lbl_summary.setStyleSheet("color:#88aacc; font-size:27px; padding:6px;")
        lay.addWidget(self._lbl_summary)
        return w

    def _build_map_tab(self) -> QWidget:
        w   = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        self.map_widget = MapWidget()
        lay.addWidget(self.map_widget)
        return w

    def _build_log_panel(self) -> QGroupBox:
        grp = QGroupBox("이벤트 로그")
        lay = QVBoxLayout(grp)
        lay.setContentsMargins(4, 8, 4, 4)
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumHeight(240)
        lay.addWidget(self.log_box)
        return grp

    # ── 헬퍼 ──────────────────────────────────────────────────────────────────
    def _on_drones_changed(self, val: int):
        self._total_drones = val + 1
        self._lbl_total.setText(f"(총 {self._total_drones}대)")
        self._init_table()

    def _init_table(self):
        n = self._total_drones
        self.drone_table.setRowCount(n)
        for i in range(n):
            did  = "drone_0" if i == 0 else f"px4_{i}"
            role = "카메라 (선두)" if i == 0 else "팔로워"
            self.drone_table.setItem(i, 0, self._cell(did))
            self.drone_table.setItem(i, 1, self._cell(role))
            self.drone_table.setItem(i, 2, self._cell("대기", "#888888"))
            for col in range(3, 7):
                self.drone_table.setItem(i, col, self._cell("—"))
            self.drone_table.setItem(i, 7, self._cell("대기"))

    def _cell(self, text: str, color: str = None) -> QTableWidgetItem:
        item = QTableWidgetItem(str(text))
        item.setTextAlignment(Qt.AlignCenter)
        if color:
            item.setForeground(QColor(color))
        return item

    def _set_banner(self, state: str):
        cfg = {
            "idle":      ("대기 중",                           "#555566", "#333344"),
            "starting":  ("시스템 시작 중...",                   "#aa6600", "#3a2a00"),
            "ready":     ("준비 완료 — 탐색 시작 버튼으로 이륙",  "#00cc55", "#003320"),
            "arming":    ("ARM 및 이륙 중...",                  "#ffaa44", "#2a1a00"),
            "hovering":  ("이륙 완료 — 탐색 명령 대기",           "#00cc55", "#003320"),
            "moving":    ("탐색 위치로 이동 중...",               "#44ccff", "#002233"),
            "searching": ("탐색 중 ◉",                          "#ffdd44", "#2a2000"),
            "landing":   ("착륙 진행 중...",                     "#5588ff", "#001a44"),
            "done":      ("비행 완료 — 결과 확인",                "#55aaff", "#001a44"),
        }
        text, fg, bg = cfg.get(state, cfg["idle"])
        self._banner.setText(text)
        self._banner.setStyleSheet(
            f"color:{fg}; background-color:{bg}; border-radius:5px; font-weight:bold;"
        )

    def _log(self, text: str, color: str = "#7acc88"):
        ts  = time.strftime("%H:%M:%S")
        line = f'<span style="color:#445566">[{ts}]</span> <span style="color:{color}">{text}</span>'
        self.log_box.append(line)
        sb = self.log_box.verticalScrollBar()
        sb.setValue(sb.maximum())

    # ── 시스템 시작 ───────────────────────────────────────────────────────────
    def start_system(self):
        if self._launch_proc and self._launch_proc.poll() is None:
            return

        drones        = self.sp_drones.value()
        altitude      = -self.sp_altitude.value()          # NED (음수)
        radius        = self.sp_radius.value()
        move_speed    = self.sp_drone_speed.value()
        form_speed    = self.sp_form_speed.value()
        return_speed  = self.sp_return_speed.value()
        period        = (2.0 * math.pi * radius) / move_speed  # 궤도 둘레 / 속도
        formation     = self.cb_formation.currentText()
        spacing       = self.sp_spacing.value()
        people        = self.sp_people.value()
        world         = self.cb_world.currentText()

        COMMAND_FILE.unlink(missing_ok=True)  # 이전 커맨드 파일 초기화

        cmd = (
            f"python3 -u {LAUNCH_PY} "
            f"--drones {drones} "
            f"--takeoff-height {altitude} "
            f"--orbit-radius {radius} "
            f"--orbit-period {period:.1f} "
            f"--formation {formation} "
            f"--spacing {spacing} "
            f"--move-speed {move_speed} "
            f"--form-speed {form_speed} "
            f"--return-speed {return_speed} "
            f"--num-people {people} "
            f"--world {world} "
            f"--command-file {COMMAND_FILE}"
        )
        self._log(f"실행: {cmd}", "#88aaff")

        self._launch_proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._start_worker("launch", self._launch_proc)

        # 상태 초기화
        for item in self._status_items:
            item.pending()
        self._people_positions = []
        self._system_state = "starting"
        self._set_banner("starting")
        self._docker_started = 0
        self._monitor_started = False
        self._init_table()

        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_search_start.setEnabled(False)  # hovering 상태 도달 후 활성화
        self.btn_search_stop.setEnabled(False)
        self._disable_settings(True)

        self._log("시스템 시작 명령 전송 완료")

    # ── 시스템 종지 ───────────────────────────────────────────────────────────
    def stop_system(self):
        if self._launch_proc and self._launch_proc.poll() is None:
            self._launch_proc.terminate()
        if self._monitor_proc and self._monitor_proc.poll() is None:
            self._monitor_proc.terminate()
        for w in self._workers:
            w.stop()
        self._workers.clear()

        # Gazebo 프로세스 강제 종료
        subprocess.run(["pkill", "-f", "gzserver"], capture_output=True)
        subprocess.run(["pkill", "-f", "gzclient"], capture_output=True)

        self._system_state = "idle"
        self._set_banner("idle")
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.btn_search_start.setEnabled(False)
        self.btn_search_stop.setEnabled(False)
        self._disable_settings(False)
        # 탐색 목표 초기화
        self._search_target = None
        self.map_widget.update_search_target(None)
        COMMAND_FILE.unlink(missing_ok=True)
        self._log("시스템 종지 (Gazebo 종료)", "#ff8888")

    def _disable_settings(self, disabled: bool):
        for w in [self.sp_drones, self.sp_altitude, self.sp_radius,
                  self.sp_drone_speed, self.sp_form_speed, self.sp_return_speed,
                  self.cb_formation, self.sp_spacing, self.sp_people, self.cb_world]:
            w.setEnabled(not disabled)
        # 탐색 좌표 입력은 시스템 가동 중에는 항상 편집 가능
        self.sp_search_x.setEnabled(True)
        self.sp_search_y.setEnabled(True)

    # ── 서브프로세스 워커 관리 ────────────────────────────────────────────────
    def _start_worker(self, source: str, proc: subprocess.Popen):
        worker = SubprocWorker(source, proc)
        worker.line_received.connect(self._on_log_line)
        worker.start()
        self._workers.append(worker)

    def _start_monitor(self):
        if self._monitor_started:
            return
        if not MONITOR_PY.exists():
            self._log(f"drone_monitor.py 없음: {MONITOR_PY}", "#ff8888")
            return
        if not WS_SETUP.exists():
            self._log(f"ROS2 워크스페이스 없음: {WS_SETUP}", "#ff8888")
            return
        self._monitor_started = True
        cmd = (
            f"source {WS_SETUP} && "
            f"ROS_DOMAIN_ID=0 python3 -u {MONITOR_PY} "
            f"--drones {self._total_drones}"
        )
        self._monitor_proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._start_worker("monitor", self._monitor_proc)
        self._log(f"드론 모니터 시작 (총 {self._total_drones}대)", "#88aacc")

    # ── 로그 라인 파싱 ────────────────────────────────────────────────────────
    def _on_log_line(self, source: str, line: str):
        if source == "monitor":
            self._parse_monitor(line)
            return

        # launch / offboard 출력 처리
        color = "#7acc88"
        if "경고" in line or "Warning" in line:
            color = "#ffaa44"
        elif "오류" in line or "Error" in line or "error" in line:
            color = "#ff6666"
        elif "[감지]" in line:
            color = "#ff6666"   # 적 감지 — 빨간색 강조
        elif "비행 결과" in line or "=" * 10 in line:
            color = "#88ccff"
        self._log(line, color)

        # ── 상태 체크 파싱 (launch.py 실제 출력 문자열 기준) ──────────────────
        # [0] Gazebo 서버+클라이언트
        if "gzserver 시작 중" in line:
            self._status_items[0].running("Gazebo 서버 시작 중...")
        elif "준비 완료" in line and "Gazebo" in line:
            self._status_items[0].running("Gazebo 서버 준비 완료, 클라이언트 시작 중...")
        elif "GUI 시작됨" in line:
            pid = line.split("PID=")[-1].rstrip(")") if "PID=" in line else "?"
            self._status_items[0].ok(f"Gazebo 서버+클라이언트 실행 완료 (PID {pid})")

        # [1] World 파일
        elif "world 파일 생성 완료" in line:
            world_name = self.cb_world.currentText()
            self._status_items[1].ok(f"World 로드 완료  [{world_name}]")

        # [2] Docker 컨테이너 — 개별 "Started" 라인 카운트
        if "Container px4_drone" in line and "Started" in line:
            self._docker_started += 1
            self._status_items[2].running(
                f"컨테이너 {self._docker_started}/{self._total_drones}대 시작 중..."
            )
        elif "컨테이너 시작 완료" in line:
            self._status_items[2].ok(f"Docker 컨테이너 {self._total_drones}대 시작 완료")

        # [3] ARM + Offboard
        if "ARM 명령 전송" in line:
            self._status_items[3].running("드론 ARM 중...")
        elif "Offboard 모드 전환 명령 전송" in line:
            self._status_items[3].running("Offboard 모드 전환 중...")
        elif "목표 고도 도달" in line:
            self._status_items[3].ok(f"드론 ARM + Offboard 활성화 ({self._total_drones}대)")

        # [4] 상태 전환 감지
        # 리더가 IDLE 상태로 준비 완료 → 모니터 시작 + 탐색 시작 버튼 활성화
        if "GCS 탐색 명령 대기 중" in line:
            self._status_items[4].ok("이륙 대기 — 탐색 시작 버튼으로 이륙")
            self._system_state = "ready"
            self._set_banner("ready")
            self.btn_search_start.setEnabled(True)
            # ready 상태에서 모니터 시작 — ARM 전에도 위치·상태 토픽은 수신 가능
            if not self._monitor_started:
                self._start_monitor()

        # 탐색 명령 수신 후 ARM 시작
        elif "ARM 및 이륙 시작" in line:
            self._status_items[4].running("ARM 및 이륙 중...")

        # 이륙 완료 → 이동 시작 (IDLE → TAKEOFF → MOVE 경로)
        elif "목표 고도 도달 → 탐색 목표 이동 시작" in line:
            self._status_items[4].ok("이륙 완료 — 탐색 위치로 이동 중")
            self._system_state = "moving"
            self._set_banner("moving")
            self.btn_search_stop.setEnabled(True)

        # 이륙 완료 → 호버링 (이미 비행 중 새 탐색 목표 없는 경우)
        elif "목표 고도 도달 → 호버링 대기" in line:
            self._status_items[4].ok("이륙 완료 — 탐색 명령 대기 중")
            self._system_state = "hovering"
            self._set_banner("hovering")
            self.btn_search_start.setEnabled(True)

        elif "비행 결과 보고" in line or "Offboard 제어 완료" in line:
            self._system_state = "done"
            self._set_banner("done")

        # 리더 드론 감지 이벤트 → 지도에 위치 추가 (NED 좌표)
        # 로그 형식: "[감지] person_N 발견! 위치(nx,ny) 누적 M/T명"
        if "[감지]" in line and "위치(" in line:
            try:
                coords = line.split("위치(")[1].split(")")[0]
                nx, ny = map(float, coords.split(","))
                if (nx, ny) not in self._people_positions:
                    self._people_positions.append((nx, ny))
                    self.map_widget.update_data(
                        {}, self._people_positions, self.sp_radius.value()
                    )
                # 누적 카운트 파싱 → 상태 패널 업데이트
                if "누적" in line:
                    cnt_part = line.split("누적")[1].strip().split("명")[0].strip()
                    self._status_items[4].ok(f"탐색 중 — 인원 {cnt_part}명 감지")
            except Exception:
                pass

    def _parse_monitor(self, line: str):
        try:
            data: dict = json.loads(line)
        except Exception:
            return

        active = sum(1 for s in data.values() if s.get("armed"))
        orbit  = sum(1 for s in data.values() if s.get("nav_state") == 14)
        self._lbl_summary.setText(
            f"전체: {len(data)} / 활성(ARM): {active} / Offboard: {orbit}"
        )

        nav_label = {
            0:  "수동",
            2:  "위치제어",
            3:  "자동임무",
            4:  "대기",
            5:  "곡예",
            6:  "홈복귀",
            14: "Offboard",
            17: "이륙중",
            18: "착륙중",
            19: "추적",
        }
        mission_map = {
            "idle":      "대기",
            "starting":  "시작 중",
            "ready":     "이륙 대기",
            "arming":    "ARM/이륙 중",
            "hovering":  "호버링",
            "moving":    "이동 중",
            "searching": "탐색 중",
            "landing":   "착륙 중",
            "done":      "완료",
        }
        mission_str = mission_map.get(self._system_state, "대기")

        for row_idx in range(self.drone_table.rowCount()):
            did  = "drone_0" if row_idx == 0 else f"px4_{row_idx}"
            s    = data.get(did)
            if not s:
                continue
            armed = s.get("armed", False)
            nav   = s.get("nav_state", 0)
            state_str = nav_label.get(nav, str(nav))
            state_col = "#44cc88" if armed else "#888888"

            self.drone_table.item(row_idx, 2).setText(state_str)
            self.drone_table.item(row_idx, 2).setForeground(QColor(state_col))
            self.drone_table.item(row_idx, 3).setText(f"{s.get('x', 0):.1f}")
            self.drone_table.item(row_idx, 4).setText(f"{s.get('y', 0):.1f}")
            self.drone_table.item(row_idx, 5).setText(f"{s.get('z', 0):.1f}")
            bat = s.get("battery", 0)
            bat_col = "#ff4444" if bat < 20 else "#ffaa44" if bat < 40 else "#44cc88"
            self.drone_table.item(row_idx, 6).setText(f"{bat:.0f}")
            self.drone_table.item(row_idx, 6).setForeground(QColor(bat_col))
            self.drone_table.item(row_idx, 7).setText(mission_str)

        self.map_widget.update_data(data, self._people_positions, self.sp_radius.value())

    # ── 상태 표시줄 갱신 ──────────────────────────────────────────────────────
    def _refresh_statusbar(self):
        state_kor = {
            "idle":      "대기 중",
            "starting":  "시작 중",
            "ready":     "이륙 대기",
            "arming":    "ARM/이륙 중",
            "hovering":  "호버링 대기",
            "moving":    "탐색 위치 이동 중",
            "searching": "탐색 중",
            "landing":   "착륙 중",
            "done":      "완료",
        }
        state_str = state_kor.get(self._system_state, "대기 중")
        proc_alive = self._launch_proc and self._launch_proc.poll() is None
        conn = "연결됨" if proc_alive else "연결 안됨"
        self.statusBar().showMessage(
            f"시스템: {state_str}  |  총 드론: {self._total_drones}대  |  "
            f"프로세스: {conn}  |  모니터: "
            f"{'활성' if self._monitor_proc and self._monitor_proc.poll() is None else '비활성'}"
        )

    def _on_search_start(self):
        nx = self.sp_search_x.value()
        ny = self.sp_search_y.value()
        radius  = self.sp_radius.value()
        speed   = self.sp_drone_speed.value()
        period  = (2.0 * math.pi * radius) / speed  # 궤도 둘레 / 속도
        altitude = -self.sp_altitude.value()  # NED

        cmd = {
            "command":    "search",
            "x":          nx,
            "y":          ny,
            "altitude":   altitude,
            "radius":     radius,
            "period":     period,
            "move_speed": speed,
        }
        try:
            COMMAND_FILE.write_text(json.dumps(cmd))
        except Exception as e:
            self._log(f"커맨드 파일 쓰기 실패: {e}", "#ff6666")
            return

        self._search_target = (nx, ny)
        self.map_widget.update_search_target((nx, ny))

        # ready 상태(이륙 전)면 arming 표시, 이미 비행 중이면 moving
        if self._system_state == "ready":
            self._system_state = "arming"
            self._set_banner("arming")
            self.btn_search_stop.setEnabled(False)  # 이륙 완료 후 활성화
        else:
            self._system_state = "moving"
            self._set_banner("moving")
            self.btn_search_stop.setEnabled(True)
        self.btn_search_start.setEnabled(False)
        self._log(
            f"탐색 명령 전송 → N={nx:.1f}m  E={ny:.1f}m  반경={radius:.0f}m  속도={speed:.1f}m/s  주기={period:.0f}s",
            "#44ccff",
        )

    def _on_search_stop(self):
        cmd = {"command": "home_land", "return_speed": self.sp_return_speed.value()}
        try:
            COMMAND_FILE.write_text(json.dumps(cmd))
        except Exception as e:
            self._log(f"커맨드 파일 쓰기 실패: {e}", "#ff6666")
            return

        self._search_target = None
        self.map_widget.update_search_target(None)

        self._system_state = "landing"
        self._set_banner("landing")
        self.btn_search_start.setEnabled(False)
        self.btn_search_stop.setEnabled(False)
        self._log("홈 복귀 및 착륙 명령 전송", "#ffaa44")

    def closeEvent(self, event):
        self.stop_system()
        event.accept()


# ── 진입점 ────────────────────────────────────────────────────────────────────
def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(STYLE)
    app.setApplicationName("PX4-ROS2 GCS")

    font = QFont("Noto Sans CJK KR", 27)
    app.setFont(font)

    window = GCSMainWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
