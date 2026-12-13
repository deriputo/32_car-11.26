"""小车蓝牙遥测监视器。"""
from collections import Counter, deque
import os
from pathlib import Path
import sys
from time import monotonic

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets as Qt
from serial.tools import list_ports

from protocol import Acknowledgement, ERROR_LABELS, ErrorEvent
from serial_worker import SerialWorker

SPEED = (
    ("target_l", "左轮目标", "#247abb", True), ("speed_l", "左轮实测", "#247abb", False),
    ("target_r", "右轮目标", "#dd6337", True), ("speed_r", "右轮实测", "#dd6337", False),
)
PWM = (
    ("pwm_l", "左轮 PWM", "#278857", False), ("pwm_r", "右轮 PWM", "#9258a5", False),
)


def recording_dir():
    root = Path("E:/") if os.name == "nt" and Path("E:/").is_dir() else Path.home()
    return root / "Codex" / "32_car 11.26" / "outputs" / "bt-recordings"


class Monitor(Qt.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("小车蓝牙遥测监视器")
        self.resize(1290, 840)
        self.worker = None
        self.output_dir = recording_dir()
        self.closing = False
        self.control_online = False
        self.remote_enabled = False
        self.pending_mode = None
        self.held_direction = None
        self.control_ack = Qt.QLabel("等待连接")
        self.want_recording = False
        self.record_error = ""
        self.samples = deque(maxlen=1500)
        self.counts = Counter()
        self.mask = 0
        self.latest = None
        self.dirty = True
        self.rate_time, self.rate_count, self.rate = monotonic(), 0, 0.0
        self.curves = {}

        self.setStyleSheet("""
            QMainWindow { background: #f1f4f8; }
            QGroupBox { font-weight: 600; padding-top: 8px; }
            QTableWidget { background: #fff; alternate-background-color: #f4f7fa; }
        """)
        root = Qt.QWidget()
        layout = Qt.QVBoxLayout(root)
        self.setCentralWidget(root)
        layout.addLayout(self._connection_bar())
        layout.addWidget(self._controls())

        sensors = Qt.QHBoxLayout()
        sensors.addWidget(Qt.QLabel("循迹传感器（1＝压黑线）"))
        self.sensors = [Qt.QLabel() for _ in range(4)]
        for label in self.sensors:
            label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            label.setMinimumWidth(85)
            sensors.addWidget(label)
        sensors.addStretch()
        layout.addLayout(sensors)
        self._show_sensors()

        controls = Qt.QHBoxLayout()
        self.pause = self._button("暂停曲线", self._pause, checkable=True)
        self.window_seconds = self._options((10, 20), " s")
        self.window_seconds.currentIndexChanged.connect(self._mark_dirty)
        self.show_pwm = Qt.QCheckBox("叠加左右 PWM")
        self.show_pwm.toggled.connect(self._toggle_pwm)
        self.record = self._button("开始录制", self._record_toggle)
        self.record.setEnabled(False)
        self.path_label = Qt.QLabel(str(self.output_dir))
        self.path_label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        for widget in (self.pause, self._button("清空曲线", self._clear_plots),
                       self.window_seconds, self.show_pwm):
            controls.addWidget(widget)
        controls.addStretch()
        controls.addWidget(self.record)
        controls.addWidget(self.path_label, 1)
        layout.addLayout(controls)

        split = Qt.QSplitter(QtCore.Qt.Orientation.Vertical)
        split.addWidget(self._charts())
        split.addWidget(self._alerts())
        split.setSizes([535, 220])
        layout.addWidget(split, 1)
        self.statusBar().showMessage("未连接")
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(40)
        self.heartbeat = QtCore.QTimer(self)
        self.heartbeat.setTimerType(QtCore.Qt.TimerType.PreciseTimer)
        self.heartbeat.timeout.connect(self._heartbeat)
        self.heartbeat.start(100)
        Qt.QApplication.instance().installEventFilter(self)

    def _button(self, title, slot, checkable=False):
        button = Qt.QPushButton(title)
        button.setCheckable(checkable)
        button.clicked.connect(slot)
        return button

    def _options(self, values, suffix=""):
        combo = Qt.QComboBox()
        for value in values:
            combo.addItem(f"{value}{suffix}", value)
        return combo

    def _connection_bar(self):
        row = Qt.QHBoxLayout()
        self.ports = Qt.QComboBox()
        self.ports.setEditable(True)
        self.ports.setMinimumWidth(215)
        self.baud = self._options((115200, 57600, 38400, 19200, 9600))
        self.period = self._options((40, 20), " ms")
        self.scan = self._button("刷新串口", self._scan_ports)
        self.connect_button = self._button("连接", self._toggle_connection)
        for title, widget in (("串口", self.ports), ("波特率", self.baud), ("遥测周期", self.period)):
            row.addWidget(Qt.QLabel(title))
            row.addWidget(widget)
        row.addWidget(self.scan)
        row.addWidget(self.connect_button)
        row.addStretch()
        self._scan_ports()
        return row

    def _controls(self):
        panel = Qt.QGroupBox("模式切换与遥控测试")
        column = Qt.QVBoxLayout(panel)
        row = Qt.QHBoxLayout()
        column.addLayout(row)
        self.estop = self._button("急停  ·  空格", self._emergency_stop)
        self.estop.setStyleSheet("background:#bb2630; color:white; font-weight:700; padding:8px 16px;")
        self.mode_buttons = (
            self._button("待命 IDLE", lambda: self._mode_command("IDLE")),
            self._button("进入遥控", lambda: self._mode_command("RC")),
            self._button("启动自主", lambda: self._mode_command("AUTO1")),
            self._button("预留停车", lambda: self._mode_command("AUTO2")),
        )
        for button in (self.estop, *self.mode_buttons):
            row.addWidget(button)
        self.direction_buttons = []
        for direction, title in (("F", "前进 W"), ("L", "左转 A"), ("B", "后退 S"), ("R", "右转 D")):
            button = Qt.QPushButton(title)
            button.pressed.connect(lambda d=direction: self._press_direction("mouse", d))
            button.released.connect(lambda d=direction: self._release_direction("mouse", d))
            self.direction_buttons.append(button)
            row.addWidget(button)
        self.auto1_status = Qt.QLabel()
        column.addWidget(self.auto1_status)
        self.auto2_status = Qt.QLabel()
        column.addWidget(self.auto2_status)
        row.addWidget(self.control_ack, 1)
        self.test_bar = Qt.QGroupBox("标定与测试指令")
        tests = Qt.QHBoxLayout(self.test_bar)
        self.command_input = Qt.QLineEdit()
        self.command_input.setPlaceholderText("TEST,STR,50")
        self.command_input.returnPressed.connect(self._send_custom)
        tests.addWidget(self.command_input, 1)
        tests.addWidget(self._button("发送", self._send_custom))
        for label, command in (
            ("左灯", "LED,TEST,3"), ("右灯", "LED,TEST,4"), ("双闪", "LED,TEST,5"),
            ("直行50", "TEST,STR,50"), ("掉头180", "TEST,SPIN,180"),
            ("左圆25", "TEST,ARC,L,25,360"), ("右圆25", "TEST,ARC,R,25,360"),
            ("任务码1（遮左）", "TEST,TASK,1"), ("任务码2（遮右）", "TEST,TASK,2"),
        ):
            button = self._button(label, lambda checked=False, cmd=command: self._send(cmd))
            button.setToolTip(command)
            tests.addWidget(button)
        self.start_stage = Qt.QComboBox()
        for number, label in ((1, "发车底边"), (3, "S弯"), (4, "任务码"), (5, "大弯"),
                              (9, "右转"), (15, "左转1"), (21, "左转2"), (27, "环岛1"),
                              (32, "环岛2"), (37, "终点")):
            self.start_stage.addItem(f"{number} {label}", number)
        tests.addWidget(self.start_stage)
        tests.addWidget(self._button("预设跳段", lambda: self._send(f"TEST,STAGE,{self.start_stage.currentData()}")))
        column.addWidget(self.test_bar)
        self._update_controls()
        return panel

    def _send_custom(self):
        command = self.command_input.text().strip().upper()
        if not command:
            return
        if not command.isascii() or not command.isprintable() or " " in command:
            self.control_ack.setText("请输入单行 ASCII 指令，字段之间用逗号分隔")
            return
        if command in ("STOP", "X"):
            self._emergency_stop()
        elif command in ("MODE,IDLE", "MODE,RC", "MODE,AUTO1", "MODE,AUTO2"):
            self._mode_command(command.split(",")[1])
        else:
            self._send(command)

    def _update_controls(self):
        self.test_bar.setEnabled(self.control_online)
        for button in (self.estop, *self.mode_buttons):
            button.setEnabled(self.control_online)
        for button in self.direction_buttons:
            button.setEnabled(self.control_online and self.remote_enabled)

    def _send(self, command):
        if self.control_online and self.worker is not None:
            self.worker.send_command(command)

    def _mode_command(self, mode):
        self._release_direction()
        self.remote_enabled = False
        self._update_controls()
        self.pending_mode = f"MODE,{mode}"
        self._send(self.pending_mode)
        self.control_ack.setText(f"等待确认 {self.pending_mode}")

    def _emergency_stop(self):
        self.held_direction = None
        self.remote_enabled = False
        self._update_controls()
        self.pending_mode = "STOP"
        self._send("STOP")
        self.control_ack.setText("已请求急停")

    def _press_direction(self, source, direction):
        if self.control_online and self.remote_enabled:
            self.held_direction = (source, direction)
            self._send(f"RC,{direction}")

    def _release_direction(self, source=None, direction=None):
        if self.held_direction is not None and (
            source is None or self.held_direction == (source, direction)
        ):
            self.held_direction = None
            self._send("RC,S")

    def _heartbeat(self):
        if not self.remote_enabled or not self.isActiveWindow():
            return
        if self.held_direction is None:
            self._send("HB")
        else:
            self._send(f"RC,{self.held_direction[1]}")

    def eventFilter(self, watched, event):
        kind = event.type()
        if watched is self and kind == QtCore.QEvent.Type.WindowDeactivate:
            self._release_direction()
        if watched is self.command_input and kind == QtCore.QEvent.Type.FocusIn:
            self._release_direction()
        if kind not in (QtCore.QEvent.Type.KeyPress, QtCore.QEvent.Type.KeyRelease):
            return super().eventFilter(watched, event)
        if not self.control_online or not self.isActiveWindow():
            return super().eventFilter(watched, event)
        pressed = kind == QtCore.QEvent.Type.KeyPress
        key = event.key()
        if key == QtCore.Qt.Key.Key_Space:
            if pressed and not event.isAutoRepeat():
                self._emergency_stop()
            return True
        if self.command_input.hasFocus():
            return super().eventFilter(watched, event)
        directions = {
            QtCore.Qt.Key.Key_W: "F", QtCore.Qt.Key.Key_A: "L",
            QtCore.Qt.Key.Key_S: "B", QtCore.Qt.Key.Key_D: "R",
        }
        if self.remote_enabled and key in directions:
            if not event.isAutoRepeat():
                if pressed:
                    self._press_direction("keyboard", directions[key])
                else:
                    self._release_direction("keyboard", directions[key])
            return True
        return super().eventFilter(watched, event)

    def _acknowledged(self, command):
        if command.startswith("TASK,"):
            parts = command.split(",")
            if len(parts) == 3 and len(parts[2]) in (7, 10) and parts[2][1:].isdigit():
                code, detail = parts[1:]
                label = {"P":"直接定位", "E":"外灯回正后定位", "L":"⚠ 定位失败，使用默认码", "S":"横带推断", "C":"⚠ 位置冲突，使用默认码", "D":"⚠ 信息不足，使用默认码", "M":"⚠ 补偿后横带落在 43–44.5 cm 模糊区，使用默认码"}.get(detail[0], "未知")
                pos = [f"{int(v)/10:g} cm" if int(v) else "未记录" for v in (detail[1:4], detail[4:7])]
                gap = f" · 断线 {int(detail[7:])/10:g} cm" if len(detail) == 10 and int(detail[7:]) else ""
                order = "左→右 / 右→左" if code == "1" else "右→左 / 左→右"
                pattern = "先细后粗" if code == "1" else "先粗后细"
                self.control_ack.setText(f"{label} {code}（{pattern}）· 横带 {pos[0]} / {pos[1]} {gap} · 两岛 {order}")
                return
        if command.startswith("STG1,"):
            stage = command.split(",", 1)[1]
            labels = (
                "已退出", "发车与底边循迹", "跨直线虚线", "不对称 S 弯", "读取三列任务码",
                "大弯循迹", "跨圆弧虚线", "全圈完成并停车", "异常停车",
                "寻找右转标志", "右标停稳", "右灯闪烁", "越右标找直角", "右直角对轴", "右转捕线",
                "寻找左转标志 1", "左标 1 停稳", "左灯 1 闪烁", "越左标 1 找直角", "左直角 1 对轴", "左转 1 捕线",
                "寻找左转标志 2", "左标 2 停稳", "左灯 2 闪烁", "越左标 2 找直角", "左直角 2 对轴", "左转 2 捕线",
                "寻找双横线 1", "越过双横线 1", "环岛 1 首环", "环岛 1 中线对齐", "环岛 1 次环",
                "中段凹弯与双横线 2", "越过双横线 2", "环岛 2 首环", "环岛 2 中线对齐", "环岛 2 次环",
                "左上弯与寻找斑马线", "越过斑马线", "终点停稳", "终点双闪",
            )
            index = int(stage) if len(stage) <= 2 and stage.isdecimal() else len(labels)
            label = labels[index] if index < len(labels) else stage
            self.auto1_status.setText(f"自主 {stage}  {label}")
            return
        if command.startswith("STG2,"):
            stage = command.split(",", 1)[1]
            labels = (
                "已退出", "循迹找 G4", "盲走 G4", "寻找左直角", "对准左转轴",
                "左转前停稳", "左转灯", "左转捕线", "循迹找入口 E", "驶入双岛切点",
                "绕第一岛", "两岛衔接", "绕第二岛", "捕获出口 X", "循迹找 G5",
                "盲走 G5", "寻找终点 T", "驶入终点框", "掉头前停稳",
                "原地掉头捕线", "掉头后停稳", "终点双灯", "已完成", "异常停车",
            )
            index = int(stage) if len(stage) <= 2 and stage.isdecimal() else len(labels)
            label = labels[index] if index < len(labels) else stage
            self.auto2_status.setText(f"第二段 {stage}  {label}")
            return
        if command == "STOP" or command.startswith("MODE,"):
            if self.pending_mode is not None and command != self.pending_mode:
                return
            self.pending_mode = None
            self.held_direction = None
            self.remote_enabled = command == "MODE,RC"
            self._update_controls()
        messages = {
            "TASK,1": "执行码 1（来源未知）", "TASK,2": "执行码 2（来源未知）",
            "TEST,TASK,1": "已预设任务码 1（遮左）", "TEST,TASK,2": "已预设任务码 2（遮右）",
            "MOTION,DONE": "标定动作完成", "MOTION,LINE": "标定动作已捕线",
            "MOTION,TIMEOUT": "标定动作超时停车", "MOTION,FAULT": "标定动作故障停车",
            "AUTO1,DONE": "全圈完成并停车", "AUTO1,FAULT": "自主运行故障停车",
        }
        if command.startswith("TEST,STAGE,"):
            stage = command.rsplit(",", 1)[1]
            index = self.start_stage.findData(int(stage)) if stage.isdecimal() else -1
            label = self.start_stage.itemText(index) if index >= 0 else stage
            self.control_ack.setText(f"已预设起步阶段 {label}")
        else:
            self.control_ack.setText(messages.get(command, f"已确认 {command}"))

    def _selected_port(self):
        index = self.ports.currentIndex()
        text = self.ports.currentText()
        if index >= 0 and text == self.ports.itemText(index):
            return self.ports.currentData()
        return text.strip()

    def _scan_ports(self):
        previous = self._selected_port()
        self.ports.clear()
        try:
            ports = sorted(list_ports.comports())
        except OSError as error:
            ports = ()
            self.statusBar().showMessage(f"串口扫描失败：{error}")
        for port in ports:
            self.ports.addItem(f"{port.device}  {port.description}", port.device)
        index = self.ports.findData(previous)
        if index >= 0:
            self.ports.setCurrentIndex(index)
        elif previous:
            self.ports.setEditText(previous)

    def _plot(self, title, label):
        plot = pg.PlotWidget(background="#ffffff", title=title)
        plot.setLabel("left", label, color="#334155")
        plot.setLabel("bottom", "设备时间", units="s", color="#334155")
        plot.showGrid(x=True, y=True, alpha=0.22)
        plot.addLegend(offset=(8, 6), labelTextColor="#263447")
        return plot

    def _secondary_axis(self, plot, label, low, high):
        item = plot.getPlotItem()
        view = pg.ViewBox(enableMenu=False)
        item.scene().addItem(view)
        item.showAxis("right")
        item.getAxis("right").setLabel(label, color="#334155")
        item.getAxis("right").linkToView(view)
        view.setXLink(item)
        view.setYRange(low, high, padding=0)
        view.setMouseEnabled(x=False, y=False)

        def resize():
            view.setGeometry(item.vb.sceneBoundingRect())
        item.vb.sigResized.connect(resize)
        resize()
        return view

    def _add_curve(self, plot, spec, view=None):
        key, name, color, dashed = spec
        style = QtCore.Qt.PenStyle.DashLine if dashed else QtCore.Qt.PenStyle.SolidLine
        pen = pg.mkPen(color, width=2, style=style)
        if view is None:
            curve = plot.plot(name=name, pen=pen, connect="finite")
        else:
            curve = pg.PlotDataItem(pen=pen, connect="finite")
            view.addItem(curve)
            plot.getPlotItem().legend.addItem(curve, name)
        self.curves[key] = curve

    def _charts(self):
        charts = Qt.QWidget()
        box = Qt.QVBoxLayout(charts)
        box.setContentsMargins(0, 0, 0, 0)
        self.speed_plot = self._plot("轮速与内环输出", "脉冲 / 秒")
        pwm_view = self._secondary_axis(self.speed_plot, "PWM 指令", 0, 75)
        for spec in SPEED:
            self._add_curve(self.speed_plot, spec)
        for spec in PWM:
            self._add_curve(self.speed_plot, spec, pwm_view)
        self._toggle_pwm(False)
        self.line_plot = self._plot("走线偏差与外环修正", "偏线误差")
        self.line_plot.setYRange(-3.5, 3.5, padding=0)
        turn_view = self._secondary_axis(self.line_plot, "差速修正（pps）", -55, 55)
        self._add_curve(self.line_plot, ("line_err", "偏线误差", "#22768b", False))
        self._add_curve(self.line_plot, ("turn", "差速修正", "#ad591c", False), turn_view)
        box.addWidget(self.speed_plot)
        box.addWidget(self.line_plot)
        return charts

    def _alerts(self):
        area = Qt.QGroupBox("异常告警")
        layout = Qt.QVBoxLayout(area)
        badges = Qt.QGridLayout()
        self.badges = {}
        for index, code in enumerate(ERROR_LABELS):
            label = Qt.QLabel()
            label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            badges.addWidget(label, index // 4, index % 4)
            self.badges[code] = label
        layout.addLayout(badges)
        self._update_badges()
        self.log = Qt.QTableWidget(0, 4)
        self.log.setHorizontalHeaderLabels(["设备时间（ms）", "异常", "状态", "详情"])
        self.log.setAlternatingRowColors(True)
        self.log.setEditTriggers(Qt.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.log.verticalHeader().hide()
        self.log.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.log)
        return area

    def _enable_connection_settings(self, enabled):
        for widget in (self.ports, self.baud, self.period, self.scan):
            widget.setEnabled(enabled)

    def _toggle_connection(self):
        if self.worker is not None:
            self._release_direction()
            self.control_online, self.remote_enabled = False, False
            self._update_controls()
            self.worker.stop_requested.set()
            self.connect_button.setEnabled(False)
            self.record.setEnabled(False)
            return
        port = self._selected_port()
        if not port:
            self.statusBar().showMessage("请选择串口")
            return
        self.counts.clear()
        self.remote_enabled = False
        self.held_direction = None
        self.pending_mode = None
        self.control_ack.setText("等待连接")
        self.auto1_status.clear()
        self.auto2_status.clear()
        self.mask, self.latest = 0, None
        self._show_sensors()
        self._update_badges()
        self.log.setRowCount(0)
        self._clear_plots()
        self.record_error = ""
        self.rate_time, self.rate_count, self.rate = monotonic(), 0, 0.0
        self.worker = SerialWorker(port, self.baud.currentData(), self.period.currentData(), self.output_dir)
        self._enable_connection_settings(False)
        self.connect_button.setText("断开")
        self.worker.start()

    def _record_toggle(self):
        if self.worker is not None:
            self.want_recording = not self.want_recording
            self.worker.request_recording(self.want_recording)
            self._record_button_text()

    def _record_button_text(self):
        self.record.setText("停止录制" if self.want_recording else "开始录制")

    def _mark_dirty(self):
        self.dirty = True

    def _pause(self, paused):
        self.pause.setText("继续曲线" if paused else "暂停曲线")
        self._mark_dirty()

    def _clear_plots(self):
        self.samples.clear()
        for curve in self.curves.values():
            curve.setData([], [])
        self._mark_dirty()

    def _toggle_pwm(self, visible):
        self.speed_plot.getPlotItem().showAxis("right", visible)
        for key, *_ in PWM:
            self.curves[key].setVisible(visible)
        self._mark_dirty()

    def _show_sensors(self):
        colors = {"1": ("#233846", "#ffffff"), "0": ("#e6edf3", "#22374c"), "–": ("#dae1e9", "#4b6076")}
        for index, label in enumerate(self.sensors):
            state = self.latest.sensors[index] if self.latest else "–"
            title = f"light[{index}]  {state}"
            if label.text() != title:
                bg, fg = colors[state]
                label.setText(title)
                label.setStyleSheet(f"padding: 7px; border-radius: 4px; color: {fg}; background: {bg}")

    def _update_badges(self):
        for code, label in self.badges.items():
            active = bool(self.mask & (1 << (code - 1)))
            title = f"{ERROR_LABELS[code]} · {'激活' if active else '正常'} · {self.counts[code]}"
            if label.text() != title:
                label.setText(title)
                color = "background:#ffe5e1; color:#962e23" if active else "background:#e8edf3; color:#30465b"
                label.setStyleSheet(f"padding: 5px; border-radius: 4px; {color}")

    def _log_event(self, event):
        if event.state:
            self.counts[event.code] += 1
        if self.latest is None:
            self.mask = self.mask | event.bit if event.state else self.mask & ~event.bit
        if self.log.rowCount() >= 500:
            self.log.removeRow(0)
        row = self.log.rowCount()
        self.log.insertRow(row)
        if event.code == 5:
            detail = f"漏 {event.detail} 拍"
        elif event.code <= 2:
            detail = f"异常时压线通道数 {event.detail}"
        else:
            detail = "左轮" if event.detail == 1 else "右轮"
        shade = QtGui.QColor("#ffe7e1" if event.state else "#e1f3e8")
        for col, text in enumerate((str(event.ms), ERROR_LABELS[event.code],
                                   "触发" if event.state else "恢复", detail)):
            item = Qt.QTableWidgetItem(text)
            item.setBackground(shade)
            self.log.setItem(row, col, item)

    def _draw(self):
        if self.pause.isChecked() or not self.dirty or not self.samples:
            return
        self.dirty = False
        end = self.samples[-1][0]
        width = self.window_seconds.currentData()
        visible = [(stamp, frame) for stamp, frame in self.samples if stamp >= end - width]
        times = np.array([stamp for stamp, _ in visible])
        for key, curve in self.curves.items():
            if key.startswith("pwm_") and not self.show_pwm.isChecked():
                continue
            values = np.array([
                np.nan if key == "line_err" and frame.err_mask & 0x03 else getattr(frame, key)
                for _, frame in visible
            ])
            curve.setData(times, values)
        for plot in (self.speed_plot, self.line_plot):
            plot.setXRange(max(0, end - width), max(width, end), padding=0)

    def _refresh(self):
        if self.worker is None:
            return
        batch, status, pending = self.worker.batch()
        online = status.connection.startswith("已连接") and not self.worker.stop_requested.is_set()
        if self.control_online != online:
            self.control_online = online
            if not online:
                self.remote_enabled = False
                self.held_direction = None
            self._update_controls()
        saw_alert = False
        for frame, seconds, reset in batch:
            if isinstance(frame, ErrorEvent):
                self._log_event(frame)
                saw_alert = True
            elif isinstance(frame, Acknowledgement):
                if online:
                    self._acknowledged(frame.command)
            else:
                if reset:
                    self._clear_plots()
                self.latest = frame
                self.mask = frame.err_mask
                self.samples.append((seconds, frame))
                self._mark_dirty()
        if batch:
            self._show_sensors()
            self._update_badges()
        if saw_alert:
            self.log.scrollToBottom()
        self._draw()

        now = monotonic()
        if now - self.rate_time >= 1:
            self.rate = (status.total - self.rate_count) / (now - self.rate_time)
            self.rate_time, self.rate_count = now, status.total
        self.statusBar().showMessage(
            f"{status.connection}  |  {self.rate:.1f} Hz  |  接收 {status.total}  |  "
            f"校验失败 {status.bad_checksum}  |  格式错误 {status.malformed}  |  "
            f"TEL 估算丢帧 {status.estimated_missing}  |  界面丢弃 {status.ui_dropped}"
        )
        if status.record_error and status.record_error != self.record_error:
            self.want_recording = False
            self._record_button_text()
        self.record_error = status.record_error
        self.path_label.setText(status.record_error or status.record_path or str(self.output_dir))
        self.record.setEnabled(status.connection.startswith("已连接") and not self.worker.stop_requested.is_set())
        if not pending and status.finished:
            self.worker = None
            self.want_recording = False
            self._record_button_text()
            self.connect_button.setText("连接")
            self.connect_button.setEnabled(True)
            self.record.setEnabled(False)
            self._enable_connection_settings(True)
            if self.closing:
                self.close()

    def closeEvent(self, event):
        if self.worker is None:
            event.accept()
        else:
            event.ignore()
            self.closing = True
            self._release_direction()
            self.worker.stop_requested.set()


def main():
    app = Qt.QApplication(sys.argv)
    window = Monitor()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
