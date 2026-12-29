"""Live plot of the motor telemetry from the ESP32-S3, and control of the robot.

Telemetry is read from the serial port (nothing is written to it); commands go
over MQTT.

    python3 main.py                     # /dev/ttyACM0 @ 921600, broker on localhost
    python3 main.py --mqtt-host 192.168.0.10
    python3 main.py --demo              # generated data, no board needed
    python3 main.py --list-ports
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import time
from typing import Callable, Optional

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from robot_commands import DEFAULT_MQTT_HOST, DEFAULT_MQTT_PORT, MAX_RPM, RobotCommands
from serial_protocol import MOTORS_STOP, LogEvent, Sample, SessionReset
from serial_reader import (
    DEFAULT_BAUD,
    DEFAULT_PORT,
    CsvRecorder,
    DemoByteSource,
    SerialByteSource,
    TelemetryReader,
)

REFRESH_MS = 33

# Dark chart theme.
SURFACE = "#1a1a19"
INK = "#ffffff"
INK_2 = "#c3c2b7"
MUTED = "#898781"
GOOD = "#0ca30c"
WARNING = "#fab219"
CRITICAL = "#d03b3b"

COLOR_CURRENT = "#9085e9"
COLOR_BATTERY = "#c98500"
COLOR_SET = "#3987e5"
COLOR_REG = "#d95926"
COLOR_ACTUAL = "#199e70"


class SessionData:
    """Columns of one session. A NaN row marks a loss or a full stop: the curve breaks there."""

    T, CURRENT, M1_SET, M1_REG, M1_ACTUAL, M2_SET, M2_REG, M2_ACTUAL, PID, BATTERY = range(10)
    COLS = 10
    # set, reg, actual columns of motor 1 and motor 2.
    MOTORS = ((M1_SET, M1_REG, M1_ACTUAL), (M2_SET, M2_REG, M2_ACTUAL))

    def __init__(self) -> None:
        self._rows = np.empty((self.COLS, 4096))
        self.n = 0
        self.t0_us: Optional[int] = None

    def add(self, s: Sample) -> None:
        if self.t0_us is None:
            self.t0_us = s.ts_us
        t = (s.ts_us - self.t0_us) / 1e6
        if s.dropped_before and self.n:
            self._append_break(t)
        self._append((t, s.current_ma,
                      s.m1.set_rpm, s.m1.reg_rpm, s.m1.actual_rpm,
                      s.m2.set_rpm, s.m2.reg_rpm, s.m2.actual_rpm,
                      float(s.pid_step), s.battery_v))

    def add_break(self) -> None:
        """Breaks the curves after the last sample."""
        if self.n:
            self._append_break(self._rows[self.T, self.n - 1])

    def last(self) -> Optional[int]:
        """Index of the last sample, skipping the break rows."""
        return self.nearest(math.inf)

    def col(self, i: int) -> np.ndarray:
        return self._rows[i, :self.n]

    def nearest(self, t: float) -> Optional[int]:
        """Index of the sample closest in time, skipping the break rows."""
        if self.n == 0:
            return None
        times = self.col(self.T)
        i = int(np.searchsorted(times, t))
        # Two break rows can stand next to each other: look a few rows around.
        candidates = [j for j in range(max(0, i - 3), min(self.n, i + 3))
                      if not math.isnan(self._rows[self.M1_SET, j])]
        if not candidates:
            return None
        if t == math.inf:
            return candidates[-1]
        return min(candidates, key=lambda j: abs(times[j] - t))

    def row(self, i: int) -> np.ndarray:
        return self._rows[:, i]

    def _append_break(self, t: float) -> None:
        self._append((t,) + (math.nan,) * (self.COLS - 1))

    def _append(self, row) -> None:
        if self.n == self._rows.shape[1]:
            self._rows = np.concatenate([self._rows, np.empty_like(self._rows)], axis=1)
        self._rows[:, self.n] = row
        self.n += 1


def _swatch(color: str, dashed: bool = False) -> str:
    return f'<span style="color:{color}">{"╍╍" if dashed else "━━"}</span>'


def _value(v: float, fmt: str = "{:.0f}") -> str:
    text = "—" if math.isnan(v) else fmt.format(v)
    return f'<span style="color:{INK}"><b>{text}</b></span>'


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, make_source: Callable[[], object], raw_echo: bool,
                 recorder: CsvRecorder, window_s: float,
                 commands: Optional[RobotCommands]) -> None:
        super().__init__()
        self._make_source = make_source
        self._raw_echo = raw_echo
        self._recorder = recorder
        self._commands = commands       # None in the demo: it must not drive a real robot
        self._reader: Optional[TelemetryReader] = None
        self._data = SessionData()
        self._session = 1
        self._session_note = ""
        self._last_log = ""
        self._hover_t: Optional[float] = None

        self._build_ui(window_s)
        self._start_reader()

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(REFRESH_MS)

    # --- UI ------------------------------------------------------------------

    def _build_ui(self, window_s: float) -> None:
        pg.setConfigOptions(antialias=True, background=SURFACE, foreground=MUTED)

        self._conn_label = QtWidgets.QLabel()
        self._mqtt_label = QtWidgets.QLabel()
        self._follow = QtWidgets.QCheckBox("Следить за новыми данными")
        self._follow.setChecked(True)
        self._follow.toggled.connect(self._on_follow_toggled)
        self._window = QtWidgets.QDoubleSpinBox()
        self._window.setRange(2.0, 3600.0)
        self._window.setDecimals(0)
        self._window.setSuffix(" с")
        self._window.setValue(window_s)
        reconnect = QtWidgets.QPushButton("Переподключить")
        reconnect.clicked.connect(self._reconnect)

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(self._conn_label)
        controls.addStretch(1)
        controls.addWidget(self._follow)
        controls.addWidget(QtWidgets.QLabel("Окно:"))
        controls.addWidget(self._window)
        controls.addWidget(reconnect)

        self._speed = QtWidgets.QLineEdit("150")
        self._speed.setValidator(QtGui.QIntValidator(0, MAX_RPM, self))
        self._speed.setMaximumWidth(80)
        self._speed.setToolTip(f"0..{MAX_RPM} об/мин, одна скорость на оба мотора")
        self._speed.returnPressed.connect(self._send_speed)
        self._speed_button = QtWidgets.QPushButton("Задать скорость")
        self._speed_button.clicked.connect(self._send_speed)
        self._stop_button = QtWidgets.QPushButton("Остановить")
        self._stop_button.clicked.connect(self._send_stop)
        save = QtWidgets.QPushButton("Сохранить данные")
        save.setToolTip("Закончить текущий файл и писать дальше в новый")
        save.clicked.connect(self._save_data)
        self._note_label = QtWidgets.QLabel()       # what the last button did
        # It may hold a long file path: without this the window grows to fit it.
        self._note_label.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                       QtWidgets.QSizePolicy.Policy.Preferred)

        robot = QtWidgets.QHBoxLayout()
        robot.addWidget(self._mqtt_label)
        robot.addSpacing(16)
        robot.addWidget(QtWidgets.QLabel("Скорость, об/мин:"))
        robot.addWidget(self._speed)
        robot.addWidget(self._speed_button)
        robot.addWidget(self._stop_button)
        robot.addSpacing(16)
        robot.addWidget(save)
        robot.addWidget(self._note_label, 1)

        self._graphics = pg.GraphicsLayoutWidget()
        self._graphics.installEventFilter(self)

        self._p_current = self._graphics.addPlot(row=0, col=0)
        self._p_battery = self._graphics.addPlot(row=1, col=0)
        # One plot per motor: setRpm, regRpm and actualRpm of that motor.
        self._p_motors = [self._graphics.addPlot(row=2 + i, col=0) for i in range(2)]
        self._p_current.setLabel("left", "мА")
        self._p_battery.setLabel("left", "В")
        self._p_battery.setXLink(self._p_current)
        for plot in self._p_motors:
            plot.setXLink(self._p_current)
            plot.setLabel("left", "об/мин")
        self._p_motors[-1].setLabel("bottom", "время сессии, с")
        # The plots on session time, linked by x.
        self._time_plots = (self._p_current, self._p_battery, *self._p_motors)

        for plot in self._time_plots:
            plot.showGrid(x=True, y=True, alpha=0.2)
            # The same width everywhere, or the time axes would not line up.
            plot.getAxis("left").setWidth(70)
            plot.setClipToView(True)
            plot.setAutoVisible(y=True)
            plot.setMenuEnabled(False)
            plot.getViewBox().sigRangeChangedManually.connect(self._on_manual_range)

        def pen(color: str, dashed: bool = False):
            style = QtCore.Qt.PenStyle.DashLine if dashed else QtCore.Qt.PenStyle.SolidLine
            return pg.mkPen(color, width=2, style=style)

        self._c_current = self._p_current.plot(pen=pen(COLOR_CURRENT), connect="finite")
        self._c_battery = self._p_battery.plot(pen=pen(COLOR_BATTERY), connect="finite")
        # Per motor: the set, reg and actual curves.
        self._c_motors = [(plot.plot(pen=pen(COLOR_SET, dashed=True), connect="finite"),
                           plot.plot(pen=pen(COLOR_REG), connect="finite"),
                           plot.plot(pen=pen(COLOR_ACTUAL), connect="finite"))
                          for plot in self._p_motors]

        cursor_pen = pg.mkPen(MUTED, width=1)
        self._cursors = []
        for plot in self._time_plots:
            line = pg.InfiniteLine(angle=90, movable=False, pen=cursor_pen)
            line.setVisible(False)
            plot.addItem(line, ignoreBounds=True)
            self._cursors.append(line)
        self._graphics.scene().sigMouseMoved.connect(self._on_mouse_moved)

        self._stats_label = QtWidgets.QLabel()
        self._stats_label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        self.statusBar().addWidget(self._stats_label, 1)

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(8, 8, 8, 0)
        layout.addLayout(controls)
        layout.addLayout(robot)
        layout.addWidget(self._graphics, 1)
        self.setCentralWidget(central)
        self.resize(1200, 1000)
        self._show_values(None)

    # --- Reader --------------------------------------------------------------

    def _start_reader(self) -> None:
        source = self._make_source()
        self.setWindowTitle(f"Телеметрия мотора — {source.describe()}")
        self._reader = TelemetryReader(source, raw_echo=self._raw_echo, recorder=self._recorder)
        self._reader.start()

    def _reconnect(self) -> None:
        if self._reader is not None:
            self._reader.stop()
        self._recorder.new_session()
        self._new_session("переподключение")
        self._start_reader()

    def _new_session(self, note: str) -> None:
        self._session += 1
        self._session_note = note
        self._data = SessionData()
        self._redraw()

    # --- Robot and files -----------------------------------------------------

    def _send_speed(self) -> None:
        # Enter in the field comes here past the disabled button.
        if self._commands is None or not self._speed.hasAcceptableInput():
            return
        rpm = int(self._speed.text())
        self._show_sent(self._commands.set_speed(rpm), f"скорость {rpm} об/мин")

    def _send_stop(self) -> None:
        if self._commands is not None:
            self._show_sent(self._commands.stop(), "остановка")

    def _show_sent(self, sent: bool, what: str) -> None:
        self._show_note(f"Отправлено: {what}" if sent else f"Не отправлено, нет связи с брокером: {what}")

    def _save_data(self) -> None:
        path = self._recorder.rotate()
        self._show_note(f"Сохранено: {path}" if path else "Сохранять нечего: новых данных ещё нет")

    def _show_note(self, text: str) -> None:
        self._note_label.setText(f"{time.strftime('%H:%M:%S')} {text}")
        self._note_label.setToolTip(text)      # the label may be cut off

    # --- Refresh -------------------------------------------------------------

    def _tick(self) -> None:
        changed = False
        for ev in self._reader.drain():
            if isinstance(ev, Sample):
                self._data.add(ev)
                changed = True
            elif isinstance(ev, SessionReset):
                self._new_session(f"ресет платы ({ev.reason})")
            elif isinstance(ev, LogEvent):
                self._last_log = f"L,{ev.subsystem},{ev.event}"
                if (ev.subsystem, ev.event) == MOTORS_STOP:
                    self._data.add_break()

        if changed:
            self._redraw()
        if self._follow.isChecked():
            self._follow_latest()
        self._show_values(self._hover_t)
        self._update_status()

    def _redraw(self) -> None:
        d = self._data
        t = d.col(d.T)
        self._c_current.setData(t, d.col(d.CURRENT))
        self._c_battery.setData(t, d.col(d.BATTERY))
        # The rpm only from pid_step=1 lines: in the others it is a repeat, and
        # drawing it would make a flat step out of every window. The break rows
        # are NaN in PID too (NaN != 0), so they stay and break the curves.
        fresh = d.col(d.PID) != 0
        for curves, cols in zip(self._c_motors, d.MOTORS):
            for curve, c in zip(curves, cols):
                curve.setData(t[fresh], d.col(c)[fresh])

    def _follow_latest(self) -> None:
        if self._data.n == 0:
            return
        window = self._window.value()
        t_last = float(self._data.col(SessionData.T)[-1])
        lo, hi = (t_last - window, t_last) if t_last > window else (0.0, window)
        self._p_current.setXRange(lo, hi, padding=0)

    def _on_follow_toggled(self, on: bool) -> None:
        if on:
            for plot in self._time_plots:
                plot.enableAutoRange(axis="y")

    def _on_manual_range(self, *_args) -> None:
        # Panning or zooming by hand means the user wants to look at something:
        # stop scrolling it away.
        self._follow.setChecked(False)

    # --- Cursor and values ---------------------------------------------------

    def _on_mouse_moved(self, pos) -> None:
        for plot in self._time_plots:
            if plot.sceneBoundingRect().contains(pos):
                self._hover_t = plot.getViewBox().mapSceneToView(pos).x()
                break
        else:
            self._hover_t = None
        self._show_values(self._hover_t)

    def eventFilter(self, obj, event) -> bool:
        if obj is self._graphics and event.type() == QtCore.QEvent.Type.Leave:
            self._hover_t = None
            self._show_values(None)
        return super().eventFilter(obj, event)

    def _show_values(self, hover_t: Optional[float]) -> None:
        d = self._data
        i = d.nearest(hover_t) if hover_t is not None else d.last()
        row = d.row(i) if i is not None else np.full(d.COLS, math.nan)

        for line in self._cursors:
            line.setVisible(hover_t is not None and i is not None)
            if hover_t is not None and i is not None:
                line.setPos(row[d.T])

        where = "курсор" if hover_t is not None else "последнее"
        t_text = "—" if math.isnan(row[d.T]) else f"{row[d.T]:.3f} с"
        self._p_current.setTitle(
            f"Ток {_value(row[d.CURRENT], '{:.3f}')} мА"
            f'&nbsp;&nbsp;&nbsp;<span style="color:{MUTED}">{where}: t = {t_text}</span>',
            color=INK_2)
        self._p_battery.setTitle(
            f"Напряжение батареи {_value(row[d.BATTERY], '{:.3f}')} В", color=INK_2)
        for n, (plot, (c_set, c_reg, c_actual)) in enumerate(zip(self._p_motors, d.MOTORS), 1):
            plot.setTitle(
                f"Мотор {n}:&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_SET, dashed=True)} заданная {_value(row[c_set])}&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_REG)} регулированная {_value(row[c_reg])}&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_ACTUAL)} фактическая {_value(row[c_actual])} об/мин",
                color=INK_2)

    def _update_status(self) -> None:
        r = self._reader
        if r.error:
            conn = f'<span style="color:{CRITICAL}">✖ ошибка:</span> {r.error}'
        elif r.connected:
            conn = f'<span style="color:{GOOD}">●</span> подключено'
        else:
            conn = f'<span style="color:{MUTED}">○</span> подключение…'
        session = f"сессия {self._session}"
        if self._session_note:
            session += f" (начата: {self._session_note})"
        self._conn_label.setText(f"{conn} &nbsp;·&nbsp; {session}")

        online = self._commands is not None and self._commands.connected
        if self._commands is None:
            mqtt = f'<span style="color:{MUTED}">○</span> MQTT отключён (демо)'
        elif online:
            mqtt = f'<span style="color:{GOOD}">●</span> MQTT {self._commands.host}'
        else:
            mqtt = f'<span style="color:{WARNING}">○</span> MQTT {self._commands.host}: нет связи'
        self._mqtt_label.setText(mqtt)
        self._speed_button.setEnabled(online and self._speed.hasAcceptableInput())
        self._stop_button.setEnabled(online)

        s = r.stats()
        parts = [
            f"байт {r.bytes_read}",
            f"строк {s.lines}",
            f"сэмплов {s.samples}",
            f"битых {s.bad_lines}",
            f"неизвестных {s.unknown_lines}",
            f"nan {s.non_finite}",
            f"пропущено {s.dropped}",
            f"ресетов {s.resets}",
            f"wrap {s.wraps}",
            f"переполнение очереди {r.overflowed}",
        ]
        path = self._recorder.path
        parts.append(f"файл {os.path.basename(path)}: {self._recorder.rows} строк" if path
                     else "файл: ждёт данных")
        if self._last_log:
            parts.insert(0, f"лог: {self._last_log}")     # first: the end may be cut off
        self._stats_label.setText("  ·  ".join(parts))

    def closeEvent(self, event) -> None:
        self._timer.stop()
        if self._reader is not None:
            self._reader.stop()
        self._recorder.close()
        if self._commands is not None:
            self._commands.close()
        super().closeEvent(event)


def list_ports() -> None:
    from serial.tools import list_ports as lp

    ports = sorted(lp.comports(), key=lambda p: p.device)
    if not ports:
        print("Портов не найдено.")
    for p in ports:
        print(f"{p.device}\t{p.description}\t{p.hwid}")


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Живой график телеметрии мотора из serial-порта ESP32-S3 и управление роботом по MQTT.")
    ap.add_argument("--port", default=DEFAULT_PORT, help=f"serial-порт (по умолчанию {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"скорость (по умолчанию {DEFAULT_BAUD})")
    ap.add_argument("--no-dtr", action="store_true",
                    help="не поднимать DTR/RTS при открытии (чтобы не ресетнуть плату)")
    ap.add_argument("--list-ports", action="store_true", help="показать порты и выйти")
    ap.add_argument("--demo", action="store_true", help="сгенерированные данные вместо порта")
    ap.add_argument("--raw", action="store_true", help="дублировать сырые байты в stdout")
    ap.add_argument("--logs", metavar="DIR",
                    default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"),
                    help="папка для файлов plot_<дата>_<время>.csv (по умолчанию logs/)")
    ap.add_argument("--mqtt-host", default=DEFAULT_MQTT_HOST,
                    help=f"адрес MQTT-брокера (по умолчанию {DEFAULT_MQTT_HOST})")
    ap.add_argument("--mqtt-port", type=int, default=DEFAULT_MQTT_PORT,
                    help=f"порт MQTT-брокера (по умолчанию {DEFAULT_MQTT_PORT})")
    ap.add_argument("--window", type=float, default=30.0, help="ширина окна по времени, с (по умолчанию 30)")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.list_ports:
        list_ports()
        return 0

    if args.demo:
        make_source = DemoByteSource
    else:
        def make_source():
            return SerialByteSource(args.port, args.baud, no_dtr=args.no_dtr)

    recorder = CsvRecorder(args.logs)
    commands = None if args.demo else RobotCommands(args.mqtt_host, args.mqtt_port)
    if commands is not None:
        commands.start()

    app = QtWidgets.QApplication(sys.argv[:1])
    window = MainWindow(make_source, args.raw, recorder, args.window, commands)
    # Ctrl+C in the terminal closes the window properly (the CSV gets closed too).
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
