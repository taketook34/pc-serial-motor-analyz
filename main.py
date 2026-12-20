"""Live plot of the motor telemetry coming from the ESP32-S3 serial port.

Read-only: nothing is ever written to the port.

    python3 main.py                     # /dev/ttyACM0 @ 921600
    python3 main.py --demo              # generated data, no board needed
    python3 main.py -c 5                # exit after saving 5 averages files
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
import pandas as pd
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from serial_protocol import LogEvent, Sample, SessionReset
from serial_reader import (
    DEFAULT_BAUD,
    DEFAULT_PORT,
    CsvRecorder,
    DemoByteSource,
    SerialByteSource,
    TelemetryReader,
)
from telemetry_store import TelemetryStore

REFRESH_MS = 33

# Size of the sample store (telemetry_store.py): STORE_ROWS rows of STORE_COLS
# samples each. Every row, once full, gives one point on the average current
# plot. Lines come ~20 times a second at any speed (pid_step=0 lines included),
# so 10 x 10 fills in ~5 s and 1000 x 100 in ~1.4 h; after that writing starts
# over from cell [0, 0].
STORE_ROWS = 10
STORE_COLS = 10

# Dark chart theme.
SURFACE = "#1a1a19"
INK = "#ffffff"
INK_2 = "#c3c2b7"
MUTED = "#898781"
GOOD = "#0ca30c"
WARNING = "#fab219"
CRITICAL = "#d03b3b"

COLOR_CURRENT = "#9085e9"
COLOR_SET = "#3987e5"
COLOR_REG = "#d95926"
COLOR_ACTUAL = "#199e70"


class SessionData:
    """Columns of one session. A NaN row marks lost lines: the curve breaks there."""

    T, CURRENT, M1_SET, M1_REG, M1_ACTUAL, M2_SET, M2_REG, M2_ACTUAL, PID = range(9)
    COLS = 9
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
            self._append((t,) + (math.nan,) * (self.COLS - 1))
        self._append((t, s.current_ma,
                      s.m1.set_rpm, s.m1.reg_rpm, s.m1.actual_rpm,
                      s.m2.set_rpm, s.m2.reg_rpm, s.m2.actual_rpm,
                      float(s.pid_step)))

    def col(self, i: int) -> np.ndarray:
        return self._rows[i, :self.n]

    def nearest(self, t: float) -> Optional[int]:
        """Index of the sample closest in time, skipping the break rows."""
        if self.n == 0:
            return None
        times = self.col(self.T)
        i = int(np.searchsorted(times, t))
        candidates = [j for j in (i - 1, i, i + 1)
                      if 0 <= j < self.n and not math.isnan(self._rows[self.M1_SET, j])]
        if not candidates:
            return None
        return min(candidates, key=lambda j: abs(times[j] - t))

    def row(self, i: int) -> np.ndarray:
        return self._rows[:, i]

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
                 recorder: Optional[CsvRecorder], window_s: float, averages_dir: str,
                 max_files: Optional[int] = None) -> None:
        super().__init__()
        self._make_source = make_source
        self._raw_echo = raw_echo
        self._recorder = recorder
        self._max_files = max_files     # close after saving this many averages files
        self._reader: Optional[TelemetryReader] = None
        self._data = SessionData()
        self._session = 1
        self._session_note = ""
        self._last_log = ""
        self._hover_t: Optional[float] = None

        # Not reset by a new session: it keeps everything until it fills up.
        self._store = TelemetryStore(STORE_ROWS, STORE_COLS, csv_dir=averages_dir)
        self._store_wraps_seen = 0
        self._avg_seq = self._avg_row = self._avg_current = np.empty(0)
        self._hover_seq: Optional[float] = None

        self._build_ui(window_s)
        self._start_reader()

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(REFRESH_MS)

    # --- UI ------------------------------------------------------------------

    def _build_ui(self, window_s: float) -> None:
        pg.setConfigOptions(antialias=True, background=SURFACE, foreground=MUTED)

        self._conn_label = QtWidgets.QLabel()
        self._store_label = QtWidgets.QLabel()     # stays empty until the store fills up
        # The text has a long file path: without this the window grows to fit it.
        self._store_label.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                        QtWidgets.QSizePolicy.Policy.Preferred)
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
        controls.addSpacing(16)
        controls.addWidget(self._store_label, 1)     # takes the free space
        controls.addWidget(self._follow)
        controls.addWidget(QtWidgets.QLabel("Окно:"))
        controls.addWidget(self._window)
        controls.addWidget(reconnect)

        self._graphics = pg.GraphicsLayoutWidget()
        self._graphics.installEventFilter(self)

        self._p_current = self._graphics.addPlot(row=0, col=0)
        # One plot per motor: setRpm, regRpm and actualRpm of that motor.
        self._p_motors = [self._graphics.addPlot(row=1 + i, col=0) for i in range(2)]
        self._p_current.setLabel("left", "мА")
        for plot in self._p_motors:
            plot.setXLink(self._p_current)
            plot.setLabel("left", "об/мин")
        self._p_motors[-1].setLabel("bottom", "время сессии, с")
        # The plots on session time, linked by x.
        self._time_plots = (self._p_current, *self._p_motors)

        for plot in self._time_plots:
            plot.showGrid(x=True, y=True, alpha=0.2)
            plot.setClipToView(True)
            plot.setAutoVisible(y=True)
            plot.setMenuEnabled(False)
            plot.getViewBox().sigRangeChangedManually.connect(self._on_manual_range)

        def pen(color: str, dashed: bool = False):
            style = QtCore.Qt.PenStyle.DashLine if dashed else QtCore.Qt.PenStyle.SolidLine
            return pg.mkPen(color, width=2, style=style)

        self._c_current = self._p_current.plot(pen=pen(COLOR_CURRENT), connect="finite")
        # Per motor: the set, reg and actual curves.
        self._c_motors = [(plot.plot(pen=pen(COLOR_SET, dashed=True), connect="finite"),
                           plot.plot(pen=pen(COLOR_REG), connect="finite"),
                           plot.plot(pen=pen(COLOR_ACTUAL), connect="finite"))
                          for plot in self._p_motors]

        # Averages of the store rows. Its own x axis: a row can span sessions,
        # so session time does not apply to it.
        self._p_avg = self._graphics.addPlot(row=3, col=0)
        self._p_avg.setLabel("left", "мА")
        self._p_avg.setLabel("bottom", f"номер усреднения (одна строка массива = {STORE_COLS} сэмплов)")
        self._p_avg.showGrid(x=True, y=True, alpha=0.2)
        self._p_avg.setMenuEnabled(False)
        self._c_avg = self._p_avg.plot(pen=pen(COLOR_CURRENT), connect="finite",
                                       symbol="o", symbolSize=8, symbolBrush=COLOR_CURRENT,
                                       symbolPen=pg.mkPen(SURFACE, width=2))

        cursor_pen = pg.mkPen(MUTED, width=1)
        self._cursors = []
        for plot in self._time_plots:
            line = pg.InfiniteLine(angle=90, movable=False, pen=cursor_pen)
            line.setVisible(False)
            plot.addItem(line, ignoreBounds=True)
            self._cursors.append(line)
        self._avg_cursor = pg.InfiniteLine(angle=90, movable=False, pen=cursor_pen)
        self._avg_cursor.setVisible(False)
        self._p_avg.addItem(self._avg_cursor, ignoreBounds=True)
        self._graphics.scene().sigMouseMoved.connect(self._on_mouse_moved)

        self._stats_label = QtWidgets.QLabel()
        self._stats_label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        self.statusBar().addWidget(self._stats_label, 1)

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(8, 8, 8, 0)
        layout.addLayout(controls)
        layout.addWidget(self._graphics, 1)
        self.setCentralWidget(central)
        self.resize(1200, 1000)
        self._show_values(None)
        self._show_avg(None)

    # --- Reader --------------------------------------------------------------

    def _start_reader(self) -> None:
        source = self._make_source()
        self.setWindowTitle(f"Телеметрия мотора — {source.describe()}")
        self._reader = TelemetryReader(source, raw_echo=self._raw_echo, recorder=self._recorder)
        self._reader.start()

    def _reconnect(self) -> None:
        if self._reader is not None:
            self._reader.stop()
        if self._recorder is not None:
            self._recorder.new_session()
        self._new_session("переподключение")
        self._start_reader()

    def _new_session(self, note: str) -> None:
        self._session += 1
        self._session_note = note
        self._data = SessionData()
        self._redraw()

    # --- Refresh -------------------------------------------------------------

    def _tick(self) -> None:
        changed = avg_changed = False
        for ev in self._reader.drain():
            if isinstance(ev, Sample):
                self._data.add(ev)
                avg_changed |= self._store.add(ev, self._session)
                changed = True
                if self._store.wraps == self._max_files:
                    break   # the last file is saved: the rest would start one more
            elif isinstance(ev, SessionReset):
                self._new_session(f"ресет платы ({ev.reason})")
            elif isinstance(ev, LogEvent):
                self._last_log = f"L,{ev.subsystem},{ev.event}"

        if changed:
            self._redraw()
        if avg_changed:
            self._redraw_avg()
        if self._store.wraps != self._store_wraps_seen:
            self._store_wraps_seen = self._store.wraps
            self._notify_store_full()
            if self._store.wraps == self._max_files:
                self.close()
                return
        if self._follow.isChecked():
            self._follow_latest()
        self._show_values(self._hover_t)
        self._show_avg(self._hover_seq)
        self._update_status()

    def _redraw(self) -> None:
        d = self._data
        t = d.col(d.T)
        self._c_current.setData(t, d.col(d.CURRENT))
        # The rpm only from pid_step=1 lines: in the others it is a repeat, and
        # drawing it would make a flat step out of every window. The break rows
        # are NaN in PID too (NaN != 0), so they stay and break the curves.
        fresh = d.col(d.PID) != 0
        for curves, cols in zip(self._c_motors, d.MOTORS):
            for curve, c in zip(curves, cols):
                curve.setData(t[fresh], d.col(c)[fresh])

    def _redraw_avg(self) -> None:
        h = self._store.history()
        self._avg_seq = h["seq"].to_numpy()
        self._avg_row = h.index.to_numpy()
        self._avg_current = h["current_ma"].to_numpy()
        self._c_avg.setData(self._avg_seq, self._avg_current)

    def _notify_store_full(self) -> None:
        s = self._store
        text = (f"Массив {s.rows}×{s.cols} заполнен (раз: {s.wraps}), "
                f"усреднения сохранены в {s.last_saved}, "
                f"запись идёт с ячейки [0, 0] поверх старых данных")
        print(f"{time.strftime('%H:%M:%S')} {text}", file=sys.stderr)
        self._store_label.setText(f'<span style="color:{WARNING}">⚠</span> {text}')
        self._store_label.setToolTip(text)     # the label may be cut off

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
        if self._p_avg.sceneBoundingRect().contains(pos):
            self._hover_seq = self._p_avg.getViewBox().mapSceneToView(pos).x()
        else:
            self._hover_seq = None
        self._show_values(self._hover_t)
        self._show_avg(self._hover_seq)

    def eventFilter(self, obj, event) -> bool:
        if obj is self._graphics and event.type() == QtCore.QEvent.Type.Leave:
            self._hover_t = self._hover_seq = None
            self._show_values(None)
            self._show_avg(None)
        return super().eventFilter(obj, event)

    def _show_values(self, hover_t: Optional[float]) -> None:
        d = self._data
        # A break row always comes before a sample, so the last row is a sample.
        i = d.nearest(hover_t) if hover_t is not None else (d.n - 1 if d.n else None)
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
        for n, (plot, (c_set, c_reg, c_actual)) in enumerate(zip(self._p_motors, d.MOTORS), 1):
            plot.setTitle(
                f"Мотор {n}:&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_SET, dashed=True)} заданная {_value(row[c_set])}&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_REG)} регулированная {_value(row[c_reg])}&nbsp;&nbsp;&nbsp;"
                f"{_swatch(COLOR_ACTUAL)} фактическая {_value(row[c_actual])} об/мин",
                color=INK_2)

    def _show_avg(self, hover_seq: Optional[float]) -> None:
        seq = self._avg_seq
        if not len(seq):
            i = None
        elif hover_seq is None:
            i = len(seq) - 1
        else:
            i = int(np.abs(seq - hover_seq).argmin())

        self._avg_cursor.setVisible(hover_seq is not None and i is not None)
        if hover_seq is not None and i is not None:
            self._avg_cursor.setPos(seq[i])

        where = "курсор" if hover_seq is not None else "последнее"
        which = "—" if i is None else f"№{seq[i]:.0f}, строка {self._avg_row[i]}"
        current = math.nan if i is None else self._avg_current[i]
        s = self._store
        self._p_avg.setTitle(
            f"Средний ток по строке массива {_value(current, '{:.3f}')} мА"
            f'&nbsp;&nbsp;&nbsp;<span style="color:{MUTED}">{where}: {which}'
            f"&nbsp;&nbsp;·&nbsp;&nbsp;массив {s.rows}×{s.cols}, "
            f"следующая ячейка [{s.row}, {s.col}]</span>",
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
            f"в массив записано {self._store.stored}, усреднений {self._store.averaged}",
        ]
        if self._recorder is not None:
            parts.append(f"CSV {self._recorder.rows} строк → {self._recorder.path}")
        if self._last_log:
            parts.append(f"лог: {self._last_log}")
        self._stats_label.setText("  ·  ".join(parts))

    def closeEvent(self, event) -> None:
        self._timer.stop()
        if self._reader is not None:
            self._reader.stop()
        if self._recorder is not None:
            self._recorder.close()
        self._save_plots()
        super().closeEvent(event)

    def _save_plots(self) -> None:
        """Saves what the plots hold at exit next to the pass_NNNN.csv files:
        plot_session.csv (current and rpm of both motors in the current session)
        and plot_averages.csv (the average current plot)."""
        out_dir = self._store.csv_dir
        os.makedirs(out_dir, exist_ok=True)
        d = self._data
        columns = {"t_s": d.col(d.T), "pid_step": d.col(d.PID), "current_ma": d.col(d.CURRENT)}
        for n, (c_set, c_reg, c_actual) in enumerate(d.MOTORS, 1):
            columns.update({f"m{n}_set_rpm": d.col(c_set), f"m{n}_reg_rpm": d.col(c_reg),
                            f"m{n}_actual_rpm": d.col(c_actual)})
        session = pd.DataFrame(columns)
        # Without the break rows: they only mark lost lines for the curves.
        session.dropna(subset=["m1_set_rpm"]).astype({"pid_step": "int64"}).to_csv(
            os.path.join(out_dir, "plot_session.csv"), index=False)
        self._store.history().astype({"seq": "int64"}).to_csv(
            os.path.join(out_dir, "plot_averages.csv"))
        print(f"{time.strftime('%H:%M:%S')} Данные графиков сохранены в {out_dir}", file=sys.stderr)


def list_ports() -> None:
    from serial.tools import list_ports as lp

    ports = sorted(lp.comports(), key=lambda p: p.device)
    if not ports:
        print("Портов не найдено.")
    for p in ports:
        print(f"{p.device}\t{p.description}\t{p.hwid}")


def positive_int(text: str) -> int:
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError(f"нужно целое число больше 0, получено {text}")
    return n


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Живой график телеметрии мотора из serial-порта ESP32-S3 (только чтение).")
    ap.add_argument("--port", default=DEFAULT_PORT, help=f"serial-порт (по умолчанию {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"скорость (по умолчанию {DEFAULT_BAUD})")
    ap.add_argument("--no-dtr", action="store_true",
                    help="не поднимать DTR/RTS при открытии (чтобы не ресетнуть плату)")
    ap.add_argument("--list-ports", action="store_true", help="показать порты и выйти")
    ap.add_argument("--demo", action="store_true", help="сгенерированные данные вместо порта")
    ap.add_argument("--raw", action="store_true", help="дублировать сырые байты в stdout")
    ap.add_argument("--record", metavar="FILE", help="писать сэмплы в CSV")
    ap.add_argument("--averages", metavar="DIR",
                    default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs",
                                         time.strftime("averages_%Y%m%d_%H%M%S")),
                    help="папка, куда при каждом заполнении массива сохраняются усреднения, "
                         "отдельным файлом pass_NNNN.csv, а при выходе — данные графиков "
                         "в plot_session.csv и plot_averages.csv "
                         "(по умолчанию logs/averages_<дата>_<время>)")
    ap.add_argument("-c", "--count", type=positive_int, metavar="K",
                    help="выйти после сохранения K файлов усреднений (по умолчанию работать без ограничения)")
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

    recorder = CsvRecorder(args.record) if args.record else None

    app = QtWidgets.QApplication(sys.argv[:1])
    window = MainWindow(make_source, args.raw, recorder, args.window, args.averages, args.count)
    # Ctrl+C in the terminal closes the window properly (the CSV gets closed too).
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
