"""Transport: byte sources, the background reader thread and the CSV recorder.

    source.read() -> parser.feed() -> deque of events -> consumer calls drain()

The consumer (the GUI) never waits on the port: it collects whatever has
accumulated on its own timer.
"""

from __future__ import annotations

import csv
import math
import os
import random
import sys
import threading
import time
from collections import deque
from typing import Callable, Iterable, List, Optional

from serial_protocol import (
    ENCODER_ROTATE_TICKS,
    LINE_PERIOD_US,
    PID_PERIOD_US,
    US_IN_MINUTE,
    Event,
    ParserStats,
    Sample,
    SessionReset,
    TelemetryParser,
)

DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 921600
MAX_EVENTS = 200_000


# --- Byte sources ----------------------------------------------------------

class SerialByteSource:
    """The board's serial port. Read-only: nothing is ever written to it."""

    def __init__(self, port: str = DEFAULT_PORT, baud: int = DEFAULT_BAUD,
                 no_dtr: bool = False, timeout: float = 0.05) -> None:
        self.port = port
        self.baud = baud
        self.no_dtr = no_dtr
        self.timeout = timeout
        self._handle = None

    def open(self) -> None:
        import serial  # here, so the demo source runs without pyserial

        # 8N1, no flow control: pyserial defaults, the same as arduino-cli monitor.
        handle = serial.Serial()
        handle.port = self.port
        handle.baudrate = self.baud
        handle.timeout = self.timeout
        if self.no_dtr:
            # Must happen before open(): on a native-USB ESP32-S3 a DTR pulse
            # can reset the board or drop it into the bootloader.
            handle.dtr = False
            handle.rts = False
        handle.open()
        self._handle = handle

    def read(self) -> bytes:
        # Everything that has arrived; if nothing has, block briefly for one byte
        # instead of spinning.
        handle = self._handle
        return handle.read(handle.in_waiting or 1)

    def close(self) -> None:
        if self._handle is not None:
            self._handle.close()
            self._handle = None

    def describe(self) -> str:
        text = f"{self.port} @ {self.baud}"
        return text + " (no DTR/RTS)" if self.no_dtr else text


class DemoByteSource:
    """Fake board for running without hardware (--demo). It only produces bytes.

    It emits D lines in the firmware format with smoothly changing made-up
    numbers, plus the defects a real stream has, so the demo goes through the
    real parser rather than around it: the first line is cut, lines get
    dropped (single and in bursts), the current is sometimes nan, unknown
    lines and binary garbage show up, and now and then the "board" restarts.

    As in the firmware, a line goes out every ~50 ms with a fresh current
    and battery voltage, and
    on every second line (pid_step=1) the windows of both motors close; the
    lines in between repeat the motor fields. delta, actualRpm and the
    timestamps agree with each other like in real lines. The two motors cycle
    through different setRpm levels, so a mix-up of their columns is easy to
    see.
    """

    # Values the setRpm column of each motor cycles through.
    SET_LEVELS = ((150, 250, 80, 300, 0, 40, 200),
                  (100, 0, 220, 150, 60, 280, 120))
    LEVEL_PERIOD_S = 8.0
    REBOOT_PERIOD_S = 90.0
    JITTER_US = 300             # how far a line may be off LINE_PERIOD_US
    SPEED_TAU_S = 0.4           # how smoothly the speed follows setRpm

    BATTERY_V = 12.4            # with no load
    BATTERY_OHMS = 0.8          # how much the voltage sags under the current

    # Defect rates, per line.
    DROP_P = 0.016              # a single lost line
    BURST_P = 0.004             # 2..6 lost lines in a row
    NAN_P = 0.005               # current sent as nan
    NOISE_P = 0.01              # an unknown line or garbage after the line

    def __init__(self, seed: Optional[int] = None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self._rng = random.Random(seed)
        self._clock = clock
        self._sleep = sleep
        self._pending = bytearray()

    def open(self) -> None:
        self._start = self._clock()
        self._host_s = 0.0          # when the last line went out, seconds since open()
        self._ts_us = 4_200_000     # the "board" has been running for a while
        self._reset_motors()
        self._tick = 0
        self._drop_burst = 0
        self._next_reboot_s = self.REBOOT_PERIOD_S
        # The connection lands in the middle of a line.
        self._pending += b"2,100,104,98,262.407,12.190\n"

    def read(self) -> bytes:
        self._generate_until(self._clock() - self._start)
        if not self._pending:
            self._sleep(0.02)
            return b""
        # Arbitrary chunk boundaries, like a real port.
        n = self._rng.randint(1, 128)
        chunk = bytes(self._pending[:n])
        del self._pending[:n]
        return chunk

    def close(self) -> None:
        pass

    def describe(self) -> str:
        return "demo (generated data)"

    # --- Generated stream --------------------------------------------------

    def _generate_until(self, now_s: float) -> None:
        while True:
            if self._host_s >= self._next_reboot_s:
                self._reboot()
            dt_us = LINE_PERIOD_US + self._rng.randint(-self.JITTER_US, self.JITTER_US)
            dt_s = dt_us / 1e6
            if self._host_s + dt_s > now_s:
                return
            self._host_s += dt_s
            self._next_line(dt_us)

    def _next_line(self, dt_us: int) -> None:
        self._ts_us += dt_us
        pid_step = self._tick % (PID_PERIOD_US // LINE_PERIOD_US) == 0
        self._tick += 1
        level = int(self._host_s // self.LEVEL_PERIOD_S)
        fields, current = [], self._rng.gauss(0.0, 1.5)
        for i, motor in enumerate(self._motors):
            levels = self.SET_LEVELS[i]
            current += self._advance_motor(motor, levels[level % len(levels)], dt_us)
            if pid_step:
                self._close_motor_window(motor)
            fields += motor["fields"]
        battery = self.BATTERY_V - self.BATTERY_OHMS * current / 1000 + self._rng.gauss(0.0, 0.01)
        self._emit(pid_step, fields, current, battery)
        self._emit_noise()

    def _reset_motors(self) -> None:
        # Per motor: speed in rpm (what actualRpm is measured from), encoder
        # ticks as a float (the fraction carries over to the next window), the
        # count the firmware reports, when the open window started and the
        # five D line fields of the last closed window.
        self._motors = [{"speed": 0.0, "ticks": 0.0, "count": 0, "set_rpm": 0,
                         "window_start_us": self._ts_us, "fields": [0, 0, 0, 0, 0]}
                        for _ in self.SET_LEVELS]

    def _advance_motor(self, m: dict, set_rpm: int, dt_us: int) -> float:
        """Moves one motor on by one line period. Returns its current right now."""
        dt_s = dt_us / 1e6
        m["set_rpm"] = set_rpm
        m["ticks"] += m["speed"] * ENCODER_ROTATE_TICKS / 60 * dt_s
        goal = 0.95 * set_rpm
        speed = m["speed"] + (goal - m["speed"]) * (1 - math.exp(-dt_s / self.SPEED_TAU_S))
        if set_rpm > 0:
            speed = max(0.0, speed + self._rng.gauss(0.0, 0.7))
            current = 60 + 0.55 * speed + 0.4 * max(goal - speed, 0.0) + self._rng.gauss(0.0, 3.0)
        else:
            if speed < 1.0:
                speed = 0.0
            current = 0.0
        m["speed"] = speed
        return current

    def _close_motor_window(self, m: dict) -> None:
        """Closes one motor's window, like read(): new five D line fields."""
        window_us = self._ts_us - m["window_start_us"]
        m["window_start_us"] = self._ts_us
        delta = int(m["ticks"]) - m["count"]
        m["count"] += delta
        # The firmware's formula, with C integer division.
        actual = delta * US_IN_MINUTE // window_us // ENCODER_ROTATE_TICKS if window_us > 0 else 0
        set_rpm = m["set_rpm"]
        # regRpm column: above setRpm while the speed is still behind.
        reg_rpm = int(max(0, min(300, set_rpm + 1.5 * (set_rpm - m["speed"])))) if set_rpm > 0 else 0
        m["fields"] = [m["count"], delta, set_rpm, reg_rpm, actual]

    def _emit_noise(self) -> None:
        # Rare noise between lines: an unknown line type or binary garbage.
        if self._rng.random() < self.NOISE_P:
            if self._rng.random() < 0.5:
                self._pending += b"X,diag,%d\n" % self._rng.randrange(1000)
            else:
                self._pending += bytes(self._rng.randrange(0x80, 0x100) for _ in range(12)) + b"\n"

    def _emit(self, pid_step: bool, motor_fields: List[int], current: float, battery: float) -> None:
        # Lost lines, the way the firmware loses them when its TX buffer is full.
        if self._drop_burst > 0:
            self._drop_burst -= 1
            return
        r = self._rng.random()
        if r < self.BURST_P:
            self._drop_burst = self._rng.randint(1, 5)
            return
        if r < self.BURST_P + self.DROP_P:
            return

        cur = "nan" if self._rng.random() < self.NAN_P else f"{current:.3f}"
        line = (f"D,{self._ts_us},{int(pid_step)},{','.join(map(str, motor_fields))},"
                f"{cur},{battery:.3f}\n")
        self._pending += line.encode("ascii")

    def _reboot(self) -> None:
        # Bootloader output at another baud, then the ROM banner, then the
        # firmware's boot log lines.
        self._pending += bytes(self._rng.randrange(0x80, 0x100) for _ in range(24)) + b"\n"
        self._pending += (b"ESP-ROM:esp32s3-20210327\r\n"
                          b"rst:0xc (RTC_SW_CPU_RST),boot:0x8 (SPI_FAST_FLASH_BOOT)\r\n")
        self._pending += b"L,ina226_,ok\r\nL,collect,start_core1\n"
        self._ts_us = 320_000
        self._reset_motors()
        self._tick = 0
        self._next_reboot_s += self.REBOOT_PERIOD_S


# --- Recorder --------------------------------------------------------------

class CsvRecorder:
    """Writes every sample to disk as it arrives, into plot_<date>_<time>.csv.

    A file is created with its first sample, so there are no empty ones.
    rotate() ends the current file and the next sample starts another. A board
    reset or a reconnect does the same, because the time starts over there.
    t_s counts from the first sample of the session, like on the plots.
    """

    FIELDS = ("t_s", "pid_step", "current_ma",
              "m1_set_rpm", "m1_reg_rpm", "m1_actual_rpm",
              "m2_set_rpm", "m2_reg_rpm", "m2_actual_rpm",
              "battery_v")

    def __init__(self, out_dir: str, flush_every: int = 200) -> None:
        self.out_dir = out_dir
        self.path: Optional[str] = None     # the file being written, None between files
        self.rows = 0                       # rows in it
        self._flush_every = flush_every
        self._t0_us: Optional[int] = None
        self._file = None
        self._writer = None
        self._closed = False
        self._lock = threading.Lock()

    def write(self, events: Iterable[Event]) -> None:
        with self._lock:
            for ev in events:
                if isinstance(ev, SessionReset):
                    self._end_file()
                    self._t0_us = None
                elif isinstance(ev, Sample) and not self._closed:
                    self._write_sample(ev)

    def rotate(self) -> Optional[str]:
        """Ends the current file. Returns its path, None if there was nothing."""
        with self._lock:
            return self._end_file()

    def new_session(self) -> None:
        with self._lock:
            self._end_file()
            self._t0_us = None

    def close(self) -> None:
        with self._lock:
            self._end_file()
            self._closed = True

    def _write_sample(self, s: Sample) -> None:
        if self._t0_us is None:
            self._t0_us = s.ts_us
        if self._file is None:
            self._start_file()
        self._writer.writerow((
            f"{(s.ts_us - self._t0_us) / 1e6:.6f}", int(s.pid_step),
            "" if math.isnan(s.current_ma) else s.current_ma,
            s.m1.set_rpm, s.m1.reg_rpm, s.m1.actual_rpm,
            s.m2.set_rpm, s.m2.reg_rpm, s.m2.actual_rpm,
            "" if math.isnan(s.battery_v) else s.battery_v))
        self.rows += 1
        if self.rows % self._flush_every == 0:
            self._file.flush()

    def _start_file(self) -> None:
        os.makedirs(self.out_dir, exist_ok=True)
        base = os.path.join(self.out_dir, time.strftime("plot_%Y%m%d_%H%M%S"))
        path, n = base + ".csv", 1
        while True:
            try:
                # "x": never overwrite, two files may start within one second.
                self._file = open(path, "x", newline="", encoding="utf-8")
                break
            except FileExistsError:
                n += 1
                path = f"{base}_{n}.csv"
        self.path = path
        self.rows = 0
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.FIELDS)

    def _end_file(self) -> Optional[str]:
        if self._file is None:
            return None
        self._file.close()
        path, self._file, self._writer, self.path = self.path, None, None, None
        return path


# --- Reader thread ---------------------------------------------------------

class TelemetryReader(threading.Thread):
    """Reads the source in the background and queues parsed events.

    Never raises to the outside: an error in open()/read() lands in .error and
    the thread ends. bytes_read tells a silent port apart from one that
    delivers garbage; overflowed counts events thrown away because the
    consumer did not keep up.
    """

    def __init__(self, source, parser: Optional[TelemetryParser] = None, *,
                 raw_echo: bool = False, recorder: Optional[CsvRecorder] = None,
                 max_events: int = MAX_EVENTS) -> None:
        super().__init__(daemon=True, name="telemetry-reader")
        self.source = source
        self.parser = parser if parser is not None else TelemetryParser()
        self.raw_echo = raw_echo
        self.recorder = recorder
        self.bytes_read = 0
        self.overflowed = 0
        self.error: Optional[str] = None
        self.connected = False
        self._events: deque = deque(maxlen=max_events)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()

    def run(self) -> None:
        try:
            self.source.open()
            self.connected = True
            while not self._stop_event.is_set():
                chunk = self.source.read()
                if not chunk:
                    continue
                self.bytes_read += len(chunk)
                if self.raw_echo:
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()

                with self._lock:
                    events = self.parser.feed(chunk)
                    free = self._events.maxlen - len(self._events)
                    if len(events) > free:
                        self.overflowed += len(events) - free
                    self._events.extend(events)

                if self.recorder is not None and events:
                    self.recorder.write(events)
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            self.connected = False
            try:
                self.source.close()
            except Exception:
                pass

    def drain(self) -> List[Event]:
        """Everything accumulated since the previous call."""
        with self._lock:
            events = list(self._events)
            self._events.clear()
        return events

    def stats(self) -> ParserStats:
        """A consistent copy of the parser counters."""
        with self._lock:
            return ParserStats(**vars(self.parser.stats))

    def stop(self, timeout: float = 1.0) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout)
