"""Transport: byte sources, the background reader thread and the CSV recorder.

    source.read() -> parser.feed() -> deque of events -> consumer calls drain()

The consumer (the GUI) never waits on the port: it collects whatever has
accumulated on its own timer.
"""

from __future__ import annotations

import csv
import math
import random
import sys
import threading
import time
from collections import deque
from typing import Callable, Iterable, List, Optional

from serial_protocol import (
    ENCODER_ROTATE_TICKS,
    REPORT_US,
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

    Windows end after 100 encoder ticks or 1 s, as in the firmware, so delta,
    actualRpm and the timestamp step agree with each other like in real lines.
    """

    SET_LEVELS = (150, 250, 80, 300, 0, 40, 200)   # values the setRpm column cycles through
    LEVEL_PERIOD_S = 8.0
    REBOOT_PERIOD_S = 90.0
    REPORT_TICKS = 100          # esp-fw/motor.h
    SPEED_TAU_S = 0.4           # how smoothly the speed follows setRpm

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
        self._host_s = 0.0          # when the last window ended, seconds since open()
        self._ts_us = 4_200_000     # the "board" has been running for a while
        self._count = 0
        self._speed = 0.0           # rpm, what actualRpm is measured from
        self._drop_burst = 0
        self._next_reboot_s = self.REBOOT_PERIOD_S
        # The connection lands in the middle of a line.
        self._pending += b"7,150,151,150,212.407\n"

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
            dt_s, delta = self._next_window()
            if self._host_s + dt_s > now_s:
                return
            self._host_s += dt_s
            self._close_window(dt_s, delta)

    def _next_window(self):
        """Length and tick count of the window that starts now."""
        ticks_per_s = self._speed * ENCODER_ROTATE_TICKS / 60
        timeout_s = REPORT_US / 1e6
        if ticks_per_s * timeout_s >= self.REPORT_TICKS:
            return self.REPORT_TICKS / ticks_per_s, self.REPORT_TICKS
        return timeout_s, int(ticks_per_s * timeout_s)

    def _close_window(self, dt_s: float, delta: int) -> None:
        dt_us = max(1, round(dt_s * 1e6))
        self._ts_us += dt_us
        self._count += delta
        # The firmware's formula, with C integer division.
        actual = delta * US_IN_MINUTE // dt_us // ENCODER_ROTATE_TICKS

        level = int(self._host_s // self.LEVEL_PERIOD_S) % len(self.SET_LEVELS)
        set_rpm = self.SET_LEVELS[level]
        goal = 0.95 * set_rpm
        self._speed += (goal - self._speed) * (1 - math.exp(-dt_s / self.SPEED_TAU_S))
        if set_rpm > 0:
            self._speed = max(0.0, self._speed + self._rng.gauss(0.0, 1.0))
            # regRpm column: above setRpm while the speed is still behind.
            reg_rpm = int(max(0, min(300, set_rpm + 1.5 * (set_rpm - self._speed))))
            current = 60 + 0.55 * self._speed + 0.4 * max(goal - self._speed, 0.0) + self._rng.gauss(0.0, 3.0)
        else:
            if self._speed < 1.0:
                self._speed = 0.0
            reg_rpm = 0
            current = self._rng.gauss(0.0, 1.5)

        self._emit(self._ts_us, delta, set_rpm, reg_rpm, actual, current)

        # Rare noise between lines: an unknown line type or binary garbage.
        if self._rng.random() < self.NOISE_P:
            if self._rng.random() < 0.5:
                self._pending += b"X,diag,%d\n" % self._rng.randrange(1000)
            else:
                self._pending += bytes(self._rng.randrange(0x80, 0x100) for _ in range(12)) + b"\n"

    def _emit(self, ts_us: int, delta: int, set_rpm: int, reg_rpm: int,
              actual: int, current: float) -> None:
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
        line = f"D,{ts_us},{self._count},{delta},{set_rpm},{reg_rpm},{actual},{cur}\n"
        self._pending += line.encode("ascii")

    def _reboot(self) -> None:
        # Bootloader output at another baud, then the ROM banner, then the
        # firmware's boot log lines.
        self._pending += bytes(self._rng.randrange(0x80, 0x100) for _ in range(24)) + b"\n"
        self._pending += (b"ESP-ROM:esp32s3-20210327\r\n"
                          b"rst:0xc (RTC_SW_CPU_RST),boot:0x8 (SPI_FAST_FLASH_BOOT)\r\n")
        self._pending += b"L,ina226_,ok\r\nL,report,start_core0\nL,model,start_core1\n"
        self._ts_us = 320_000
        self._count = 0
        self._speed = 0.0
        self._next_reboot_s += self.REBOOT_PERIOD_S


# --- Recorder --------------------------------------------------------------

class CsvRecorder:
    """Writes samples to disk as they arrive.

    Outlives any single reader, so a reconnect does not cut the file. Sessions
    are numbered: a board reset or a reconnect starts the next one.
    """

    FIELDS = ("session", "ts_us", "count", "delta", "set_rpm", "reg_rpm",
              "actual_rpm", "current_ma", "dropped_before")

    def __init__(self, path: str, flush_every: int = 2000) -> None:
        self.path = path
        self.rows = 0
        self._flush_every = flush_every
        self._unflushed = 0
        self._session = 0
        self._lock = threading.Lock()
        self._file = open(path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.FIELDS)

    def write(self, events: Iterable[Event]) -> None:
        with self._lock:
            for ev in events:
                if isinstance(ev, SessionReset):
                    self._session += 1
                elif isinstance(ev, Sample):
                    self._writer.writerow((self._session, ev.ts_us, ev.count, ev.delta,
                                           ev.set_rpm, ev.reg_rpm, ev.actual_rpm,
                                           ev.current_ma, ev.dropped_before))
                    self.rows += 1
                    self._unflushed += 1
            if self._unflushed >= self._flush_every:
                self._file.flush()
                self._unflushed = 0

    def new_session(self) -> None:
        with self._lock:
            self._session += 1

    def close(self) -> None:
        with self._lock:
            if not self._file.closed:
                self._file.close()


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
