"""Parser for the motor telemetry stream (format: TELEMETRY_FORMAT.md).

There is no serial code here on purpose: feed() takes raw bytes and returns
events, so everything below is tested with synthetic byte strings.

Lines the firmware sends (fields separated by ',', lines end with '\\n'):

    D,<timestampUs>,<pid_step>,<m1 motor>,<m2 motor>,<currentmA>,<batteryV>
        pid_step  = 1 if read() (encoder window + PID step) ran for this line,
                    0 if the motor fields repeat the previous line's
        <motor> = <count>,<delta>,<setRpm>,<regRpm>,<actualRpm>
        currentmA is the total current of both motors (one INA226)
        batteryV is the battery voltage, read together with the current

The firmware chooses how often lines go out, and pid_step=1 comes whenever a
window has closed since the previous line (about every PID_PERIOD_US). Nothing
here relies on the line rate or on the order of the flags. The rpm of a line is
the average over the last closed window; the current and the voltage are
instant readings.
    L,<subsystem>,<event>           e.g. L,collect,start_core1

Every problem in the stream is handled by skipping the line and counting it,
never by raising: ParserStats is what tells a wrong baud (bad_lines grows fast)
apart from a wrong format (unknown_lines grows).
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import List, Optional, Union

# --- Firmware constants (esp-fw/motor.h) -----------------------------------
# PID_PERIOD_US is the encoder window (REPORT_PERIOD_MS). LINE_PERIOD_US is only
# the line rate of the demo generator: the real one depends on the firmware's
# pollTime, and the parser does not use it.
ENCODER_ROTATE_TICKS = 292
US_IN_MINUTE = 60_000_000
PID_PERIOD_US = 100_000
LINE_PERIOD_US = 50_000

# --- Parser settings -------------------------------------------------------
# This many bytes without a '\n' is not a line but binary garbage (wrong baud,
# bootloader output). The firmware never sends a line longer than 192 bytes.
MAX_LINE_BYTES = 4096

# The timestamp is int64 esp_timer_get_time() and never wraps in practice.
# The unwrap below is only for a firmware that switches to 32-bit micros():
# it applies to raw values that fit in 32 bits, and WRAP_WINDOW_US must cover
# the longest normal step (one window, ~100 ms) with a wide margin.
WRAP_32 = 1 << 32
WRAP_WINDOW_US = 20 * PID_PERIOD_US

# Log event the firmware sends once per boot (L,collect,start_core1). Seeing it
# after samples means the board restarted.
BOOT_EVENT_PREFIX = "start_"

# Log event of a full stop: no D lines follow until the next speed command.
MOTORS_STOP = ("motors", "stop")

D_FIELDS = 15

_INT_RE = re.compile(r"-?\d+")
_FLOAT_RE = re.compile(r"-?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?|-?(?:nan|inf)", re.IGNORECASE)


# --- Events ----------------------------------------------------------------

@dataclass(frozen=True)
class MotorReading:
    """One motor's part of a D line."""
    count: int              # absolute encoder count
    delta: int              # ticks in this window
    set_rpm: int            # target
    reg_rpm: int            # PID output, applies to the next window
    actual_rpm: int         # measured by the encoder


@dataclass(frozen=True)
class Sample:
    """One D line: the current and voltage at ts_us and the last closed window of each motor."""
    ts_us: int              # line time, unwrapped; restarts after SessionReset
    pid_step: bool          # True: m1/m2 are a new window; False: they repeat the previous line
    m1: MotorReading
    m2: MotorReading
    current_ma: float       # both motors together; NaN if the firmware sent nan/inf
    battery_v: float        # battery voltage, V; NaN if the firmware sent nan/inf
    dropped_before: int = 0  # 1 if a line with a new encoder window was lost before this one


@dataclass(frozen=True)
class LogEvent:
    subsystem: str
    event: str


@dataclass(frozen=True)
class SessionReset:
    """The board restarted: samples before and after must not be joined."""
    reason: str


Event = Union[Sample, LogEvent, SessionReset]


@dataclass
class ParserStats:
    lines: int = 0          # complete non-empty lines seen (first one excluded)
    samples: int = 0
    bad_lines: int = 0      # garbage, non-ASCII, broken numbers, wrong field count
    unknown_lines: int = 0  # well-formed text with an unknown line type
    non_finite: int = 0     # nan/inf current or voltage values
    dropped: int = 0        # losses seen by the encoder count
    resets: int = 0
    wraps: int = 0


class TelemetryParser:
    def __init__(self) -> None:
        self.stats = ParserStats()
        self._buf = bytearray()
        # The first line after connecting almost always starts mid-line.
        self._discard_next = True
        self._last: Optional[Sample] = None
        self._wrap_offset = 0
        self._after_stop = False   # the count may have moved while the motors were off
        self._wide_ts = False   # a raw timestamp >= 2^32 was seen: no 32-bit wrap

    def feed(self, chunk: bytes) -> List[Event]:
        """Accepts bytes cut anywhere, returns the events of completed lines."""
        events: List[Event] = []
        self._buf += chunk

        start = 0
        while True:
            nl = self._buf.find(b"\n", start)
            if nl < 0:
                break
            self._handle_line(bytes(self._buf[start:nl]), events)
            start = nl + 1
        del self._buf[:start]

        if len(self._buf) > MAX_LINE_BYTES:
            self._buf.clear()
            self.stats.bad_lines += 1
            # What arrives up to the next '\n' is the tail of the same garbage.
            self._discard_next = True

        return events

    # --- Lines -------------------------------------------------------------

    def _handle_line(self, raw: bytes, events: List[Event]) -> None:
        if self._discard_next:
            self._discard_next = False
            return

        raw = raw.rstrip(b"\r")   # Serial.println() ends lines with "\r\n"
        if not raw:
            return
        self.stats.lines += 1

        try:
            text = raw.decode("ascii")
        except UnicodeDecodeError:
            self.stats.bad_lines += 1
            return
        if not text.isprintable():
            self.stats.bad_lines += 1
            return

        parts = text.split(",")
        kind = parts[0]
        if kind == "D":
            self._handle_sample(parts, events)
        elif kind == "L":
            self._handle_log(parts, events)
        else:
            self.stats.unknown_lines += 1

    def _handle_log(self, parts: List[str], events: List[Event]) -> None:
        if len(parts) < 3:
            self.stats.bad_lines += 1
            return
        subsystem, event = parts[1], parts[2]
        if event.startswith(BOOT_EVENT_PREFIX) and self._last is not None:
            self._reset("boot", events)
        if (subsystem, event) == MOTORS_STOP:
            self._after_stop = True
        events.append(LogEvent(subsystem, event))

    def _handle_sample(self, parts: List[str], events: List[Event]) -> None:
        # Exactly: a line of another length is another format, and reading it
        # by position would silently put wrong values into the fields.
        if len(parts) != D_FIELDS:
            self.stats.bad_lines += 1
            return
        int_fields = parts[1:13]
        float_fields = parts[13:]
        if (not all(_INT_RE.fullmatch(p) for p in int_fields)
                or not all(_FLOAT_RE.fullmatch(p) for p in float_fields)
                or parts[2] not in ("0", "1")):
            self.stats.bad_lines += 1
            return

        ts_raw, pid_step, *motors = (int(p) for p in int_fields)
        if ts_raw < 0:
            self.stats.bad_lines += 1
            return
        m1, m2 = MotorReading(*motors[:5]), MotorReading(*motors[5:])

        current, battery = (self._finite(p) for p in float_fields)

        ts = self._unwrap(ts_raw, events)
        dropped = self._dropped_before(bool(pid_step), m1, m2)

        sample = Sample(ts, bool(pid_step), m1, m2, current, battery, dropped)
        self._last = sample
        self.stats.samples += 1
        self.stats.dropped += dropped
        events.append(sample)

    def _finite(self, text: str) -> float:
        value = float(text)
        if math.isfinite(value):
            return value
        self.stats.non_finite += 1
        return math.nan

    # --- Timeline ----------------------------------------------------------

    def _unwrap(self, ts_raw: int, events: List[Event]) -> int:
        """Returns the unwrapped timestamp; emits SessionReset if time went back."""
        if ts_raw >= WRAP_32:
            self._wide_ts = True

        ts = ts_raw + self._wrap_offset
        last = self._last
        if last is None or ts >= last.ts_us:
            return ts

        prev_raw = last.ts_us - self._wrap_offset
        step = ts_raw + WRAP_32 - prev_raw
        if not self._wide_ts and prev_raw > WRAP_32 - WRAP_WINDOW_US and 0 < step < WRAP_WINDOW_US:
            self._wrap_offset += WRAP_32
            self.stats.wraps += 1
            return ts_raw + self._wrap_offset

        self._reset("timestamp went back", events)
        return ts_raw

    def _dropped_before(self, pid_step: bool, m1: MotorReading, m2: MotorReading) -> int:
        """1 if a line with a new encoder window was lost before this one, else 0.

        Only the encoder count is checked, so any line rate and any order of
        the flags are fine. Without losses, for each motor:
            pid_step=1: count[i] - count[i-1] == delta[i] (a new window),
            pid_step=0: count[i] == count[i-1] (the same window repeated).
        The first line after a full stop is not checked: the firmware starts a
        new window there.
        Not seen: a lost pid_step=0 line (it carries only sensor readings) and
        any loss while the motors stand still.
        """
        last = self._last
        after_stop, self._after_stop = self._after_stop, False
        if last is None or after_stop:
            return 0

        def adds_up(m: MotorReading, prev: MotorReading) -> bool:
            moved = m.delta if pid_step else 0
            return m.count - prev.count == moved

        return 0 if adds_up(m1, last.m1) and adds_up(m2, last.m2) else 1

    def _reset(self, reason: str, events: List[Event]) -> None:
        events.append(SessionReset(reason))
        self.stats.resets += 1
        self._last = None
        self._wrap_offset = 0
        self._wide_ts = False
