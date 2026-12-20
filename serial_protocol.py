"""Parser for the motor telemetry stream (format: TELEMETRY_FORMAT.md).

There is no serial code here on purpose: feed() takes raw bytes and returns
events, so everything below is tested with synthetic byte strings.

Lines the firmware sends (fields separated by ',', lines end with '\\n'):

    D,<timestampUs>,<pid_step>,<m1 motor>,<m2 motor>,<currentmA>
        pid_step  = 1 if read() (encoder window + PID step) ran for this line,
                    0 if the motor fields repeat the previous line's
        <motor> = <count>,<delta>,<setRpm>,<regRpm>,<actualRpm>
        currentmA is the total current of both motors (one INA226)

A line goes out every LINE_PERIOD_US, a window closes every PID_PERIOD_US, so
the lines alternate 1,0,1,0,... The rpm of a line is the average over the
window that ended at its last pid_step=1 line; the current is an instant
reading at the line's own timestamp. In a pid_step=1 line the current is the
END of the window its rpm was measured over.
    L,<subsystem>,<event>           e.g. L,model,start_core1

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
# One timer in the firmware: a line every LINE_PERIOD_US (LINE_PERIOD_MS), and
# on every second line the measurement window of both motors closes with a PID
# step, every PID_PERIOD_US (REPORT_PERIOD_MS). Lines come ~20 times a second
# at any speed, a stopped motor included.
ENCODER_ROTATE_TICKS = 292
US_IN_MINUTE = 60_000_000
PID_PERIOD_US = 100_000
LINE_PERIOD_US = 50_000

# --- Parser settings -------------------------------------------------------
# This many bytes without a '\n' is not a line but binary garbage (wrong baud,
# bootloader output). The firmware never sends a line longer than 192 bytes.
MAX_LINE_BYTES = 4096

# The step to the previous line is compared against the line period; a step
# longer than this factor means lines were lost in between.
DROP_FACTOR = 1.8

# The timestamp is int64 esp_timer_get_time() and never wraps in practice.
# The unwrap below is only for a firmware that switches to 32-bit micros():
# it applies to raw values that fit in 32 bits, and WRAP_WINDOW_US must cover
# the longest normal step (one window, ~100 ms) with a wide margin.
WRAP_32 = 1 << 32
WRAP_WINDOW_US = 20 * PID_PERIOD_US

# Log event the firmware sends once per boot (L,model,start_core1). Seeing it
# after samples means the board restarted.
BOOT_EVENT_PREFIX = "start_"

D_FIELDS = 14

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


MOTOR_FIELDS = ("count", "delta", "set_rpm", "reg_rpm", "actual_rpm")


@dataclass(frozen=True)
class Sample:
    """One D line: the current at ts_us and the last closed window of each motor."""
    ts_us: int              # line time, unwrapped; restarts after SessionReset
    pid_step: bool          # True: the window closed at ts_us; False: m1/m2 repeat the previous line
    m1: MotorReading
    m2: MotorReading
    current_ma: float       # both motors together; NaN if the firmware sent nan/inf
    dropped_before: int = 0  # estimated lines lost right before this one

    def values(self) -> tuple:
        """The fields in the order of SAMPLE_FIELDS."""
        return (self.ts_us, int(self.pid_step), *vars(self.m1).values(), *vars(self.m2).values(),
                self.current_ma, self.dropped_before)


# Flat names of Sample.values(), for CSV files and pandas.
SAMPLE_FIELDS = (("ts_us", "pid_step") + tuple(f"m1_{f}" for f in MOTOR_FIELDS)
                 + tuple(f"m2_{f}" for f in MOTOR_FIELDS) + ("current_ma", "dropped_before"))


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
    non_finite: int = 0     # nan/inf current values
    dropped: int = 0        # lines lost, estimated from the gaps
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
        events.append(LogEvent(subsystem, event))

    def _handle_sample(self, parts: List[str], events: List[Event]) -> None:
        # Exactly: a line of another length is another format, and reading it
        # by position would silently put wrong values into the fields.
        if len(parts) != D_FIELDS:
            self.stats.bad_lines += 1
            return
        int_fields = parts[1:13]
        if (not all(_INT_RE.fullmatch(p) for p in int_fields) or not _FLOAT_RE.fullmatch(parts[13])
                or parts[2] not in ("0", "1")):
            self.stats.bad_lines += 1
            return

        ts_raw, pid_step, *motors = (int(p) for p in int_fields)
        if ts_raw < 0:
            self.stats.bad_lines += 1
            return
        m1, m2 = MotorReading(*motors[:5]), MotorReading(*motors[5:])

        current = float(parts[13])
        if not math.isfinite(current):
            current = math.nan
            self.stats.non_finite += 1

        ts = self._unwrap(ts_raw, events)
        dropped = self._dropped_before(ts, bool(pid_step), m1, m2)

        sample = Sample(ts, bool(pid_step), m1, m2, current, dropped)
        self._last = sample
        self.stats.samples += 1
        self.stats.dropped += dropped
        events.append(sample)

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

    def _dropped_before(self, ts: int, pid_step: bool, m1: MotorReading, m2: MotorReading) -> int:
        """Estimates how many lines were lost between the previous line and this one.

        Three signs, any one is enough:
          - order: without losses pid_step alternates 1,0,1,0,...;
          - count: without losses, for each motor,
              pid_step=1: count[i] - count[i-1] == delta[i] (a new window),
              pid_step=0: count[i] == count[i-1] (the same window repeated);
          - time:  without losses the step is one line, LINE_PERIOD_US.
        A new target resets that motor's window baseline (MotorController::set),
        so a motor whose setRpm changed is left out of the count check; the
        other checks still apply.
        Lost lines are only counted, never interpolated.
        """
        last = self._last
        if last is None:
            return 0

        step = ts - last.ts_us

        def adds_up(m: MotorReading, prev: MotorReading) -> bool:
            if m.set_rpm != prev.set_rpm:
                return True
            moved = m.delta if pid_step else 0
            return m.count - prev.count == moved

        if (pid_step != last.pid_step
                and adds_up(m1, last.m1) and adds_up(m2, last.m2)
                and step <= DROP_FACTOR * LINE_PERIOD_US):
            return 0
        return max(1, round(step / LINE_PERIOD_US) - 1)

    def _reset(self, reason: str, events: List[Event]) -> None:
        events.append(SessionReset(reason))
        self.stats.resets += 1
        self._last = None
        self._wrap_offset = 0
        self._wide_ts = False
