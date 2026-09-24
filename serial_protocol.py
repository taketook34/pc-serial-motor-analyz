"""Parser for the motor telemetry stream (format: TELEMETRY_FORMAT.md).

There is no serial code here on purpose: feed() takes raw bytes and returns
events, so everything below is tested with synthetic byte strings.

Lines the firmware sends (fields separated by ',', lines end with '\\n'):

    D,<timestampUs>,<count>,<delta>,<setRpm>,<regRpm>,<actualRpm>,<currentmA>
    L,<subsystem>,<event>           e.g. L,report,start_core0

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
# A measurement window closes after REPORT_TICKS encoder edges or after
# REPORT_US, whichever comes first, so the step between lines is not constant:
# ~68 ms at 300 rpm, ~1 s when the motor is slow or stopped.
ENCODER_ROTATE_TICKS = 292
US_IN_MINUTE = 60_000_000
REPORT_US = 1_000_000

# --- Parser settings -------------------------------------------------------
# This many bytes without a '\n' is not a line but binary garbage (wrong baud,
# bootloader output). The firmware never sends a line longer than 128 bytes.
MAX_LINE_BYTES = 4096

# The step to the previous line is compared against the length of this line's
# own window; a step longer than this factor means lines were lost in between.
DROP_FACTOR = 1.8

# The timestamp is int64 esp_timer_get_time() and never wraps in practice.
# The unwrap below is only for a firmware that switches to 32-bit micros():
# it applies to raw values that fit in 32 bits, and WRAP_WINDOW_US must cover
# the longest normal step (one timed-out window, ~1 s).
WRAP_32 = 1 << 32
WRAP_WINDOW_US = 2 * REPORT_US

# Log events the firmware sends once per boot (L,report,start_core0 and
# L,model,start_core1). Seeing one after samples means the board restarted.
BOOT_EVENT_PREFIX = "start_"

D_FIELDS = 8

_INT_RE = re.compile(r"-?\d+")
_FLOAT_RE = re.compile(r"-?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?|-?(?:nan|inf)", re.IGNORECASE)


# --- Events ----------------------------------------------------------------

@dataclass(frozen=True)
class Sample:
    """One closed measurement window (a D line)."""
    ts_us: int              # window close time, unwrapped; restarts after SessionReset
    count: int              # absolute encoder count
    delta: int              # ticks in this window
    set_rpm: int            # target
    reg_rpm: int            # PID output, applies to the next window
    actual_rpm: int         # measured by the encoder
    current_ma: float       # NaN if the firmware sent nan/inf
    dropped_before: int = 0  # estimated lines lost right before this one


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
    bad_lines: int = 0      # garbage, non-ASCII, broken numbers, too few fields
    unknown_lines: int = 0  # well-formed text with an unknown line type
    non_finite: int = 0     # nan/inf current values
    dropped: int = 0        # lines lost, estimated from the gaps
    resets: int = 0
    wraps: int = 0


def estimate_window_us(delta: int, actual_rpm: int) -> float:
    """How long the window of one D line lasted, from that line alone.

    actualRpm = delta * 60e6 / dtUs / 292, so dtUs follows back from the two
    values. Truncation of actualRpm makes this slightly long; it is capped at
    REPORT_US because no window stays open longer than that. With no motion
    the window was closed by the timeout.
    """
    if delta == 0 or actual_rpm == 0:
        return float(REPORT_US)
    window = abs(delta) * US_IN_MINUTE / (ENCODER_ROTATE_TICKS * abs(actual_rpm))
    return min(float(REPORT_US), window)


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
        # Extra fields at the end are allowed: a newer firmware may append some.
        if len(parts) < D_FIELDS:
            self.stats.bad_lines += 1
            return
        int_fields = parts[1:7]
        if not all(_INT_RE.fullmatch(p) for p in int_fields) or not _FLOAT_RE.fullmatch(parts[7]):
            self.stats.bad_lines += 1
            return

        ts_raw, count, delta, set_rpm, reg_rpm, actual_rpm = (int(p) for p in int_fields)
        if ts_raw < 0:
            self.stats.bad_lines += 1
            return

        current = float(parts[7])
        if not math.isfinite(current):
            current = math.nan
            self.stats.non_finite += 1

        ts = self._unwrap(ts_raw, events)
        dropped = self._dropped_before(ts, count, delta, set_rpm, actual_rpm)

        sample = Sample(ts, count, delta, set_rpm, reg_rpm, actual_rpm, current, dropped)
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

    def _dropped_before(self, ts: int, count: int, delta: int, set_rpm: int, actual_rpm: int) -> int:
        """Estimates how many lines were lost between the previous line and this one.

        Two signs, either is enough:
          - count: without losses count[i] - count[i-1] == delta[i] exactly;
          - time:  without losses the step equals this line's own window.
        A new target resets the firmware's window baseline (MotorController::set),
        so the first line after a setRpm change is not checked.
        Lost lines are only counted, never interpolated.
        """
        last = self._last
        if last is None or set_rpm != last.set_rpm:
            return 0

        step = ts - last.ts_us
        window = estimate_window_us(delta, actual_rpm)
        if count - last.count == delta and step <= DROP_FACTOR * window:
            return 0
        return max(1, round(step / window) - 1)

    def _reset(self, reason: str, events: List[Event]) -> None:
        events.append(SessionReset(reason))
        self.stats.resets += 1
        self._last = None
        self._wrap_offset = 0
        self._wide_ts = False
