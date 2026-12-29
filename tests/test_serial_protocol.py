import math
import random

from serial_protocol import (
    ENCODER_ROTATE_TICKS,
    LINE_PERIOD_US,
    PID_PERIOD_US,
    US_IN_MINUTE,
    WRAP_32,
    LogEvent,
    MotorReading,
    Sample,
    SessionReset,
    TelemetryParser,
)

# Whatever arrives first is thrown away as a cut line.
PRIME = b"2,150,155,147,301.250,12.060\n"


def d(ts, count, delta, set_rpm=150, reg=150, act=150, cur="200.000", m2=None, pid=1, bat="12.000"):
    """A D line. Motor 2 gets the same values as motor 1 unless m2 gives its five."""
    m1 = (count, delta, set_rpm, reg, act)
    fields = (ts, pid, *m1, *(m2 or m1), cur, bat)
    return ("D," + ",".join(map(str, fields)) + "\n").encode()


def ticks_per_window(rpm):
    return round(rpm * ENCODER_ROTATE_TICKS / 60 * PID_PERIOD_US / 1e6)


def windows(n, rpm=150, ts=1_000_000, count=0, set_rpm=150):
    """n consecutive 100 ms windows at a constant speed, computed like the firmware
    does: each is a pid_step=1 line followed 50 ms later by its pid_step=0 repeat."""
    dt = PID_PERIOD_US
    delta = ticks_per_window(rpm)
    act = delta * US_IN_MINUTE // dt // ENCODER_ROTATE_TICKS
    lines = []
    for _ in range(n):
        ts += dt
        count += delta
        lines.append(d(ts, count, delta, set_rpm, set_rpm, act, pid=1))
        lines.append(d(ts + LINE_PERIOD_US, count, delta, set_rpm, set_rpm, act, pid=0))
    return lines


def parse(data, parser=None):
    parser = parser or TelemetryParser()
    return parser.feed(data), parser


def samples(events):
    return [e for e in events if isinstance(e, Sample)]


# --- Framing ---------------------------------------------------------------

def test_first_line_is_discarded_even_if_complete():
    events, p = parse(d(1000, 100, 100) + d(2000, 200, 100))
    assert len(samples(events)) == 1
    assert samples(events)[0].ts_us == 2000
    assert p.stats.lines == 1


def test_byte_by_byte_gives_the_same_result_as_one_chunk():
    stream = (PRIME + b"".join(windows(5)) + b"L,collect,start_core1\n"
              + b"\xff\xfe junk\n" + b"X,diag,1\n" + b"".join(windows(3, ts=2_000_000, count=500)))

    whole_events, whole = parse(stream)

    split = TelemetryParser()
    split_events = []
    for i in range(len(stream)):
        split_events += split.feed(stream[i:i + 1])

    assert split_events == whole_events
    assert split.stats == whole.stats
    assert len(samples(split_events)) == 16


def test_crlf_line_endings_are_accepted():
    events, p = parse(PRIME + b"L,ina226_,ok\r\n")
    assert events == [LogEvent("ina226_", "ok")]
    assert p.stats.bad_lines == 0


def test_empty_lines_are_ignored():
    events, p = parse(PRIME + b"\n\r\n" + windows(1)[0])
    assert len(samples(events)) == 1
    assert p.stats.lines == 1 and p.stats.bad_lines == 0


# --- Garbage and bad lines -------------------------------------------------

def test_garbage_in_the_middle_is_skipped_and_counted():
    w = windows(4)
    events, p = parse(PRIME + w[0] + w[1] + b"\x80\x91\xfe\x00\n" + w[2] + w[3])
    got = samples(events)
    assert len(got) == 4
    assert all(s.dropped_before == 0 for s in got)
    assert p.stats.bad_lines == 1


def test_control_characters_are_bad_lines():
    _, p = parse(PRIME + b"D,1,2\x003,4\n")
    assert p.stats.bad_lines == 1


def test_long_run_without_newline_is_flushed():
    p = TelemetryParser()
    p.feed(PRIME)
    assert p.feed(b"\xaa" * 5000) == []
    assert p.stats.bad_lines == 1
    # The rest of the same garbage run up to the next '\n' is dropped too,
    # the next real line parses.
    events = p.feed(b"tail of garbage\n" + windows(1)[0])
    assert len(samples(events)) == 1
    assert p.stats.bad_lines == 1
    assert p.stats.unknown_lines == 0


def test_unknown_line_type_is_counted_not_an_error():
    events, p = parse(PRIME + b"X,diag,1\n" + b"ESP-ROM:esp32s3-20210327\n" + windows(1)[0])
    assert len(samples(events)) == 1
    assert p.stats.unknown_lines == 2
    assert p.stats.bad_lines == 0


def test_broken_lines_are_bad_lines():
    lines = [
        b"D,1000,1,100,100\n",                                        # too few fields
        b"D,10a0,1,100,100,150,150,150,90,90,150,150,150,200.000,12.000\n",  # broken integer
        b"D,1_000,1,100,100,150,150,150,90,90,150,150,150,200.000,12.000\n", # int() would accept this
        b"D,1000,1,100,100,150,150,150,90,9.0,150,150,150,200.000,12.000\n", # broken motor 2 integer
        b"D,1000,1,100,100,150,150,150,90,90,150,150,150,20.0.1,12.000\n",   # broken float
        b"D,1000,1,100,100,150,150,150,90,90,150,150,150,200.000,\n",  # empty value
        b"D,1000,1,100,100,150,150,150,90,90,150,150,150,200.000,1x\n",  # broken voltage
        b"D,-5,1,100,100,150,150,150,90,90,150,150,150,200.000,12.000\n",    # negative timestamp
        b"D,1000,2,100,100,150,150,150,90,90,150,150,150,200.000,12.000\n",  # pid_step not 0/1
        b"D,1000,-1,100,100,150,150,150,90,90,150,150,150,200.000,12.000\n", # pid_step not 0/1
        b"L,collect\n",                                                 # log line too short
    ]
    events, p = parse(PRIME + b"".join(lines))
    assert events == []
    assert p.stats.bad_lines == len(lines)


def test_lines_of_another_length_are_bad_lines():
    # Older formats would put values into the wrong fields if read by position:
    # the one-motor line, the two-motor line without pid_step, the one without voltage.
    events, p = parse(PRIME
                      + b"D,1000,100,100,150,150,150,200.000\n"                           # 8 fields
                      + b"D,1000,100,100,150,150,150,90,90,150,150,150,200.000\n"         # 13 fields
                      + b"D,1000,1,100,100,150,150,150,90,90,150,150,150,200.000\n"         # 14 fields
                      + b"D,1000,1,100,100,150,150,150,90,90,150,150,150,200.000,12.000,42\n")   # 16 fields
    assert events == []
    assert p.stats.bad_lines == 4


def test_motor_fields_are_not_mixed_up():
    events, p = parse(PRIME + b"D,5234567,0,7305,73,150,152,149,7290,72,120,155,147,301.250,12.060\n")
    assert samples(events) == [Sample(5234567, False,
                                      MotorReading(7305, 73, 150, 152, 149),
                                      MotorReading(7290, 72, 120, 155, 147),
                                      301.25, 12.06)]
    assert p.stats.bad_lines == 0


def test_random_bytes_never_raise():
    rng = random.Random(7)
    p = TelemetryParser()
    for _ in range(200):
        chunk = bytes(rng.choice(b"D,L0123456789.-\n\r\xff") for _ in range(rng.randint(1, 500)))
        p.feed(chunk)
    assert p.stats.lines > 0


# --- Lost lines ------------------------------------------------------------

def test_lines_alternate_pid_step():
    events, p = parse(PRIME + b"".join(windows(3)))
    got = samples(events)
    assert [s.pid_step for s in got] == [True, False] * 3
    # A repeat line carries the same motor fields as the line before it.
    assert got[1].m1 == got[0].m1 and got[1].m2 == got[0].m2
    assert p.stats.dropped == 0


def test_fast_lines_with_a_rare_flag_are_not_a_loss():
    # A line every 6 ms, the flag on the first line after each 100 ms window.
    delta = ticks_per_window(150)
    lines, count, next_window = [], 0, PID_PERIOD_US
    for t in range(6_000, 1_000_000, 6_000):
        fresh = t >= next_window
        if fresh:
            next_window += PID_PERIOD_US
            count += delta
        lines.append(d(1_000_000 + t, count, delta if count else 0, pid=int(fresh)))
    events, p = parse(PRIME + b"".join(lines))
    got = samples(events)
    assert len(got) == len(lines)
    assert sum(s.pid_step for s in got) == 9
    assert p.stats.dropped == 0


def test_lost_fresh_lines_are_one_loss():
    w = windows(10)
    events, p = parse(PRIME + b"".join(w[:8] + w[12:]))
    assert [s.dropped_before for s in samples(events)] == [0] * 8 + [1] + [0] * 7
    assert p.stats.dropped == 1


def test_lost_repeat_line_is_not_counted():
    w = windows(3)
    events, _ = parse(PRIME + w[0] + w[1] + w[2] + w[4] + w[5])
    assert [s.dropped_before for s in samples(events)] == [0] * 5


def test_one_lost_fresh_line_is_seen_by_count_alone():
    # Repeat, (fresh lost), repeat: the second repeat's count is the lost
    # window's, not the previous line's.
    events, p = parse(PRIME
                      + d(1_000_000, 1000, 73, pid=0)
                      + d(1_050_000, 1073, 73, pid=0))
    assert [s.dropped_before for s in samples(events)] == [0, 1]


def test_changing_speed_and_timer_jitter_are_not_a_loss():
    # Speeding up from a stop to full speed and back, lines a bit off 50 ms.
    rng = random.Random(3)
    lines, ts, count, delta, act = [], 1_000_000, 0, 0, 0
    for rpm in [0, 5, 12, 19] + list(range(25, 301, 5)) + list(range(300, 20, -7)) + [15, 3, 0]:
        dt_repeat = LINE_PERIOD_US + rng.randint(-500, 500)
        dt_fresh = LINE_PERIOD_US + rng.randint(-500, 500)
        ts += dt_repeat
        lines.append(d(ts, count, delta, act=act, pid=0))   # the previous window again
        ts += dt_fresh
        delta = ticks_per_window(rpm)
        count += delta
        act = delta * US_IN_MINUTE // (dt_repeat + dt_fresh) // ENCODER_ROTATE_TICKS
        lines.append(d(ts, count, delta, act=act, pid=1))
    events, p = parse(PRIME + b"".join(lines))
    assert len(samples(events)) == len(lines)
    assert p.stats.dropped == 0


def test_time_gap_with_both_motors_stopped_is_not_a_loss():
    events, p = parse(PRIME
                      + d(1_000_000, 500, 0, set_rpm=0, reg=0, act=0, pid=1)
                      + d(1_150_000, 500, 0, set_rpm=0, reg=0, act=0, pid=0))
    assert [s.dropped_before for s in samples(events)] == [0, 0]


def test_count_jump_of_one_motor_reveals_loss():
    # Motor 2's count moved in a line that should only repeat the window.
    events, p = parse(PRIME
                      + d(1_000_000, 1000, 73, m2=(2000, 50, 100, 100, 102), pid=1)
                      + d(1_050_000, 1000, 73, m2=(2100, 50, 100, 100, 102), pid=0))
    assert [s.dropped_before for s in samples(events)] == [0, 1]


def test_new_target_is_not_a_loss():
    # MotorController::set() keeps the window, so the count still adds up.
    events, p = parse(PRIME
                      + d(1_000_000, 1000, 73, set_rpm=150, act=150, pid=0)
                      + d(1_050_000, 1060, 60, set_rpm=250, act=123, pid=1))
    assert [s.dropped_before for s in samples(events)] == [0, 0]
    assert p.stats.dropped == 0


def test_count_moved_during_a_full_stop_is_not_a_loss():
    # The ticks between the last window and the stop never get a line.
    events, p = parse(PRIME + d(1_000_000, 1000, 73) + b"L,motors,stop\nL,motors,run\n"
                      + d(9_000_000, 1031, 0, pid=0) + d(9_050_000, 1104, 73, pid=1)
                      + d(9_100_000, 1300, 73, pid=1))
    # Only the first line after the stop is let through unchecked.
    assert [s.dropped_before for s in samples(events)] == [0, 0, 0, 1]
    assert p.stats.resets == 0


def test_board_reset_while_stopped_is_a_reset():
    events, p = parse(PRIME + d(9_000_000, 1000, 73) + b"L,motors,stop\nL,collect,start_core1\n"
                      + d(300_000, 0, 0, pid=0))
    assert p.stats.resets == 1


# --- Resets and rollover ---------------------------------------------------

def test_timestamp_going_back_starts_a_new_session():
    events, p = parse(PRIME + b"".join(windows(3, ts=50_000_000, count=9000))
                      + b"".join(windows(2, ts=300_000, count=0)))
    kinds = [type(e).__name__ for e in events]
    assert kinds == ["Sample"] * 6 + ["SessionReset"] + ["Sample"] * 4
    after = samples(events)[6:]
    assert all(s.dropped_before == 0 for s in after)
    assert p.stats.resets == 1


def test_boot_log_lines_reset_once():
    boot = b"L,ina226_,ok\r\nL,collect,start_core1\n"
    events, p = parse(PRIME + b"".join(windows(3, ts=50_000_000)) + boot
                      + b"".join(windows(2, ts=300_000)))
    resets = [e for e in events if isinstance(e, SessionReset)]
    assert resets == [SessionReset("boot")]
    assert p.stats.resets == 1
    # The reset comes before the boot line that revealed it.
    i = events.index(resets[0])
    assert events[i + 1] == LogEvent("collect", "start_core1")


def test_boot_log_line_before_any_sample_is_not_a_reset():
    events, p = parse(PRIME + b"L,collect,start_core1\n" + b"".join(windows(2)))
    assert p.stats.resets == 0


def test_32bit_timestamp_rollover_is_unwrapped():
    step = LINE_PERIOD_US
    before = WRAP_32 - step // 2
    after = before + step - WRAP_32
    events, p = parse(PRIME + d(before - step, 1000, 146, act=300, pid=1)
                      + d(before, 1000, 146, act=300, pid=0)
                      + d(after, 1146, 146, act=300, pid=1))
    got = samples(events)
    assert not any(isinstance(e, SessionReset) for e in events)
    assert p.stats.wraps == 1
    assert got[2].ts_us == before + step
    assert [s.dropped_before for s in got] == [0, 0, 0]


def test_64bit_timestamp_past_2_32_then_small_is_a_reset():
    # esp_timer_get_time() is int64: after ~71.6 min values exceed 2^32 and a
    # small value afterwards can only mean a reboot.
    events, p = parse(PRIME + d(WRAP_32 + 100_000, 1000, 100) + d(200_000, 100, 100))
    assert p.stats.resets == 1
    assert p.stats.wraps == 0


def test_big_step_back_near_2_32_is_a_reset_not_a_wrap():
    events, p = parse(PRIME + d(WRAP_32 - 500_000, 1000, 100) + d(5_000_000, 100, 100))
    assert p.stats.resets == 1
    assert p.stats.wraps == 0


# --- Non-finite values -----------------------------------------------------

def test_nan_and_inf_current_become_nan():
    lines = [d(1_000_000 + i * LINE_PERIOD_US, 100 * (i + 1), 100, cur=c)
             for i, c in enumerate(["nan", "-nan", "inf", "12.500"])]
    events, p = parse(PRIME + b"".join(lines))
    got = samples(events)
    assert len(got) == 4
    assert all(math.isnan(s.current_ma) for s in got[:3])
    assert got[3].current_ma == 12.5
    assert p.stats.non_finite == 3
    assert p.stats.bad_lines == 0


def test_nan_voltage_does_not_touch_the_current():
    events, p = parse(PRIME + d(1_000_000, 100, 100, bat="nan"))
    s, = samples(events)
    assert math.isnan(s.battery_v) and s.current_ma == 200.0
    assert p.stats.non_finite == 1
