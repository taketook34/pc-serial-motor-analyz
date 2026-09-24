import math
import random

from serial_protocol import (
    ENCODER_ROTATE_TICKS,
    US_IN_MINUTE,
    WRAP_32,
    LogEvent,
    Sample,
    SessionReset,
    TelemetryParser,
)

# Whatever arrives first is thrown away as a cut line.
PRIME = b"5,150,151,150,212.407\n"


def d(ts, count, delta, set_rpm=150, reg=150, act=150, cur="200.000"):
    return f"D,{ts},{count},{delta},{set_rpm},{reg},{act},{cur}\n".encode()


def window_us(rpm):
    return round(100 * US_IN_MINUTE / (ENCODER_ROTATE_TICKS * rpm))


def windows(n, rpm=150, ts=1_000_000, count=0, set_rpm=150):
    """n consecutive 100-tick windows at a constant speed, computed like the firmware does."""
    dt = window_us(rpm)
    act = 100 * US_IN_MINUTE // dt // ENCODER_ROTATE_TICKS
    lines = []
    for _ in range(n):
        ts += dt
        count += 100
        lines.append(d(ts, count, 100, set_rpm, set_rpm, act))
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
    stream = (PRIME + b"".join(windows(5)) + b"L,model,start_core1\n"
              + b"\xff\xfe junk\n" + b"X,diag,1\n" + b"".join(windows(3, ts=2_000_000, count=500)))

    whole_events, whole = parse(stream)

    split = TelemetryParser()
    split_events = []
    for i in range(len(stream)):
        split_events += split.feed(stream[i:i + 1])

    assert split_events == whole_events
    assert split.stats == whole.stats
    assert len(samples(split_events)) == 8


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
        b"D,1000,100,100\n",                            # too few fields
        b"D,10a0,100,100,150,150,150,200.000\n",        # broken integer
        b"D,1_000,100,100,150,150,150,200.000\n",       # int() would accept this
        b"D,1000,100,100,150,150,150,20.0.1\n",         # broken float
        b"D,1000,100,100,150,150,150,\n",               # empty value
        b"D,-5,100,100,150,150,150,200.000\n",          # negative timestamp
        b"L,report\n",                                  # log line too short
    ]
    events, p = parse(PRIME + b"".join(lines))
    assert events == []
    assert p.stats.bad_lines == len(lines)


def test_extra_trailing_fields_are_allowed():
    events, p = parse(PRIME + b"D,1000,100,100,150,150,150,200.000,42,future\n")
    assert samples(events) == [Sample(1000, 100, 100, 150, 150, 150, 200.0)]
    assert p.stats.bad_lines == 0


def test_random_bytes_never_raise():
    rng = random.Random(7)
    p = TelemetryParser()
    for _ in range(200):
        chunk = bytes(rng.choice(b"D,L0123456789.-\n\r\xff") for _ in range(rng.randint(1, 500)))
        p.feed(chunk)
    assert p.stats.lines > 0


# --- Lost lines ------------------------------------------------------------

def test_timestamp_gap_counts_lost_lines():
    w = windows(10)
    events, p = parse(PRIME + b"".join(w[:4] + w[6:]))
    got = samples(events)
    assert [s.dropped_before for s in got] == [0, 0, 0, 0, 2, 0, 0, 0]
    assert p.stats.dropped == 2


def test_changing_window_length_is_not_a_loss():
    # Speeding up from a crawl (timed-out windows) to full speed and back.
    lines, ts, count = [], 1_000_000, 0
    for rpm in [0, 5, 12, 19] + list(range(25, 301, 5)) + list(range(300, 20, -7)) + [15, 3, 0]:
        ticks_per_s = rpm * ENCODER_ROTATE_TICKS / 60
        if ticks_per_s >= 100:
            dt, delta = window_us(rpm), 100
        else:
            dt, delta = 1_000_000, int(ticks_per_s)
        ts += dt
        count += delta
        act = delta * US_IN_MINUTE // dt // ENCODER_ROTATE_TICKS
        lines.append(d(ts, count, delta, act=act))
    events, p = parse(PRIME + b"".join(lines))
    assert len(samples(events)) == len(lines)
    assert p.stats.dropped == 0


def test_count_jump_reveals_loss_the_time_step_hides():
    # A short window got lost right before a timed-out one: the time step
    # (68 ms + 1 s) still looks like one window, the count does not add up.
    fast = window_us(300)
    events, p = parse(PRIME
                      + d(1_000_000, 1000, 100, act=300)
                      # lost: d(1_000_000 + fast, 1100, 100, act=300)
                      + d(1_000_000 + fast + 1_000_000, 1110, 10, act=2))
    assert [s.dropped_before for s in samples(events)] == [0, 1]


def test_new_target_is_not_a_loss():
    # MotorController::set() moves the window baseline: count and time jump.
    events, p = parse(PRIME
                      + d(1_000_000, 1000, 100, set_rpm=150, act=150)
                      + d(1_900_000, 1250, 100, set_rpm=250, act=240))
    assert [s.dropped_before for s in samples(events)] == [0, 0]
    assert p.stats.dropped == 0


# --- Resets and rollover ---------------------------------------------------

def test_timestamp_going_back_starts_a_new_session():
    events, p = parse(PRIME + b"".join(windows(3, ts=50_000_000, count=9000))
                      + b"".join(windows(2, ts=300_000, count=0)))
    kinds = [type(e).__name__ for e in events]
    assert kinds == ["Sample"] * 3 + ["SessionReset", "Sample", "Sample"]
    after = samples(events)[3:]
    assert all(s.dropped_before == 0 for s in after)
    assert p.stats.resets == 1


def test_boot_log_lines_reset_once():
    boot = b"L,ina226_,ok\r\nL,report,start_core0\nL,model,start_core1\n"
    events, p = parse(PRIME + b"".join(windows(3, ts=50_000_000)) + boot
                      + b"".join(windows(2, ts=300_000)))
    resets = [e for e in events if isinstance(e, SessionReset)]
    assert resets == [SessionReset("boot")]
    assert p.stats.resets == 1
    # The reset comes before the boot line that revealed it.
    i = events.index(resets[0])
    assert events[i + 1] == LogEvent("report", "start_core0")


def test_boot_log_line_before_any_sample_is_not_a_reset():
    events, p = parse(PRIME + b"L,report,start_core0\n" + b"".join(windows(2)))
    assert p.stats.resets == 0


def test_32bit_timestamp_rollover_is_unwrapped():
    step = window_us(300)
    before = WRAP_32 - step // 2
    after = before + step - WRAP_32
    events, p = parse(PRIME + d(before - step, 1000, 100, act=300)
                      + d(before, 1100, 100, act=300)
                      + d(after, 1200, 100, act=300))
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
    lines = [d(1_000_000 + i * 136_986, 100 * (i + 1), 100, cur=c)
             for i, c in enumerate(["nan", "-nan", "inf", "12.500"])]
    events, p = parse(PRIME + b"".join(lines))
    got = samples(events)
    assert len(got) == 4
    assert all(math.isnan(s.current_ma) for s in got[:3])
    assert got[3].current_ma == 12.5
    assert p.stats.non_finite == 3
    assert p.stats.bad_lines == 0
