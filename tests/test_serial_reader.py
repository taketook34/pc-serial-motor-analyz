import csv
import time

from serial_protocol import MotorReading, Sample, SessionReset, TelemetryParser
from serial_reader import CsvRecorder, DemoByteSource, TelemetryReader


class FakeClock:
    """Advances a fixed step on every call, so the demo runs faster than real time."""

    def __init__(self, step=0.05):
        self.t = 0.0
        self.step = step

    def __call__(self):
        self.t += self.step
        return self.t


def run_demo(source_cls, seconds):
    clock = FakeClock()
    src = source_cls(seed=11, clock=clock, sleep=lambda s: None)
    src.open()
    parser = TelemetryParser()
    events = []
    while clock.t < seconds:
        events += parser.feed(src.read())
    return events, parser.stats


def test_demo_goes_through_the_parser_with_all_defects():
    events, stats = run_demo(DemoByteSource, 200)
    assert stats.samples > 1000
    assert stats.bad_lines > 0
    assert stats.unknown_lines > 0
    assert stats.non_finite > 0
    assert stats.dropped > 0
    assert stats.resets >= 2
    assert any(isinstance(e, SessionReset) for e in events)


class CleanDemo(DemoByteSource):
    DROP_P = BURST_P = NAN_P = NOISE_P = 0.0
    REBOOT_PERIOD_S = 1e9


def test_clean_demo_stream_has_no_false_losses():
    # Every setRpm level of both motors, from stopped to 300 rpm.
    events, stats = run_demo(CleanDemo, 120)
    assert stats.samples > 1100
    assert stats.dropped == 0
    assert stats.bad_lines == 0
    assert stats.unknown_lines == 0
    assert stats.resets == 0


def test_demo_motors_follow_their_own_targets():
    events, _ = run_demo(CleanDemo, 120)
    got = [e for e in events if isinstance(e, Sample)]
    assert {s.m1.set_rpm for s in got} == set(CleanDemo.SET_LEVELS[0])
    assert {s.m2.set_rpm for s in got} == set(CleanDemo.SET_LEVELS[1])
    assert any(s.m1.set_rpm != s.m2.set_rpm for s in got)


def test_reader_thread_collects_and_stops():
    reader = TelemetryReader(DemoByteSource(seed=1, clock=FakeClock(), sleep=lambda s: None))
    reader.start()
    time.sleep(0.3)
    reader.stop()
    assert not reader.is_alive()
    assert reader.error is None
    assert reader.bytes_read > 0
    assert any(isinstance(e, Sample) for e in reader.drain())
    assert reader.drain() == []
    assert reader.stats().samples > 0


class FailingSource:
    def open(self):
        raise OSError("could not open port /dev/ttyACM9")

    def close(self):
        pass

    def describe(self):
        return "failing"


def test_reader_keeps_the_error_instead_of_raising():
    reader = TelemetryReader(FailingSource())
    reader.start()
    reader.join(1.0)
    assert not reader.is_alive()
    assert reader.error == "OSError: could not open port /dev/ttyACM9"
    assert reader.connected is False


def test_reader_counts_events_the_consumer_did_not_take():
    reader = TelemetryReader(DemoByteSource(seed=2, clock=FakeClock(), sleep=lambda s: None),
                             max_events=10)
    reader.start()
    time.sleep(0.3)
    reader.stop()
    assert len(reader.drain()) == 10
    assert reader.overflowed > 0


def sample(ts_us, current=200.5, pid_step=True, battery=12.06):
    return Sample(ts_us, pid_step, MotorReading(100, 100, 150, 160, 148),
                  MotorReading(70, 70, 100, 110, 99), current, battery)


def test_csv_recorder_columns(tmp_path):
    rec = CsvRecorder(str(tmp_path))
    rec.write([sample(1_000_000), sample(1_006_000, float("nan"), pid_step=False),
               sample(1_012_000, battery=float("nan"))])
    rec.close()
    path, = tmp_path.glob("plot_*.csv")
    assert path.read_text().splitlines() == [
        "t_s,pid_step,current_ma,m1_set_rpm,m1_reg_rpm,m1_actual_rpm,m2_set_rpm,m2_reg_rpm,m2_actual_rpm,battery_v",
        "0.000000,1,200.5,150,160,148,100,110,99,12.06",
        "0.006000,0,,150,160,148,100,110,99,12.06",
        "0.012000,1,200.5,150,160,148,100,110,99,",
    ]


def test_csv_recorder_rotate_starts_a_new_file(tmp_path):
    rec = CsvRecorder(str(tmp_path / "logs"))
    assert rec.rotate() is None                     # nothing yet: no empty file
    rec.write([sample(1_000_000), sample(2_000_000)])
    first = rec.path
    assert rec.rotate() == first
    assert rec.path is None and rec.rotate() is None
    rec.write([sample(3_000_000)])                  # within the same second as the first
    second = rec.path
    rec.close()

    assert first != second
    with open(first) as a, open(second) as b:
        assert [r["t_s"] for r in csv.DictReader(a)] == ["0.000000", "1.000000"]
        # The time goes on, as on the plots.
        assert [r["t_s"] for r in csv.DictReader(b)] == ["2.000000"]


def test_csv_recorder_new_file_after_reset_and_reconnect(tmp_path):
    rec = CsvRecorder(str(tmp_path))
    paths = []
    rec.write([sample(9_000_000)])
    paths.append(rec.path)
    rec.write([SessionReset("boot"), sample(300_000)])
    paths.append(rec.path)
    rec.new_session()
    rec.write([sample(5_000_000)])
    paths.append(rec.path)
    rec.close()
    rec.write([sample(6_000_000)])                  # a late reader must not reopen it

    assert len(set(paths)) == 3 == len(list(tmp_path.iterdir()))
    for path in paths:
        with open(path) as f:
            assert [r["t_s"] for r in csv.DictReader(f)] == ["0.000000"]
