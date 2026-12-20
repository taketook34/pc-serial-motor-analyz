import math

import pandas as pd
import pytest

from serial_protocol import MotorReading, Sample
from telemetry_store import SAVED_FIELDS, TelemetryStore


def sample(i, current=None):
    """A sample whose fields all derive from i, so every cell is recognizable."""
    return Sample(ts_us=1000 * i, pid_step=i % 2 == 0,
                  m1=MotorReading(count=100 * i, delta=100, set_rpm=150, reg_rpm=i, actual_rpm=2 * i),
                  m2=MotorReading(count=50 * i, delta=50, set_rpm=100, reg_rpm=3 * i, actual_rpm=4 * i),
                  current_ma=float(10 * i) if current is None else current)


def test_starts_filled_with_nan():
    store = TelemetryStore(3, 4)
    assert store.cells.shape == (12, 15)
    assert store.cells.isna().all().all()
    assert store.averages.shape == (4, 6)
    assert store.averages.isna().all().all()
    assert store.history().empty


def test_fills_row_after_row():
    store = TelemetryStore(3, 4)
    for i in range(6):
        store.add(sample(i), session=1)

    assert store.cells.loc[(0, 0), "ts_us"] == 0
    assert store.cells.loc[(0, 3), "ts_us"] == 3000
    assert store.cells.loc[(1, 0), "ts_us"] == 4000
    assert store.cells.loc[(1, 1), "ts_us"] == 5000
    assert store.cells.loc[(1, 1), "session"] == 1
    assert store.cells.loc[(1, 2)].isna().all()
    assert (store.row, store.col) == (1, 2)
    assert store.stored == 6


def test_full_column_gives_its_average():
    store = TelemetryStore(3, 4)
    completed = [store.add(sample(i), session=1) for i in range(9)]
    assert completed == [False] * 8 + [True]      # nothing until the last row

    avg = store.averages.loc[0]
    assert avg["seq"] == 1
    assert avg["current_ma"] == pytest.approx((0 + 40 + 80) / 3)
    assert avg["m1_actual_rpm"] == pytest.approx((0 + 8 + 16) / 3)
    assert avg["m1_reg_rpm"] == pytest.approx((0 + 4 + 8) / 3)
    assert avg["m2_actual_rpm"] == pytest.approx((0 + 16 + 32) / 3)
    assert avg["m2_reg_rpm"] == pytest.approx((0 + 12 + 24) / 3)
    assert store.averages.loc[1].isna().all()


def test_last_row_gives_an_average_per_sample():
    store = TelemetryStore(3, 4)
    completed = [store.add(sample(i), session=1) for i in range(12)]
    assert completed == [False] * 8 + [True] * 4
    assert store.averages["seq"].tolist() == [1, 2, 3, 4]


def test_nan_current_is_left_out_of_the_average():
    store = TelemetryStore(3, 1)
    store.add(sample(1), session=1)
    store.add(sample(2, current=math.nan), session=1)
    store.add(sample(3), session=1)
    assert store.averages.loc[0, "current_ma"] == pytest.approx(20.0)


def test_wraps_to_the_first_cell_over_old_data():
    store = TelemetryStore(2, 2)
    for i in range(4):
        store.add(sample(i), session=1)
    assert store.wraps == 1
    assert (store.row, store.col) == (0, 0)

    store.add(sample(100), session=2)
    assert store.cells.loc[(0, 0), "ts_us"] == 100_000
    assert store.cells.loc[(0, 0), "session"] == 2
    assert store.cells.loc[(0, 1), "ts_us"] == 1000          # old data until overwritten
    assert store.wraps == 1


def test_after_a_wrap_averages_wait_for_the_column_to_fill_again():
    store = TelemetryStore(2, 2)
    for i in range(4):
        store.add(sample(i), session=1)

    assert not store.add(sample(100), session=2)
    assert not store.add(sample(101), session=2)
    assert store.averages.loc[0, "seq"] == 1                # old pass kept until then
    assert store.averages.loc[0, "current_ma"] == pytest.approx((0 + 20) / 2)

    assert store.add(sample(102), session=2)
    assert store.averages.loc[0, "seq"] == 3
    assert store.averages.loc[0, "current_ma"] == pytest.approx((1000 + 1020) / 2)  # new cells only
    assert store.averages.loc[1, "seq"] == 2                # other column untouched

    assert store.add(sample(103), session=2)
    assert store.averages.loc[1, "seq"] == 4
    assert store.averages.loc[1, "current_ma"] == pytest.approx((1010 + 1030) / 2)


def test_history_is_in_order_of_appearance():
    store = TelemetryStore(2, 2)
    for i in range(7):
        store.add(sample(i), session=1)
    h = store.history()
    assert h["seq"].tolist() == [2, 3]
    assert h.index.tolist() == [1, 0]
    assert h["current_ma"].tolist() == [20.0, 50.0]
    assert store.wraps == 1


def test_full_array_saves_its_averages_to_csv(tmp_path):
    folder = tmp_path / "logs" / "averages"
    store = TelemetryStore(2, 2, csv_dir=str(folder))
    for i in range(3):
        store.add(sample(i), session=1)
    assert not folder.exists()                              # nothing until the last cell
    assert store.last_saved is None

    store.add(sample(3), session=1)
    assert store.last_saved == str(folder / "pass_0001.csv")
    saved = pd.read_csv(folder / "pass_0001.csv")
    assert saved.columns.tolist() == list(SAVED_FIELDS)
    assert saved["pass"].tolist() == [1, 1]
    assert saved["col"].tolist() == [0, 1]
    assert saved["seq"].tolist() == [1, 2]
    assert saved["current_ma"].tolist() == pytest.approx([10.0, 20.0])
    assert saved["m1_actual_rpm"].tolist() == pytest.approx([2.0, 4.0])
    assert saved["m1_reg_rpm"].tolist() == pytest.approx([1.0, 2.0])
    assert saved["m2_actual_rpm"].tolist() == pytest.approx([4.0, 8.0])
    assert saved["m2_reg_rpm"].tolist() == pytest.approx([3.0, 6.0])
    # The old name, kept for motor-data-analyz/power-data-regression.py.
    assert saved["actual_rpm"].tolist() == saved["m1_actual_rpm"].tolist()


def test_every_pass_goes_to_its_own_csv(tmp_path):
    store = TelemetryStore(2, 2, csv_dir=str(tmp_path))
    for i in range(10):
        store.add(sample(i), session=1)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["pass_0001.csv", "pass_0002.csv"]

    first = pd.read_csv(tmp_path / "pass_0001.csv")
    assert first["seq"].tolist() == [1, 2]
    assert first["current_ma"].tolist() == pytest.approx([10.0, 20.0])

    second = pd.read_csv(tmp_path / "pass_0002.csv")
    assert second["pass"].tolist() == [2, 2]
    assert second["col"].tolist() == [0, 1]
    assert second["seq"].tolist() == [3, 4]
    assert second["current_ma"].tolist() == pytest.approx([50.0, 60.0])


def test_rejects_empty_size():
    with pytest.raises(ValueError):
        TelemetryStore(0, 10)
