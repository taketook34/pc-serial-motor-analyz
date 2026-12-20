"""Storage of every sample, independent of what the plots show.

    cells     2D array rows x cols, one sample per cell
    averages  1D array, one entry per column of cells

Both are pandas DataFrames of float64 filled with NaN at the start, so an empty
cell is NaN in every field.

cells is indexed by (row, col): cells.loc[(r, c)] is one cell, cells.loc[r]
is one row. Samples fill it left to right, row after row. When the last cell
is taken, writing starts over at (0, 0) on top of the old data, and `wraps`
goes up by one.

averages is indexed by col: averages.loc[c] is the average of cells column c.
It is written the moment that column fills up on the current pass, i.e. when
its cell in the last row is taken, so averages stays empty until writing
reaches the last row. After a wrap the averages of the finished pass stay in
place until the new pass fills their columns again. history() gives the
averages in the order they appeared.

If csv_dir is given, every time the last cell is taken the whole averages
array is saved to a file of its own in that directory, pass_0001.csv,
pass_0002.csv, ..., one line per element (SAVED_FIELDS), and the next pass
starts. The directory is created when the first pass is saved.
"""

from __future__ import annotations

import os
from typing import Optional

import numpy as np
import pandas as pd

from serial_protocol import SAMPLE_FIELDS, Sample

# A cell: the D line fields, plus the session it came from (ts_us and count
# restart with every session, so without it cells of two sessions look alike).
CELL_FIELDS = ("session",) + SAMPLE_FIELDS

# The cell fields that get averaged.
AVERAGED_FIELDS = ("current_ma", "m1_actual_rpm", "m1_reg_rpm", "m2_actual_rpm", "m2_reg_rpm")

# An average: its number in order of appearance (1, 2, ... across wraps) and
# the means of one column. A nan current is skipped, not averaged in.
AVERAGE_FIELDS = ("seq",) + AVERAGED_FIELDS

# A line of the CSV file: the pass the averages came from (1, 2, ...), the
# column they belong to, and the average itself. actual_rpm is a copy of
# m1_actual_rpm under its name from the one-motor days:
# motor-data-analyz/power-data-regression.py reads it.
SAVED_FIELDS = ("pass", "col") + AVERAGE_FIELDS + ("actual_rpm",)


class TelemetryStore:
    def __init__(self, rows: int, cols: int, csv_dir: Optional[str] = None) -> None:
        if rows < 1 or cols < 1:
            raise ValueError(f"store size must be at least 1x1, got {rows}x{cols}")
        self.rows = rows
        self.cols = cols
        self.csv_dir = csv_dir
        self.last_saved: Optional[str] = None   # the CSV file of the last pass

        index = pd.MultiIndex.from_product([range(rows), range(cols)], names=["row", "col"])
        self.cells = pd.DataFrame(np.nan, index=index, columns=list(CELL_FIELDS))
        self.averages = pd.DataFrame(np.nan, index=pd.RangeIndex(cols, name="col"),
                                     columns=list(AVERAGE_FIELDS))

        self.row = 0            # the cell the next sample goes to
        self.col = 0
        self.stored = 0         # samples stored, overwritten ones included
        self.averaged = 0       # averages made, overwritten ones included
        self.wraps = 0          # times the array filled up and started over

    def add(self, s: Sample, session: int) -> bool:
        """Stores a sample. True if it gave a new average of its column."""
        self.cells.iloc[self.row * self.cols + self.col] = (session, *s.values())
        self.stored += 1

        # On every pass a column is full once its last row is taken.
        new_average = self.row == self.rows - 1
        if new_average:
            self._average_col(self.col)

        self.col += 1
        if self.col == self.cols:
            self.col = 0
            self.row += 1
            if self.row == self.rows:
                self.row = 0
                self.wraps += 1
                self._save_averages()
        return new_average

    def history(self) -> pd.DataFrame:
        """The averages made so far, oldest first."""
        return self.averages.dropna(subset=["seq"]).sort_values("seq")

    def _average_col(self, c: int) -> None:
        cells = self.cells.iloc[c::self.cols]
        means = cells[list(AVERAGED_FIELDS)].mean()
        self.averaged += 1
        self.averages.iloc[c] = (self.averaged, *means)

    def _save_averages(self) -> None:
        """Saves the averages of the pass just finished to a CSV file of its own."""
        if self.csv_dir is None:
            return
        out = self.averages.astype({"seq": "int64"}).reset_index()
        out.insert(0, "pass", self.wraps)
        out["actual_rpm"] = out["m1_actual_rpm"]
        os.makedirs(self.csv_dir, exist_ok=True)
        path = os.path.join(self.csv_dir, f"pass_{self.wraps:04d}.csv")
        out[list(SAVED_FIELDS)].to_csv(path, index=False)
        self.last_saved = path
