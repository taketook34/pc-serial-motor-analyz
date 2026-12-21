# pc-serial-read

A desktop program that reads two-motor telemetry from the ESP32-S3 serial
port (`esp-fw` firmware) and plots it in real time. It also averages the data
and saves the averages to CSV for later analysis.

The program only reads from the port; it never writes to it.

## Installation

Requires Python 3.10 (the version it was tested with).

```bash
python3 -m venv env
source env/bin/activate
pip install -r requirements.txt
```

Dependencies (`requirements.txt`): pyserial, numpy, pandas, pyqtgraph,
PySide6-Essentials (Qt for the window), pytest (for the tests).

On Linux, to read `/dev/ttyACM0` without sudo your user must be in the
`dialout` group:

```bash
sudo usermod -aG dialout $USER   # then log out and back in
```

## Running

```bash
python3 main.py                    # /dev/ttyACM0, 921600 baud
python3 main.py --demo             # generated data, no board needed
python3 main.py --list-ports       # list available ports
python3 main.py --port /dev/ttyUSB0
python3 main.py -c 5               # exit after saving 5 averages files
```

All options:

| Option | What it does |
|--------|--------------|
| `--port PORT` | Serial port (default `/dev/ttyACM0`) |
| `--baud N` | Baud rate (default 921600, same as the firmware) |
| `--no-dtr` | Do not raise DTR/RTS when opening the port, so the board does not reset |
| `--list-ports` | List ports and exit |
| `--demo` | Generated data instead of the port |
| `--raw` | Echo the raw bytes from the port to the terminal |
| `--record FILE` | Write every sample to a CSV file |
| `--averages DIR` | Folder for the averages files (default `logs/averages_<date>_<time>`) |
| `-c K`, `--count K` | Close the program after saving K averages files |
| `--window S` | Width of the plot time window in seconds (default 30) |

You can quit by closing the window or with `Ctrl+C` in the terminal: either
way the files are saved properly.

## What is on screen

The interface is in Russian. Four plots, top to bottom:

1. **Current** — total current of both motors (the board has one sensor), mA.
2. **Motor 1** — target, regulated (PID output) and actual speed.
3. **Motor 2** — the same for the second motor.
4. **Average current** — one point per filled row of the averaging array
   (see below).

The first three plots share the time axis. Hover the mouse to see the values
at that point in the plot titles. Panning or zooming a plot by hand turns
auto-scroll off; turn it back on with the «Следить за новыми данными»
("Follow new data") checkbox. The «Переподключить» ("Reconnect") button
reopens the port and starts a new session.

The status bar at the bottom shows statistics. The main things to watch:

- `битых` (bad lines) growing fast — most likely the wrong baud rate.
- `неизвестных` (unknown lines) growing — a firmware with a different format
  is writing to the port.
- `пропущено` (dropped) — how many lines were lost on the way (they also show
  as gaps in the plots).
- `ресетов` (resets) — how many times the board rebooted. Each reset starts a
  new session.

## Saved files

Samples are collected into a 10×10 array (`STORE_ROWS`, `STORE_COLS` in
`main.py`). A line arrives about 20 times a second, so the array fills in
about 5 seconds. Every time the array is full, the averages of its columns are
written to a separate file, and writing starts over from cell [0, 0].

In the `--averages` folder (default `logs/averages_<date>_<time>/`):

| File | Written | Contents |
|------|---------|----------|
| `pass_0001.csv`, `pass_0002.csv`, … | Each time the array fills up | Column averages: `pass, col, seq, current_ma, m1_actual_rpm, m1_reg_rpm, m2_actual_rpm, m2_reg_rpm, actual_rpm` |
| `plot_session.csv` | On exit | Everything shown on the plots for the current session: `t_s, pid_step, current_ma, m1_set_rpm, m1_reg_rpm, m1_actual_rpm, m2_…` |
| `plot_averages.csv` | On exit | Points of the average current plot |

In `pass_*.csv` the `actual_rpm` column is a copy of `m1_actual_rpm`. It keeps
its old name because the analysis scripts (`motor-data-analyz`) read it.

With `--record FILE`, every sample is written as well: `session, ts_us,
pid_step, m1_count, m1_delta, m1_set_rpm, m1_reg_rpm, m1_actual_rpm, m2_…,
current_ma, dropped_before`.

The `logs/` folder is not tracked by git.

## Data format from the board

The firmware sends lines separated by `\n`, fields separated by commas. The
program accepts only `D` lines with exactly 14 fields; everything else is
counted and skipped.

```
D,5234567,1,7305,73,150,152,149,7290,72,150,155,147,301.250
```

```
D, timestampUs, pid_step,
   m1_count, m1_delta, m1_setRpm, m1_regRpm, m1_actualRpm,
   m2_count, m2_delta, m2_setRpm, m2_regRpm, m2_actualRpm,
   currentmA
```

- A line arrives every 50 ms; the encoder window and PID step run every 100 ms.
- `pid_step` = 1: the speeds are fresh; 0: the speeds repeat the previous
  line, only the current is fresh. That is why the speed curves are drawn only
  from `pid_step` = 1 lines, while the current is drawn from all of them.
- `currentmA` — total current of both motors, an instantaneous reading at the
  moment of the line.

`L,...` lines are service messages. `L,model,start_core1` means the board has
booted; the program uses it to detect a reset.

## Project files

| File | Contents |
|------|----------|
| `main.py` | Window, plots, command-line options |
| `serial_protocol.py` | Parses the byte stream into events: sample, log, reset. Detects lost lines. Does not touch the port, so it is easy to test |
| `serial_reader.py` | Reads the port in a background thread, demo generator, CSV writer (`--record`) |
| `telemetry_store.py` | Averaging array and saving `pass_*.csv` |
| `tests/` | pytest tests |

## Tests

```bash
pytest
```

No board is needed for the tests.
