# pc-serial-read

A desktop program that reads two-motor telemetry from the ESP32-S3 serial
port (`esp-fw` firmware), plots it in real time and writes it to CSV files. It
also controls the robot: sets the speed and stops it, over MQTT.

Nothing is ever written to the serial port; commands go only through MQTT.

## Installation

Requires Python 3.10 (the version it was tested with).

```bash
python3 -m venv env
source env/bin/activate
pip install -r requirements.txt
```

Dependencies (`requirements.txt`): pyserial, numpy, paho-mqtt, pyqtgraph,
PySide6-Essentials (Qt for the window), pytest (for the tests).

On Linux, to read `/dev/ttyACM0` without sudo your user must be in the
`dialout` group:

```bash
sudo usermod -aG dialout $USER   # then log out and back in
```

Control needs an MQTT broker (for example mosquitto) that both this computer
and the robot can reach. The robot gets its address when it is flashed, see
the `esp-fw` README.

## Running

```bash
python3 main.py                    # /dev/ttyACM0, 921600 baud
python3 main.py --demo             # generated data, no board needed
python3 main.py --list-ports       # list available ports
python3 main.py --port /dev/ttyUSB0
python3 main.py --mqtt-host 192.168.0.10   # the broker is on another computer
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
| `--logs DIR` | Folder for the data files (default `logs/`) |
| `--mqtt-host HOST` | MQTT broker address (default `localhost`) |
| `--mqtt-port N` | MQTT broker port (default 1883) |
| `--window S` | Width of the plot time window in seconds (default 30) |

You can quit by closing the window or with `Ctrl+C` in the terminal: either
way the data file is closed properly.

## What is on screen

The interface is in Russian. Four plots, top to bottom:

1. **Current** — total current of both motors (the board has one sensor), mA.
2. **Battery voltage**, V.
3. **Motor 1** — target, regulated (PID output) and actual speed.
4. **Motor 2** — the same for the second motor.

The plots share the time axis. Hover the mouse to see the values
at that point in the plot titles. Panning or zooming a plot by hand turns
auto-scroll off; turn it back on with the «Следить за новыми данными»
("Follow new data") checkbox. The «Переподключить» ("Reconnect") button
reopens the port and starts a new session.

The second row of controls is for the robot and the files:

- «Скорость» field and «Задать скорость» ("Set speed", or Enter) — speed of
  both motors, 0..300 rpm. At 0 the motors stand still, the data goes on.
- «Остановить» ("Stop") — full stop: motors off, no data. Setting a speed
  starts the robot again.
- «Сохранить данные» ("Save data") — ends the current file and continues in a
  new one.

The command buttons work only while the broker is connected (green dot), and
are off in `--demo`. The dot says nothing about the robot itself: that it got
the command is seen from the `лог: L,cmd,…` text in the status bar.

The status bar at the bottom shows statistics. The main things to watch:

- `битых` (bad lines) growing fast — most likely the wrong baud rate.
- `неизвестных` (unknown lines) growing — a firmware with a different format
  is writing to the port.
- `пропущено` (dropped) — how many times a line with new motor values was lost
  (seen by the encoder count, shown as a gap in the plots). Lost lines with
  only sensor readings, or lost while the motors stand still, are not seen.
- `ресетов` (resets) — how many times the board rebooted. Each reset starts a
  new session.

## Saved files

Every sample is written as it arrives to `logs/plot_<date>_<time>.csv`:

`t_s, pid_step, current_ma, m1_set_rpm, m1_reg_rpm, m1_actual_rpm, m2_set_rpm,
m2_reg_rpm, m2_actual_rpm, battery_v`

- `t_s` — seconds from the start of the session, the same as on the plots. It
  goes on in the file started by «Сохранить данные».
- A new file also starts after a board reset or a reconnect.
- A file is created with its first sample, so there are no empty files.
- `current_ma` or `battery_v` is empty if the board sent `nan` for it.

The `pass_*.csv` averages read by the `motor-data-analyz` scripts are no longer
created.

The `logs/` folder is not tracked by git.

## Data format from the board

The firmware sends lines separated by `\n`, fields separated by commas. The
program accepts only `D` lines with exactly 15 fields; everything else is
counted and skipped.

```
D,5234567,1,7305,73,150,152,149,7290,72,150,155,147,301.250,12.060
```

```
D, timestampUs, pid_step,
   m1_count, m1_delta, m1_setRpm, m1_regRpm, m1_actualRpm,
   m2_count, m2_delta, m2_setRpm, m2_regRpm, m2_actualRpm,
   currentmA, batteryV
```

- The line rate depends on the speed (6 ms at 150 rpm with 60 readings per
  revolution); the encoder window and PID step run every 100 ms.
- `pid_step` = 1: the speeds are new; 0: they repeat the previous line, only the
  current and the voltage are fresh. The speed curves are drawn only from `pid_step` = 1 lines,
  the current and the voltage from all of them. The order of the flags does not matter.
- `currentmA` — total current of both motors, an instantaneous reading at the
  moment of the line.
- `batteryV` — battery voltage in volts, read right after the current.

`L,...` lines are service messages. `L,collect,start_core1` means the board has
booted; the program uses it to detect a reset. `L,motors,stop` means a full
stop: the curves break there.

## Project files

| File | Contents |
|------|----------|
| `main.py` | Window, plots, command-line options |
| `serial_protocol.py` | Parses the byte stream into events: sample, log, reset. Detects lost lines. Does not touch the port, so it is easy to test |
| `serial_reader.py` | Reads the port in a background thread, demo generator, CSV writer |
| `robot_commands.py` | Sends the commands over MQTT |
| `tests/` | pytest tests |

## Tests

```bash
pytest
```

No board is needed for the tests.
