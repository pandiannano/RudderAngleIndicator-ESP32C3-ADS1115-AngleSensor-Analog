# RAI-Config: configuration and calibration tool

Windows desktop app for the Rudder Angle + Hydraulic Oil Level Indicator
(ESP32-C3 firmware in [`../RudderAngleIndicator`](../RudderAngleIndicator)).
Each button sends one of the firmware's serial commands, so you don't need a
serial terminal.

## Run it

**Windows:** run `RAI-Config.exe`. It is a single file and needs no installation.
Windows SmartScreen may warn the first time because the file isn't signed: click
*More info*, then *Run anyway*.

**From source (any OS):**

```
pip install -r requirements.txt
python rai_config.py
```

Tkinter must be installed: it comes with Python on Windows, and is `python3-tk` on Debian/Ubuntu.

## Using it

1. Plug in the device, choose its COM port, then click **Connect** (115200 baud).
   The app reads the current settings and turns on live updates.
2. The **Live readings** panel on the left shows the rudder angle gauge, the oil
   level bar, the float sensor state (NORMAL / OPEN CIRCUIT / SHORT CIRCUIT) and
   the supply voltage.
3. Use the tabs:

| Tab | What it does | Commands sent |
|-----|--------------|---------------|
| Rudder calibration | Set CENTRE / MAX (+45°) / MIN (−45°) with the sensor in position, or type in voltages; restore defaults | `CENTRE`, `MAX`, `MIN`, `ANGLE CENTRE\|MAX\|MIN <V>`, `DEFAULTS ANGLE` |
| Float sensor (13 levels) | Record or type the voltage for each level; short/open thresholds; restore defaults | `LEVEL <n>`, `LEVEL <n> <V>`, `LEVELS`, `SHORTV <V>`, `OPENV <V>`, `DEFAULTS LEVEL` |
| Meter & motor | Needle centre, scale, limit, direction, coil sequence; needle test, sweep, home, AUTO | `METER CENTRE\|SCALE\|LIMIT\|DIR`, `MOTOR REV`, `TEST <deg>`, `SWEEP`, `HOME`, `AUTO` |
| Device | Detailed status, raw ADC voltages, VDD ratiometric correction, save/reload, factory defaults | `STATUS`, `RAW`, `HELP`, `RATIO ON\|OFF`, `SAVE`, `LOAD`, `DEFAULTS ALL` |

* **Live updates** (bottom right) sends `MON <ms>` or `MON OFF`.
* The **serial console** shows every command and reply. You can also type any
  command there yourself.
* Numbers are checked before sending (a comma also works as the decimal point).
* Restoring defaults and changing the coil sequence ask for confirmation first.

## Building the .exe

The GitHub Actions workflow [`build-gui.yml`](../.github/workflows/build-gui.yml)
builds `RAI-Config.exe` with PyInstaller on Windows and checks that it starts
(`--selftest`). Download it from the workflow run's **Artifacts**. When a
GitHub Release is published, the same workflow attaches `RAI-Config.exe` to it.
To build it yourself on Windows:

```
pip install -r requirements.txt pyinstaller
pyinstaller --onefile --windowed --name RAI-Config --icon rai_icon.ico --add-data "rai_icon.ico;." rai_config.py
```

The result is `dist\RAI-Config.exe`.

## Testing without hardware

[`dev/device_simulator.py`](dev/device_simulator.py) (Linux/macOS) creates a
virtual serial port that answers the same commands in the same format as the
firmware. Type the port path it prints into the Port box.
