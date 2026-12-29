# Windows tools: RAI-Config and RSU-Modbus-Tester

**RAI-Config** is a Windows desktop app for the Rudder Angle + Hydraulic Oil Level Indicator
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

## RSU-Modbus-Tester: Modbus RTU test tool

`RSU-Modbus-Tester.exe` tests the **Rudder Sensor Unit** (firmware 1.1,
`RudderSensorUnit_3V3.ino`) over Modbus RTU / RS485, with the PC as master. It
has the same layout as RAI-Config. Each control sends the frame from the
register map and shows the request and reply in hex, with the CRC checked
and the values decoded.

1. Plug in the RS485 adapter, choose its COM port, check the settings
   (default 115200 8N1, slave 1, timeouts 100 ms read / 500 ms write) and click
   **Connect**. It reads all 7 input registers and all 3 holding registers.
2. **Live readings:** rudder angle gauge, the four status bits as lights, a
   fault banner when bit 0 is 0 or there is no reply, and request counters.
   Tick **Poll every** to read angle + status (or all 7) continuously.
3. Tabs:

| Tab | What it does | Frames sent |
|-----|--------------|-------------|
| Input registers (04) | Read each of the 7 input registers, angle + status, or all 7; raw hex and decoded values | `01 04 00 xx 00 01`, `01 04 00 00 00 02`, `01 04 00 00 00 07` |
| Settings & calibration (03/06) | Read the 3 holding registers; write centre angle (60.00 to 300.00°) and direction; restore 180.00°; set the present position as centre | `01 03 00 00 00 03`, `01 06 00 00 vv vv`, `01 06 00 01 00 0x`, `01 06 00 02 5A 5A` |
| Error tests | The 8 error tests from the register map, each with PASS/FAIL against the expected reply; "Run all safe tests" | Section 8 frames |
| Raw frames | Send any documented command, or type a custom hex frame (CRC added for you); angle-to-hex converter | Anything |

* **Adapter echoes TX:** tick this if your RS485 adapter sends back its own transmitted bytes.
* Writes that change the calibration ask for confirmation first.
* The "Set centre with sensor wire broken" test really sets the centre when
  the sensor works. It is left out of "Run all safe tests" and asks before it runs.
* **Copy log** copies the whole Modbus traffic log to the clipboard.

## Building the .exe

The GitHub Actions workflow [`build-gui.yml`](../.github/workflows/build-gui.yml)
builds `RAI-Config.exe` and `RSU-Modbus-Tester.exe` with PyInstaller on Windows
and checks that both start (`--selftest`). Download them from the workflow run's
**Artifacts**. When a GitHub Release is published, the same workflow attaches
both files to it.
To build it yourself on Windows:

```
pip install -r requirements.txt pyinstaller
pyinstaller --onefile --windowed --name RAI-Config --icon rai_icon.ico --add-data "rai_icon.ico;." rai_config.py
pyinstaller --onefile --windowed --name RSU-Modbus-Tester --icon rai_icon.ico --add-data "rai_icon.ico;." rsu_modbus.py
```

The result is `dist\RAI-Config.exe`.

## Testing without hardware

[`dev/device_simulator.py`](dev/device_simulator.py) (Linux/macOS) creates a
virtual serial port that answers the same commands in the same format as the
firmware. Type the port path it prints into the Port box.

[`dev/modbus_simulator.py`](dev/modbus_simulator.py) does the same for the
Modbus tester: a Rudder Sensor Unit slave that gives the replies in the register
map. A mode file sets the sensor condition (an angle, `sweep`, `wire` or `ads`).
