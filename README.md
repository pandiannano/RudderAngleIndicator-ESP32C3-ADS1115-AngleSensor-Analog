# RudderAngleIndicator-ESP32C3-ADS1115-AngleSensor-Analog
I’m going to develop an analog rudder angle indicator using an ESP32-C3 MCU and a Hall effect angle sensor with a 0–360° range and 0–3.3V output. I’ll also use a float sensor with a resistance range of 0–190 ohms and 13 levels. For the analog meter, I’ll use an MR1108 stepper motor.

## Rudder Angle Indicator + Hydraulic Oil Level Indicator

ESP32-C3 firmware (Arduino) that reads a 0–360° rudder angle sensor and a
0–190 Ω hydraulic oil float sensor through an **ADS1115** 16-bit ADC, drives
an **MR1108** gauge stepper as the analog rudder meter, and lets you calibrate
everything over the serial port.

Sketch: [`RudderAngleIndicator/RudderAngleIndicator.ino`](RudderAngleIndicator/RudderAngleIndicator.ino)
(plus [`Types.h`](RudderAngleIndicator/Types.h) in the same folder: keep both files together).

No extra libraries are needed. The ADS1115 is driven directly with `Wire`.
Settings are stored in flash (NVS, `Preferences`).

## Wiring

| Item                    | Connection                                      |
|-------------------------|-------------------------------------------------|
| ADS1115 SDA / SCL       | GPIO8 / GPIO9 (change `PIN_I2C_SDA/SCL` if needed) |
| ADS1115 ADDR            | GND (address 0x48)                              |
| ADS1115 VDD             | 3.3 V (same supply as the sensors)              |
| AIN0                    | Rudder angle sensor output (0–3.3 V)            |
| AIN1                    | Float sensor divider: VDD–510 Ω–AIN1–float–GND  |
| AIN2                    | GND (reference)                                 |
| AIN3                    | VDD 3.3 V (reference)                           |
| MR1108 pin 1            | GPIO0                                           |
| MR1108 pin 2 + pin 3    | GPIO1 (pins 2 and 3 shorted)                    |
| MR1108 pin 4            | GPIO2                                           |

The motor is driven with the 6-state, 3-wire half-step sequence from the MR11xx
datasheet ("Half-stepping Mode of Operation"; the same sequence as the
Switec X25/X27 partial-step drive with pins 2 and 3 tied). That gives 3 steps per
degree, 945 steps for 315°. GPIO drive strength is set to maximum.

## How it works

### Rudder meter

* The needle homes against its end stop at power-up, then goes to 180°.
* The rudder angle is calculated piecewise-linearly from three calibration
  voltages: CENTRE (0°), MAX (+45°) and MIN (−45°).
* Needle angle = `180 + rudder` (default), so:

| Sensor | Meter shows | Stepper position |
|-------:|------------:|-----------------:|
| 135°   | −45°        | 135°             |
| 180°   | 0°          | 180°             |
| 225°   | +45°        | 225°             |

* The motor runs from a high-resolution timer with acceleration and
  deceleration, so it moves smoothly while the ADC is being read.
* If the needle turns the wrong way for your dial, send `METER DIR -1`.
  If homing drives away from the stop, send `MOTOR REV 1`.

### Supply check and ratiometric correction

AIN2 (GND) and AIN3 (VDD) are read on every cycle:

* GND above 50 mV → `GND REFERENCE FAULT`.
* VDD outside 3.3 V ±5 % → `SUPPLY OUT OF TOLERANCE` warning.
* VDD below 2.5 V → `VDD REFERENCE FAULT` (correction is turned off).

Both sensors are ratiometric: they are powered from the same 3.3 V. Every
reading is scaled to a nominal 3.300 V (`V × 3.300 / VDD_measured`), so a small
supply drift does not move the needle or change the oil level. Turn this off
with `RATIO OFF`.

### Oil level and wire faults

The float voltage is `V = 3.3 × R / (R + 510)`, so 0–190 Ω gives about
**0–0.896 V**, not 0–3.3 V. The 13 calibrated level voltages are compared with
a slowly filtered reading (to ignore oil sloshing). Hysteresis between
neighbouring levels stops the level from flickering.

| Reading (normalised)                       | Result shown                     |
|--------------------------------------------|----------------------------------|
| ≤ `SHORTV` (default 0.030 V, about 4.7 Ω)  | **SHORT CIRCUIT** (wire shorted to GND) |
| ≥ `OPENV` (default 2.80 V)                 | **OPEN CIRCUIT** (wire disconnected) |
| Below the lowest level window              | OUT OF RANGE LOW                 |
| Between the highest level and `OPENV`      | OUT OF RANGE HIGH                |
| Otherwise                                  | NORMAL, LEVEL n/13 (%)           |

A state must hold for 5 consecutive samples before it is reported. Changes are
printed immediately, for example `!! OIL SENSOR FAULT: OPEN CIRCUIT ...`.

## Default calibration (before the first calibration)

Rudder (0–360° → 0–3.3 V, 9.17 mV/°):

| Point        | Voltage  |
|--------------|----------|
| 180° (0)     | 1.6500 V |
| 225° (+45)   | 2.0625 V |
| 135° (−45)   | 1.2375 V |

Float sensor: 13 equal steps up to 190 Ω (`R = 190 × n / 13`):

| Level | Ω     | V      | Level | Ω     | V      |
|------:|------:|-------:|------:|------:|-------:|
| 1     | 14.6  | 0.0919 | 8     | 116.9 | 0.6155 |
| 2     | 29.2  | 0.1789 | 9     | 131.5 | 0.6766 |
| 3     | 43.8  | 0.2612 | 10    | 146.2 | 0.7351 |
| 4     | 58.5  | 0.3394 | 11    | 160.8 | 0.7909 |
| 5     | 73.1  | 0.4136 | 12    | 175.4 | 0.8444 |
| 6     | 87.7  | 0.4842 | 13    | 190.0 | 0.8957 |
| 7     | 102.3 | 0.5514 |       |       |        |

Edit `DEF_ANG_V_*` and `DEF_LEVEL_V[]` in the sketch if your sensors differ.

## Calibration over serial (115200 baud, line ending "Newline")

### Rudder sensor

1. Put the rudder sensor at the centre position and send `CENTRE`.
   The needle goes to **180°**. MAX and MIN shift by the same amount, so the
   meter is usable right away.
2. Turn the sensor to the +45° position and send `MAX` (or `SET +45`).
   The needle goes to **225°**.
3. Turn the sensor to the −45° position and send `MIN` (or `SET -45`).
   The needle goes to **135°**.

Each command averages 32 samples and saves to flash automatically. You can
also type a value directly, for example `ANGLE MAX 2.0710`.

### Float sensor (13 levels)

For each level 1…13: put the float at that level and send `LEVEL n`
(for example `LEVEL 1` … `LEVEL 13`). To type a value directly, send
`LEVEL 7 0.5530`. Send `LEVELS` to see the table with the estimated
resistance and the current level. Fault thresholds: `SHORTV <V>`, `OPENV <V>`.

## Command reference

| Command                         | Action |
|---------------------------------|--------|
| `HELP` / `?`                    | List commands |
| `STATUS` / `S`                  | Detailed status |
| `CENTRE` / `CENTER` / `SET 0`   | Record rudder 0° (needle 180°) |
| `MAX` / `SET +45`               | Record rudder +45° (needle 225°) |
| `MIN` / `SET -45`               | Record rudder −45° (needle 135°) |
| `ANGLE CENTRE\|MAX\|MIN <V>`    | Type in a rudder calibration voltage |
| `LEVEL <n>`                     | Record the float voltage for level n (1–13) |
| `LEVEL <n> <V>`                 | Type in the voltage for level n |
| `LEVELS`                        | Show the level table |
| `SHORTV <V>` / `OPENV <V>`      | Wire fault thresholds |
| `METER CENTRE <deg>`            | Needle angle for rudder 0 (default 180) |
| `METER SCALE <x>`               | Needle degrees per rudder degree (default 1) |
| `METER DIR <1\|-1>`             | Reverse the needle direction |
| `METER LIMIT <deg>`             | Clamp the displayed rudder angle (default ±45) |
| `MOTOR REV <0\|1>`              | Reverse the coil sequence, then re-home |
| `HOME`                          | Re-home the needle |
| `TEST <deg>` / `SWEEP` / `AUTO` | Motor test modes / back to tracking |
| `RAW`                           | Raw ADC pin voltages |
| `MON ON\|OFF\|<ms>`             | Periodic one-line status (default on, 1000 ms) |
| `RATIO ON\|OFF`                 | VDD ratiometric correction |
| `SAVE` / `LOAD`                 | Save or reload settings (calibration saves automatically) |
| `DEFAULTS ANGLE\|LEVEL\|ALL`    | Restore defaults |

Example status line:

```
RUDDER  +12.3 deg (1.7627 V) | NEEDLE 192.3 deg | OIL LEVEL  7/13 ( 50%) 0.5514 V | VDD 3.298 V OK
```

## Hardware notes

* **Float sensor range:** a 0 Ω reading looks exactly like a shorted wire (0 V).
  If your float really reaches about 0 Ω at one end, short-circuit detection
  cannot tell the two apart. Lower `SHORTV`, or add a small series resistor
  (for example 10 Ω) in the float line and calibrate with it fitted.
* **Strapping pins:** GPIO2, GPIO8 and GPIO9 are ESP32-C3 strapping pins. The I2C
  pull-ups on GPIO8/9 are fine. If the board does not boot with the motor
  connected, check the level on GPIO2 at reset.
* **Motor speed at 3.3 V:** the MR1108 datasheet rates the motor at 5 V (coil
  280–310 Ω, start-stop 200 Hz, max 600 Hz full step). At 3.3 V the coil current
  is about 11 mA and torque is lower. So homing runs at 2000 µs per half step,
  below the start-stop rate, and top speed is limited to 800 µs per half step
  (about 417°/s). If the needle loses steps with a heavy pointer, raise the
  periods in `ACCEL_TABLE`. Gear play is 0.5–1° (datasheet).
* **Coil current:** the MR1108 is driven directly from the GPIOs at maximum drive
  strength, as is usual for X27-type gauge motors. Optional clamp diodes on the
  motor pins protect against back-EMF.
* **Oil level output:** only one stepper is defined (the rudder meter). The oil level
  and all fault states go to the serial port.
