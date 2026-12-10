# Cockpit Hub: Marine Cockpit Control and Monitoring Panel

Demo video: https://youtu.be/oM1cu4MeFgk

Representative bench prototype built on an ESP32. Four switch-controlled loads (navigation light, anchor light, horn, bilge pump motor) are switched through a relay module, while an INA219 measures total load current and bus voltage. The ESP32 sends a JSON line stream over USB, and a Streamlit dashboard shows it live and logs it to CSV.

## Results (firmware 1.1, final run 20261209_184614)

13.5 min run, 1,618 telemetry lines, 250 events, 0 dropped telemetry lines, 0 dropped events.

| Load | Switch-on events | Steady current | Start-up peak (max) | Switch-to-load latency, median (max) |
|---|---|---|---|---|
| Nav light | 27 | 18.6 mA | 19.0 mA | 10.3 ms (11.1 ms) |
| Anchor light | 34 | 7.2 mA | 7.6 mA | 10.9 ms (11.5 ms) |
| Horn | 34 | 22.7 mA | 28.6 mA | 11.0 ms (12.7 ms) |
| Bilge pump motor | 22 | 183 mA | 2.25 A | 9.9 ms (10.7 ms) |

Latency is measured from the first raw edge on the switch pin (so it includes the 5 ms debounce) to the first INA219 sample showing the current rise. Overall: median 10.7 ms, 95th percentile 11.5 ms, maximum 12.7 ms. The automatic anchor light (night rule) responded in 5.05 to 5.75 ms over 6 events.

| Acceptance criterion | Target | Measured | Result |
|---|---|---|---|
| Switch-to-load latency, 95th percentile | at most 30 ms | 11.5 ms | Pass |
| INA219 current error against multimeter | at most 3 % | 2.07 % worst (2 points) | Pass |
| Dropped lines | 0 | 0 | Pass |
| Peak total current | at most 2.0 A | 2.02 to 2.25 A on 22 of 22 motor starts | **Not met** |

Fault demonstration: with the horn unplugged, 2 of 2 presses were flagged `NORISE` (no current rise), and the next press with the horn reconnected was `OK`.

## Findings and limits

- **Motor start-up exceeds the 2.0 A budget.** The coreless motor draws 2.02 to 2.25 A for the first 150 ms. The single USB supply (no separate power adapter, no fuse) sags by about 2.4 V during that window. The ESP32 did not reset and no data was lost. A separate supply or a soft-start would be the next change.
- **INA219 calibration.** The first calibration showed the INA219 reading about 12 % high, so firmware 1.1 applies a gain of 0.89. After the correction the error is -1.12 % at 16 mA and +2.07 % at 31 mA. Both points are at low current, the reference resistance uncertainty is about 1.2 %, and the correction was **not verified at the motor currents** (about 180 mA steady, about 2.2 A start-up).
- This is a bench prototype with LEDs, a buzzer and a small motor as loads. It is not marine-rated hardware.

## How it works

| Part | Detail |
|---|---|
| Controller | ESP32, firmware 1.1 ([`firmware/cockpit/cockpit.ino`](firmware/cockpit/cockpit.ino)) |
| Inputs | SW1 to SW3 toggle switches, SW4 push button (horn), LDR module (night detect), fuel potentiometer, DS18B20 temperature sensor |
| Outputs | 4-channel active-LOW relay module driving nav light, anchor light, bilge pump motor and horn |
| Measurement | INA219 (I2C 0x40) between +5 V and the joined relay COM terminals, 500 ms telemetry, 150 ms start-up peak window |
| Automation | At night with SW2 off, the anchor light is switched on automatically |
| Link | USB serial, 115200 baud, one JSON line per message (`boot`, `tel`, `evt`, `sys`) |
| Dashboard | Streamlit app with Overview, Signals, Processing and Analysis pages, CSV logging with a run id per session |

Pin map: SW1 to SW4 on GPIO 13, 14, 27, 26. Relay IN1 to IN4 on GPIO 19, 18, 17, 16. LDR GPIO 34, fuel potentiometer GPIO 35, DS18B20 GPIO 32 (4.7 kohm pull-up), INA219 SDA 21 and SCL 22.


## Run the dashboard

Simulator (no hardware needed):

```
pip install -r dashboard/requirements.txt
cd dashboard
python -m streamlit run dashboard.py
```

With the ESP32 connected (close the Arduino Serial Monitor first):

```
python -m streamlit run dashboard.py -- --port COM3
```

Replace `COM3` with the serial port of the ESP32.

## Repository layout

| Path | Contents |
|---|---|
| `firmware/cockpit/cockpit.ino` | ESP32 firmware 1.1 (Arduino IDE, needs the Adafruit INA219, OneWire and DallasTemperature libraries) |
| `dashboard/dashboard.py`, `dashboard/requirements.txt` | Streamlit dashboard and its Python dependencies |
| `data/final_test_run_2026-12-09/` | `telemetry.csv` (500 ms samples), `events.csv` (one row per relay change) and `calibration.csv` (INA219 check against a multimeter reference) |

The telemetry and events files are from one 13.5-minute session (run id 20261209_184614). The two calibration points were logged earlier the same day in a separate dashboard session (run id 20261209_191538).

## Author

Arjun S. Bhate, mechanical engineer. Built December 2026.
