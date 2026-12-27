# Ni-Cd Battery Monitor

STM32F411-based monitoring system for 1S–10S Ni-Cd battery packs. It is designed to measure per-cell voltages,
ambient temperature, relative humidity and pressure, and smoke/combustible gas, and to send the data
once per second over RS485 and USB to a PC web dashboard with CSV logging.

Status: development is paused. Firmware v1.1.5 builds cleanly (0 errors, 0 warnings) and the PC software runs in
simulator mode. The 1S voltage channel ran on an earlier STM32F401 prototype over USB. The full STM32F411 board
has not been assembled, so nothing else has been tested on hardware; see [Verification status](#verification-status).

![Web dashboard in simulator mode](docs/dashboard-demo.png)

*Web dashboard in `--demo` mode. All values shown are simulated.*

## Features

- Cell voltages, 1S to 10S: three ADS1115 16-bit ADCs behind 1% resistor dividers. The internal STM32 ADC (PA0)
  is used as a cross-check and as a fallback in 1S mode.
- Environment: BME280 temperature, relative humidity and pressure, with chip-ID check (a BMP280, which has no
  humidity sensor, is rejected).
- Smoke and gas: MQ-2 sensor with 120 s warm-up, clean-air baseline tracking, Rs/R0 ratio and alarm hysteresis.
- Telemetry: 1 Hz ASCII frames with sequence number and XOR checksum, sent over RS485 (USART1) and USB CDC.
- PC dashboard: Python/Flask server with live charts, alarm panel, lost and corrupt frame counters,
  CSV logging (including a device restart counter) and a hardware-free `--demo` mode.
- Robustness: independent watchdog (IWDG, ~2 s), I2C bus recovery (up to 9 clock pulses + STOP),
  non-blocking sensor state machines, a status code for every measurement (no silent zeros) and
  reset-cause reporting at boot.

## System architecture

```mermaid
flowchart LR
    PACK["Ni-Cd pack<br/>1S – 10S"]

    subgraph BOARD["Measurement board"]
        AFE["1% dividers<br/>3× ADS1115"]
        BME["BME280<br/>T / RH / P"]
        MQ2["MQ-2<br/>smoke / gas"]
        MCU["STM32F411<br/>BlackPill"]
        XY["XY-485<br/>transceiver"]
    end

    subgraph HOST["PC"]
        CONV["USB–RS485<br/>adapter"]
        APP["Python / Flask<br/>server"]
        WEB["Web dashboard<br/>CSV log"]
    end

    PACK -->|cell taps| AFE
    AFE -->|I2C| MCU
    BME -->|I2C| MCU
    MQ2 -->|ADC| MCU
    MCU -->|UART| XY
    XY -->|RS485| CONV
    CONV --> APP
    MCU -.->|USB CDC| APP
    APP --> WEB
```

Solid lines show the primary data path. The dashed line is the USB CDC debug and backup telemetry link.

## Hardware

| Part | Role | Notes |
|---|---|---|
| STM32F411CEU6 "BlackPill" | Main MCU | 96 MHz SYSCLK, 48 MHz USB clock, 512 KB flash, 128 KB RAM |
| ADS1115 ×3 | Cell voltage ADCs | 16-bit, I2C addresses 0x48 / 0x49 / 0x4B, PGA ±2.048 V |
| BME280 (3.3 V module) | Temperature / humidity / pressure | I2C 0x76, shares the bus with the ADS1115s |
| MQ-2 module | Smoke / combustible gas | Analog output scaled from 0–5 V to 0–2.96 V (47 kΩ / 68 kΩ divider) |
| XY-485 | RS485 transceiver | 3.3 V, automatic direction control (no DE/RE pin) |
| USB–RS485 adapter | PC side of the RS485 link | Appears as a COM port |

### Pin map (STM32F411)

| Pin | Function | Connection |
|---|---|---|
| PA0 | ADC1_IN0 | 1S cell voltage; shares the Tap 1 divider node (1 kΩ series, 100 kΩ pull-down, 100 nF) with ADS1115 #1 AIN0 |
| PA1 | ADC1_IN1 | MQ-2 analog output via 47 kΩ / 68 kΩ divider; the low-side resistor also pulls the input low when the sensor is missing |
| PB6 / PB7 | I2C1 SCL / SDA, 400 kHz | ADS1115 ×3, BME280 (4.7 kΩ pull-ups) |
| PA9 / PA10 | USART1 TX / RX, 115200 8N1 | XY-485 through 1 kΩ series resistors |
| PA11 / PA12 | USB OTG FS | USB CDC debug and telemetry |
| PC13 | GPIO output, active low | On-board status LED |

Safety: in 2S and higher configurations, cell taps must never be connected directly to an MCU or ADC pin.
Always connect them through the dividers. The ADS1115 analog inputs must stay between GND − 0.3 V and
VDD + 0.3 V (3.6 V at VDD = 3.3 V); the design keeps every divider output at or below 1.75 V.
The MQ-2 is not a certified fire detector.

## Repository layout

```
firmware/             STM32CubeIDE project (C, HAL)
  Core/Inc, Core/Src  Application modules: ads1115, bme280, mq2, cells, battery,
                      telemetry, rs485, iwdg, adc_util
pc-app/               PC software: nicd_monitor.py (Flask server), templates/, requirements.txt
docs/                 Images used in this README
```

Code comments, console messages and the dashboard interface are in Turkish.

## Build and flash

### Build

1. In STM32CubeIDE, import the `firmware` folder (File > Import > Existing Projects into Workspace).
   The project is named `NiCd_Monitor_F411`.
   Tested with STM32CubeIDE 2.2.0, GNU Tools for STM32 14.3.1 and STM32Cube FW_F4 V1.28.3.
2. Build the Debug configuration (Project > Build Project, or `Ctrl+B`).
   The output is `firmware/Debug/NiCd_Monitor_F411.hex`.

A clean build of v1.1.5 produces a `.hex` file with SHA-256
`36f8ebc219485a276078bdebb059be500db231b018115727e830129b1dad907e`.

### Flash over USB DFU

This procedure has not yet been verified on the STM32F411 board.

1. Hold the BOOT0 button and connect the USB-C cable (or hold BOOT0 and tap NRST), then release BOOT0.
2. In STM32CubeProgrammer, select the USB connection, open the `.hex` file and start programming.
3. After reset, the USB console prints a banner like the one below (`Hedef` is the configured cell count):
   `[NICD] Ni-Cd Monitor F411 v1.1.5 | SYSCLK=96 MHz | Hedef=<n>S | Reset=<cause>`

The number of cells is a compile-time setting: `APP_CELL_COUNT` in `Core/Src/main.c` (1 to 10).

## PC software quick start

Requires Python 3.10 or newer. The commands below were tested on Windows with Python 3.14 and the `py` launcher.

```powershell
cd pc-app
py -m pip install -r requirements.txt

py nicd_monitor.py --demo            # no hardware: built-in simulator
py nicd_monitor.py --port COM4       # live data over USB CDC or a USB-RS485 adapter
```

Then open <http://localhost:5000> in a browser.

| Option | Default | Description |
|---|---|---|
| `--port` | — | Serial port, for example `COM4` |
| `--baud` | `115200` | Baud rate |
| `--demo` | off | Run the simulator instead of reading a serial port |
| `--web-port` | `5000` | Port for the web dashboard |
| `--no-csv` | off | Disable CSV logging (logs are written to `pc-app/kayitlar/`) |

## Telemetry protocol (NICD v1)

One ASCII line per second, 115200 8N1:

```
$NICD,<seq>,<t>,<n>,<c1>,...,<c10>,<pack>,<vdda>,<T>,<RH>,<P>,<smk>,<flags>*<CS>\r\n
```

| Field | Unit / format | Description |
|---|---|---|
| `seq` | 0–65535 | Frame sequence number (wraps); the PC uses it to detect lost frames |
| `t` | s | Time since boot |
| `n` | 1–10 | Configured cell count (`APP_CELL_COUNT`) |
| `c1`–`c10` | mV | Cell voltages; empty if the cell is missing, faulty or not used |
| `pack` | mV | Sum of all active cells; empty if any active cell is invalid |
| `vdda` | mV | MCU supply voltage measured with VREFINT |
| `T`, `RH`, `P` | °C, %, hPa (0.1) | BME280 readings; empty if the sensor is missing or faulty |
| `smk` | Rs/R0 (0.01) | MQ-2 resistance ratio; empty during warm-up or if the sensor is missing |
| `flags` | 4 hex digits | 16-bit status bitmask (table below) |
| `CS` | 2 hex digits | XOR of all characters between `$` and `*` |

Empty fields mean "no valid reading". A missing sensor is never reported as 0.

Examples:

```
$NICD,1,1,1,1248,,,,,,,,,,1248,3291,,,,,0014*3D
$NICD,340,340,10,1251,1249,1253,1250,1248,1252,1250,1247,1251,1249,12500,3302,24.6,45.2,1012.4,0.98,0000*3F
```

The first frame is 1S with BME280 and MQ-2 missing (`flags` 0014 = `BME_ERR` + `MQ2_ERR`); the second is 10S with
all readings valid.

| Bit | Flag | Meaning |
|---|---|---|
| 0 | `CELL_FAULT` | Cell missing, open tap wire, reversed or out of range (< 0.30 V or > 1.70 V) |
| 1 | `ADS_ERR` | A required ADS1115 does not respond on I2C |
| 2 | `BME_ERR` | BME280 missing or faulty |
| 3 | `MQ2_WARMUP` | MQ-2 warming up (first 120 s, alarm suppressed) |
| 4 | `MQ2_ERR` | MQ-2 missing, no contact or out of range (sensor output < 0.04 V or ≥ 4.90 V) |
| 5 | `SMOKE_ALARM` | Smoke or gas alarm (on at Rs/R0 < 0.60, off at Rs/R0 > 0.75) |
| 6 | `CELL_LOW` | At least one cell < 1.00 V |
| 7 | `CELL_HIGH` | At least one cell > 1.60 V |
| 8 | `CELL_IMBALANCE` | Highest minus lowest active cell > 50 mV |
| 9 | `ADC_ERR` | Internal STM32 ADC error |

### Status LED (PC13)

The LED shows the highest-priority active condition.

| Priority | Pattern | Meaning |
|---|---|---|
| 1 | 100 ms period (10 Hz), 50 ms on | Smoke or gas alarm |
| 2 | Steady on | Critical fault: cell missing, ADS1115 not responding or ADC error |
| 3 | 250 ms period (4 Hz), 125 ms on | Warning: low/high cell, imbalance, BME280 or MQ-2 missing |
| 4 | 500 ms period (2 Hz), 250 ms on | MQ-2 warming up |
| 5 | 1000 ms period (1 Hz), 100 ms on | All normal (`flags` = 0000) |

## Design principles

Every measurement path follows the same rules:

1. A missing sensor produces a meaningful status, not a fake value.
2. Physically impossible readings are flagged `OUT_OF_RANGE`.
3. Every HAL return code is checked and errors are propagated.
4. Instability is detected (min/max spread, jumps between consecutive readings).
5. Status text is derived from data, never hard-coded.
6. No blocking delays: conversions are "start now, read later".
7. Unconnected inputs have a defined state (a pull-down or the divider's low-side resistor).

## Verification status

"Implemented in code" means the function exists in the firmware or PC software and builds without errors or
warnings. It does not mean the function has been verified on hardware.

| ID | Item | Evidence so far | Status |
|---|---|---|---|
| G-01 | Cell voltage measurement, 1S–10S | Clean build | Implemented in code, not verified on hardware |
| G-02 | 1S internal ADC (PA0) error ≤ ±5 mV | Channel read plausible values on the STM32F401 prototype; error not measured against a reference | Not done |
| G-03 | 10S maximum cell error ≤ ±10 mV | — | Not done |
| G-04 | BME280 temperature, humidity, pressure; chip ID 0x60 | Clean build | Implemented in code, not verified on hardware |
| G-05 | MQ-2 warm-up and alarm hysteresis | Clean build | Implemented in code, not verified on hardware |
| G-06 | 1 Hz NICD v1 telemetry with XOR checksum and sequence number | Clean build; example frames accepted by the PC parser | Implemented in code, not verified on hardware |
| G-07 | Transmission over RS485 and USB CDC | Clean build | Implemented in code, not verified on hardware |
| G-08 | Empty fields instead of fake values | Clean build | Implemented in code, not verified on hardware |
| G-09 | Web dashboard and CSV logging | Runs in simulator mode (`--demo`) | Implemented in code, not verified on hardware |
| G-10 | Watchdog restart within ~2 s | Clean build | Implemented in code, not verified on hardware |
| G-11 | Recovery without lock-up in 9 fault scenarios | — | Not done |
| G-12 | 24 h continuous 10S logging, frame loss < 0.1% | — | Not done |

## Known limitations

1. Not verified on the target hardware. Values in this document are design values.
2. The circuit is designed for perfboard and has not been built; there is no PCB.
3. Calibration coefficients are compiled into the firmware (`cells.c`) and are currently theoretical
   (gain 1.0, offset 0.0). New values require a rebuild and reflash.
4. The cell count is selected at compile time (`APP_CELL_COUNT`). Changing it requires a rebuild and reflash.
5. On the RS485 link the board only transmits. It does not accept commands or configuration.
6. Current and cell temperature are not measured. The BME280 measures ambient temperature only.
7. The state-of-charge estimate is made only on the 1S internal channel, from a voltage lookup table.
   Because the Ni-Cd discharge curve is very flat, it is a coarse indicator and its accuracy has not been
   measured. There is no coulomb counting.
8. The board has no real-time clock. The `t` field is time since boot; the PC adds date and time to the CSV log.
9. The MQ-2 reference R0 is measured automatically during 110–120 s of warm-up, assuming clean air.
   If the system starts in smoky air, the reference is wrong. The sensor also reacts to LPG, propane,
   alcohol and humidity changes.
10. There is no galvanic isolation. The battery pack, the measurement circuit and the PC share a common ground.

## Roadmap

Done:

- [x] 1S cell voltage via the internal ADC, with VREFINT-calibrated VDDA (run on the STM32F401 prototype)
- [x] Telemetry protocol and PC web dashboard
- [x] Firmware for BME280, MQ-2, RS485, 3× ADS1115 and IWDG (builds cleanly)

Not started, if the project is resumed:

- [ ] Hardware bring-up: BME280, MQ-2 and RS485 link
- [ ] ADS1115 calibration: 1S → 2S → 4S → 10S against a reference multimeter
- [ ] Endurance and fault tests
- [ ] Custom PCB to replace the perfboard design

## Author

Designed and developed by Görkem İÇBUDAK, Electrical and Electronics Engineering, Sivas Cumhuriyet University.
Personal project, built in part during a long-term industrial internship at ASPİLSAN Enerji (2026).

Code, documentation and review were AI-assisted (Claude Code); requirements and hardware design decisions are by the author.

## License

The project's own code is released under the [MIT License](LICENSE).

### Third-party components

These libraries keep their own licenses, which are included next to the code:

| Component | Path | License |
|---|---|---|
| STM32F4xx HAL driver | `firmware/Drivers/STM32F4xx_HAL_Driver` | BSD-3-Clause |
| CMSIS core and device files | `firmware/Drivers/CMSIS` | Apache-2.0 |
| STM32 USB Device Library | `firmware/Middlewares/ST/STM32_USB_Device_Library` | SLA0044 (use on ST devices only) |

Files generated by STM32CubeMX carry STMicroelectronics copyright headers and remain under ST's terms.
