# Eolian Auto Solar — CAN Bus Component Simulator

Firmware for an Arduino Uno + MCP2515 CAN controller board that **impersonates
real components of the Eolian Auto Solar (Universidad de Chile) solar car's CAN
bus** — either the Orion BMS 2 battery management system, or the car's two
Kelly motor controllers. It lets the team develop and test the rest of the
car's CAN network (main controller, dashboard, loggers, …) on the bench,
sending and answering realistic CAN traffic without the real battery pack or
motor controllers connected.

Built with [PlatformIO](https://platformio.org/) for the `arduino` framework on
an `atmelavr` / Arduino Uno target, using the
[`mcp_can`](https://github.com/coryjfowler/MCP_CAN_lib) library to drive an
MCP2515-based CAN module over SPI.

## How it works

The firmware builds as **one** simulated component at a time, selected at
compile time:

- `include/header.h` `#error`s out unless either `_BMS` or `_KELLY` is defined
  (`include/header.h:3-5`), so a build that doesn't pick a component fails on
  purpose.
- `src/main.cpp` `#ifdef`s its way through `setup()`/`loop()`, instantiating
  either an `OrionBms2` or two `KellyController`s and configuring the CAN bus
  at the bitrate that component actually uses on the real car (500 kbps for
  the BMS, 1 Mbps for the Kelly controllers).

Both simulated components share the same scaffolding:

- A small **state machine** (`applyState()` / `updateState()`) that advances to
  the next state every `STATE_DURATION` milliseconds (500 ms by default,
  `include/header.h:9`), filling its public fields with realistic values for
  that state.
- `DEBUG_PRINT` / `DEBUG_PRINTLN` macros (`include/header.h:12-18`) that print
  to the serial monitor only when the build defines `DEBUG_ON`, and otherwise
  compile away to nothing.

Where they differ is *how* they talk on the bus:

- The **BMS** is a broadcaster: it pushes its status out periodically, every
  `BROADCAST_INTERVAL_MS` (100 ms, `include/header.h:10`), regardless of
  whether anything is listening.
- The **Kelly controllers** are request/response: they stay silent until
  queried on their assigned CAN ID, then answer with the requested data — just
  like the real controllers' CCP (CAN Calibration Protocol) interface.

## Hardware setup

| Item | Notes |
| --- | --- |
| Board | Arduino Uno (`board = uno`, `platform = atmelavr`) |
| CAN controller | MCP2515-based module (e.g. a typical "CAN Bus Shield"), driven via the `mcp_can` library |
| Chip-select pin | `SPI_CS_PIN` = digital pin **9** (`include/header.h:8`) — wire the module's `CS`/`SS` line here, and `SCK`/`MOSI`/`MISO`/`INT` to the Uno's SPI header as usual |
| CAN bus bitrate | **500 kbps** when simulating the BMS, **1000 kbps** when simulating the Kelly controllers — set the rest of the bus (or your CAN analyzer) to match the firmware you flash |
| Serial monitor | 115200 baud (`monitor_speed = 115200`) |

## Project layout

| Path | Role |
| --- | --- |
| `include/header.h` | Shared configuration: SPI pin, timing constants, the `_BMS`/`_KELLY` build-time guard, and the `DEBUG_*` logging macros. Included by every other module. |
| `src/main.cpp` | Entry point. Wires up the `MCP_CAN` instance and, depending on the active build flag, instantiates and drives either the BMS or the Kelly simulator. |
| `lib/bms/orion_bms2.{h,cpp}` | `OrionBms2` — simulates the Orion BMS 2 battery management system. |
| `lib/kelly/kelly.{h,cpp}` | `KellyController` — simulates a Kelly motor controller (instantiated twice, once per side of the car). |

Each library's `library.json` adds `-I ../../include` to its build flags so it
can `#include <header.h>` from the shared `include/` directory.

## Building, flashing, and debugging

`platformio.ini` defines three environments:

| Environment | Build flags | Purpose |
| --- | --- | --- |
| `Base` | `-Werror` | Template environment with **no** component selected — fails to compile by design (see the `#error` mentioned above). Not meant to be built. |
| `BMS` | `-Werror -D_BMS` | Builds the Orion BMS 2 simulator. |
| `KELLY` | `-Werror -D_KELLY` | Builds the dual Kelly motor controller simulator. |

Build and upload one of the real environments with the PlatformIO CLI, e.g.:

```sh
# Build and flash the BMS simulator
pio run -e BMS -t upload

# Build and flash the Kelly simulator
pio run -e KELLY -t upload

# Open the serial monitor at 115200 baud
pio device monitor
```

To see the `DEBUG_PRINT`/`DEBUG_PRINTLN` traces (state-change logs, CAN init
status, etc.) on the serial monitor, add `-D DEBUG_ON` to the chosen
environment's `build_flags` before building — without it those calls compile
away entirely and add no code size or runtime cost.

> Both `BMS` and `KELLY` set `board_build.export_compile_commands = yes`, which
> generates `compile_commands.json` for clangd/IDE tooling. `.clangd` adds the
> `--target=avr` flag (and strips LTO-related flags) so clangd can parse the
> AVR-targeted build.

## Orion BMS 2 simulator (`-D_BMS`)

`OrionBms2` (`lib/bms/orion_bms2.{h,cpp}`) cycles through four states, one
every `STATE_DURATION` (500 ms), and broadcasts its status as three CAN frames
every `BROADCAST_INTERVAL_MS` (100 ms) — independent of any traffic on the bus.

### Simulated states

The cycle is `IDLE → CHARGING → DISCHARGING → FAULT → IDLE → …`. Each state
sets a full snapshot of pack telemetry in `applyState()`:

| State | Pack current | Pack / open voltage | SOC | CCL | High / low temp | DTC flags | Relay state |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `IDLE` | 0 A | 372.0 V / 373.0 V | 80 % | 100 A | 28 °C / 24 °C | `0x0000` | `0b00000000` (both relays open) |
| `CHARGING` | −20.0 A | 390.0 V / 388.0 V | 85 % | 200 A | 32 °C / 28 °C | `0x0000` | `0b00000010` (charge relay closed) |
| `DISCHARGING` | +80.0 A | 360.0 V / 365.0 V | 72 % | 0 A | 38 °C / 33 °C | `0x0000` | `0b00000001` (discharge relay closed) |
| `FAULT` | 0 A | 340.0 V / 342.0 V | 65 % | 0 A | 55 °C / 40 °C | `0x0001` (bit 0 set) | `0b00000000` (both relays open) |

Currents and voltages are stored internally ×10 (e.g. `packCurrent = -200`
means −20.0 A), matching the scaling used on the wire.

### CAN broadcast protocol

Configured in `src/main.cpp` as `BMS_CONFIG = { 0x6B0, 0x6B2, 0x6B3, CAN_500KBPS }`.
Each broadcast cycle (`broadcast()`) sends all three frames back to back, then
advances a shared 4-bit rolling counter: `rollingCounter = (rollingCounter + 1) & 0x0F`.

**`0x6B0`** — pack current, voltage, open voltage, SOC, relay state (8 bytes, big-endian):

| Byte(s) | Field | Type / scale |
| --- | --- | --- |
| 0–1 | Pack current | `int16`, A × 10 |
| 2–3 | Pack instantaneous voltage | `uint16`, V × 10 |
| 4–5 | Pack open-circuit voltage | `uint16`, V × 10 |
| 6 | Pack SOC | `uint8`, % |
| 7 | Relay state | `uint8`, bit flags |

**`0x6B2`** — high/low cell voltage, high-temp sensor ID, temperatures, rolling counter, checksum (8 bytes, big-endian):

| Byte(s) | Field | Type / scale |
| --- | --- | --- |
| 0–1 | High cell voltage | `uint16`, mV |
| 2 | Low cell voltage | `uint8`, mV / 16 (placeholder scale — see source comment "scale tbd") |
| 3 | High-temp thermistor ID | `uint8`, sensor index (always `0` here) |
| 4 | High temperature | `int8`, °C |
| 5 | Low temperature | `int8`, °C |
| 6 | Rolling counter | `uint8`, 0–15 |
| 7 | Checksum | `uint8`, sum of bytes 0–6 mod 256 |

Cell voltages are derived from the pack voltage as a rough approximation for a
96-cell-series pack: `highCellMv = packVoltage * 100 / 96 + 20` and
`lowCellMv = packVoltage * 100 / 96 / 16 − 1`.

**`0x6B3`** — pack CCL, SOC, DTC flags, rolling counter, checksum (8 bytes, big-endian):

| Byte(s) | Field | Type / scale |
| --- | --- | --- |
| 0–1 | Pack charge current limit (CCL) | `uint16`, A × 10 |
| 2 | Pack SOC | `uint8`, % |
| 3 | Reserved | `0x00` |
| 4–5 | DTC flags #1 | `uint16` |
| 6 | Rolling counter | `uint8`, 0–15 |
| 7 | Checksum | `uint8`, sum of bytes 0–6 mod 256 |

The checksum used by `0x6B2` and `0x6B3` is the simple sum of the frame's first
seven bytes truncated to one byte (`OrionBms2::checksum`, `lib/bms/orion_bms2.h:43-48`).

## Kelly motor controller simulator (`-D_KELLY`)

`KellyController` (`lib/kelly/kelly.{h,cpp}`) is instantiated **twice** in
`src/main.cpp`, modeling the car's left and right motor controllers:

| Instance | Name | Query ID (listens on) | Response ID (replies on) | State-cycle start offset |
| --- | --- | --- | --- | --- |
| `leftMotor` | `LEFT` | `0x01` | `0x64` | `0` |
| `rightMotor` | `RIGHT` | `0x01` | `0xC8` | `STATE_DURATION / 2` (250 ms) |

Both instances listen on the **same** query ID (`0x01`): `loop()` forwards any
frame addressed to `0x01` to *both* `handleQuery()` calls, so a single CCP
query reaches both controllers and each replies independently on its own
response ID. The right motor's state clock starts half a cycle out of phase
with the left one's, so the two units don't change state in lockstep — making
the simulated traffic look like two independent machines rather than mirrors
of each other.

The CAN bus runs at **1 Mbps** (`CAN_1000KBPS`, hardcoded in `src/main.cpp` —
unlike `OrionConfig`, `KellyConfig` doesn't carry a bitrate field).

### Simulated states

Each controller cycles `IDLE → ACCELERATING → BRAKING → ERROR_STATE → IDLE → …`
every `STATE_DURATION` (500 ms), updating its telemetry in `applyState()`:

| State | TPS A/D | Brake A/D | RPM | PWM | Error code |
| --- | --- | --- | --- | --- | --- |
| `IDLE` | 0 | 0 | 0 | 0 | `0x0000` |
| `ACCELERATING` | 200 | 0 | 3500 | 85 | `0x0000` |
| `BRAKING` | 0 | 180 | 1200 | 15 | `0x0000` |
| `ERROR_STATE` | 0 | 0 | 0 | 0 | `0x4008` |

### CCP query/response protocol

Unlike the BMS, a Kelly controller never speaks first: `loop()` waits for a CAN
frame addressed to a controller's `queryId`, then `handleQuery()` reads the
first payload byte as a CCP command code and replies on that controller's
`responseId`. Commands (or sub-commands) the simulator doesn't recognize
produce no reply at all, *except* for the explicit `default` case below.

| Command | Name | Reply payload |
| --- | --- | --- |
| `0xF2`, sub-command `64` | `CCP_FLASH_READ` → `INFO_MODULE_NAME` | 8 ASCII bytes: `"KHB12601"` |
| `0xF2`, sub-command `83` | `CCP_FLASH_READ` → `INFO_SOFTWARE_VER` | 2 BCD bytes `0x01 0x01` (firmware "v1.1") |
| `0xF2`, sub-command `4` | `CCP_FLASH_READ` → `CAL_TPS_DEAD_ZONE_LOW` | 1 byte: `10` |
| `0xF2`, sub-command `5` | `CCP_FLASH_READ` → `CAL_BRAKE_DEAD_ZONE_LOW` | 1 byte: `10` |
| `0xF2`, sub-command `38` | `CCP_FLASH_READ` → `CAL_TPS_DEAD_ZONE_HIGH` | 1 byte: `245` |
| `0xF2`, sub-command `39` | `CCP_FLASH_READ` → `CAL_BRAKE_DEAD_ZONE_HIGH` | 1 byte: `245` |
| `0x1B` | `CCP_A2D_BATCH_READ1` | 5 bytes: brake A/D, TPS A/D, control-power A/D (`120`), Vs A/D (`127`, ≈5 V rail), B+ A/D (`150`) — all but the first two are fixed dummy values |
| `0x1A` | `CCP_A2D_BATCH_READ2` | 6 bytes: three-phase currents `Ia, Ib, Ic` (`128` each) and voltages `Va, Vb, Vc` (`110` each) — fixed dummy values |
| `0x33` | `CCP_MONITOR1` | 6 bytes: PWM, motor-enable flag (`0` while in `ERROR_STATE`, else `1`), motor temperature (`45 °C`), controller temperature (`35 °C`), high-/low-side FET heat-sink temperatures (`38 °C` / `37 °C`) |
| `0x37` | `CCP_MONITOR2` | 5 bytes: RPM (big-endian `uint16`), current as % of rated (`50`), error code (big-endian `uint16`) |
| `0x42`, with `COM_READING` (`rxBuf[1]`) `== 0` | `COM_SW_ACC` (throttle switch) | 1 byte: `1` if currently `ACCELERATING`, else `0` |
| `0x43`, with `COM_READING == 0` | `COM_SW_BRK` (brake switch) | 1 byte: `1` if currently `BRAKING`, else `0` |
| `0x44`, with `COM_READING == 0` | `COM_SW_REV` (reverse switch) | 1 byte: always `0` — reverse isn't simulated |
| anything else | `CCP_INVALID_COMMAND` | 1 byte: `0xE3` |

The dead-zone calibration values returned over `0xF2` are defined as constants
in `lib/kelly/kelly.h:5-8` (`CAL_TPS_DEAD_ZONE_LOW/HIGH`,
`CAL_BRAKE_DEAD_ZONE_LOW/HIGH`).

## Configuration reference

Shared tunables live in `include/header.h`; per-component identifiers live in
the `*_CONFIG` constants near the top of `src/main.cpp`.

| Constant | Value | Defined in | Effect |
| --- | --- | --- | --- |
| `SPI_CS_PIN` | `9` | `include/header.h` | Digital pin wired to the CAN module's chip-select line |
| `STATE_DURATION` | `500` ms | `include/header.h` | How often each simulator's state machine advances to its next state |
| `BROADCAST_INTERVAL_MS` | `100` ms | `include/header.h` | How often the BMS simulator pushes its three CAN frames |
| `DEBUG_ON` | undefined by default | build flag | When defined, turns `DEBUG_PRINT`/`DEBUG_PRINTLN` into real `Serial.print`/`println` calls |
| `CAL_TPS_DEAD_ZONE_LOW` / `HIGH` | `10` / `245` | `lib/kelly/kelly.h` | Throttle-position dead-zone calibration values reported over CCP |
| `CAL_BRAKE_DEAD_ZONE_LOW` / `HIGH` | `10` / `245` | `lib/kelly/kelly.h` | Brake-position dead-zone calibration values reported over CCP |
| `BMS_CONFIG` | `{ 0x6B0, 0x6B2, 0x6B3, CAN_500KBPS }` | `src/main.cpp` | BMS broadcast CAN IDs and bus bitrate |
| `LEFT_CONFIG` / `RIGHT_CONFIG` | query `0x01`; response `0x64` / `0xC8` | `src/main.cpp` | Kelly controllers' query and response CAN IDs |
