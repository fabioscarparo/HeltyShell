<p align="center">
  <img src="assets/icon.svg" alt="HeltyShell icon" width="96">
</p>

<h1 align="center">
  <img src="assets/name.svg" alt="HeltyShell" width="360">
</h1>

<p align="center">
  <strong>Interactive shell for Helty Flow ventilation units (Flow40, Flow120) over Modbus RTU.<br>
  Read temperatures, sensors, air counters, configuration and alarms; change the fan speed; inspect any register. One Python file, no dependencies.</strong>
</p>

<p align="center">
  <a href="https://www.python.org/"><img alt="Python 3.9+" src="https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=fff"></a>
  <img alt="macOS | Linux" src="https://img.shields.io/badge/Platform-macOS%20%7C%20Linux-333">
  <img alt="Modbus RTU" src="https://img.shields.io/badge/Modbus-RTU-333">
  <img alt="No dependencies" src="https://img.shields.io/badge/Dependencies-none-333">
  <a href="LICENSE"><img alt="MIT" src="https://img.shields.io/badge/License-MIT-333"></a>
</p>


HeltyShell talks to a **Helty Flow** decentralized ventilation unit with heat recovery (**Flow40**, **Flow120**), through the Modbus terminal block of the unit and an inexpensive **USB-RS485 adapter**. It finds the unit on the bus by itself, detects whether it uses **Green or Blue electronics (PCB)**, adapts to the fitted sensors, shows its state in plain words and lets you change the operating mode from the terminal.

It is meant for the moments when you need to look inside the unit: checking the wiring, finding its Modbus address, exploring its registers or trying commands before building a permanent integration.

Writing to a machine that ventilates your home deserves some care, so every write goes through a single path with a dozen safeguards. Out of the box only the machine state register is writable, the unit's model is verified before anything is sent, and a write that is not acknowledged is never retried blindly.

The whole tool is a single Python file that drives the serial port directly through `termios`: no `pyserial`, no `pip install`, just the `python3` that already comes with macOS.

---

## Getting started

### Requirements

- A **Helty Flow40** or **Helty Flow120** with the Modbus terminal block: the green 7-position terminal block (1-6 and X) next to the RJ socket.
- A **USB-RS485 adapter**, such as the common CH340/CH343, FTDI or CP210x based ones. The shell finds it by itself when it shows up as `/dev/cu.usbserial*`, `/dev/cu.usbmodem*`, `/dev/cu.wchusbserial*`, `/dev/ttyUSB*` or `/dev/ttyACM*`; any other path can be given with `--port`.
- **macOS or Linux** with **Python 3.9** or later.

### Wiring

Connect the adapter to terminals 4 and 5 of the unit:

| Unit terminal | Signal | Adapter |
|---|---|---|
| 4 | Modbus + | A (D+) |
| 5 | Modbus - | B (D-) |

The adapter is powered over USB, so the 24 V terminals of the unit (1 and 2) stay unconnected. Turn the unit off before opening it and connecting the wires.

If the unit does not respond, swap A and B: manufacturers do not label the two lines consistently, and swapping them does no harm.

The RS-485 bus must have **a single master**. If another Modbus gateway is connected to the unit, for example an ESPHome device, disconnect it while HeltyShell is in use. On tested Green PCB units the built-in front control panel continues to work alongside a Modbus master, though Helty's newer Flow120 datasheet notes that some control panel configurations are disabled when Modbus RTU is used.

### Running

```bash
git clone https://github.com/fabioscarparo/HeltyShell.git
cd HeltyShell
./helty
```

The shell finds the serial port and the unit by itself. A single command can also be run without opening the shell, which makes HeltyShell usable from scripts:

```bash
./helty status
./helty speed 2
```

The exit code is `0` only if the command succeeded: a command blocked by a safeguard or cancelled at a confirmation returns `1`.

---

## At a glance

```text
$ ./helty
HeltyShell - Helty Flow control over Modbus RTU
Port: /dev/cu.usbserial-110 · 19200 8N1
✓ Unit found: slave 2, Helty Flow (Flow40 / Flow120) (PID 0x1102)
Type 'help' for the list of commands, 'exit' to quit.
helty[2]> status
  Mode                Off  (0)
  Indoor temp.        21.6 °C
  Outdoor temp.       18.0 °C
  Filter air          21970 m³
  Total air           21970 m³
  Alarms              none
helty[2]> config
  PCB                 Green
  Auto free-cooling   off
  Sensors             active
  Panel LED           on
  Manual FC timer     20 min
  Heater ON temp.     -14.0 °C
  Heater OFF temp.    3.0 °C
  Elite power LED     0 %
  Elite light timer   infinite (0)
helty[2]> speed 2
✓ Mode: Speed 2
helty[2]> mode
    0  Off
    1  Speed 1
  ● 2  Speed 2
    3  Speed 3
    4  Speed 4
    5  Hyper
    6  Night
    7  Free cooling
helty[2]> write 5 1
Write blocked: HR 5 is protected (password and non-volatile data): the shell never writes it.
```

---

## Commands

### Control

| Command | Description |
|---|---|
| `status` | Mode, temperatures, fitted sensors, air counters, active functions and alarms |
| `off` | Turns the unit off |
| `speed <1-4>` | Sets the fan speed |
| `hyper`, `night`, `freecooling` | Start a preset |
| `mode [0-7 \| name]` | Without arguments shows the current mode and the list, otherwise sets it |
| `monitor [seconds]` | Reads the status at intervals (default 5 s), Ctrl+C to stop |

Mode names also work as commands on their own: `v1` to `v4`, `boost` for Hyper, `free` or `fc` for Free cooling.

### Readings

| Command | Description |
|---|---|
| `temp` | Indoor and outdoor temperature |
| `alarms` | Alarm and status register (`IR 1006`), bit by bit |
| `info` | Port, slave, firmware, model, detected PCB (Green/Blue) and fitted sensors |
| `config` | Unit configuration registers (auto-detects Green or Blue PCB) |
| `dump [ir\|hr] [from] [to]` | Lists registers one by one (default IR 1000-1020) |
| `read <ir\|hr> <address> [count]` | Reads raw registers, in decimal, hex and signed |
| `write <address> <value>` | Writes a holding register, through every safeguard below |

### Unit and bus

| Command | Description |
|---|---|
| `identify` | Finds the unit on the bus and checks its model |
| `scan [from] [to]` | Lists every slave that responds and its model (default 1-247) |
| `id [n]` | Shows or changes the slave address, checking the model |
| `model [flow40\|flow120\|clear]` | Shows or sets the unit model profile (nominal airflow, power, heat recovery, noise and filters) |
| `port [path]` | Shows the current and available ports, or opens another one |
| `timeout [seconds]` | Shows or changes the response timeout |
| `debug [on\|off]` | Shows the Modbus frames sent and received |

### Safety

| Command | Description |
|---|---|
| `safety` | Summary of the active safeguards |
| `readonly [on\|off]` | Blocks or allows every write |
| `log [n]` | The latest writes from the log (default 10) |
| `exit` | Closes the shell (also `quit` or Ctrl+D) |

`help` lists the commands and `help <command>` explains one. Tab completes commands, mode names and port paths, and the history is kept between sessions.

Ctrl+C interrupts the running command or clears the line being typed without closing the shell, and at a confirmation prompt it means *no*. A write that has already been sent is not interrupted: the shell reads it back and logs it before returning to the prompt.

---

## Safeguards

Every write goes through a single check, in this order:

1. **Read-only mode.** With `--read-only` or `readonly on`, no write is sent.
2. **Protected registers.** HR 0-15 hold the password and non-volatile data and are never written, not even in expert mode.
3. **Allowed registers and values.** Without `--expert`, only HR 1000 (machine state) is writable, with values 0 to 7.
4. **Model check.** Before writing, the shell verifies that the slave has a known Helty Flow PID (`0x1102`) and blocks otherwise; `--ignore-pid` allows unknown or unexposed PIDs only when you ask for it. A corrupted response is requested again, so a single glitch on the bus does not block the session.
5. **No needless writes.** If the register already holds the requested value, nothing is sent.
6. **Minimum interval.** At least 3 seconds between two writes, also across separate runs of `./helty`. Turning the unit off is always allowed.
7. **Typed confirmation in expert mode.** Writing a register other than HR 1000 requires typing its number. For signed temperature registers (`HR 1070`, `HR 1072`), negative values are accepted and encoded as 16-bit two's complement.
8. **Free bus.** The shell listens to the bus for 0.3 seconds before writing and blocks the write if it hears another master. This is a best-effort check: a master that polls every 30 or 60 seconds almost always goes unnoticed, so disconnecting it is what really protects the bus.
9. **Active faults.** If the unit reports a fault (sensors, fans, EEPROM, frost), starting it requires a confirmation.
10. **No retries.** If the unit does not acknowledge a write, the shell does not repeat it: it reads the register back and reports its current value.
11. **Read-back and log.** Every write is read back and logged to `helty_writes.log` with the previous, requested and read-back values.
12. **No broadcast.** Every request goes to a single address (1-247), never to all units at once.
13. **Exclusive port.** While the shell is open, no other HeltyShell can use the same serial port, and on real adapters no other program can either.

Reading never changes anything: `status`, `monitor`, `dump`, `read` and `scan` are always safe.

---

## Options

| Option | Default | Description |
|---|---|---|
| `--port`, `-p` | detected automatically | Serial port |
| `--id`, `-a` | found automatically | Slave address of the unit (1-247) |
| `--model`, `-m` | saved profile (or none) | Unit model profile for nominal specs (`flow40` or `flow120`) |
| `--baud`, `-b` | `19200` | Baud rate |
| `--parity`, `-P` | `N` | Parity: `N`, `E` or `O` |
| `--timeout`, `-t` | `0.5` | Response timeout in seconds |
| `--debug`, `-d` | off | Shows the Modbus frames |
| `--read-only`, `-r` | off | Blocks every write |
| `--expert` | off | Allows writing registers other than HR 1000, with a typed confirmation |
| `--ignore-pid` | off | Allows writes even if the model is not recognised |

The exit codes are `0` on success, `1` when the command fails, is blocked or is cancelled, `2` for an invalid `--id` and `130` when interrupted with Ctrl+C. Colours are turned off when the output is not a terminal or the `NO_COLOR` variable is set.

---

## How it works

### Talking to the unit

Helty Flow units (Flow40, Flow120) speak the **Helty Device Remote Protocol** (HDRP) and the **Helty Device Application Protocol** (HDAP), built on Modbus RTU:

| Parameter | Value |
|---|---|
| Physical layer | RS-485, terminals 4 (+) and 5 (-) |
| Speed and format | 19200 baud, 8 data bits, no parity, 1 stop bit |
| Factory address | 2 |
| Functions used | `03` read holding registers, `04` read input registers, `06` write single register |

### Registers

Helty ships Flow units with two PCB revisions: **Green PCB** and **Blue PCB** (*Elettronica Verde* / *Elettronica Blu*). Input registers and machine state control (`HR 1000`) are shared; configuration holding registers differ between the two PCBs. HeltyShell detects the PCB automatically by probing `HR 1060` (Green) vs `HR 1101`/`1085`/`1096` (Blue).

#### Input registers (`FC 04`)

| Register | Content | Unit / Notes |
|---|---|---|
| IR 1000 | Indoor temperature | Signed `×0.1 °C` |
| IR 1001 | Outdoor temperature | Signed `×0.1 °C`, below zero in winter |
| IR 1004 | Relative humidity | `×0.1 %` (fallback `400` = `40.0 %` when sensor is not fitted) |
| IR 1005 | CO2eq / CO2 | `ppm` (when CO2 sensor is fitted) |
| IR 1006 | Alarms and status flags | 16-bit bitmask, see below |
| IR 1010 | Partial filter air counter | `×10 m³` (Helty's table writes `10^-1 mc`, meaning raw = m³ / 10) |
| IR 1011 | Temperature? | `×0.1 °C` (observed equal to IR 1000) |
| IR 1012 | Firmware version | e.g. `117` |
| IR 1013 | Product ID (PID) | `0x1102` on tested Flow40 and Flow120 (Green PCB) |
| IR 1015 | VOC / IAQ | `ppb` or VOC index (when sensor is fitted) |
| IR 1020 | Total air volume counter | `×10 m³` (raw = m³ / 10, up to 655350 m³) |

The alarm and status register (`IR 1006`) uses all 16 bits:

| Bit | Meaning | Kind |
|---|---|---|
| `0x0001` | Internal sensor fault | Alarm |
| `0x0002` | External sensor fault | Alarm |
| `0x0004` | Internal fan fault | Alarm |
| `0x0008` | External fan fault | Alarm |
| `0x0010` | EEPROM error | Alarm |
| `0x0020` | Frost alarm (ICE / indoor temp.) | Alarm |
| `0x0040` | High humidity | Alarm |
| `0x0080` | High/low humidity | Alarm |
| `0x0100` | Temperature delta / low temperature | Alarm |
| `0x0200` | CO2/VOC alarm | Alarm |
| `0x0400` | Filter alarm | Alarm |
| `0x0800` | Free-heating active | Status |
| `0x1000` | Humidity sensor not fitted | Info |
| `0x2000` | Free-cooling active | Status |
| `0x4000` | CO2/VOC sensor not fitted | Info |
| `0x8000` | Automatic free-cooling (Helty's sheet says Blue PCB only, also active on tested Green PCB fw 117) | Status |

`status` and `monitor` inspect `0x1000` and `0x4000` dynamically: humidity, CO2 and VOC are displayed only when the corresponding sensor is fitted, and operational status flags (`0x0800`, `0x2000`, `0x8000`) are shown as active functions rather than alarms. On a healthy unit without humidity/CO2 sensors, `IR 1006` normally reads `0x5000` (`20480`) with automatic free-cooling off, and `0xD000` (`53248`) when automatic free-cooling is enabled.

#### Holding registers (`FC 03` / `FC 06`)

| Register | Range / Unit | Content | Green PCB | Blue PCB |
|---|---|---|---|---|
| HR 0-15 | | Password and non-volatile data (never written) | - | - |
| HR 1000 | `0-7` | Machine state (`0` off, `1-4` speed, `5` Hyper, `6` Night, `7` Free cooling) | yes | yes |
| HR 1051 | `0-9999 min` | Manual free-cooling timer (default `20`) | yes* | yes |
| HR 1060 | bitmask | `ConfigStatus`: `0x01` AutoFC, `0x02` No sensors, `0x04` Panel LED off | yes | no |
| HR 1063 | `0-100 %` | Power LED intensity (Elite models only) | yes | no |
| HR 1064 | `0-999 s` | Light timer, `0` = infinite (Elite models only) | yes | no |
| HR 1070 | `-200..100` (`×0.1 °C`) | Heater ON temperature (signed 16-bit) | yes | yes |
| HR 1072 | `-400..400` (`×0.1 °C`) | Heater OFF temperature (signed 16-bit) | yes | yes |
| HR 1085 | `0-1` | Exclude sensors (`0` active, `1` excluded) | no | yes |
| HR 1096 | `0-1` | Panel LED (`0` on, `1` off) | no | yes |
| HR 1100 | `0x4550` | Reset partial filter counter (`m³`) | no | yes |
| HR 1101 | `0-1` | Free-cooling mode (`0` manual, `1` auto) | no | yes |
| HR 1117 | `1-254` | Modbus slave ID (default `2`) | no | yes |

*\*Helty's documentation marks `HR 1051` as Blue PCB only, but it also responds (`20` min) on tested Green PCB Flow40 and Flow120 units. `HR 1060` is confirmed writable on Green PCB (bit `0x01` toggles automatic free-cooling and updates `IR 1006` bit `0x8000`; bit `0x04` is saved by the board, though Flow40 standard panels ignore panel LED off, while Flow120 lists Panel LED On/Off as supported).*

### Flow40 vs Flow120 specifications

Because both Flow40 and Flow120 (Green PCB, firmware 117) report the same product ID (`0x1102`), HeltyShell cannot distinguish them over Modbus alone. Setting an optional profile with `model flow40` or `model flow120` (remembered per port and slave in `.helty_state.json`, or passed with `--model`) adds nominal datasheet specs to `mode`, `status` and `info`.

| Mode (`HR 1000`) | Flow40 airflow / power / recovery / sound (3 m) | Flow120 airflow / power / recovery / sound (3 m) |
|---|---|---|
| Night (`6`) | 8 m³/h · 2 W · 91% · 14.5 dB(A) | 13 m³/h · 3 W · 88% · 18.5 dB(A) |
| Speed 1 (`1`) | 10 m³/h · 4 W · 91% · 15.0 dB(A) | 30 m³/h · 6 W · 82% · 19.5 dB(A) |
| Speed 2 (`2`) | 17 m³/h · 6 W · 80% · 20.9 dB(A) | 45 m³/h · 9 W · 75% · 23.5 dB(A) |
| Speed 3 (`3`) | 26 m³/h · 9 W · 76% · 26.3 dB(A) | 60 m³/h · 13 W · 72% · 28.5 dB(A) |
| Speed 4 (`4`) | 37 m³/h · 18 W · 70% · 34.5 dB(A) | 80 m³/h · 16.3 W · 68% · 35.5 dB(A) |
| Hyper (`5`) | 42 m³/h · 20 W · 68% · 37.5 dB(A) | 120 m³/h · 39 W · 57% · 42.5 dB(A) |

Additional datasheet notes:

- **Filters**: Flow40 uses `ePM2.5 65% + Coarse 90%` (intake) and `Coarse 70%` (exhaust). Flow120 / 120H / C120 use `ePM2.5 65% (F7)` (intake, optional `ePM1 80% (F9)`) and `Coarse 60% (G1)` (exhaust).
- **Power and dimensions**: both run on 230 V AC (24 V DC internal); Flow40 draws up to 0.15 A (108 x 408 x 253 mm, 4 kg), Flow120 up to 0.3 A (160 x 920 x 286 mm, 10 kg). Flow30 does not support Modbus RTU.
- **Sensors and control panel**: external CO2/IAQ monitors require the Cloud control panel; standard-panel units therefore report the CO2/VOC missing-sensor bit (`0x4000`). Although Helty's Flow120 datasheet notes that Modbus RTU disables the control panel on some configurations, on tested Green PCB units the standard front panel and an ESPHome Modbus master work simultaneously.

### Finding the unit

At start-up the shell tries the last address that worked on that port, then the factory address 2. If neither responds it scans the whole bus (1-247, about 40 seconds) and checks the product ID of every device that answers. When it finds a known Helty unit it remembers the port and the address, so the next start is immediate.

With several serial devices connected, for example the adapter and a development board, it uses the port where the unit was found last time. It never tries the other ports at random: opening a port can reset boards such as an ESP32.

### Driving the serial port

The port is opened in raw mode through `termios`, with a non-blocking file descriptor and `select()` for timeouts. Responses are framed by their expected length, and each one is checked for CRC, sender address, function code and byte count before it is used. A 20 ms gap separates two frames.

The port is locked with `flock` against other instances of the shell and with `TIOCEXCL` against any other program, so two masters cannot end up sharing the same adapter.

---

## Files

The shell keeps its files next to the script:

| File | Content |
|---|---|
| `.helty_state.json` | Remembered port, address, model profile and time of the last write |
| `.helty_history` | Command history |
| `helty_writes.log` | One line per write attempt |

---

## Tests

The tests run against **simulated Helty Flow units (Green and Blue PCB) on a pseudo-terminal**, so neither the unit nor the adapter is needed:

```bash
python3 -m unittest -v test_helty_shell
```

The simulated units can corrupt their responses on request, which lets the tests cover Green/Blue PCB detection, fitted vs unfitted sensors, operational status flags, safeguards, signed expert writes, noisy buses, exit codes, Ctrl+C, the remembered port, exclusive access and Tab completion. They use a temporary directory and never touch the real state and log files.

---

## Project structure

```text
assets/
  icon.svg               the HeltyShell icon
  name.svg               the HeltyShell wordmark

helty                    launcher: ./helty [options] [command]
helty_shell.py           the whole shell: serial port, Modbus RTU client, safeguards, commands
test_helty_shell.py      tests against simulated Helty Flow units (Green and Blue PCB)
```

---

## Known limits

HeltyShell has been developed and tested on macOS with a **Flow40** and a **Flow120** (both Green PCB, firmware 117, PID `0x1102`) using USB-RS485 adapters. Linux uses the same `termios` interfaces and its device names are recognised, but it has not been tried with real hardware. Windows is not supported.

Blue PCB support (`config`, PCB auto-detection and Blue-specific registers) is implemented from Helty's official Modbus register documentation and covered by the simulated test suite, but has not yet been tested against a physical Blue PCB unit.

Only PID `0x1102` is recognised out of the box. Other Helty units or firmware revisions that expose a different PID (or omit `IR 1013`) can be used with `--ignore-pid`.

---

## Note

HeltyShell is a **personal project**, provided as is: use it at your own risk. Opening the unit and connecting anything to it may affect its warranty.

It is **not affiliated with, endorsed by, or developed by Helty**. Helty, Flow40 and Flow120 are trademarks of their respective owners, used only to describe compatibility and the hardware used during development.
