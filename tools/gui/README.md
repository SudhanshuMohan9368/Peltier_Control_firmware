# Peltier test / PID tuning GUI

Front-end for the firmware over **Serial** (`src/serial_cmd.cpp`, 115200
baud) or **CAN** (`src/can_bus.cpp`, 500 kbps) — pick one with the
*Transport* dropdown before connecting. Plots the status line the firmware already prints
once a second (Peltier/board temp, target, PWM), and can log every parsed
sample to CSV.

## Setup

```
pip install -r requirements.txt
python peltier_gui.py
```

Tkinter ships with standard Python on Windows, no separate install needed —
**except** the Microsoft Store Python build (the one at
`...\AppData\Local\Microsoft\WindowsApps\python.exe`) does not include it.
On this machine, use the Anaconda interpreter instead, which already has
both `pyserial` and `matplotlib`:

```
"C:\Users\sudhanshu Mohan\anaconda3\python.exe" peltier_gui.py
```

## CAN transport

Needs `python-can` (in `requirements.txt`) and a USB-CAN adapter. Choose
*Transport = CAN*, then set:

- **Interface** — python-can backend (`slcan` for CANable/serial-style
  dongles, `pcan`, `socketcan`, `gs_usb`, `kvaser`, `vector`; `virtual` for
  testing without hardware).
- **Channel** — e.g. `COM5` for slcan, `PCAN_USBBUS1` for PCAN, `0` for gs_usb.
- **Bitrate** — 500000 (firmware fixed). **Device ID** — default `0x701`
  (range `0x701`-`0x70F`); enter `0x700` to address the discovery ID.

Needs firmware **2.1.0** (CAN protocol v2, IDs `0x701`-`0x70F`). For firmware
**2.2.0** (Beluga IDs `0x6A1`-`0x6A4`) use `peltier_gui2.py`, see below. The GUI sends requests
to the Device ID and listens for the board's ACK on ID+0x10 (`0x711`) and
PROCESSED / events on ID+0x20 (`0x721`). On connect it asks for the version
and prints `Firmware x.y.z  CAN protocol v2`. Older v1 firmware replies on
the Device ID itself, and the console says so.

The same buttons work: Run/Heat/Stop, `temp`, fan on/off, `invert_on/off`,
hold mode, `can_id <id>` (the GUI follows the new ID after the unit
confirms), **Version** and **Apply reached band**. Once a second the GUI
reads the board's status (FSM state, mode, fan, target, reached flag,
Peltier temp) and board temperature (whole degrees). The graph and CSV get
those. When the board sends `TARGET_REACHED`, the console shows
`RX EVENT TARGET_REACHED run=.. T=..C target=..C` and the **Reached**
readout turns `YES`. Not available over CAN, by firmware design: PWM, PID
gains/band, autotune, adapt, `save`, `config`, `can_stats`. Those print
"serial-only" in the console; switch to Serial for them. CAN setpoints are
one byte, so fractional targets are rounded to whole degrees.

Over Serial, the **Reached** readout follows the firmware's
`TARGET REACHED run=..` line and the `Reached=` field of `status`.

## What it does

- Port picker + connect/disconnect, auto-reconnect not implemented on
  purpose (matches the firmware's "no surprises" serial philosophy).
- Run / Heat / Stop / fan controls, `status` / `config` / `save` buttons.
- Manual PID gain entry (Kp/Ki/Kd) and hysteresis band, sent via the new
  `kp <val>` / `ki <val>` / `kd <val>` / `band <val>` serial commands
  (added alongside this GUI — see `src/serial_cmd.cpp`). Fields
  auto-populate from the boot banner, `config` replies, and autotune
  results so you always see the gains currently running on the board.
- Autotune trigger (`autotune cool/heat <C>`) and adapt on/off/reset for
  the bang-bang hysteresis self-tuning.
- Live graph: Peltier temp, board temp, target, and PWM vs. time
  (last 10 minutes kept in memory).
- Raw command box for anything not covered by a button.
- CSV logging: "Start CSV Logging" prompts for a save path, then appends
  one row per parsed status line (timestamp, elapsed seconds, state,
  mode, PWM, both temps, target, fan) until stopped.

## Notes

- Gain/band changes are RAM-only on the firmware side until you send
  `save` (same "protect flash write endurance" rule as everything else
  in this project) — the GUI's "Save to flash" button does that.
- The parser only understands the exact status-line format in
  `src/main.cpp`'s `loop()` print (`[STATE|MODE] PWM:.. P:..C B:..C
  T:..C Fan:..`). If that format changes, update `STATUS_RE` in
  `peltier_gui.py` to match.

## GUI 2 (`peltier_gui2.py`) - firmware 2.2.0, Beluga IDs

Same GUI and buttons as `peltier_gui.py`, for firmware **2.2.0+**, which
moved the CAN IDs into the Beluga `0x6Ax` block (next to the miscellaneous
board `0x6A5`/`0x6B5`):

| | Request | ACK | Response / events |
|---|---|---|---|
| Unit 0 (default) | `0x6A1` | `0x6B1` | `0x6C1` |
| Unit 1 | `0x6A2` | `0x6B2` | `0x6C2` |
| Discovery | `0x6A0` | `0x6B0` | `0x6C0` |

Device IDs `0x6A1`-`0x6A4` (or `0x6A0` for discovery). Entering a 2.1.0 ID
(`0x701`...) is refused with a hint to use `peltier_gui.py`. Serial mode is
identical in both GUIs.

    python peltier_gui2.py

`peltier_gui.py` is unchanged and still talks to 2.1.0 boards.
