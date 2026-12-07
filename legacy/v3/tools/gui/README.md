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
- **Bitrate** — 500000 (firmware fixed). **Device ID** — default `0x701`;
  enter `0x700` to address the discovery ID.

The same buttons work: Run/Heat/Stop, `temp`, fan on/off, `invert_on/off`,
hold mode, and `can_id <id>` (the GUI follows the new ID after the unit
confirms). Temperatures are polled once a second (whole degrees, 0-254 C,
read-only), so the graph and CSV get Peltier/board temp, target, mode and
fan. Not available over CAN, by firmware design: PWM, FSM state detail,
PID gains/band, autotune, adapt, `save`, `config` — those buttons print
"serial-only" in the console; switch to Serial for them. CAN setpoints are
one byte, so fractional targets are rounded to whole degrees.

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
